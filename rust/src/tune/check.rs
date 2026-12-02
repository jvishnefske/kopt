//! `kopt check BOARD length [--rules FILE.toml]`: every `[[length.group]]` measured with the shared length model,
//! one verdict per rule, group and far-end part.
use serde_json::json;

use super::rules::{evaluate, measure, Compiled, GroupReport};
use crate::check::{Check, CheckResult, Ctx};
use crate::length::{LengthModel, Opts, MIL};
use crate::model::Model;

pub struct Length;

impl Check for Length {
    fn name(&self) -> &'static str {
        "length"
    }
    fn about(&self) -> &'static str {
        "routed length / skew groups ([[length.group]], --rules rules/ddr3-imx6.toml): max, match, pairs, windows"
    }
    fn run(&self, ctx: &Ctx) -> CheckResult {
        match run(ctx) {
            Ok(r) => r,
            Err(e) => CheckResult::error(self.name(), &e),
        }
    }
}

fn run(ctx: &Ctx) -> anyhow::Result<CheckResult> {
    let (rules, pack) = super::rule_set(ctx.cfg)?;
    let m = super::extract(ctx.kicad, &ctx.board, &ctx.work.join("length.model.json"))?;
    let mut r = verdict(&m, &rules)?;
    r.metrics["rules_file"] = json!(pack.map(|p| p.display().to_string()));
    Ok(r)
}

/// The check result of `rules` on model `m` (no KiCad needed: tests and `kopt tune` use it directly).
pub fn verdict(m: &Model, rules: &crate::config::LengthCfg) -> anyhow::Result<CheckResult> {
    let c = Compiled::new(rules)?;
    let lm = LengthModel::new(m, Opts { pad_hit: crate::length::PadHit::parse(&c.cfg.pad_hit)? });
    let members = measure(&lm, &c);
    let groups = evaluate(&c, &members);
    let n_rules: usize = groups.iter().map(|g| g.rules.len()).sum();
    let failed: Vec<String> = groups.iter().flat_map(|g| g.rules.iter().filter(|r| !r.pass).map(|r| format!("{}.{}", r.group, r.rule))).collect();
    let ok = failed.is_empty() && groups.iter().any(|g| !g.skipped);
    let summary = format!(
        "{}/{} rules pass in {} groups{} ({} members){}",
        n_rules - failed.len(),
        n_rules,
        groups.iter().filter(|g| !g.skipped).count(),
        match groups.iter().filter(|g| g.skipped).count() {
            0 => String::new(),
            n => format!(" ({n} without members skipped)"),
        },
        members.len(),
        if failed.is_empty() { String::new() } else { format!("; failing: {}", failed.join(", ")) }
    );
    let metrics = json!({"groups": groups.len(), "groups_pass": groups.iter().filter(|g| g.pass).count(), "rules": n_rules, "rules_failed": failed.len(),
        "members": members.len(), "unrouted": members.iter().filter(|m| m.length.is_none()).count(), "pad_hit": c.cfg.pad_hit});
    Ok(CheckResult::verdict("length", ok, summary, metrics).with_details(json!({"groups": groups, "text": table(&groups)})))
}

/// Text table: per group its verdicts, per member its length, deviation from the group's longest member, barrel and
/// stub share.
pub fn table(groups: &[GroupReport]) -> String {
    let mut s = String::new();
    for g in groups {
        if g.skipped {
            s += &format!("skip {} (no member on the board)\n", g.name);
            continue;
        }
        s += &format!("{} {}\n", if g.pass { "PASS" } else { "FAIL" }, g.name);
        for r in &g.rules {
            s += &format!("    {:<5} {:<11}{} {}\n", if r.pass { "ok" } else { "FAIL" }, r.rule, r.to.as_ref().map(|t| format!(" @{t}")).unwrap_or_default(), r.detail);
        }
        let hi = g.members.iter().filter_map(|m| m.length).fold(f64::NEG_INFINITY, f64::max);
        for m in &g.members {
            let l = m.length.map(|l| format!("{l:9.3} mm  {:+8.1} mil", (l - hi) / MIL)).unwrap_or_else(|| "     open".into());
            s += &format!(
                "      {:<14} {} -> {:<8} {l}  barrel {:.3}  stub {:.3}{}\n",
                m.short(),
                m.from,
                m.to.as_deref().unwrap_or("-"),
                m.barrel,
                m.stub,
                if m.series.is_empty() { String::new() } else { format!("  via {}", m.series.join(",")) }
            );
        }
    }
    s
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::config::Config;
    use crate::length::tests::{ball, base, fp, tr};

    #[test]
    fn check_on_a_synthetic_bus() {
        let mut m = base();
        let mut u1 = vec![];
        let mut u2 = vec![];
        for (i, (n, l)) in [("CLK_P", 20.0), ("CLK_N", 20.05), ("A0", 19.9), ("A1", 19.0)].iter().enumerate() {
            let y = i as f64;
            u1.push(ball(n, &format!("{}", i + 1), 0.0, y, 0.35, "F.Cu"));
            u2.push(ball(n, &format!("{}", i + 1), *l, y, 0.35, "F.Cu"));
            m.tracks.push(tr(n, "F.Cu", (0.0, y), (*l, y), 0.1));
        }
        m.footprints = vec![fp("U1", "", u1), fp("U2", "", u2)];
        let t = "[length]\n[[length.group]]\nname = 'clk'\nnets = 'CLK_[PN]'\npair_match = 0.127\n\
                 [[length.group]]\nname = 'addr'\nnets = 'A\\d'\nref = 'clk'\nref_max = 0\nref_min = -5.08\nmatch = 0.635\n";
        let c = Config::parse(t).unwrap();
        let r = verdict(&m, &c.length).unwrap();
        assert_eq!(r.status, crate::check::Status::Fail, "{}", r.summary);
        assert_eq!(r.metrics["rules_failed"], 1, "{}", r.summary);
        assert!(r.summary.contains("addr.match"), "{}", r.summary);
        let text = r.details["text"].as_str().unwrap();
        assert!(text.contains("A1") && text.contains("FAIL addr"), "{text}");
    }
}
