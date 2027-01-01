//! `kopt tune BOARD --group NAME [--rules FILE.toml] (--out OUT | --in-place)`: length / skew tuning.
//!
//! 1. stage the input, extract the model with pcbnew (as `kopt route`);
//! 2. measure every `[[length.group]]` with the shared length model and derive the targets from the rules
//!    (`tune::rules::targets`: reference groups grow over the groups that refer to them, the rest is raised into
//!    its band);
//! 3. with `--shorten` (two-way), the over-long members re-routed alone first (`tune::shorten`), then the accordion /
//!    trombone tuner on the selected groups (`tune::tuner`); the report gives every member's length and each
//!    group's spread (skew) before and after;
//! 4. the tuned model goes the way of `kopt route`'s candidates (`route::deliver`): write-back edits, apply with
//!    pcbnew on a staged copy, refill with kicad-cli, gate on new KiCad DRC errors and unrouted, repair rounds
//!    (here: nets with new DRC errors go back to their input copper), `--out` / `--in-place`.
use clap::Args;
use serde_json::json;
use std::collections::BTreeSet;
use std::path::PathBuf;

use super::common::{kicad, load_config, say};
use super::route::{deliver, out_target, Deliver};
use super::Global;
use crate::kicad::project::{resolve_board, stage, Work};
use crate::length::{LengthModel, Opts};
use crate::tune::rules::{evaluate, measure, targets, Compiled, GroupReport, Member};
use crate::tune::tuner::{Tuner, DONE};
use crate::zoo::Board;

#[derive(Args, Debug, Clone)]
pub struct TuneArgs {
    /// the board (.kicad_pcb, .kicad_pro or project directory)
    pub board: PathBuf,
    /// groups to tune (names of `[[length.group]]`, comma separated, or `all`)
    #[arg(long, default_value = "all", value_delimiter = ',')]
    pub group: Vec<String>,
    /// the rule pack (default `[check.length] rules`, else the config's `[length]`)
    #[arg(long)]
    pub rules: Option<PathBuf>,
    /// write the tuned board here (never the input)
    #[arg(long, conflicts_with = "in_place")]
    pub out: Option<PathBuf>,
    /// replace the input board (a backup is kept)
    #[arg(long)]
    pub in_place: bool,
    /// write even when KiCad holds a lock on the target, and even when the gate fails
    #[arg(long)]
    pub force: bool,
    /// also write the write-back edits JSON here
    #[arg(long)]
    pub emit_edits: Option<PathBuf>,
    /// stop after the write-back edits (with --emit-edits)
    #[arg(long)]
    pub no_apply: bool,
    /// skip the KiCad gate (DRC / unrouted)
    #[arg(long)]
    pub no_gate: bool,
    /// rounds of DRC repair (nets with new DRC errors go back to their input copper)
    #[arg(long, default_value_t = 3)]
    pub repair: usize,
    /// layers the tuner may meander on (default [tune] layers, else every copper layer)
    #[arg(long, value_delimiter = ',')]
    pub layers: Vec<String>,
    /// round-robin rounds (default [tune] rounds)
    #[arg(long)]
    pub rounds: Option<usize>,
    /// also write the tuned board model JSON here (before the gate)
    #[arg(long)]
    pub model_out: Option<PathBuf>,
    /// work directory (kept); default a temp dir removed on success
    #[arg(long)]
    pub work: Option<PathBuf>,
    #[arg(long)]
    pub keep_work: bool,
    /// two-way matching: first re-route alone every member more than its group's tolerance above the group's
    /// shortest member (or above max / target), kept when it gets shorter; then meander (default [tune] shorten)
    #[arg(long)]
    pub shorten: bool,
}

/// Per group and far-end part: the spread (longest - shortest member, mm) before and after, and every member's
/// length after.
fn skew_table(c: &Compiled, before: &[Member], after: &[Member], sel: &BTreeSet<String>) -> serde_json::Value {
    let spread = |ms: &[Member], g: &str, to: &str| -> Option<(f64, f64)> {
        let ls: Vec<f64> = ms.iter().filter(|m| m.group == g && m.to_ref.as_deref() == Some(to)).filter_map(|m| m.length).collect();
        (!ls.is_empty()).then(|| (ls.iter().cloned().fold(f64::INFINITY, f64::min), ls.iter().cloned().fold(0.0, f64::max)))
    };
    let mut rows = vec![];
    for cg in c.groups.iter().filter(|g| sel.contains(&g.g.name)) {
        let tos: BTreeSet<&String> = after.iter().chain(before).filter(|m| m.group == cg.g.name).filter_map(|m| m.to_ref.as_ref()).collect();
        for to in tos {
            let (b, a) = (spread(before, &cg.g.name, to), spread(after, &cg.g.name, to));
            let lens: serde_json::Map<String, serde_json::Value> = after.iter().filter(|m| m.group == cg.g.name && m.to_ref.as_ref() == Some(to)).map(|m| (m.short().to_string(), json!(m.length))).collect();
            rows.push(json!({"group": cg.g.name, "to": to, "spread_before": b.map(|x| x.1 - x.0), "spread_after": a.map(|x| x.1 - x.0),
                "shortest": a.map(|x| x.0), "longest": a.map(|x| x.1), "tolerance": cg.g.match_, "lengths": lens}));
        }
    }
    json!(rows)
}

fn verdicts(g: &[GroupReport]) -> serde_json::Value {
    let rules: Vec<_> = g.iter().flat_map(|g| g.rules.iter()).collect();
    json!({"rules": rules.len(), "pass": rules.iter().filter(|r| r.pass).count(),
        "failing": rules.iter().filter(|r| !r.pass).map(|r| format!("{}.{}", r.group, r.rule)).collect::<Vec<_>>()})
}

pub fn run(g: &Global, a: TuneArgs) -> anyhow::Result<i32> {
    let t0 = std::time::Instant::now();
    let board = resolve_board(&a.board)?;
    let mut cfg = load_config(g, Some(&board))?;
    if let Some(r) = &a.rules {
        anyhow::ensure!(r.exists(), "--rules {}: no such file", r.display());
        cfg.check.length.rules = Some(std::path::absolute(r)?.display().to_string());
    }
    if !a.layers.is_empty() {
        cfg.tune.layers = a.layers.clone();
    }
    if let Some(r) = a.rounds {
        cfg.tune.rounds = r;
    }
    cfg.tune.validate()?;
    let (rules, pack) = crate::tune::rule_set(&cfg)?;
    let c = Compiled::new(&rules)?;
    let names: BTreeSet<String> = c.groups.iter().map(|g| g.g.name.clone()).collect();
    let sel: BTreeSet<String> = if a.group.iter().any(|x| x == "all") { names.clone() } else { a.group.iter().cloned().collect() };
    for s in &sel {
        anyhow::ensure!(names.contains(s), "--group {s:?}: not a group of the rules ({})", names.iter().cloned().collect::<Vec<_>>().join(", "));
    }
    let target = out_target(&board, a.no_apply, a.in_place, a.out.as_ref(), a.force)?;

    let k = kicad(g, &cfg);
    let work = Work::new(a.work.as_deref(), a.keep_work)?;
    let stem = board.file_stem().map(|s| s.to_string_lossy().to_string()).unwrap_or_else(|| "board".into());
    let staged_in = stage(&board, None, &work.path("in"), &stem, false)?;
    say(g, format!("extract {}", board.display()));
    let raw_p = work.path("raw.json");
    k.helper()?.extract(&staged_in, &raw_p)?;
    let b = Board::load(&raw_p)?;
    // the tuner works on the model as extracted (KiCad's track uuids: the write-back rips exactly what it replaced)
    let kraw = crate::model::Model::load(&raw_p)?;

    // measure; two-way: shorten the over-long members first; targets
    let pad_hit = crate::length::PadHit::parse(&c.cfg.pad_hit)?;
    let members0 = measure(&LengthModel::new(&kraw, Opts { pad_hit }), &c);
    let before = evaluate(&c, &members0);
    let (start, shortened) = if a.shorten || cfg.tune.shorten {
        let (m, log) = crate::tune::shorten::shorten(&kraw, &cfg, &c, &sel, pad_hit)?;
        for at in &log {
            let f = |x: &std::collections::BTreeMap<String, f64>| x.iter().map(|(k, v)| format!("{k} {v:.3}")).collect::<Vec<_>>().join(", ");
            say(g, format!("shorten {}: {} ({} -> {})", crate::config::short_net(&at.net), at.why, f(&at.before), f(&at.after)));
        }
        (m, log)
    } else {
        (kraw.clone(), vec![])
    };
    let (members, tgts, notes) = {
        let members = if shortened.iter().any(|a| a.kept) { measure(&LengthModel::new(&start, Opts { pad_hit }), &c) } else { members0.clone() };
        let (t, notes) = targets(&c, &members, &cfg.tune, Some(&sel));
        (members, t, notes)
    };
    for n in &notes {
        say(g, format!("targets: {n}"));
    }
    let vb = verdicts(&before);
    say(g, format!("before: {}/{} rules pass{}", vb["pass"], vb["rules"], if vb["failing"].as_array().map(|v| v.is_empty()).unwrap_or(true) { String::new() } else { format!("; failing {}", vb["failing"]) }));

    // tune
    let t1 = std::time::Instant::now();
    let mut tu = Tuner::new(start.clone(), &cfg.tune, &cfg, &members, &tgts, &sel, pad_hit)?;
    let need0: f64 = tu.jobs.iter().map(|j| j.need().max(0.0)).sum();
    say(g, format!("tune: {} members of {} with {:.3} mm to add", tu.jobs.iter().filter(|j| j.need() > DONE).count(), sel.iter().cloned().collect::<Vec<_>>().join(","), need0));
    tu.run();
    for l in &tu.log {
        if l.starts_with("round") {
            say(g, l);
        }
    }
    let tune_s = t1.elapsed().as_secs_f64();
    let mut out_model = tu.m.clone();
    crate::tune::tuner::align_to_raw(&kraw, &mut out_model);
    if let Some(p) = &a.model_out {
        super::common::write_json(p, &out_model)?;
    }
    let after = {
        let lm = LengthModel::new(&out_model, Opts { pad_hit });
        evaluate(&c, &measure(&lm, &c))
    };
    let va = verdicts(&after);
    say(g, format!("after (model): {}/{} rules pass{} in {tune_s:.1} s", va["pass"], va["rules"], if va["failing"].as_array().map(|v| v.is_empty()).unwrap_or(true) { String::new() } else { format!("; failing {}", va["failing"]) }));
    let jobs: Vec<_> = tu.jobs.iter().map(|j| json!({"group": j.group, "net": j.net, "start": j.start, "target": j.target, "length": j.length, "left": j.need(), "moves": j.moves})).collect();
    if let Some(dir) = a.work.as_ref() {
        std::fs::write(dir.join("tune.log"), tu.log.join("\n"))?;
    }

    let rep = json!({"status": "ok", "command": "tune", "board": board.display().to_string(), "rules_file": pack.map(|p| p.display().to_string()),
        "groups": sel, "targets_notes": notes, "before": vb, "after_model": va, "jobs": jobs, "tune_s": tune_s, "shorten": shortened,
        "skew": skew_table(&c, &members0, &measure(&LengthModel::new(&out_model, Opts { pad_hit }), &c), &sel),
        "left": tu.jobs.iter().filter(|j| j.need() > DONE).map(|j| json!([j.net, j.need()])).collect::<Vec<_>>()});
    let d = Deliver { target, in_place: a.in_place, force: a.force, emit_edits: a.emit_edits.clone(), no_apply: a.no_apply, no_gate: a.no_gate, repair: a.repair, revert_only: true };
    let (code, mut rep) = deliver(g, &d, &cfg, &k, work, &board, &stem, &staged_in, &b, &kraw, &out_model, None, cfg.route.seed, rep, t0)?;
    // the delivered board's verdicts: after repair reverts, from the written candidate's own model
    let reverted = rep["repair"]["reverted_nets"].as_array().map(|v| v.len()).unwrap_or(0);
    if reverted > 0 {
        let take: BTreeSet<String> = rep["repair"]["reverted_nets"].as_array().into_iter().flatten().filter_map(|x| x.as_str().map(String::from)).collect();
        let m = super::route::merge_nets(&kraw, &out_model, &|n: &str| !take.contains(n));
        let lm = LengthModel::new(&m, Opts { pad_hit });
        rep["after"] = verdicts(&evaluate(&c, &measure(&lm, &c)));
    } else {
        rep["after"] = va.clone();
    }
    if g.json {
        println!("{}", serde_json::to_string_pretty(&rep)?);
    } else {
        println!(
            "{}: tune {} -> rules {}/{} -> {}/{} pass, DRC new {}, unrouted {} -> {}, write-back {} segs, {:.0} s{}",
            rep["status"].as_str().unwrap_or("?"),
            sel.iter().cloned().collect::<Vec<_>>().join(","),
            vb["pass"],
            vb["rules"],
            rep["after"]["pass"],
            rep["after"]["rules"],
            rep["drc"]["new"],
            rep["unrouted"]["before"],
            rep["unrouted"]["after"],
            rep["writeback"]["segs"],
            rep["wall_s"].as_f64().unwrap_or(0.0),
            rep["out"].as_str().map(|o| format!(" -> {o}")).or_else(|| rep["candidate"].as_str().map(|c| format!("; not written (candidate {c})"))).unwrap_or_default()
        );
        for r in rep["skew"].as_array().into_iter().flatten() {
            let mm = |k: &str| r[k].as_f64().map(|v| format!("{v:.3}")).unwrap_or_else(|| "-".into());
            println!("  {} @{}: spread {} -> {} mm (tolerance {}), {} .. {} mm", r["group"].as_str().unwrap_or(""), r["to"].as_str().unwrap_or(""), mm("spread_before"), mm("spread_after"), mm("tolerance"), mm("shortest"), mm("longest"));
        }
        if let Some(f) = rep["after"]["failing"].as_array().filter(|f| !f.is_empty()) {
            println!("  still failing: {}", f.iter().filter_map(|x| x.as_str()).collect::<Vec<_>>().join(", "));
        }
    }
    Ok(code)
}
