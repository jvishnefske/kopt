//! `kopt power rules`: IPC-2221 minimum-width DRC rules per rail, as a marked generated block of the board's
//! `.kicad_dru` (port of `b2/dru.py` and the POWER RULES section of the rex `.kicad_dru`).
//!
//! Rails with `rules != false` are grouped by (current, dT); each group gets an outer and an inner rule
//! `track_width (min W)` with the condition `(A.NetName == '..' || ..) && !A.intersectsCourtyard('*')` (the courtyard
//! neck-down exemption). A width at or below the board minimum (`[power] min_width`) gets no rule. The block sits
//! between [`BEGIN`] and [`END`]; user rules outside it are kept byte for byte, and re-running replaces only the block.
use std::collections::BTreeMap;

use super::ipc::{Stackup, MIL};
use crate::config::Config;

pub const BEGIN: &str = "# >>> kopt power rules (generated; do not edit) >>>";
pub const END: &str = "# <<< kopt power rules <<<";

/// One rule group: the rails of one current and dT.
#[derive(Clone, Debug, PartialEq)]
pub struct Group {
    pub current: f64,
    pub dt: f64,
    /// (rail name, net)
    pub nets: Vec<(String, String)>,
    pub outer: f64,
    pub inner: f64,
}

/// The rule groups of a config, highest current first. A net named by several rails takes the highest current.
/// `dt_override`: the CLI's `--dt` (wins over the rails' and `[power] dt`).
pub fn groups(cfg: &Config, st: &Stackup, dt_override: Option<f64>) -> anyhow::Result<Vec<Group>> {
    let p = &cfg.power;
    // net -> (current, dt, rail)
    let mut per: BTreeMap<String, (f64, f64, String)> = BTreeMap::new();
    for (name, r) in &p.rails {
        if r.rules == Some(false) || r.current <= 0.0 || r.net.is_empty() {
            continue;
        }
        anyhow::ensure!(!r.net.contains('\''), "rail {name}: net {:?} has a quote (not expressible in a KiCad rule condition)", r.net);
        let dt = dt_override.or(r.dt).unwrap_or(p.dt);
        anyhow::ensure!(dt > 0.0, "rail {name}: dT must be positive");
        let e = per.entry(r.net.clone()).or_insert((r.current, dt, name.clone()));
        if r.current > e.0 {
            *e = (r.current, dt, name.clone());
        }
    }
    let mut g: Vec<Group> = vec![];
    for (net, (i, dt, rail)) in per {
        let key = |x: &Group| (x.current - i).abs() < 1e-9 && (x.dt - dt).abs() < 1e-9;
        match g.iter_mut().find(|x| key(x)) {
            Some(x) => x.nets.push((rail, net)),
            None => g.push(Group { current: i, dt, nets: vec![(rail, net)], outer: st.rule_width(i, true, dt, p.min_width), inner: st.rule_width(i, false, dt, p.min_width) }),
        }
    }
    g.sort_by(|a, b| b.current.partial_cmp(&a.current).unwrap_or(std::cmp::Ordering::Equal).then(a.dt.partial_cmp(&b.dt).unwrap_or(std::cmp::Ordering::Equal)));
    Ok(g)
}

/// `5.8` -> `5A8`, `5` -> `5A0`, `0.52` -> `0A52` (the rex rule names).
pub fn current_tag(i: f64) -> String {
    let s = format!("{i:.3}");
    let s = s.trim_end_matches('0');
    let s = if s.ends_with('.') { format!("{s}0") } else { s.to_string() };
    s.replace('.', "A")
}

fn condition(g: &Group) -> String {
    let nets: Vec<String> = g.nets.iter().map(|(_, n)| format!("A.NetName == '{n}'")).collect();
    format!("({}) && !A.intersectsCourtyard('*')", nets.join(" || "))
}

/// The generated block (markers included, ends with a newline).
pub fn block(cfg: &Config, st: &Stackup, stackup_name: &str, dt_override: Option<f64>) -> anyhow::Result<String> {
    let gs = groups(cfg, st, dt_override)?;
    let minw = cfg.power.min_width;
    let mut s = String::new();
    s.push_str(BEGIN);
    s.push('\n');
    s.push_str("# Minimum track width per power net from its rated current (kopt power rules; [power.rails.*] of kopt.toml).\n");
    s.push_str("# Formula IPC-2221 (Fig. 6-4 curve fit):  I = k * dT^0.44 * A^0.725,  A [mil^2] = W [mil] * t [mil]\n");
    s.push_str("#   k = 0.048 outer (F.Cu, B.Cu), 0.024 inner;  W = (I / (k*dT^0.44))^(1/0.725) / t mil,\n");
    s.push_str(&format!("#   rounded up to 0.01 mm, never below the board minimum {minw} mm (no rule at the minimum).\n"));
    s.push_str(&format!(
        "#   Stackup {stackup_name}: outer t = {:.4} mm = {:.3} mil, inner t = {:.4} mm = {:.3} mil.\n",
        st.outer_mil * MIL,
        st.outer_mil,
        st.inner_mil * MIL,
        st.inner_mil
    ));
    s.push_str("#   Neck-down exemption: copper touching any footprint courtyard is not checked.\n");
    s.push_str("# Rails (rated current, dT, net):\n");
    for g in &gs {
        for (rail, net) in &g.nets {
            let r = if rail == net { String::new() } else { format!("  ({rail})") };
            s.push_str(&format!("#   {:>5.2} A  dT {:>4} C  {net}{r}\n", g.current, g.dt));
        }
    }
    s.push_str("# Resulting minimum widths (outer / inner):\n");
    for g in &gs {
        s.push_str(&format!("#   {:>5.2} A  dT {:>4} C  {:.2} / {:.2} mm\n", g.current, g.dt, g.outer, g.inner));
    }
    for g in &gs {
        let dt_tag = if dt_override.is_none() && (g.dt - cfg.power.dt).abs() > 1e-9 { format!("_dt{}", g.dt) } else { String::new() };
        s.push_str(&format!("\n# --- {} A\n", g.current));
        for (layer, w) in [("outer", g.outer), ("inner", g.inner)] {
            if w <= minw + 1e-9 {
                s.push_str(&format!("# ({layer}: {w:.2} mm is the board minimum, no rule)\n"));
                continue;
            }
            s.push_str(&format!(
                "(rule \"kopt_pwr_{}{dt_tag}_{layer}\"\n  (layer {layer})\n  (condition \"{}\")\n  (constraint track_width (min {w:.2}mm)))\n",
                current_tag(g.current),
                condition(g)
            ));
        }
    }
    s.push_str(END);
    s.push('\n');
    Ok(s)
}

/// `existing` (a `.kicad_dru`, or None) with the generated block replaced, or appended when it has none. Text outside
/// the markers is kept byte for byte.
pub fn splice(existing: Option<&str>, block: &str) -> anyhow::Result<String> {
    let t = existing.unwrap_or("");
    if t.trim().is_empty() {
        return Ok(format!("(version 1)\n\n{block}"));
    }
    match (t.find(BEGIN), t.find(END)) {
        (Some(a), Some(b)) if b > a => {
            let mut e = b + END.len();
            if t[e..].starts_with("\r\n") {
                e += 2;
            } else if t[e..].starts_with('\n') {
                e += 1;
            }
            Ok(format!("{}{block}{}", &t[..a], &t[e..]))
        }
        (None, None) => {
            let sep = if t.ends_with("\n\n") {
                ""
            } else if t.ends_with('\n') {
                "\n"
            } else {
                "\n\n"
            };
            Ok(format!("{t}{sep}{block}"))
        }
        _ => anyhow::bail!("the .kicad_dru has an unbalanced kopt power rules marker ({BEGIN:?} / {END:?}): fix it by hand"),
    }
}

/// net -> (outer min, inner min) of every `track_width (min ..)` rule of a `.kicad_dru` whose condition lists nets as
/// `A.NetName == '...'` (for comparing generated rules with hand-written ones). Later rules win.
pub fn width_rules(dru: &str) -> BTreeMap<String, (Option<f64>, Option<f64>)> {
    let mut m: BTreeMap<String, (Option<f64>, Option<f64>)> = BTreeMap::new();
    let mut rest = dru;
    while let Some(i) = rest.find("(rule ") {
        let r = &rest[i..];
        let end = r[1..].find("(rule ").map(|j| j + 1).unwrap_or(r.len());
        let body = &r[..end];
        rest = &r[end..];
        let Some(wi) = body.find("track_width (min ") else { continue };
        let w: Option<f64> = body[wi + 17..].split("mm").next().and_then(|x| x.trim().parse().ok());
        let outer = body.contains("(layer outer)");
        let inner = body.contains("(layer inner)");
        let mut s = body;
        while let Some(k) = s.find("A.NetName == '") {
            let a = &s[k + 14..];
            let Some(q) = a.find('\'') else { break };
            let n = &a[..q];
            if !n.contains('*') {
                let e = m.entry(n.to_string()).or_default();
                if outer || !inner {
                    e.0 = w;
                }
                if inner || !outer {
                    e.1 = w;
                }
            }
            s = &a[q..];
        }
    }
    m
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::config::RailCfg;

    fn cfg(rails: &[(&str, f64)]) -> Config {
        let mut c = Config::default();
        for (n, i) in rails {
            c.power.rails.insert(n.to_string(), RailCfg { net: n.to_string(), current: *i, ..Default::default() });
        }
        c
    }

    fn rex() -> Config {
        cfg(&[("+VIN", 5.0), ("+3V3", 3.0), ("+1V375_VDDSOC_IN", 2.5), ("+5V", 2.0), ("USB_HOST_VBUS", 1.0), ("+3V0_ALWAYS", 0.5), ("+VREF", 0.3), ("+1V2", 3.0)])
    }

    #[test]
    fn widths_equal_the_rex_header() {
        let st = Stackup::jlc6();
        let g = groups(&rex(), &st, None).unwrap();
        let w: Vec<(f64, f64, f64)> = g.iter().map(|g| (g.current, g.outer, g.inner)).collect();
        let want = [(5.0, 2.77, 14.39), (3.0, 1.37, 7.12), (2.5, 1.07, 5.54), (2.0, 0.79, 4.07), (1.0, 0.31, 1.57), (0.5, 0.12, 0.61), (0.3, 0.06, 0.30)];
        assert_eq!(w.len(), want.len());
        for ((i, o, n), (wi, wo, wn)) in w.iter().zip(want) {
            assert!((i - wi).abs() < 1e-9 && (o - wo).abs() < 1e-9 && (n - wn).abs() < 1e-9, "{i} A: {o}/{n} vs {wo}/{wn}");
        }
        assert_eq!(g[1].nets.iter().map(|x| x.1.as_str()).collect::<Vec<_>>(), ["+1V2", "+3V3"], "3 A group");
        let b = block(&rex(), &st, "jlc-6l", None).unwrap();
        assert!(b.contains("(rule \"kopt_pwr_5A0_outer\"\n  (layer outer)\n  (condition \"(A.NetName == '+VIN') && !A.intersectsCourtyard('*')\")\n  (constraint track_width (min 2.77mm)))"));
        assert!(b.contains("(condition \"(A.NetName == '+1V2' || A.NetName == '+3V3') && !A.intersectsCourtyard('*')\")\n  (constraint track_width (min 7.12mm))"));
        assert!(b.contains("(min 0.30mm)") && b.contains("(min 0.06mm)"));
        // the generated text parses back to the same widths
        let wr = width_rules(&b);
        assert_eq!(wr["+VIN"], (Some(2.77), Some(14.39)));
        assert_eq!(wr["+VREF"], (Some(0.06), Some(0.30)));
    }

    #[test]
    fn board_minimum_gets_no_rule_and_rules_false_is_skipped() {
        let mut c = cfg(&[("+5V_LDO1", 0.1), ("+X", 2.0)]);
        c.power.rails.get_mut("+X").unwrap().rules = Some(false);
        let b = block(&c, &Stackup::jlc6(), "jlc-6l", None).unwrap();
        assert!(!b.contains("kopt_pwr_0A1_outer") && b.contains("kopt_pwr_0A1_inner") && b.contains("(min 0.07mm)"));
        assert!(!b.contains("'+X'"));
        assert_eq!(current_tag(5.8), "5A8");
        assert_eq!(current_tag(5.0), "5A0");
        assert_eq!(current_tag(0.52), "0A52");
    }

    #[test]
    fn splice_keeps_user_rules_and_is_idempotent() {
        let st = Stackup::jlc6();
        let b1 = block(&rex(), &st, "jlc-6l", None).unwrap();
        let user = "(version 1)\n# mine\n(rule \"x\"\n  (condition \"A.Type == 'Via'\")\n  (constraint disallow via))\n";
        let s1 = splice(Some(user), &b1).unwrap();
        assert!(s1.starts_with(user), "user rules first, byte for byte");
        assert_eq!(splice(Some(&s1), &b1).unwrap(), s1, "idempotent");
        // a user rule after the block survives a re-run with other rails
        let s2 = format!("{s1}(rule \"after\")\n");
        let b2 = block(&cfg(&[("+A", 1.0)]), &st, "jlc-6l", None).unwrap();
        let s3 = splice(Some(&s2), &b2).unwrap();
        assert_eq!(s3, format!("{user}\n{b2}(rule \"after\")\n"));
        assert_eq!(s3.matches(BEGIN).count(), 1);
        // no file: a fresh one
        assert_eq!(splice(None, &b2).unwrap(), format!("(version 1)\n\n{b2}"));
        // unbalanced markers are refused
        assert!(splice(Some(&format!("{user}{BEGIN}\n")), &b2).is_err());
    }

    #[test]
    fn dt_override_and_per_rail_dt() {
        let mut c = cfg(&[("+A", 3.0), ("+B", 3.0)]);
        c.power.rails.get_mut("+B").unwrap().dt = Some(20.0);
        let g = groups(&c, &Stackup::jlc6(), None).unwrap();
        assert_eq!(g.len(), 2, "different dT: two groups");
        assert!(block(&c, &Stackup::jlc6(), "jlc-6l", None).unwrap().contains("kopt_pwr_3A0_dt20_outer"));
        let g = groups(&c, &Stackup::jlc6(), Some(10.0)).unwrap();
        assert_eq!(g.len(), 1);
    }
}
