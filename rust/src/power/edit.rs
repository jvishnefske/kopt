//! Shared pieces of the `kopt power` board edits: per-net width targets from the rails, the `track_width` facts of a
//! KiCad DRC report, and DRC repair spots (the board ops themselves are pcbnew helper ops, `kopt_power_edit.py`).
use regex::Regex;
use serde::Serialize;
use std::collections::BTreeMap;
use std::sync::OnceLock;

use super::ipc::Stackup;
use super::rules;
use crate::config::{net_match, Config};
use crate::kicad::drc::{Report, Violation};

/// The rule width of one net (`kopt power rules` widths).
#[derive(Clone, Debug, PartialEq, Serialize)]
pub struct Target {
    pub current: f64,
    pub outer: f64,
    pub inner: f64,
}

/// net -> target of every ruled rail (`rules != false`), optionally only nets matching `nets`.
pub fn targets(cfg: &Config, st: &Stackup, dt: Option<f64>, nets: Option<&Regex>) -> anyhow::Result<BTreeMap<String, Target>> {
    let mut m = BTreeMap::new();
    for g in rules::groups(cfg, st, dt)? {
        for (_, n) in &g.nets {
            if nets.map(|r| net_match(r, n)).unwrap_or(true) {
                m.insert(n.clone(), Target { current: g.current, outer: g.outer, inner: g.inner });
            }
        }
    }
    Ok(m)
}

fn re_min() -> &'static Regex {
    static R: OnceLock<Regex> = OnceLock::new();
    R.get_or_init(|| Regex::new(r"min(?:imum)?(?: width)? ([0-9.]+) ?mm").expect("regex"))
}

fn re_len() -> &'static Regex {
    static R: OnceLock<Regex> = OnceLock::new();
    R.get_or_init(|| Regex::new(r"length ([0-9.]+) mm").expect("regex"))
}

fn re_net() -> &'static Regex {
    static R: OnceLock<Regex> = OnceLock::new();
    R.get_or_init(|| Regex::new(r"\[([^\]]*)\]").expect("regex"))
}

fn is_tw(v: &Violation) -> bool {
    v.kind == "track_width"
}

/// uuid -> rule minimum (mm, from `... min width 2.7700 mm; actual ...`) of the tracks a report flags `track_width`.
pub fn track_width_want(r: &Report) -> BTreeMap<String, Option<f64>> {
    r.violations
        .iter()
        .filter(|v| is_tw(v))
        .filter_map(|v| {
            let u = v.items.first()?.uuid.clone();
            let w = re_min().captures(&v.description).and_then(|c| c[1].parse().ok());
            Some((u, w))
        })
        .collect()
}

/// `track_width` facts of a report: count, total length (mm) and per net (count, length).
#[derive(Clone, Debug, Default, PartialEq, Serialize)]
pub struct TwStats {
    pub count: usize,
    pub length: f64,
    pub nets: BTreeMap<String, (usize, f64)>,
}

pub fn track_width_stats(r: &Report) -> TwStats {
    let mut s = TwStats::default();
    for v in r.violations.iter().filter(|v| is_tw(v)) {
        let d = v.items.first().map(|i| i.description.as_str()).unwrap_or("");
        let l: f64 = re_len().captures(d).and_then(|c| c[1].parse().ok()).unwrap_or(0.0);
        let n = re_net().captures(d).map(|c| c[1].to_string()).unwrap_or_default();
        s.count += 1;
        s.length += l;
        let e = s.nets.entry(n).or_default();
        e.0 += 1;
        e.1 += l;
    }
    s.length = (s.length * 1000.0).round() / 1000.0;
    for e in s.nets.values_mut() {
        e.1 = (e.1 * 1000.0).round() / 1000.0;
    }
    s
}

/// A repair spot handed to an op: copper of `net` (None: any net) within `r` mm of (x, y) is left as it was.
#[derive(Clone, Debug, PartialEq, Serialize)]
pub struct Freeze {
    pub net: Option<String>,
    pub x: f64,
    pub y: f64,
    pub r: f64,
}

impl Freeze {
    /// `[net, x, y, r]` for the helper ops
    pub fn json(&self) -> serde_json::Value {
        serde_json::json!([self.net, self.x, self.y, self.r])
    }
}

/// Grow `spots` by the items of new DRC errors `(net, x, y)` (radius `r`); a spot already there is widened (x2, up
/// to 2 mm). Returns how many spots were added or widened.
pub fn grow_spots(spots: &mut Vec<Freeze>, items: &[(String, f64, f64)], r: f64) -> usize {
    let mut n = 0;
    for (net, x, y) in items {
        match spots.iter_mut().find(|s| s.net.as_deref() == Some(net) && (s.x - x).abs() < 1e-6 && (s.y - y).abs() < 1e-6) {
            Some(s) if s.r < 2.0 => {
                s.r = (s.r * 2.0).min(2.0);
                n += 1;
            }
            Some(_) => {}
            None => {
                spots.push(Freeze { net: Some(net.clone()), x: *x, y: *y, r });
                n += 1;
            }
        }
    }
    n
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::config::RailCfg;
    use crate::kicad::drc::Item;

    fn tw(u: &str, d: &str, item: &str) -> Violation {
        Violation { description: d.into(), severity: "error".into(), kind: "track_width".into(), items: vec![Item { description: item.into(), uuid: u.into(), pos: None }] }
    }

    #[test]
    fn track_width_facts_of_a_report() {
        let r = Report {
            violations: vec![
                tw("u1", "Track width (rule 'pwr_5A0_outer' min width 2.7700 mm; actual 0.7100 mm)", "Track [+VIN] on L1_TOP_SIG, length 10.3550 mm"),
                tw("u2", "Track width (rule 'x' min 0.61 mm; actual 0.25 mm)", "Track [+3V0_ALWAYS] on L4_PWR, length 1.5 mm"),
                tw("u3", "Track width (rule 'pwr_5A0_outer' min width 2.7700 mm; actual 0.2 mm)", "Track [+VIN] on L1_TOP_SIG, length 0.6450 mm"),
                Violation { kind: "clearance".into(), ..Default::default() },
            ],
            ..Default::default()
        };
        let w = track_width_want(&r);
        assert_eq!(w.len(), 3);
        assert_eq!(w["u1"], Some(2.77));
        assert_eq!(w["u2"], Some(0.61));
        let s = track_width_stats(&r);
        assert_eq!(s.count, 3);
        assert!((s.length - 12.5).abs() < 1e-9);
        assert_eq!(s.nets["+VIN"], (2, 11.0));
    }

    #[test]
    fn targets_from_rails() {
        let mut c = Config::default();
        for (n, i) in [("+VIN", 5.0), ("+3V0", 0.5)] {
            c.power.rails.insert(n.into(), RailCfg { net: n.into(), current: i, ..Default::default() });
        }
        let t = targets(&c, &Stackup::jlc6(), None, None).unwrap();
        assert_eq!(t["+VIN"], Target { current: 5.0, outer: 2.77, inner: 14.39 });
        assert_eq!(t["+3V0"].inner, 0.61);
        let re = crate::config::rx(r"\+VIN").unwrap();
        assert_eq!(targets(&c, &Stackup::jlc6(), None, Some(&re)).unwrap().len(), 1);
    }

    #[test]
    fn spots_grow_then_widen() {
        let mut s = vec![];
        assert_eq!(grow_spots(&mut s, &[("+A".into(), 1.0, 2.0), ("+B".into(), 1.0, 2.0)], 0.05), 2);
        assert_eq!(grow_spots(&mut s, &[("+A".into(), 1.0, 2.0)], 0.05), 1);
        assert_eq!(s[0].r, 0.1);
        assert_eq!(s[0].json(), serde_json::json!(["+A", 1.0, 2.0, 0.1]));
    }
}
