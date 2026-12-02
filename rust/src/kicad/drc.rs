//! kicad-cli DRC reports (`kicad-cli pcb drc --format json`, schema `https://schemas.kicad.org/drc.v1.json`):
//! types, violation signatures and the base/final diff (ports of `scripts/drc_diff.py`, the DRC half of
//! `scripts/final_gate.py` and the per-type net of `scripts/zoo_truth.py`, H2).
use serde::{Deserialize, Serialize};
use std::collections::BTreeMap;

/// kicad-cli reports at most this many violations of one type (`zoo_truth.py DRC_CAP`): a per-type count at the cap
/// is a lower bound.
pub const DRC_CAP: usize = 199;

#[derive(Clone, Debug, Default, Deserialize, Serialize)]
pub struct Item {
    #[serde(default)]
    pub description: String,
    #[serde(default)]
    pub uuid: String,
    #[serde(default)]
    pub pos: Option<serde_json::Value>,
}

#[derive(Clone, Debug, Default, Deserialize, Serialize)]
pub struct Violation {
    #[serde(default)]
    pub description: String,
    #[serde(default)]
    pub severity: String,
    #[serde(rename = "type", default)]
    pub kind: String,
    #[serde(default)]
    pub items: Vec<Item>,
}

#[derive(Clone, Debug, Default, Deserialize, Serialize)]
pub struct Report {
    #[serde(default)]
    pub kicad_version: String,
    #[serde(default)]
    pub violations: Vec<Violation>,
    #[serde(default)]
    pub unconnected_items: Vec<Violation>,
    #[serde(default)]
    pub schematic_parity: Vec<Violation>,
}

/// (severity, type, sorted item descriptions): the violation's identity across two boards (`drc_diff.py`).
pub type Sig = (String, String, Vec<String>);

impl Violation {
    pub fn sig(&self) -> Sig {
        let mut d: Vec<String> = self.items.iter().map(|i| i.description.clone()).collect();
        d.sort();
        (self.severity.clone(), self.kind.clone(), d)
    }
}

/// Multiset of signatures.
pub fn sigs(v: &[Violation]) -> BTreeMap<Sig, usize> {
    let mut m = BTreeMap::new();
    for x in v {
        *m.entry(x.sig()).or_insert(0) += 1;
    }
    m
}

/// `a - b` of two signature multisets (Counter subtraction, positive counts only).
pub fn minus(a: &BTreeMap<Sig, usize>, b: &BTreeMap<Sig, usize>) -> BTreeMap<Sig, usize> {
    a.iter().filter_map(|(k, &n)| n.checked_sub(b.get(k).copied().unwrap_or(0)).filter(|&d| d > 0).map(|d| (k.clone(), d))).collect()
}

pub fn count_by<F: Fn(&Violation) -> String>(v: &[Violation], f: F) -> BTreeMap<String, usize> {
    let mut m = BTreeMap::new();
    for x in v {
        *m.entry(f(x)).or_insert(0) += 1;
    }
    m
}

impl Report {
    pub fn load(p: &std::path::Path) -> anyhow::Result<Report> {
        let t = std::fs::read(p).map_err(|e| anyhow::anyhow!("DRC report {}: {e}", p.display()))?;
        Ok(serde_json::from_slice(&t)?)
    }
    pub fn by_severity(&self) -> BTreeMap<String, usize> {
        count_by(&self.violations, |v| v.severity.clone())
    }
    pub fn by_type(&self) -> BTreeMap<String, usize> {
        count_by(&self.violations, |v| v.kind.clone())
    }
    /// error-severity violations, not counting `ignore` types
    pub fn errors(&self, ignore: &[String]) -> usize {
        self.violations.iter().filter(|v| v.severity == "error" && !ignore.contains(&v.kind)).count()
    }
}

/// The DRC difference of a final board against its base.
#[derive(Clone, Debug, Default, Serialize)]
pub struct Diff {
    /// signatures new on the final board (`drc_diff.py new`), not counting allowed types
    pub new: usize,
    pub gone: usize,
    pub new_by_type: BTreeMap<String, usize>,
    /// per type: final - base where > 0 (zoo_truth H2: robust against signature churn on refill)
    pub net_by_type: BTreeMap<String, usize>,
    pub net_new: usize,
    /// types at KiCad's report cap on either side (their net is a lower bound)
    pub capped: Vec<String>,
    pub new_violations: Vec<serde_json::Value>,
    pub parity_new: usize,
}

/// Diff `fin` against `base`. Types in `allow` neither count as new nor in the net.
pub fn diff(base: &Report, fin: &Report, allow: &[String]) -> Diff {
    let (s0, s1) = (sigs(&base.violations), sigs(&fin.violations));
    let new = minus(&s1, &s0);
    let gone = minus(&s0, &s1);
    let mut d = Diff::default();
    for (k, n) in &new {
        if allow.contains(&k.1) {
            continue;
        }
        d.new += n;
        *d.new_by_type.entry(k.1.clone()).or_insert(0) += n;
        d.new_violations.push(serde_json::json!({"severity": k.0, "type": k.1, "items": k.2, "n": n}));
    }
    d.gone = gone.values().sum();
    let (t0, t1) = (base.by_type(), fin.by_type());
    for (t, &n1) in &t1 {
        let n0 = t0.get(t).copied().unwrap_or(0);
        if n1 > n0 && !allow.contains(t) {
            d.net_by_type.insert(t.clone(), n1 - n0);
        }
    }
    d.net_new = d.net_by_type.values().sum();
    d.capped = t0.keys().chain(t1.keys()).filter(|t| t0.get(*t).copied().unwrap_or(0).max(t1.get(*t).copied().unwrap_or(0)) >= DRC_CAP).cloned().collect();
    d.capped.sort();
    d.capped.dedup();
    let (p0, p1) = (sigs(&base.schematic_parity), sigs(&fin.schematic_parity));
    d.parity_new = minus(&p1, &p0).values().sum();
    d
}

/// The violations of `fin` whose signature is new against `base` (multiset: as many as the count rose), with their
/// items' positions; types in `allow` excluded.
pub fn new_items<'a>(base: &Report, fin: &'a Report, allow: &[String]) -> Vec<&'a Violation> {
    let mut left = minus(&sigs(&fin.violations), &sigs(&base.violations));
    let mut v = vec![];
    for x in &fin.violations {
        if allow.contains(&x.kind) {
            continue;
        }
        if let Some(n) = left.get_mut(&x.sig()).filter(|n| **n > 0) {
            *n -= 1;
            v.push(x);
        }
    }
    v
}

/// (net, x, y) of a violation item: the net from `... [NET] ...`, the position from `pos` (mm).
pub fn item_net_pos(i: &Item) -> Option<(String, f64, f64)> {
    let d = &i.description;
    let (a, b) = (d.find('[')?, d.find(']')?);
    let net = d.get(a + 1..b)?.to_string();
    if net.is_empty() || net.starts_with("<no net>") {
        return None;
    }
    let p = i.pos.as_ref()?;
    Some((net, p["x"].as_f64()?, p["y"].as_f64()?))
}

#[cfg(test)]
mod tests {
    use super::*;

    fn v(sev: &str, t: &str, items: &[&str]) -> Violation {
        Violation { severity: sev.into(), kind: t.into(), description: String::new(), items: items.iter().map(|d| Item { description: d.to_string(), ..Default::default() }).collect() }
    }

    #[test]
    fn signature_ignores_item_order() {
        assert_eq!(v("error", "clearance", &["b", "a"]).sig(), v("error", "clearance", &["a", "b"]).sig());
        assert_ne!(v("error", "clearance", &["a"]).sig(), v("warning", "clearance", &["a"]).sig());
    }

    #[test]
    fn diff_counts_like_drc_diff_py() {
        let base = Report { violations: vec![v("error", "clearance", &["a", "b"]), v("error", "clearance", &["a", "b"]), v("warning", "silk", &["x"])], ..Default::default() };
        let fin = Report {
            violations: vec![v("error", "clearance", &["b", "a"]), v("error", "clearance", &["c", "d"]), v("error", "track_width", &["t"]), v("error", "hole", &["h"])],
            schematic_parity: vec![v("warning", "missing_footprint", &["R9"])],
            ..Default::default()
        };
        let d = diff(&base, &fin, &["hole".to_string()]);
        assert_eq!(d.new, 2, "clearance c-d + track_width; hole allowed");
        assert_eq!(d.gone, 2, "one duplicate clearance a-b and the silk warning");
        assert_eq!(d.new_by_type.get("track_width"), Some(&1));
        assert_eq!(d.net_by_type.get("clearance"), None, "2 -> 2: no net");
        assert_eq!(d.net_new, 1);
        assert_eq!(d.parity_new, 1);
        assert!(d.capped.is_empty());
    }

    #[test]
    fn new_items_with_positions() {
        let mut a = v("error", "clearance", &["Track [/A] on F.Cu", "Via [/B] on F.Cu - B.Cu"]);
        a.items[0].pos = Some(serde_json::json!({"x": 1.5, "y": 2.0}));
        let base = Report { violations: vec![v("warning", "silk", &["x"])], ..Default::default() };
        let fin = Report { violations: vec![v("warning", "silk", &["x"]), a.clone(), v("error", "hole", &["h"])], ..Default::default() };
        let n = new_items(&base, &fin, &["hole".to_string()]);
        assert_eq!(n.len(), 1);
        assert_eq!(item_net_pos(&n[0].items[0]), Some(("/A".to_string(), 1.5, 2.0)));
        assert_eq!(item_net_pos(&n[0].items[1]), None, "no position");
    }

    #[test]
    fn parses_kicad_cli_json() {
        let j = r#"{"$schema":"https://schemas.kicad.org/drc.v1.json","kicad_version":"10.0.8","schematic_parity":[],
          "unconnected_items":[{"description":"Missing connection between items","items":[{"description":"PTH pad 1","pos":{"x":1,"y":2},"uuid":"u"}],"severity":"error","type":"unconnected_items"}],
          "violations":[{"description":"d","items":[{"description":"Footprint X","pos":{"x":1,"y":2},"uuid":"u"}],"severity":"warning","type":"lib_footprint_issues"}]}"#;
        let r: Report = serde_json::from_str(j).unwrap();
        assert_eq!(r.unconnected_items.len(), 1);
        assert_eq!(r.by_severity().get("warning"), Some(&1));
        assert_eq!(r.errors(&[]), 0);
    }
}
