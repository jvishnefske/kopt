//! `kopt power strips`: the job of the `power_strips` helper op (port of rex-complete `b3/strips.py`, E60). Every track
//! a KiCad DRC flags `track_width` becomes copper of a zone strip on its layer and net (zones are not width-checked):
//! the violating tracks are clustered per (net, layer) by shared end points; a cluster's outline is the union of the
//! tracks' own capsules (the copper that was legal before) and capsules of min(rule width, cap) minus other-net zone
//! outlines (+ gap). Zones get distinct priorities from `prio0`, solid pads, islands removed; the tracks are deleted
//! by text edit (E48).
use serde_json::{json, Value};
use std::collections::BTreeMap;

use super::edit::Freeze;

#[derive(Clone, Debug, PartialEq)]
pub struct Opts {
    pub cap_outer: f64,
    pub cap_inner: f64,
    pub prio0: i64,
    pub gap: f64,
    /// zone names (regex) the strips may overlap instead of avoiding (a background plane of lower priority)
    pub carve: Option<String>,
}

impl Default for Opts {
    fn default() -> Self {
        Opts { cap_outer: 3.4, cap_inner: 1.2, prio0: 40, gap: 0.2, carve: None }
    }
}

/// The helper job (`kopt_power_edit.op_power_strips`); `want`: uuid -> rule minimum of the violating tracks.
pub fn job(want: &BTreeMap<String, Option<f64>>, o: &Opts, freeze: &[Freeze]) -> Value {
    json!({
        "want": want,
        "cap_outer": o.cap_outer, "cap_inner": o.cap_inner, "prio0": o.prio0, "gap": o.gap, "carve": o.carve,
        "prefix": "KOPT_STRIP",
        "freeze": freeze.iter().map(Freeze::json).collect::<Vec<_>>(),
    })
}

/// Per net: (strips, segments, length mm) of the op's result.
pub fn per_net(res: &Value) -> BTreeMap<String, (usize, u64, f64)> {
    let mut m: BTreeMap<String, (usize, u64, f64)> = BTreeMap::new();
    for s in res["strips"].as_array().into_iter().flatten() {
        let e = m.entry(s["net"].as_str().unwrap_or("?").to_string()).or_default();
        e.0 += 1;
        e.1 += s["segs"].as_u64().unwrap_or(0);
        e.2 += s["length"].as_f64().unwrap_or(0.0);
    }
    m
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn job_and_per_net() {
        let mut w = BTreeMap::new();
        w.insert("u1".to_string(), Some(2.77));
        w.insert("u2".to_string(), None);
        let j = job(&w, &Opts { carve: Some("^PWR_PLANE_L4$".into()), ..Opts::default() }, &[]);
        assert_eq!(j["want"]["u1"], 2.77);
        assert!(j["want"]["u2"].is_null());
        assert_eq!(j["cap_outer"], 3.4);
        assert_eq!(j["prio0"], 40);
        assert_eq!(j["carve"], "^PWR_PLANE_L4$");
        let r = json!({"strips": [{"net": "+A", "segs": 2, "length": 1.5}, {"net": "+A", "segs": 1, "length": 0.5}, {"net": "+B", "segs": 4, "length": 3.0}]});
        let p = per_net(&r);
        assert_eq!(p["+A"], (2, 3, 2.0));
        assert_eq!(p["+B"], (1, 4, 3.0));
    }
}
