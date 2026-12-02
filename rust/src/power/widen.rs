//! `kopt power widen`: the job of the `power_widen` helper op (port of rex-complete `pwr/widen.py`): split power
//! tracks at courtyard crossings (the outside piece starts half the target width + 0.05 mm clear, E46), then widen
//! every power track outside a courtyard to its rule width ([`super::rules`]), or to the widest width (0.01 mm steps)
//! that keeps 0.1 mm to other-net copper, 0.2 mm to holes and 0.3 mm to the board edge.
use serde_json::{json, Value};
use std::collections::BTreeMap;

use super::edit::{Freeze, Target};

/// Clearances of the widening search (widen.py).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Clear {
    pub copper: f64,
    pub hole: f64,
    pub edge: f64,
    pub step: f64,
}

impl Default for Clear {
    fn default() -> Self {
        Clear { copper: 0.1, hole: 0.2, edge: 0.3, step: 0.01 }
    }
}

/// The helper job (`kopt_power_edit.op_power_widen`).
pub fn job(targets: &BTreeMap<String, Target>, split: bool, c: Clear, freeze: &[Freeze]) -> Value {
    json!({
        "targets": targets,
        "split": split,
        "split_min_current": 0.1,
        "cl": c.copper, "hcl": c.hole, "ecl": c.edge, "step": c.step,
        "freeze": freeze.iter().map(Freeze::json).collect::<Vec<_>>(),
    })
}

/// One line per net of the op's result: `net: widened k / checked n, at target m, below-rule length a -> b mm`.
pub fn summary(res: &Value) -> Vec<String> {
    let mut v: Vec<String> = res["nets"]
        .as_object()
        .into_iter()
        .flatten()
        .map(|(n, s)| format!("{n}: widened {} / checked {}, at target {}, below-rule length {} -> {} mm", s["widened"], s["checked"], s["at_target"], s["len_below_before"], s["len_below_after"]))
        .collect();
    v.sort();
    v
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn job_shape() {
        let mut t = BTreeMap::new();
        t.insert("+VIN".to_string(), Target { current: 5.0, outer: 2.77, inner: 14.39 });
        let j = job(&t, true, Clear::default(), &[Freeze { net: Some("+VIN".into()), x: 1.0, y: 2.0, r: 0.05 }]);
        assert_eq!(j["targets"]["+VIN"]["outer"], 2.77);
        assert_eq!(j["split"], true);
        assert_eq!(j["freeze"][0], json!(["+VIN", 1.0, 2.0, 0.05]));
        assert_eq!(j["hcl"], 0.2);
        let s = summary(&json!({"nets": {"+VIN": {"widened": 2, "checked": 3, "at_target": 1, "len_below_before": 9.0, "len_below_after": 4.5}}}));
        assert_eq!(s, ["+VIN: widened 2 / checked 3, at target 1, below-rule length 9.0 -> 4.5 mm"]);
    }
}
