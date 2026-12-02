//! `kopt power pour`: the spec of the `power_pour` helper op (port of rex-complete `pour/build.py`) and of the neck
//! report `power_analyze` (port of `pour/analyze.py`). The spec is validated here (unknown keys are errors) before
//! pcbnew sees it.
use serde::{Deserialize, Serialize};
use std::collections::BTreeMap;

type Pt = [f64; 2];

#[derive(Clone, Debug, Default, Deserialize, Serialize, PartialEq)]
#[serde(deny_unknown_fields)]
pub struct Spec {
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub del_uuids: Vec<String>,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub del_tracks: Vec<DelTracks>,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub tracks: Vec<TrackSpec>,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub vias: Vec<ViaSpec>,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub via_fields: Vec<ViaField>,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub zones: Vec<ZoneSpec>,
}

/// Tracks of `net` on `layer` with both ends inside the polygon.
#[derive(Clone, Debug, Deserialize, Serialize, PartialEq)]
#[serde(deny_unknown_fields)]
pub struct DelTracks {
    pub net: String,
    pub layer: String,
    pub inside: Vec<Pt>,
}

#[derive(Clone, Debug, Deserialize, Serialize, PartialEq)]
#[serde(deny_unknown_fields)]
pub struct TrackSpec {
    pub net: String,
    pub layer: String,
    pub pts: Vec<Pt>,
    pub w: f64,
}

#[derive(Clone, Debug, Deserialize, Serialize, PartialEq)]
#[serde(deny_unknown_fields)]
pub struct ViaSpec {
    pub net: String,
    pub x: f64,
    pub y: f64,
    pub d: f64,
    pub drill: f64,
    /// "skip": not added when it fails the legality check
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub check: Option<String>,
}

/// Greedy legal grid points in `box`, nearest `prefer` first, at least `d + gap` apart.
#[derive(Clone, Debug, Deserialize, Serialize, PartialEq)]
#[serde(deny_unknown_fields)]
pub struct ViaField {
    #[serde(default)]
    pub name: String,
    pub net: String,
    #[serde(rename = "box")]
    pub bbox: [f64; 4],
    pub n: usize,
    pub d: f64,
    pub drill: f64,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub pitch: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub gap: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub prefer: Option<Pt>,
}

#[derive(Clone, Debug, Deserialize, Serialize, PartialEq)]
#[serde(deny_unknown_fields)]
pub struct ZoneSpec {
    pub name: String,
    pub net: String,
    pub layer: String,
    pub prio: i64,
    pub poly: Vec<Pt>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub clearance: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub min_w: Option<f64>,
    /// subtract other zones' outlines of `net` on the layer, inflated by `gap`
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub avoid: Vec<Avoid>,
    /// extra polygons subtracted
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub cut: Vec<Vec<Pt>>,
    /// plane channels for vias / through pads of other nets inside the pour (build.py `notch`)
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub notch: Option<serde_json::Value>,
}

#[derive(Clone, Debug, Deserialize, Serialize, PartialEq)]
#[serde(deny_unknown_fields)]
pub struct Avoid {
    pub net: String,
    pub gap: f64,
}

impl Spec {
    pub fn load(p: &std::path::Path) -> anyhow::Result<Spec> {
        let t = std::fs::read(p).map_err(|e| anyhow::anyhow!("pour spec {}: {e}", p.display()))?;
        let s: Spec = serde_json::from_slice(&t).map_err(|e| anyhow::anyhow!("pour spec {}: {e}", p.display()))?;
        s.validate()?;
        Ok(s)
    }

    pub fn validate(&self) -> anyhow::Result<()> {
        for z in &self.zones {
            anyhow::ensure!(z.poly.len() >= 3, "zone {}: a polygon needs 3 points", z.name);
        }
        for t in &self.tracks {
            anyhow::ensure!(t.pts.len() >= 2 && t.w > 0.0, "track on {}: 2 points and a positive width", t.net);
        }
        for v in self.vias.iter().map(|v| (v.d, v.drill)).chain(self.via_fields.iter().map(|f| (f.d, f.drill))) {
            anyhow::ensure!(v.1 > 0.0 && v.0 > v.1, "via {} / {}: diameter must exceed drill", v.0, v.1);
        }
        Ok(())
    }

    /// what the spec does, in counts
    pub fn counts(&self) -> BTreeMap<&'static str, usize> {
        [("del_uuids", self.del_uuids.len()), ("del_tracks", self.del_tracks.len()), ("tracks", self.tracks.len()), ("vias", self.vias.len()), ("via_fields", self.via_fields.len()), ("zones", self.zones.len())]
            .into_iter()
            .filter(|x| x.1 > 0)
            .collect()
    }
}

/// One line per net of an analyze result: neck width, dT at the neck, required width at 10 C, islands.
pub fn analyze_summary(res: &serde_json::Value) -> Vec<String> {
    res.as_object()
        .into_iter()
        .flatten()
        .map(|(n, r)| {
            format!(
                "{n} ({}): neck {} mm at ({}, {}), dT {} C, 10 C needs {} mm, median {} mm, {} islands",
                r["layer"].as_str().unwrap_or("?"),
                r["neck"][2],
                r["neck"][0],
                r["neck"][1],
                r["dT_neck"],
                r["w_req_10C"],
                r["median_w"],
                r["islands"].as_array().map(|a| a.len()).unwrap_or(0)
            )
        })
        .collect()
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn parses_build_py_specs() {
        let j = r#"{"zones": [{"name": "Z", "net": "+VIN", "layer": "In3.Cu", "prio": 62, "poly": [[0,0],[1,0],[1,1]],
            "avoid": [{"net": "+3V3", "gap": 0.3}], "cut": [[[0,0],[0.1,0],[0.1,0.1]]], "notch": {"nets": ["+3V3"], "w": 0.6, "r": 0.7}}],
            "via_fields": [{"name": "F", "net": "+VIN", "box": [0,0,1,1], "n": 3, "d": 0.6, "drill": 0.3, "prefer": [0.5, 0.5]}],
            "vias": [{"net": "+VIN", "x": 1, "y": 2, "d": 0.6, "drill": 0.3, "check": "skip"}],
            "tracks": [{"net": "+VIN", "layer": "F.Cu", "pts": [[0,0],[1,1]], "w": 0.5}],
            "del_uuids": ["u"], "del_tracks": [{"net": "+VIN", "layer": "F.Cu", "inside": [[0,0],[1,0],[1,1]]}]}"#;
        let s: Spec = serde_json::from_str(j).unwrap();
        s.validate().unwrap();
        assert_eq!(s.counts().len(), 6);
        assert_eq!(s.via_fields[0].bbox, [0.0, 0.0, 1.0, 1.0]);
        // round trip keeps the keys build.py reads
        let v = serde_json::to_value(&s).unwrap();
        assert_eq!(v["via_fields"][0]["box"], serde_json::json!([0.0, 0.0, 1.0, 1.0]));
        assert!(serde_json::from_str::<Spec>(r#"{"zonez": []}"#).is_err(), "unknown keys are errors");
        let bad: Spec = serde_json::from_str(r#"{"vias": [{"net": "a", "x": 0, "y": 0, "d": 0.2, "drill": 0.3}]}"#).unwrap();
        assert!(bad.validate().is_err());
    }

    #[test]
    fn spec_loads_from_file() {
        let p = std::env::temp_dir().join(format!("kopt-pour-spec-{}.json", std::process::id()));
        std::fs::write(&p, r#"{"zones": [], "via_fields": []}"#).unwrap();
        let s = Spec::load(&p).unwrap();
        assert_eq!((s.zones.len(), s.via_fields.len()), (0, 0));
        std::fs::remove_file(&p).ok();
    }

    #[test]
    fn analyze_lines() {
        let r = serde_json::json!({"+2V5": {"layer": "B.Cu", "neck": [1.0, 2.0, 4.55], "dT_neck": 14.0, "w_req_10C": 5.54, "median_w": 6.0, "islands": [{}]}});
        assert_eq!(analyze_summary(&r), ["+2V5 (B.Cu): neck 4.55 mm at (1.0, 2.0), dT 14.0 C, 10 C needs 5.54 mm, median 6.0 mm, 1 islands"]);
    }
}
