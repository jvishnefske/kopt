//! Rule resolution (port of kopt/rules.py): net classes + board setup minimums + .kicad_dru + config regions.
//!
//! KiCad 10 precedence: with a project file, net-class clearance/width win over custom clearance rules;
//! `rules.dru_clearance = "max"` takes the max of both.

use regex::Regex;
use std::collections::BTreeMap;

use crate::config::{net_match, Config};
use crate::geom::pseg;
use crate::model::{DruConstraint, DruRule, Model, NetClass};
use crate::sexpr;

pub const VIA_TYPES: [&str; 4] = ["through", "blind", "buried", "micro"];

fn mm(v: &str) -> Option<f64> {
    // compiled once: a rules file has a length per constraint
    static LEN: std::sync::OnceLock<Regex> = std::sync::OnceLock::new();
    let re = LEN.get_or_init(|| Regex::new(r"^([-0-9.eE+]+)\s*(mm|mil|in|um)?$").unwrap());
    let c = re.captures(v.trim())?;
    let x: f64 = c[1].parse().ok()?;
    Some(match c.get(2).map(|m| m.as_str()) {
        None | Some("mm") => x,
        Some("mil") => x * 0.0254,
        Some("in") => x * 25.4,
        Some("um") => x / 1000.0,
        _ => x,
    })
}

/// Parse a .kicad_dru text into rules (same structure as python parse_dru).
pub fn parse_dru(text: &str) -> Vec<DruRule> {
    if text.trim().is_empty() {
        return vec![];
    }
    let tree = match sexpr::parse(&sexpr::strip_comments(text)) {
        Ok(t) => t,
        Err(_) => return vec![],
    };
    let mut out = vec![];
    for top in &tree {
        // top-level items: (version 1) (rule ...)
        let list: Vec<&sexpr::S> = if top.head() == Some("rule") { vec![top] } else { top.find_all("rule").collect() };
        for r in list {
            let name = r.items().get(1).and_then(|s| s.text()).unwrap_or("").to_string();
            let cond = r.find("condition").and_then(|c| c.items().get(1)).and_then(|s| s.text()).unwrap_or("").to_string();
            let layer = r.find("layer").and_then(|c| c.items().get(1)).and_then(|s| s.text()).map(|s| s.to_string());
            let mut cons = vec![];
            for c in r.find_all("constraint") {
                let it = c.items();
                let kind = it.get(1).and_then(|s| s.text()).unwrap_or("").to_string();
                let mut d = DruConstraint { kind, ..Default::default() };
                for sub in &it[2.min(it.len())..] {
                    match sub {
                        sexpr::S::List(_) => {
                            let h = sub.head().unwrap_or("");
                            let v = sub.items().get(1).and_then(|s| s.text()).and_then(mm);
                            match h {
                                "min" => d.min = v,
                                "opt" => d.opt = v,
                                "max" => d.max = v,
                                _ => {}
                            }
                        }
                        other => d.args.push(other.text().unwrap_or("").to_string()),
                    }
                }
                cons.push(d);
            }
            out.push(DruRule { name, condition: cond, constraints: cons, layer });
        }
    }
    out
}

/// Allowed via types from disallow rules.
pub fn via_restrictions(rules: &[DruRule]) -> Vec<String> {
    let mut allowed: Vec<String> = VIA_TYPES.iter().map(|s| s.to_string()).collect();
    let re = Regex::new(r"A\.Via_Type\s*(==|!=)\s*'(\w+)'").unwrap();
    for r in rules {
        for c in &r.constraints {
            if c.kind != "disallow" {
                continue;
            }
            for a in &c.args {
                match a.as_str() {
                    "blind_via" | "micro_via" | "buried_via" | "through_via" => {
                        let t = a.split('_').next().unwrap();
                        allowed.retain(|x| x != t);
                    }
                    "via" => {
                        let cond = r.condition.replace('"', "'");
                        if cond.trim().is_empty() {
                            allowed.clear();
                        } else if let Some(m) = re.captures(&cond) {
                            let t = m[2].to_lowercase();
                            if &m[1] == "!=" {
                                allowed.retain(|x| *x == t);
                            } else {
                                allowed.retain(|x| *x != t);
                                if t == "blind" {
                                    allowed.retain(|x| x != "buried");
                                }
                            }
                        }
                    }
                    _ => {}
                }
            }
        }
    }
    allowed.sort();
    allowed
}

pub fn custom_clearances(rules: &[DruRule]) -> Vec<(String, String, f64)> {
    let mut out = vec![];
    for r in rules {
        for c in &r.constraints {
            if c.kind == "clearance" {
                if let Some(m) = c.min {
                    out.push((r.name.clone(), r.condition.clone(), m));
                }
            }
        }
    }
    out
}

#[derive(Clone, Debug)]
pub struct Region {
    pub name: String,
    pub nets: Option<Regex>,
    pub fps: Option<Regex>,
    pub rect: Option<[f64; 4]>,
    pub layers: Vec<String>,
    pub width: Option<f64>,
    pub clearance: Option<f64>,
    pub margin: f64,
    /// (diameter, drill) of vias placed inside the region
    pub via: Option<(f64, f64)>,
    /// via-in-pad allowed inside the region
    pub vip: bool,
    pub escape_layers: Vec<String>,
}

#[derive(Clone)]
pub struct Rules {
    pub setup: BTreeMap<String, f64>,
    pub classes: BTreeMap<String, NetClass>,
    pub default: NetClass,
    pub net_class: BTreeMap<String, String>,
    pub via_types: Vec<String>,
    pub dru_max: bool,
    pub custom: Vec<(String, String, f64)>,
    pub copper_edge: f64,
    pub hole_clearance: f64,
    pub hole_to_hole: f64,
    pub min_clearance: f64,
    /// Smallest via annular ring `(d - drill) / 2`: board setup `min_annular`, raised by unconditional
    /// `.kicad_dru` `annular_width` minimums. Every via size `Rules` hands out satisfies it.
    pub min_annular: f64,
    pub regions: Vec<Region>,
    /// `[rules] region_clearance`: the exact check uses a region's clearance inside it (`clr_override`)
    pub region_clearance: bool,
    fp_bbox: Vec<(String, [f64; 4])>,
}

impl Rules {
    pub fn new(m: &Model, cfg: &Config) -> Rules {
        let default = m.netclasses.get("Default").cloned().unwrap_or_else(|| m.netclasses.values().next().cloned().unwrap_or_default());
        let g = |k: &str| m.rules.get(k).copied().unwrap_or(0.0);
        let regions = cfg
            .rules
            .region
            .iter()
            .map(|r| Region {
                name: r.name.clone(),
                nets: r.nets.as_ref().and_then(|p| Regex::new(&format!("^(?:{})$", p)).ok()),
                fps: r.footprints.as_ref().and_then(|p| Regex::new(&format!("^(?:{})$", p)).ok()),
                rect: r.rect,
                layers: r.layers.clone(),
                width: r.width,
                clearance: r.clearance,
                margin: r.margin.unwrap_or(0.0),
                via: r.via.map(|v| (v[0], v[1])),
                vip: r.vip,
                escape_layers: r.escape_layers.clone(),
            })
            .collect();
        Rules {
            setup: m.rules.clone(),
            classes: m.netclasses.clone(),
            default,
            net_class: m.nets.iter().map(|(k, v)| (k.clone(), v.class.clone())).collect(),
            via_types: via_restrictions(&m.dru),
            dru_max: cfg.rules.dru_clearance == "max",
            custom: custom_clearances(&m.dru),
            copper_edge: g("copper_edge"),
            hole_clearance: g("hole_clearance"),
            hole_to_hole: g("hole_to_hole"),
            min_clearance: g("min_clearance"),
            min_annular: m
                .dru
                .iter()
                .filter(|r| r.condition.trim().is_empty())
                .flat_map(|r| r.constraints.iter())
                .filter(|c| c.kind == "annular_width")
                .filter_map(|c| c.min)
                .fold(g("min_annular"), f64::max),
            regions,
            region_clearance: cfg.rules.region_clearance,
            fp_bbox: m.footprints.iter().map(|f| (f.reference.clone(), f.bbox)).collect(),
        }
    }

    /// With `[rules] region_clearance`: the clearance of new copper of `net` whose points `pts` (track ends, a via
    /// centre) all lie in regions that set one (the largest of them); None otherwise (the net-class clearance).
    pub fn clr_override(&self, net: &str, pts: &[(f64, f64)], layer: Option<&str>) -> Option<f64> {
        if !self.region_clearance || pts.is_empty() {
            return None;
        }
        let mut c: Option<f64> = None;
        for q in pts {
            let r = self.region_at(net, q.0, q.1, layer)?.clearance?;
            c = Some(c.map_or(r, |x: f64| x.max(r)));
        }
        c.map(|v| v.max(self.min_clearance))
    }

    fn cls(&self, net: &str) -> &NetClass {
        let c = self.net_class.get(net).map(|s| s.as_str()).unwrap_or("Default");
        self.classes.get(c).unwrap_or(&self.default)
    }

    fn get(&self, net: &str, f: fn(&NetClass) -> Option<f64>) -> f64 {
        f(self.cls(net)).or_else(|| f(&self.default)).unwrap_or(0.0)
    }

    /// Clearance between nets a and b (None = unnamed copper): max of both classes, >= board minimum.
    pub fn clearance(&self, a: Option<&str>, b: Option<&str>) -> f64 {
        let ca = a.map(|n| self.get(n, |c| c.clearance)).unwrap_or(0.0);
        let cb = b.map(|n| self.get(n, |c| c.clearance)).unwrap_or(0.0);
        let mut c = ca.max(cb).max(self.min_clearance);
        if self.dru_max {
            for (_, _, v) in &self.custom {
                c = c.max(*v);
            }
        }
        c
    }

    pub fn clr(&self, a: &str, b: &str) -> f64 {
        self.clearance(if a.is_empty() { None } else { Some(a) }, if b.is_empty() { None } else { Some(b) })
    }

    pub fn width(&self, net: &str) -> f64 {
        self.get(net, |c| c.track).max(self.setup.get("min_track").copied().unwrap_or(0.0))
    }

    /// A via (diameter, drill) raised to the board minimums `min_via_d`, `min_drill` and `min_annular` (KiCad
    /// `annular_width`). A legal via is returned unchanged. A via whose ring is short keeps its diameter and gets a
    /// smaller drill, `max(min_drill, d - 2 min_annular)` (same copper, so the same clearances); only where that
    /// would go below `min_drill` does the diameter grow to drill + 2 `min_annular`.
    pub fn legal_via(&self, d: f64, drill: f64) -> (f64, f64) {
        let s = |k: &str| self.setup.get(k).copied().unwrap_or(0.0);
        let (d, dr) = (d.max(s("min_via_d")), drill.max(s("min_drill")));
        if (d - dr) / 2.0 >= self.min_annular - 1e-9 {
            return (d, dr);
        }
        let dr = (d - 2.0 * self.min_annular).max(s("min_drill")).min(dr);
        let need = dr + 2.0 * self.min_annular;
        // the pad stays as it is unless it is really short (no 1e-16 growth from the subtraction above)
        (if d < need - 1e-9 { need } else { d }, dr)
    }

    pub fn via(&self, net: &str) -> (f64, f64) {
        self.legal_via(self.get(net, |c| c.via_d), self.get(net, |c| c.via_drill))
    }

    pub fn max_clearance<'a>(&self, nets: impl IntoIterator<Item = &'a String>) -> f64 {
        let mut m = self.clearance(None, None);
        for n in nets {
            m = m.max(self.clearance(Some(n), None));
        }
        m
    }

    pub fn max_clearance_all(&self) -> f64 {
        let nets: Vec<String> = self.net_class.keys().cloned().collect();
        self.max_clearance(nets.iter())
    }

    pub fn region_at(&self, net: &str, x: f64, y: f64, layer: Option<&str>) -> Option<&Region> {
        for r in &self.regions {
            if let Some(re) = &r.nets {
                if !net_match(re, net) {
                    continue;
                }
            }
            if let Some(l) = layer {
                if !r.layers.is_empty() && !r.layers.iter().any(|x| x == l) {
                    continue;
                }
            }
            let inside = if let Some([x0, y0, x1, y1]) = r.rect {
                x0 - 1e-9 <= x && x <= x1 + 1e-9 && y0 - 1e-9 <= y && y <= y1 + 1e-9
            } else if let Some(fre) = &r.fps {
                self.fp_bbox.iter().any(|(rf, b)| {
                    fre.is_match(rf) && b[0] - r.margin <= x && x <= b[2] + r.margin && b[1] - r.margin <= y && y <= b[3] + r.margin
                })
            } else {
                false
            };
            if inside {
                return Some(r);
            }
        }
        None
    }

    pub fn width_at(&self, net: &str, x: f64, y: f64, layer: Option<&str>) -> f64 {
        match self.region_at(net, x, y, layer).and_then(|r| r.width) {
            Some(w) => w.max(self.setup.get("min_track").copied().unwrap_or(0.0)),
            None => self.width(net),
        }
    }

    /// Via (diameter, drill) of `net` at a point: the region's via inside a region that sets one (never below the
    /// board minimums), else the net-class via. A via spans all layers, so the region's layer list is not applied.
    pub fn via_at(&self, net: &str, x: f64, y: f64) -> (f64, f64) {
        match self.region_at(net, x, y, None).and_then(|r| r.via) {
            Some((d, dr)) => self.legal_via(d, dr),
            None => self.via(net),
        }
    }

    /// Index of the region that applies to (net, point, layer), as `region_at`.
    pub fn region_index_at(&self, net: &str, x: f64, y: f64, layer: Option<&str>) -> Option<usize> {
        let r = self.region_at(net, x, y, layer)? as *const Region;
        self.regions.iter().position(|q| std::ptr::eq(q, r))
    }

    /// Rectangles [x0, y0, x1, y1] covered by region `i` (its rect, or the matching footprint boxes grown by the margin).
    pub fn region_rects(&self, i: usize) -> Vec<[f64; 4]> {
        let r = &self.regions[i];
        if let Some(rc) = r.rect {
            return vec![rc];
        }
        match &r.fps {
            Some(fre) => self.fp_bbox.iter().filter(|(rf, _)| fre.is_match(rf)).map(|(_, b)| [b[0] - r.margin, b[1] - r.margin, b[2] + r.margin, b[3] + r.margin]).collect(),
            None => vec![],
        }
    }

    /// Region track width / via with the board minimums applied (None: the region does not set it).
    pub fn region_width(&self, i: usize) -> Option<f64> {
        self.regions[i].width.map(|w| w.max(self.setup.get("min_track").copied().unwrap_or(0.0)))
    }
    pub fn region_via(&self, i: usize) -> Option<(f64, f64)> {
        self.regions[i].via.map(|(d, dr)| self.legal_via(d, dr))
    }

    /// Indices of the regions whose net filter matches `net` (the regions that can apply to it somewhere).
    pub fn regions_of(&self, net: &str) -> Vec<usize> {
        self.regions.iter().enumerate().filter(|(_, r)| r.nets.as_ref().map(|re| net_match(re, net)).unwrap_or(true)).map(|x| x.0).collect()
    }

    pub fn via_type_ok(&self, kind: &str) -> bool {
        self.via_types.iter().any(|v| v == kind)
    }
}

/// Exact net-to-net spacing tables on a lattice (port of rules.lattice_tables). See python docstring.
#[derive(Debug, Clone, PartialEq)]
pub struct LatticeTables {
    pub tt: i64,
    pub t45: i64,
    pub vt: BTreeMap<i64, i64>,
    pub vv: BTreeMap<i64, i64>,
    pub r_vt: f64,
    pub r_vv: f64,
    pub need_tt: f64,
}

#[allow(clippy::too_many_arguments)]
pub fn lattice_tables(step_u: f64, step_v: f64, w_a: f64, w_b: f64, clr: f64, via_d: f64, via_drill: f64, hole_clr: f64, h2h: f64) -> LatticeTables {
    let max_k: i64 = 12;
    let eps = 1e-9;
    let need_tt = (w_a + w_b) / 2.0 + clr;
    let tt = ((need_tt / step_u - eps).ceil() as i64).max(1);
    let ang = step_v.atan2(step_u);
    let t45 = tt.max((need_tt / (step_u * ang.sin()) - eps).ceil() as i64);
    let w = w_a.max(w_b);
    let r_vt = (via_d / 2.0 + w / 2.0 + clr).max(via_drill / 2.0 + w / 2.0 + hole_clr);
    let r_vv = (via_d + clr).max(via_drill + h2h).max(via_d / 2.0 + via_drill / 2.0 + hole_clr);
    let table = |r: f64| {
        let mut t = BTreeMap::new();
        for k in 0..max_k {
            let dv = k as f64 * step_v;
            if dv >= r - eps {
                break;
            }
            t.insert(k, (((r * r - dv * dv).sqrt() / step_u - eps).ceil() as i64).max(1));
        }
        t
    };
    let mut vt = table(r_vt);
    // segments between track nodes may pass closer to a via than either node: tighten to a fixed point
    loop {
        let mut changed = false;
        'outer: for k in -max_k..max_k {
            for dd in [-1i64, 0, 1] {
                let (ka, kb) = (k, k + 1);
                let ta = *vt.get(&ka.abs()).unwrap_or(&0);
                let tb = *vt.get(&kb.abs()).unwrap_or(&0);
                for xa in ta..ta + 4 {
                    let xb = xa + dd;
                    if xb < tb || xb < 0 {
                        continue;
                    }
                    let d = pseg((0.0, 0.0), (xa as f64 * step_u, ka as f64 * step_v), (xb as f64 * step_u, kb as f64 * step_v));
                    if d < r_vt - eps {
                        let tgt = if ka.abs() <= kb.abs() { ka.abs() } else { kb.abs() };
                        *vt.entry(tgt).or_insert(0) += 1;
                        changed = true;
                        break 'outer;
                    }
                }
            }
        }
        if !changed {
            break;
        }
    }
    let vv = table(r_vv);
    LatticeTables { tt, t45, vt, vv, r_vt, r_vv, need_tt }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::config::Config;

    const DRU: &str = "(version 1)\n# comment\n(rule \"through only\"\n  (condition \"A.Type == 'Via' && A.Via_Type != 'Through'\")\n  (constraint disallow via))\n(rule \"wide\"\n  (condition \"A.NetClass == 'FAST'\")\n  (constraint clearance (min 0.3mm)))\n";

    fn model(dru: &str) -> Model {
        let j = serde_json::json!({
            "layers": [{"id":0,"name":"F.Cu"},{"id":2,"name":"B.Cu"}],
            "rules": {"copper_edge":0.3,"hole_clearance":0.2,"hole_to_hole":0.1,"min_clearance":0.0,"min_track":0.05,"min_via_d":0.35,"min_drill":0.15},
            "netclasses": {"Default":{"clearance":0.085,"track":0.254,"via_d":0.889,"via_drill":0.635},
                           "FAST":{"clearance":0.09,"track":0.1,"via_d":0.4,"via_drill":0.2}},
            "nets": {"A":{"class":"FAST"},"B":{"class":"Default"},"C":{"class":"FAST"}},
            "outline_bbox": [0,0,10,10], "footprints": []
        });
        let mut m: Model = serde_json::from_value(j).unwrap();
        m.dru = parse_dru(dru);
        m
    }

    #[test]
    fn via_honours_min_annular() {
        // FAST 0.4 / 0.2 (ring 0.1), Default 0.889 / 0.635 (ring 0.127)
        let mut m = model("");
        let r = Rules::new(&m, &Config::default());
        assert_eq!(r.via("A"), (0.4, 0.2), "no annular minimum: the class via, bit for bit");
        m.rules.insert("min_annular".into(), 0.125);
        let r = Rules::new(&m, &Config::default());
        // drill 0.2 -> 0.4 - 0.25 = 0.15 (>= min_drill 0.15): same 0.4 pad, smaller hole
        let (d, dr) = r.via("A");
        assert!(d == 0.4 && (dr - 0.15).abs() < 1e-9 && (d - dr) / 2.0 >= 0.125 - 1e-9, "{d} {dr}");
        // min_drill 0.2 forbids the smaller hole: the pad grows instead
        m.rules.insert("min_drill".into(), 0.2);
        let r = Rules::new(&m, &Config::default());
        let (d, dr) = r.via("A");
        assert!((d - 0.45).abs() < 1e-9 && dr == 0.2, "{d} {dr}");
        assert_eq!(r.via("B"), (0.889, 0.635), "an already legal via is unchanged");
        // an unconditional DRU annular_width raises it; a conditional one does not
        let m2 = model("(version 1)\n(rule a (constraint annular_width (min 0.15mm)))\n(rule b (condition \"A.NetClass == 'FAST'\") (constraint annular_width (min 0.3mm)))");
        let r2 = Rules::new(&m2, &Config::default());
        assert!((r2.min_annular - 0.15).abs() < 1e-12);
        let (d, dr) = r2.via("A"); // 0.4 / 0.2: drill would be 0.1 < min_drill 0.15 -> 0.45 / 0.15
        assert!((d - 0.45).abs() < 1e-9 && (dr - 0.15).abs() < 1e-9, "{d} {dr}");
        // region vias go through the same rule
        let (d, dr) = r2.legal_via(0.3, 0.15);
        assert!((d - 0.45).abs() < 1e-9 && dr == 0.15, "{d} {dr}");
    }

    #[test]
    fn netclass_precedence_kicad10() {
        let r = Rules::new(&model(DRU), &Config::default());
        assert_eq!(r.clr("A", "C"), 0.09);
        assert_eq!(r.clr("A", "B"), 0.09);
        assert_eq!(r.width("A"), 0.1);
        assert_eq!(r.via("A"), (0.4, 0.2));
        assert_eq!(r.via_types, vec!["through".to_string()]);
        let mut cfg = Config::default();
        cfg.rules.dru_clearance = "max".into();
        assert_eq!(Rules::new(&model(DRU), &cfg).clr("A", "C"), 0.3);
    }

    #[test]
    fn region_width_and_via_from_config() {
        let mut m = model(DRU);
        m.footprints = serde_json::from_value(serde_json::json!([{"ref": "U1", "x": 5.0, "y": 5.0, "bbox": [4.0, 4.0, 6.0, 6.0], "pads": []}])).unwrap();
        let cfg: Config = toml::from_str("[[rules.region]]\nname = \"bga\"\nfootprints = \"U1|U2\"\nmargin = 1.0\nwidth = 0.076\nvia = [0.35, 0.15]\nvip = true\nescape_layers = [\"B.Cu\"]\n").unwrap();
        let r = Rules::new(&m, &cfg);
        assert_eq!(r.regions.len(), 1);
        assert!(r.regions[0].vip);
        assert_eq!(r.regions[0].escape_layers, vec!["B.Cu".to_string()]);
        // inside the bbox + margin: region width and via; outside: the net class
        assert_eq!(r.width_at("B", 3.5, 5.0, None), 0.076);
        assert_eq!(r.via_at("B", 3.5, 5.0), (0.35, 0.15));
        assert_eq!(r.width_at("B", 2.9, 5.0, None), 0.254);
        assert_eq!(r.via_at("B", 2.9, 5.0), (0.889, 0.635));
        assert_eq!(r.region_index_at("B", 5.0, 5.0, Some("F.Cu")), Some(0));
        assert_eq!(r.region_index_at("B", 9.0, 5.0, None), None);
        // a region via below the board minimum is raised to it
        let cfg2: Config = toml::from_str("[[rules.region]]\nfootprints = \"U1\"\nvia = [0.2, 0.1]\nwidth = 0.01\n").unwrap();
        let r2 = Rules::new(&m, &cfg2);
        assert_eq!(r2.via_at("B", 5.0, 5.0), (0.35, 0.15));
        assert_eq!(r2.width_at("B", 5.0, 5.0, None), 0.05);
        assert!(!r2.regions[0].vip);
    }

    #[test]
    fn via_restriction_variants() {
        assert_eq!(via_restrictions(&parse_dru("(version 1)(rule x (constraint disallow micro_via))")), vec!["blind", "buried", "through"]);
        assert_eq!(
            via_restrictions(&parse_dru("(version 1)(rule x (condition \"A.Via_Type == 'Micro'\") (constraint disallow via))")),
            vec!["blind", "buried", "through"]
        );
    }

    #[test]
    fn lattice_tables_reproduce_bus_rules() {
        let t = lattice_tables(0.1, 0.1, 0.1, 0.1, 0.09, 0.35, 0.15, 0.2, 0.1);
        assert_eq!(t.tt, 2);
        assert_eq!(t.t45, 3);
        assert_eq!((0..4).map(|k| t.vt[&k]).collect::<Vec<_>>(), vec![4, 4, 3, 2]);
        assert!(!t.vt.contains_key(&4));
        assert_eq!((0..5).map(|k| t.vv[&k]).collect::<Vec<_>>(), vec![5, 5, 5, 4, 3]);
        assert!(!t.vv.contains_key(&5));
    }

    #[test]
    fn lattice_tables_scale() {
        let t = lattice_tables(0.1, 0.1, 0.2, 0.2, 0.2, 0.6, 0.3, 0.25, 0.25);
        assert_eq!(t.tt, 4);
        assert_eq!(t.t45, 6);
        assert!(t.vt[&0] >= 6);
    }
}
