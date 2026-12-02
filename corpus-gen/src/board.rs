//! Board builder: footprints with pads in footprint-local coordinates, nets, classes, rules, copper, zones.
//! `Board::model()` gives a `kopt::model::Model`; `Board::to_json()` gives the same JSON *shape* that
//! `kopt/model.py::extract` writes (including the keys the Rust `Model` ignores, e.g. pad `shape`, `fp_bbox`,
//! `uvia_d`), so synthetic and extracted models are interchangeable for every consumer.

use std::collections::BTreeMap;

use kopt::model::{Attrs, DruRule, Footprint, Layer, Model, NetClass, NetInfo, Pad, PolyH, RuleArea, Track, Via, Zone};
use serde_json::{json, Value};

use crate::geom::{self, snap, snapp, P};

pub const MAX_ERR: f64 = 0.005;

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Shape {
    Circle,
    Rect,
    Oval,
    /// corner radius ratio (KiCad default 0.25)
    RoundRect(f64),
}
impl Shape {
    /// pcbnew PAD_SHAPE value (what `extract` writes as `shape`)
    pub fn code(&self) -> i64 {
        match self {
            Shape::Circle => 0,
            Shape::Rect => 1,
            Shape::Oval => 2,
            Shape::RoundRect(_) => 4,
        }
    }
    pub fn rratio(&self) -> f64 {
        match self {
            Shape::RoundRect(r) => *r,
            Shape::Oval => 0.5,
            _ => 0.0,
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Kind {
    Smd,
    Pth,
    Npth,
}
impl Kind {
    pub fn name(&self) -> &'static str {
        match self {
            Kind::Smd => "smd",
            Kind::Pth => "pth",
            Kind::Npth => "npth",
        }
    }
}

#[derive(Clone, Debug)]
pub struct PadDef {
    pub num: String,
    pub at: P,
    pub w: f64,
    pub h: f64,
    pub rot: f64,
    pub shape: Shape,
    pub kind: Kind,
    pub drill: f64,
}

#[derive(Clone, Debug)]
pub struct FpDef {
    pub lib_id: String,
    pub value: String,
    pub pads: Vec<PadDef>,
    /// courtyard margin around the pads (mm)
    pub court_margin: f64,
    pub tht: bool,
}

#[derive(Clone, Debug)]
pub struct PadI {
    pub num: String,
    pub net: String,
    pub at: P,
    pub w: f64,
    pub h: f64,
    pub rot: f64,
    pub shape: Shape,
    pub kind: Kind,
    pub drill: f64,
    pub layers: Vec<String>,
    pub poly: Vec<P>,
}

#[derive(Clone, Debug)]
pub struct FpI {
    pub reference: String,
    pub value: String,
    pub lib_id: String,
    pub at: P,
    pub rot: f64,
    pub side: char,
    pub locked: bool,
    pub tht: bool,
    pub pads: Vec<PadI>,
    pub court: [f64; 4],
}

#[derive(Clone, Debug)]
pub struct Class {
    pub clearance: f64,
    pub track: f64,
    pub via_d: f64,
    pub via_drill: f64,
    pub dp_width: f64,
    pub dp_gap: f64,
    /// net-name patterns (`*` wildcards) for the .kicad_pro, informational
    pub patterns: Vec<String>,
}

#[derive(Clone, Debug)]
pub struct ZoneDef {
    pub net: String,
    pub layers: Vec<String>,
    pub priority: i64,
    pub name: String,
    pub outline: Vec<P>,
    pub clearance: f64,
    pub thermal_gap: f64,
    pub thermal_width: f64,
    /// 0 none, 1 thermal, 2 solid, 3 THT thermal
    pub pad_connection: i64,
}

/// JLCPCB-like design rules (multilayer capability: track/space 0.09, via 0.45/0.2 min)
#[derive(Clone, Debug)]
pub struct Fab {
    pub copper_edge: f64,
    pub hole_clearance: f64,
    pub hole_to_hole: f64,
    pub min_clearance: f64,
    pub min_track: f64,
    pub min_via_d: f64,
    pub min_drill: f64,
    pub min_annular: f64,
}
impl Fab {
    pub fn jlc(layers: usize) -> Fab {
        if layers <= 2 {
            Fab { copper_edge: 0.3, hole_clearance: 0.25, hole_to_hole: 0.25, min_clearance: 0.127, min_track: 0.127, min_via_d: 0.5, min_drill: 0.3, min_annular: 0.1 }
        } else {
            Fab { copper_edge: 0.3, hole_clearance: 0.2, hole_to_hole: 0.25, min_clearance: 0.09, min_track: 0.09, min_via_d: 0.45, min_drill: 0.2, min_annular: 0.125 }
        }
    }
}

#[derive(Clone, Debug, Default)]
pub struct Meta {
    pub family: String,
    pub group: String,
    pub params: BTreeMap<String, String>,
    pub seed: u64,
    /// "known" (a legal complete routing exists and is emitted as the reference), "unknown"
    pub feasible: String,
    pub notes: Vec<String>,
}

#[derive(Clone, Debug)]
pub struct Board {
    pub name: String,
    pub n_layers: usize,
    pub fab: Fab,
    pub classes: BTreeMap<String, Class>,
    pub nets: BTreeMap<String, String>,
    net_order: Vec<String>,
    pub fps: Vec<FpI>,
    pub tracks: Vec<Track>,
    pub vias: Vec<Via>,
    pub zones: Vec<ZoneDef>,
    pub rule_areas: Vec<RuleArea>,
    pub outline: [f64; 4],
    pub edge_width: f64,
    pub dru_text: String,
    pub meta: Meta,
    uid: u64,
}

pub fn layer_name(i: usize, n: usize) -> String {
    if i == 0 {
        "F.Cu".into()
    } else if i + 1 == n {
        "B.Cu".into()
    } else {
        format!("In{i}.Cu")
    }
}
pub fn layer_id(i: usize, n: usize) -> i64 {
    if i == 0 {
        0
    } else if i + 1 == n {
        2
    } else {
        2 + 2 * i as i64
    }
}

fn norm_deg(a: f64) -> f64 {
    let mut a = a % 360.0;
    if a > 180.0 {
        a -= 360.0;
    }
    if a <= -180.0 {
        a += 360.0;
    }
    if a == -0.0 {
        0.0
    } else {
        a
    }
}

/// pad copper polygon (absolute) as pcbnew's GetEffectivePolygon(ERROR_OUTSIDE) approximates it
pub fn pad_poly(at: P, w: f64, h: f64, rot: f64, shape: Shape) -> Vec<P> {
    let local: Vec<P> = match shape {
        Shape::Circle => {
            let r = w / 2.0;
            geom::circle_poly((0.0, 0.0), r, geom::circle_segs(r, MAX_ERR))
        }
        Shape::Rect => geom::roundrect(w, h, 0.0, MAX_ERR),
        Shape::Oval => geom::roundrect(w, h, w.min(h) / 2.0, MAX_ERR),
        Shape::RoundRect(r) => geom::roundrect(w, h, r * w.min(h), MAX_ERR),
    };
    local.into_iter().map(|p| snapp(geom::add(at, geom::rot(p, rot)))).collect()
}

impl Board {
    pub fn new(name: &str, n_layers: usize, outline: [f64; 4]) -> Board {
        let fab = Fab::jlc(n_layers);
        let mut classes = BTreeMap::new();
        classes.insert(
            "Default".to_string(),
            Class { clearance: 0.15, track: 0.15, via_d: 0.6, via_drill: 0.3, dp_width: 0.15, dp_gap: 0.15, patterns: vec![] },
        );
        Board {
            name: name.into(),
            n_layers,
            fab,
            classes,
            nets: BTreeMap::new(),
            net_order: vec![],
            fps: vec![],
            tracks: vec![],
            vias: vec![],
            zones: vec![],
            rule_areas: vec![],
            outline,
            edge_width: 0.05,
            dru_text: String::new(),
            meta: Meta::default(),
            uid: 0,
        }
    }
    pub fn layer_names(&self) -> Vec<String> {
        (0..self.n_layers).map(|i| layer_name(i, self.n_layers)).collect()
    }
    pub fn class(&mut self, name: &str, c: Class) {
        self.classes.insert(name.into(), c);
    }
    pub fn net(&mut self, name: &str, class: &str) -> String {
        if !self.nets.contains_key(name) {
            self.nets.insert(name.into(), class.into());
            self.net_order.push(name.into());
        }
        name.into()
    }
    pub fn class_of(&self, net: &str) -> &Class {
        let c = self.nets.get(net).map(|s| s.as_str()).unwrap_or("Default");
        self.classes.get(c).unwrap_or(&self.classes["Default"])
    }
    pub fn clearance(&self, net: &str) -> f64 {
        if net.is_empty() {
            self.classes["Default"].clearance
        } else {
            self.class_of(net).clearance
        }
    }
    fn next_uuid(&mut self) -> String {
        self.uid += 1;
        // deterministic, uuid-shaped
        let n = self.uid;
        let h = crate::util::hash64(&format!("{}:{}", self.name, n));
        format!("{:08x}-{:04x}-4{:03x}-8{:03x}-{:012x}", (h >> 32) as u32, (h >> 16) as u16, (h >> 4) & 0xfff, n & 0xfff, h & 0xffff_ffff_ffff)
    }

    /// place a footprint; returns its index
    pub fn place(&mut self, def: &FpDef, reference: &str, at: P, rot: f64, side: char) -> usize {
        let all = self.layer_names();
        let mut pads = vec![];
        for d in &def.pads {
            let mut l = d.at;
            let mut lrot = d.rot;
            if side == 'B' {
                l.1 = -l.1;
                lrot = -lrot;
            }
            let p = snapp(geom::add(at, geom::rot(l, rot)));
            let r = norm_deg(lrot + rot);
            let layers = match d.kind {
                Kind::Smd => vec![if side == 'B' { "B.Cu".to_string() } else { "F.Cu".to_string() }],
                _ => all.clone(),
            };
            let poly = pad_poly(p, d.w, d.h, r, d.shape);
            pads.push(PadI { num: d.num.clone(), net: String::new(), at: p, w: d.w, h: d.h, rot: r, shape: d.shape, kind: d.kind, drill: d.drill, layers, poly });
        }
        let pts: Vec<P> = pads.iter().flat_map(|p| p.poly.iter().copied()).collect();
        let mut bb = geom::bbox(&pts);
        let m = def.court_margin;
        bb = [snap(bb[0] - m), snap(bb[1] - m), snap(bb[2] + m), snap(bb[3] + m)];
        self.fps.push(FpI {
            reference: reference.into(),
            value: def.value.clone(),
            lib_id: def.lib_id.clone(),
            at: snapp(at),
            rot: norm_deg(rot),
            side,
            locked: false,
            tht: def.tht,
            pads,
            court: bb,
        });
        self.fps.len() - 1
    }
    pub fn connect(&mut self, fp: usize, num: &str, net: &str) {
        assert!(self.nets.contains_key(net), "unknown net {net}");
        let mut hit = false;
        for p in self.fps[fp].pads.iter_mut().filter(|p| p.num == num) {
            p.net = net.into();
            hit = true;
        }
        assert!(hit, "{}: no pad {num}", self.fps[fp].reference);
    }
    pub fn pad(&self, fp: usize, num: &str) -> &PadI {
        self.fps[fp].pads.iter().find(|p| p.num == num).unwrap_or_else(|| panic!("{}: no pad {num}", self.fps[fp].reference))
    }
    pub fn track(&mut self, net: &str, layer: &str, a: P, b: P, w: f64) {
        if geom::dist(a, b) < 1e-9 {
            return;
        }
        let uuid = Some(self.next_uuid());
        self.tracks.push(Track { net: net.into(), layer: layer.into(), a: snapp(a), b: snapp(b), w, locked: false, uuid, mid: None });
    }
    pub fn path(&mut self, net: &str, layer: &str, pts: &[P], w: f64) {
        for s in pts.windows(2) {
            self.track(net, layer, s[0], s[1], w);
        }
    }
    pub fn via(&mut self, net: &str, at: P, d: f64, drill: f64) {
        let uuid = Some(self.next_uuid());
        let n = self.n_layers;
        self.vias.push(Via { net: net.into(), x: snap(at.0), y: snap(at.1), d, drill, kind: "through".into(), top: layer_name(0, n), bot: layer_name(n - 1, n), locked: false, uuid });
    }
    /// all nets that have at least one pad, in creation order
    pub fn used_nets(&self) -> Vec<String> {
        let used: std::collections::BTreeSet<&str> = self.fps.iter().flat_map(|f| f.pads.iter().map(|p| p.net.as_str())).collect();
        self.net_order.iter().filter(|n| used.contains(n.as_str())).cloned().collect()
    }
    /// drop nets with fewer than 2 pads (their pads become unconnected) and nets without pads
    pub fn prune_nets(&mut self) {
        let mut cnt: BTreeMap<String, usize> = BTreeMap::new();
        for f in &self.fps {
            for p in &f.pads {
                if !p.net.is_empty() {
                    *cnt.entry(p.net.clone()).or_default() += 1;
                }
            }
        }
        let zone_nets: std::collections::BTreeSet<String> = self.zones.iter().map(|z| z.net.clone()).collect();
        let keep = |n: &str| cnt.get(n).copied().unwrap_or(0) >= 2;
        for f in &mut self.fps {
            for p in &mut f.pads {
                if !p.net.is_empty() && !keep(&p.net) {
                    p.net.clear();
                }
            }
        }
        self.tracks.retain(|t| keep(&t.net));
        self.vias.retain(|v| keep(&v.net));
        self.zones.retain(|z| keep(&z.net));
        let _ = zone_nets;
        self.net_order.retain(|n| keep(n));
        self.nets.retain(|n, _| keep(n));
    }

    fn outline_poly(&self) -> Vec<P> {
        let [x0, y0, x1, y1] = self.outline;
        // KiCad's GetBoardPolygonOutlines order for a rectangle drawn (x0,y0)-(x1,y1)
        vec![(x1, y0), (x1, y1), (x0, y1), (x0, y0)]
    }

    pub fn model(&self) -> Model {
        let mut m = Model::default();
        m.board = format!("synthetic://{}", self.name);
        m.kicad = format!("corpus-gen {}", env!("CARGO_PKG_VERSION"));
        let n = self.n_layers;
        for i in 0..n {
            let z = if n > 1 { snap(1.6 * i as f64 / (n - 1) as f64) } else { 0.0 };
            m.layers.push(Layer { id: layer_id(i, n), name: layer_name(i, n), user: layer_name(i, n), index: i as i64, z: Some(z), ..Default::default() });
        }
        m.thickness = 1.6;
        let f = &self.fab;
        for (k, v) in [
            ("copper_edge", f.copper_edge),
            ("hole_clearance", f.hole_clearance),
            ("hole_to_hole", f.hole_to_hole),
            ("min_clearance", f.min_clearance),
            ("min_track", f.min_track),
            ("min_via_d", f.min_via_d),
            ("min_drill", f.min_drill),
            ("min_annular", f.min_annular),
            ("silk_clearance", 0.0),
        ] {
            m.rules.insert(k.into(), v);
        }
        for (k, c) in &self.classes {
            m.netclasses.insert(
                k.clone(),
                NetClass { clearance: Some(c.clearance), track: Some(c.track), via_d: Some(c.via_d), via_drill: Some(c.via_drill), dp_width: Some(c.dp_width), dp_gap: Some(c.dp_gap) },
            );
        }
        for (code, nn) in self.used_nets().iter().enumerate() {
            m.nets.insert(nn.clone(), NetInfo { code: code as i64 + 1, class: self.nets[nn].clone() });
        }
        m.dru = parse_dru_min(&self.dru_text);
        m.outline = vec![PolyH { outer: self.outline_poly(), holes: vec![] }];
        let hw = self.edge_width / 2.0;
        let [x0, y0, x1, y1] = self.outline;
        m.outline_bbox = [snap(x0 - hw), snap(y0 - hw), snap(x1 + hw), snap(y1 + hw)];
        for fp in &self.fps {
            let [a, b, c, d] = fp.court;
            let pads = fp
                .pads
                .iter()
                .map(|p| Pad {
                    num: p.num.clone(),
                    net: p.net.clone(),
                    x: p.at.0,
                    y: p.at.1,
                    w: p.w,
                    h: p.h,
                    rot: p.rot,
                    layers: p.layers.clone(),
                    drill: p.drill,
                    drill_y: p.drill,
                    kind: p.kind.name().into(),
                    poly: Some(p.poly.clone()),
                    spoke_angle: Some(if p.shape == Shape::Circle { 45.0 } else { 90.0 }),
                    zone_conn: Some(-1),
                    ..Default::default()
                })
                .collect();
            m.footprints.push(Footprint {
                reference: fp.reference.clone(),
                value: fp.value.clone(),
                lib_id: fp.lib_id.clone(),
                x: fp.at.0,
                y: fp.at.1,
                rot: fp.rot,
                side: fp.side.to_string(),
                locked: fp.locked,
                attrs: Attrs { smd: !fp.tht, tht: fp.tht, ..Default::default() },
                courtyard: vec![PolyH { outer: vec![(c, b), (c, d), (a, d), (a, b)], holes: vec![] }],
                bbox: fp.court,
                pads,
                rule_areas: vec![],
            });
        }
        m.tracks = self.tracks.clone();
        m.vias = self.vias.clone();
        for z in &self.zones {
            let fills = crate::fill::fill_zone(self, z);
            m.zones.push(Zone {
                net: z.net.clone(),
                layers: z.layers.clone(),
                priority: z.priority,
                name: z.name.clone(),
                outline: vec![PolyH { outer: z.outline.clone(), holes: vec![] }],
                filled: true,
                fills,
                clearance: Some(z.clearance),
                thermal_gap: Some(z.thermal_gap),
                thermal_width: Some(z.thermal_width),
                pad_connection: Some(z.pad_connection),
                ..Default::default()
            });
        }
        m.rule_areas = self.rule_areas.clone();
        m
    }

    /// the model as extract-shaped JSON: the Rust `Model` plus the keys only Python reads
    pub fn to_json(&self) -> Value {
        let m = self.model();
        model_json(&m, self)
    }
}

/// minimal .kicad_dru reader for the rules the generators write (one constraint per line)
pub fn parse_dru_min(text: &str) -> Vec<DruRule> {
    let mut out = vec![];
    let mut cur: Option<DruRule> = None;
    for line in text.lines() {
        let l = line.trim();
        if let Some(rest) = l.strip_prefix("(rule ") {
            if let Some(r) = cur.take() {
                out.push(r);
            }
            let name = rest.trim().trim_matches('"').to_string();
            cur = Some(DruRule { name, ..Default::default() });
        } else if let Some(rest) = l.strip_prefix("(condition ") {
            if let Some(r) = cur.as_mut() {
                let s = rest.trim_end_matches(')').trim();
                r.condition = s.trim_matches('"').to_string();
            }
        } else if let Some(rest) = l.strip_prefix("(constraint ") {
            if let Some(r) = cur.as_mut() {
                let toks: Vec<&str> = rest.trim_end_matches(')').split_whitespace().collect();
                if let Some(kind) = toks.first() {
                    let mut c = kopt::model::DruConstraint { kind: kind.to_string(), ..Default::default() };
                    for t in &toks[1..] {
                        let t = t.trim_matches(|ch| ch == '(' || ch == ')');
                        c.args.push(t.to_string());
                    }
                    r.constraints.push(c);
                }
            }
        }
    }
    if let Some(r) = cur.take() {
        out.push(r);
    }
    out
}

/// Model -> extract-shaped JSON. Keys that exist only in Python's extract are added with the values
/// pcbnew would report for a board built from this model (see scripts/model_to_board.py).
pub fn model_json(m: &Model, b: &Board) -> Value {
    let mut v = serde_json::to_value(m).expect("model serialises");
    let o = v.as_object_mut().unwrap();
    let mut out = serde_json::Map::new();
    out.insert("kopt_model".into(), json!(1));
    for (k, x) in o.iter() {
        out.insert(k.clone(), x.clone());
    }
    out.insert("dru_text".into(), json!(b.dru_text));
    // net classes: micro-via sizes exist in extract (pcbnew defaults)
    if let Some(Value::Object(nc)) = out.get_mut("netclasses") {
        for (_, c) in nc.iter_mut() {
            let c = c.as_object_mut().unwrap();
            c.insert("uvia_d".into(), json!(0.3));
            c.insert("uvia_drill".into(), json!(0.1));
        }
    }
    if let Some(Value::Array(fps)) = out.get_mut("footprints") {
        for (fi, f) in fps.iter_mut().enumerate() {
            let src = &b.fps[fi];
            let f = f.as_object_mut().unwrap();
            f.insert("sheet".into(), json!("/"));
            f.insert("sheetfile".into(), json!(format!("{}.kicad_sch", b.name)));
            f.insert("path".into(), json!(format!("/{}", src.reference)));
            f.insert("fields".into(), json!({"Reference": src.reference, "Value": src.value, "Datasheet": "", "Description": ""}));
            f.insert("fp_bbox".into(), f["bbox"].clone());
            if let Some(Value::Array(pads)) = f.get_mut("pads") {
                for (pi, p) in pads.iter_mut().enumerate() {
                    let sp = &src.pads[pi];
                    let p = p.as_object_mut().unwrap();
                    p.insert("shape".into(), json!(sp.shape.code()));
                    p.insert("rratio".into(), json!(sp.shape.rratio()));
                    p.insert("pinfunction".into(), json!(""));
                    p.insert("pintype".into(), json!(""));
                }
            }
        }
    }
    Value::Object(out)
}

pub mod lib {
    //! footprint generators (all dimensions in mm, pads in footprint-local coordinates)
    use super::*;

    fn pad(num: &str, at: P, w: f64, h: f64, shape: Shape) -> PadDef {
        PadDef { num: num.into(), at, w, h, rot: 0.0, shape, kind: Kind::Smd, drill: 0.0 }
    }

    /// two-terminal chip: size code 0201/0402/0603/0805/1206
    pub fn chip(code: &str, prefix: &str) -> FpDef {
        let (pitch, w, h) = match code {
            "0201" => (0.6, 0.3, 0.3),
            "0402" => (0.96, 0.54, 0.64),
            "0603" => (1.55, 0.8, 0.95),
            "0805" => (1.9, 1.0, 1.45),
            _ => (3.0, 1.15, 1.8),
        };
        FpDef {
            lib_id: format!("corpus:{prefix}_{code}"),
            value: format!("{prefix}{code}"),
            pads: vec![pad("1", (-pitch / 2.0, 0.0), w, h, Shape::RoundRect(0.25)), pad("2", (pitch / 2.0, 0.0), w, h, Shape::RoundRect(0.25))],
            court_margin: 0.15,
            tht: false,
        }
    }
    pub fn sot23() -> FpDef {
        FpDef {
            lib_id: "corpus:SOT-23".into(),
            value: "SOT-23".into(),
            pads: vec![
                pad("1", (-1.0, -0.95), 1.0, 0.6, Shape::RoundRect(0.25)),
                pad("2", (-1.0, 0.95), 1.0, 0.6, Shape::RoundRect(0.25)),
                pad("3", (1.0, 0.0), 1.0, 0.6, Shape::RoundRect(0.25)),
            ],
            court_margin: 0.25,
            tht: false,
        }
    }
    /// dual-row gull-wing (SOIC / TSSOP): n pins, pitch, row span (pad centre to pad centre)
    pub fn dual(n: usize, pitch: f64, span: f64, pw: f64, pl: f64, name: &str) -> FpDef {
        let half = n / 2;
        let mut pads = vec![];
        for i in 0..half {
            let y = (i as f64 - (half as f64 - 1.0) / 2.0) * pitch;
            pads.push(pad(&(i + 1).to_string(), (-span / 2.0, y), pl, pw, Shape::RoundRect(0.25)));
        }
        for i in 0..half {
            let y = ((half - 1 - i) as f64 - (half as f64 - 1.0) / 2.0) * pitch;
            pads.push(pad(&(half + i + 1).to_string(), (span / 2.0, y), pl, pw, Shape::RoundRect(0.25)));
        }
        FpDef { lib_id: format!("corpus:{name}-{n}_P{pitch}"), value: format!("{name}-{n}"), pads, court_margin: 0.25, tht: false }
    }
    /// quad package: `per_side` pins per side, pitch, body span (pad centre to pad centre), optional exposed pad
    pub fn quad(per_side: usize, pitch: f64, span: f64, pw: f64, pl: f64, ep: Option<f64>, name: &str) -> FpDef {
        let mut pads = vec![];
        let mut k = 1;
        let off = |i: usize| (i as f64 - (per_side as f64 - 1.0) / 2.0) * pitch;
        // pin 1 top-left on the left side going down, then bottom (left to right), right (bottom to top), top (right to left)
        for i in 0..per_side {
            pads.push(pad(&k.to_string(), (-span / 2.0, off(i)), pl, pw, Shape::RoundRect(0.25)));
            k += 1;
        }
        for i in 0..per_side {
            pads.push(pad(&k.to_string(), (off(i), span / 2.0), pw, pl, Shape::RoundRect(0.25)));
            k += 1;
        }
        for i in 0..per_side {
            pads.push(pad(&k.to_string(), (span / 2.0, -off(i)), pl, pw, Shape::RoundRect(0.25)));
            k += 1;
        }
        for i in 0..per_side {
            pads.push(pad(&k.to_string(), (-off(i), -span / 2.0), pw, pl, Shape::RoundRect(0.25)));
            k += 1;
        }
        if let Some(e) = ep {
            pads.push(pad(&k.to_string(), (0.0, 0.0), e, e, Shape::Rect));
        }
        FpDef { lib_id: format!("corpus:{name}-{}_P{pitch}", per_side * 4), value: format!("{name}-{}", per_side * 4), pads, court_margin: 0.25, tht: false }
    }
    pub fn ball_name(row: usize, col: usize) -> String {
        const R: &[u8] = b"ABCDEFGHJKLMNPRTUVWY";
        let r = if row < R.len() { (R[row] as char).to_string() } else { format!("{}{}", R[row / R.len() - 1] as char, R[row % R.len()] as char) };
        format!("{r}{}", col + 1)
    }
    /// BGA n x n, `keep(row, col)` decides which balls exist (depopulation)
    pub fn bga(n: usize, pitch: f64, ball: f64, keep: &dyn Fn(usize, usize) -> bool) -> FpDef {
        bga_rect(n, n, pitch, ball, keep)
    }
    pub fn bga_rect(rows: usize, cols: usize, pitch: f64, ball: f64, keep: &dyn Fn(usize, usize) -> bool) -> FpDef {
        let mut pads = vec![];
        let offc = |i: usize| (i as f64 - (cols as f64 - 1.0) / 2.0) * pitch;
        let offr = |i: usize| (i as f64 - (rows as f64 - 1.0) / 2.0) * pitch;
        for r in 0..rows {
            for c in 0..cols {
                if keep(r, c) {
                    pads.push(pad(&ball_name(r, c), (offc(c), offr(r)), ball, ball, Shape::Circle));
                }
            }
        }
        FpDef { lib_id: format!("corpus:BGA-{}_{cols}x{rows}_P{pitch}", pads.len()), value: format!("BGA{}", pads.len()), pads, court_margin: 0.5, tht: false }
    }
    /// pin header rows x cols, THT
    pub fn header(rows: usize, cols: usize, pitch: f64) -> FpDef {
        let (pd, drill) = if pitch >= 2.0 { (1.7, 1.0) } else { (1.0, 0.65) };
        let mut pads = vec![];
        let mut k = 1;
        for c in 0..cols {
            for r in 0..rows {
                let shape = if k == 1 { Shape::Rect } else { Shape::Circle };
                pads.push(PadDef { num: k.to_string(), at: (c as f64 * pitch, r as f64 * pitch), w: pd, h: pd, rot: 0.0, shape, kind: Kind::Pth, drill });
                k += 1;
            }
        }
        FpDef { lib_id: format!("corpus:PinHeader_{rows}x{cols:02}_P{pitch}"), value: format!("Conn_{rows}x{cols}"), pads, court_margin: 0.5, tht: true }
    }
    /// single-row SMD connector (FPC style) with two mechanical pads
    pub fn fpc(n: usize, pitch: f64) -> FpDef {
        let mut pads = vec![];
        let off = |i: usize| (i as f64 - (n as f64 - 1.0) / 2.0) * pitch;
        for i in 0..n {
            pads.push(pad(&(i + 1).to_string(), (off(i), 0.0), pitch * 0.55, 1.3, Shape::Rect));
        }
        let x = off(n - 1) + 1.6;
        pads.push(pad("MP", (-x, 2.2), 1.2, 1.8, Shape::Rect));
        pads.push(pad("MP", (x, 2.2), 1.2, 1.8, Shape::Rect));
        FpDef { lib_id: format!("corpus:FPC_1x{n:02}_P{pitch}"), value: format!("FPC{n}"), pads, court_margin: 0.3, tht: false }
    }
    pub fn testpoint(d: f64) -> FpDef {
        FpDef { lib_id: format!("corpus:TestPoint_D{d}"), value: "TP".into(), pads: vec![pad("1", (0.0, 0.0), d, d, Shape::Circle)], court_margin: 0.15, tht: false }
    }
    /// test point whose courtyard hugs the pad (dense lattice boards)
    pub fn testpoint_tight(d: f64) -> FpDef {
        FpDef { court_margin: 0.0, ..testpoint(d) }
    }
    pub fn square_tp(s: f64) -> FpDef {
        FpDef { lib_id: format!("corpus:TestPad_S{s}"), value: "TP".into(), pads: vec![pad("1", (0.0, 0.0), s, s, Shape::Rect)], court_margin: 0.1, tht: false }
    }
    pub fn mounting_hole(d: f64) -> FpDef {
        FpDef {
            lib_id: format!("corpus:MountingHole_{d}mm"),
            value: "MH".into(),
            pads: vec![PadDef { num: String::new(), at: (0.0, 0.0), w: d, h: d, rot: 0.0, shape: Shape::Circle, kind: Kind::Npth, drill: d }],
            court_margin: 0.5,
            tht: true,
        }
    }
}
