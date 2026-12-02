//! Explode -> route -> compact placement mode.
//!
//!  1. Rigid bodies: footprints, unioned when routed copper joins their pads; that copper moves with the body.
//!     Locked / --freeze footprints make their body fixed.
//!  2. Explode: each movable body is moved so the space between bodies grows ~F x (centre offsets from the
//!     content centroid scaled by F; topology preserved). The canvas outline is the board outline scaled by F.
//!  3. Fan-out: SMD pads of zone (plane) nets get a via next to the pad (exact-checked) that moves with the body.
//!  4. Route everything on the exploded canvas (PathFinder). Nets inside one body become body copper.
//!     Priority 1: all nets connected.
//!  5. Compact: a schedule of scales s from F down. Per stage, a position-based physics step (gravity toward
//!     C + s*h, springs along inter-body nets, collision separation of courtyard/copper rectangles with a
//!     routing-channel halo, clamp to the stage canvas) moves the bodies; then the inter-body nets are ripped and
//!     re-routed by PathFinder (negotiated rip-up = push and shove of tracks). A stage is accepted only if no
//!     net that was connected loses its connection and the exact clearance check of all copper is clean;
//!     otherwise the step is halved and retried from the last accepted state.
//!  6. Rank: unrouted, drc, area (content bbox), length, vias. Output: footprint moves, copper moves (uuid),
//!     new copper, optional rectangular outline around the compacted content.

use rstar::{primitives::GeomWithData, primitives::Rectangle, RTree, AABB};
use serde_json::{json, Map, Value};
use std::collections::{BTreeMap, BTreeSet, HashMap, HashSet};

use crate::config::{rx, Config};
use crate::geom::{snap, P};
use crate::model::{Model, Track, Via};
use crate::obstacles::{check_new_copper, NetRoute, NewVia, Obstacles, RipItem, Routes, Seg};
use crate::rank::Metrics;
use crate::route::conn;
use crate::route::general::{self, CopperMove, Edits, Move, RouteOpts};
use crate::rules::Rules;
use crate::runner::Runner;
use crate::telemetry::Trial;

#[derive(Clone, Debug)]
pub struct ExplodeOpts {
    pub factor: f64,
    pub stages: usize,
    pub physics_steps: usize,
    pub freeze: Option<String>,
    pub outline_margin: Option<f64>,
    pub fanout: bool,
    pub route: RouteOpts,
}

#[derive(Clone, Debug)]
pub struct Body {
    pub fps: Vec<usize>,
    pub fixed: bool,
    /// collision rectangles at offset 0 (x0, y0, x1, y1)
    pub rects: Vec<[f64; 4]>,
    pub center0: P,
    pub halo: f64,
}

pub struct Bodies {
    pub bodies: Vec<Body>,
    pub of_fp: Vec<usize>,
    pub of_track: HashMap<usize, usize>,
    pub of_via: HashMap<usize, usize>,
    /// copper attached to no pad: ripped in explode mode
    pub stray_tracks: Vec<usize>,
    pub stray_vias: Vec<usize>,
}

fn fp_rect(f: &crate::model::Footprint) -> [f64; 4] {
    if f.courtyard.is_empty() {
        return f.bbox;
    }
    let mut b = [f64::INFINITY, f64::INFINITY, f64::NEG_INFINITY, f64::NEG_INFINITY];
    for c in &f.courtyard {
        for p in &c.outer {
            b[0] = b[0].min(p.0);
            b[1] = b[1].min(p.1);
            b[2] = b[2].max(p.0);
            b[3] = b[3].max(p.1);
        }
    }
    b
}

/// Rigid bodies from footprints joined by routed copper.
pub fn bodies(m: &Model, rules: &Rules, freeze: Option<&regex::Regex>) -> Bodies {
    let obs = Obstacles::new(m, rules, &|_| false, true);
    let nf = m.footprints.len();
    let fp_index: HashMap<&str, usize> = m.footprints.iter().enumerate().map(|(i, f)| (f.reference.as_str(), i)).collect();
    let mut d = conn::Dsu::new(nf);
    let mut by_net: HashMap<&str, Vec<usize>> = HashMap::new();
    for (i, it) in obs.items.iter().enumerate() {
        if !it.net.is_empty() {
            by_net.entry(it.net.as_str()).or_default().push(i);
        }
    }
    let track_of_uuid: HashMap<&str, usize> = m.tracks.iter().enumerate().filter_map(|(i, t)| t.uuid.as_deref().map(|u| (u, i))).collect();
    let via_of_uuid: HashMap<&str, usize> = m.vias.iter().enumerate().filter_map(|(i, v)| v.uuid.as_deref().map(|u| (u, i))).collect();
    let mut copper_fp_t: HashMap<usize, usize> = HashMap::new();
    let mut copper_fp_v: HashMap<usize, usize> = HashMap::new();
    let zn = m.zone_nets();
    for (net, idx) in &by_net {
        if zn.contains(*net) {
            // plane nets: their copper joins everything through the plane; do not merge bodies through it
            let items: Vec<&crate::obstacles::Item> = idx.iter().map(|&i| &obs.items[i]).collect();
            for comp in conn::components(&items) {
                let fps: BTreeSet<usize> = comp.iter().filter(|&&i| items[i].kind == crate::obstacles::Kind::Pad).filter_map(|&i| fp_index.get(items[i].refd.as_str()).cloned()).collect();
                if let Some(&f0) = fps.iter().next() {
                    for &i in &comp {
                        assign(items[i], f0, &track_of_uuid, &via_of_uuid, &mut copper_fp_t, &mut copper_fp_v);
                    }
                }
            }
            continue;
        }
        let items: Vec<&crate::obstacles::Item> = idx.iter().map(|&i| &obs.items[i]).collect();
        for comp in conn::components(&items) {
            let fps: BTreeSet<usize> = comp.iter().filter(|&&i| items[i].kind == crate::obstacles::Kind::Pad).filter_map(|&i| fp_index.get(items[i].refd.as_str()).cloned()).collect();
            let has_copper = comp.iter().any(|&i| matches!(items[i].kind, crate::obstacles::Kind::Track | crate::obstacles::Kind::Via));
            if !has_copper {
                continue;
            }
            let v: Vec<usize> = fps.into_iter().collect();
            for w in v.windows(2) {
                d.union(w[0], w[1]);
            }
            if let Some(&f0) = v.first() {
                for &i in &comp {
                    assign(items[i], f0, &track_of_uuid, &via_of_uuid, &mut copper_fp_t, &mut copper_fp_v);
                }
            }
        }
    }
    let mut root_body: HashMap<usize, usize> = HashMap::new();
    let mut bl: Vec<Body> = vec![];
    let mut of_fp = vec![0; nf];
    for (i, f) in m.footprints.iter().enumerate() {
        let r = d.find(i);
        let b = *root_body.entry(r).or_insert_with(|| {
            bl.push(Body { fps: vec![], fixed: false, rects: vec![], center0: (0.0, 0.0), halo: 0.0 });
            bl.len() - 1
        });
        of_fp[i] = b;
        bl[b].fps.push(i);
        bl[b].rects.push(fp_rect(f));
        if f.locked || freeze.map(|re| re.is_match(&f.reference)).unwrap_or(false) {
            bl[b].fixed = true;
        }
    }
    let mut of_track = HashMap::new();
    let mut of_via = HashMap::new();
    for (ti, fi) in copper_fp_t {
        let b = of_fp[fi];
        of_track.insert(ti, b);
        let t = &m.tracks[ti];
        let r = t.w / 2.0;
        bl[b].rects.push([t.a.0.min(t.b.0) - r, t.a.1.min(t.b.1) - r, t.a.0.max(t.b.0) + r, t.a.1.max(t.b.1) + r]);
    }
    for (vi, fi) in copper_fp_v {
        let b = of_fp[fi];
        of_via.insert(vi, b);
        let v = &m.vias[vi];
        let r = v.d / 2.0;
        bl[b].rects.push([v.x - r, v.y - r, v.x + r, v.y + r]);
    }
    // copper not attached to any pad (stubs, dangling vias) cannot move with a body: it is ripped
    let stray_tracks: Vec<usize> = (0..m.tracks.len()).filter(|i| !of_track.contains_key(i)).collect();
    let stray_vias: Vec<usize> = (0..m.vias.len()).filter(|i| !of_via.contains_key(i)).collect();
    for b in bl.iter_mut() {
        let u = union(&b.rects);
        b.center0 = ((u[0] + u[2]) / 2.0, (u[1] + u[3]) / 2.0);
    }
    Bodies { bodies: bl, of_fp, of_track, of_via, stray_tracks, stray_vias }
}

fn assign(it: &crate::obstacles::Item, f0: usize, tu: &HashMap<&str, usize>, vu: &HashMap<&str, usize>, ct: &mut HashMap<usize, usize>, cv: &mut HashMap<usize, usize>) {
    if let Some(tag) = &it.tag {
        match it.kind {
            crate::obstacles::Kind::Track => {
                if let Some(&i) = tu.get(tag.as_str()) {
                    ct.entry(i).or_insert(f0);
                }
            }
            crate::obstacles::Kind::Via => {
                if let Some(&i) = vu.get(tag.as_str()) {
                    cv.entry(i).or_insert(f0);
                }
            }
            _ => {}
        }
    }
}

pub fn union(rs: &[[f64; 4]]) -> [f64; 4] {
    let mut u = [f64::INFINITY, f64::INFINITY, f64::NEG_INFINITY, f64::NEG_INFINITY];
    for r in rs {
        u[0] = u[0].min(r[0]);
        u[1] = u[1].min(r[1]);
        u[2] = u[2].max(r[2]);
        u[3] = u[3].max(r[3]);
    }
    u
}

fn tr(p: P, d: P) -> P {
    (snap(p.0 + d.0), snap(p.1 + d.1))
}

fn scale_pt(p: P, c: P, s: f64) -> P {
    (snap(c.0 + s * (p.0 - c.0)), snap(c.1 + s * (p.1 - c.1)))
}

/// The model with bodies at `off` (per body), outline scaled by `s` about c, plus extra copper.
pub fn stage_model(m0: &Model, b: &Bodies, off: &[P], c: P, s: f64, extra: &Routes) -> Model {
    let mut m = m0.clone();
    for (i, f) in m.footprints.iter_mut().enumerate() {
        let d = off[b.of_fp[i]];
        if d == (0.0, 0.0) {
            continue;
        }
        f.x = snap(f.x + d.0);
        f.y = snap(f.y + d.1);
        for p in f.pads.iter_mut() {
            p.x = snap(p.x + d.0);
            p.y = snap(p.y + d.1);
            if let Some(poly) = p.poly.as_mut() {
                for q in poly.iter_mut() {
                    *q = tr(*q, d);
                }
            }
        }
        for c in f.courtyard.iter_mut() {
            for q in c.outer.iter_mut() {
                *q = tr(*q, d);
            }
        }
        f.bbox = [f.bbox[0] + d.0, f.bbox[1] + d.1, f.bbox[2] + d.0, f.bbox[3] + d.1];
        for ra in f.rule_areas.iter_mut() {
            for o in ra.outline.iter_mut() {
                for q in o.outer.iter_mut() {
                    *q = tr(*q, d);
                }
            }
        }
    }
    let (st, sv): (HashSet<usize>, HashSet<usize>) = (b.stray_tracks.iter().cloned().collect(), b.stray_vias.iter().cloned().collect());
    for (i, t) in m.tracks.iter_mut().enumerate() {
        let d = b.of_track.get(&i).and_then(|&bi| off.get(bi)).copied().unwrap_or((0.0, 0.0));
        t.a = tr(t.a, d);
        t.b = tr(t.b, d);
        if let Some(mid) = t.mid.as_mut() {
            *mid = tr(*mid, d);
        }
    }
    for (i, v) in m.vias.iter_mut().enumerate() {
        let d = b.of_via.get(&i).and_then(|&bi| off.get(bi)).copied().unwrap_or((0.0, 0.0));
        let p = tr((v.x, v.y), d);
        v.x = p.0;
        v.y = p.1;
    }
    if !st.is_empty() || !sv.is_empty() {
        m.tracks = m.tracks.into_iter().enumerate().filter(|(i, _)| !st.contains(i)).map(|x| x.1).collect();
        m.vias = m.vias.into_iter().enumerate().filter(|(i, _)| !sv.contains(i)).map(|x| x.1).collect();
    }
    if s != 1.0 {
        for o in m.outline.iter_mut() {
            for q in o.outer.iter_mut() {
                *q = scale_pt(*q, c, s);
            }
            for h in o.holes.iter_mut() {
                for q in h.iter_mut() {
                    *q = scale_pt(*q, c, s);
                }
            }
        }
        let ob = m.outline_bbox;
        let (a, bb) = (scale_pt((ob[0], ob[1]), c, s), scale_pt((ob[2], ob[3]), c, s));
        m.outline_bbox = [a.0, a.1, bb.0, bb.1];
        for z in m.zones.iter_mut() {
            for o in z.outline.iter_mut() {
                for q in o.outer.iter_mut() {
                    *q = scale_pt(*q, c, s);
                }
            }
        }
        for ra in m.rule_areas.iter_mut() {
            for o in ra.outline.iter_mut() {
                for q in o.outer.iter_mut() {
                    *q = scale_pt(*q, c, s);
                }
            }
        }
    }
    // board-level rule areas include footprint ones in the model: keep them in step with their footprint
    let fp_areas: Vec<crate::model::RuleArea> = m.footprints.iter().flat_map(|f| f.rule_areas.clone()).collect();
    let board_areas: Vec<crate::model::RuleArea> = m0.rule_areas.iter().filter(|ra| !m0.footprints.iter().any(|f| f.rule_areas.contains(ra))).cloned().collect();
    if !fp_areas.is_empty() {
        m.rule_areas = board_areas;
        if s != 1.0 {
            for ra in m.rule_areas.iter_mut() {
                for o in ra.outline.iter_mut() {
                    for q in o.outer.iter_mut() {
                        *q = scale_pt(*q, c, s);
                    }
                }
            }
        }
        m.rule_areas.extend(fp_areas);
    }
    for (net, r) in extra {
        for sg in &r.segs {
            m.tracks.push(Track { net: net.clone(), layer: sg.layer.clone(), a: sg.a, b: sg.b, w: sg.w, locked: false, uuid: None, mid: None });
        }
        for v in &r.vias {
            m.vias.push(Via { net: net.clone(), x: v.xy.0, y: v.xy.1, d: v.d, drill: v.drill, kind: "through".into(), top: m0.layers[0].name.clone(), bot: m0.layers.last().unwrap().name.clone(), locked: false, uuid: None });
        }
    }
    m
}

fn shift_routes(r: &Routes, d: P) -> Routes {
    r.iter()
        .map(|(n, x)| {
            (
                n.clone(),
                NetRoute {
                    segs: x.segs.iter().map(|s| Seg { layer: s.layer.clone(), a: tr(s.a, d), b: tr(s.b, d), w: s.w }).collect(),
                    vias: x.vias.iter().map(|v| NewVia { xy: tr(v.xy, d), d: v.d, drill: v.drill, layers: v.layers.clone() }).collect(),
                },
            )
        })
        .collect()
}

fn merge_into(dst: &mut Routes, src: &Routes) {
    for (n, r) in src {
        let e = dst.entry(n.clone()).or_default();
        e.segs.extend(r.segs.iter().cloned());
        e.vias.extend(r.vias.iter().cloned());
    }
}

/// Body-attached copper (fan-outs and intra-body routes), stored at the body offset it was created with.
#[derive(Clone, Default)]
struct BodyCopper {
    routes: Vec<(usize, P, Routes)>,
}

impl BodyCopper {
    fn at(&self, off: &[P]) -> Routes {
        let mut out = Routes::new();
        for (b, o0, r) in &self.routes {
            let d = (off[*b].0 - o0.0, off[*b].1 - o0.1);
            merge_into(&mut out, &shift_routes(r, d));
        }
        out
    }
}

/// Fan-out vias for SMD pads of plane (zone) nets: a short track to a via outside the pad, exact-checked.
fn fanouts(m: &Model, rules: &Rules, b: &Bodies, off: &[P]) -> Vec<(usize, Routes)> {
    let zn = m.zone_nets();
    let plane_layers: HashMap<&str, BTreeSet<String>> = {
        let mut h: HashMap<&str, BTreeSet<String>> = HashMap::new();
        for z in &m.zones {
            h.entry(z.net.as_str()).or_default().extend(z.layers.iter().cloned());
        }
        h
    };
    let mut obs = Obstacles::new(m, rules, &|_| false, true);
    // pads already joined to a via / track of their net are fine
    let mut out = vec![];
    // 0.7071 (not FRAC_1_SQRT_2): the probe directions are part of the recorded results; keep them bit for bit
    #[allow(clippy::approx_constant)]
    let dirs = [(1.0, 0.0), (-1.0, 0.0), (0.0, 1.0), (0.0, -1.0), (0.7071, 0.7071), (-0.7071, 0.7071), (0.7071, -0.7071), (-0.7071, -0.7071)];
    for (fi, f) in m.footprints.iter().enumerate() {
        for p in &f.pads {
            if !zn.contains(&p.net) || p.drill > 0.0 || p.layers.is_empty() {
                continue;
            }
            let pl = &plane_layers[p.net.as_str()];
            if p.layers.iter().any(|l| pl.contains(l)) {
                continue;
            }
            // already has copper of its net touching it?
            let pad_shape = crate::geom::Shape::Point((p.x, p.y));
            let touched = obs.items.iter().any(|it| {
                it.net == p.net && matches!(it.kind, crate::obstacles::Kind::Via | crate::obstacles::Kind::Track | crate::obstacles::Kind::New) && it.shape.distance(&pad_shape) <= p.w.max(p.h)
            });
            if touched {
                continue;
            }
            let (vd, vdr) = rules.via(&p.net);
            let w = rules.width(&p.net);
            let clr = rules.clearance(Some(&p.net), None);
            let ext = p.w.max(p.h) / 2.0;
            let layer = p.layers[0].clone();
            let all: Vec<usize> = (0..obs.layers.len()).collect();
            let mut done = false;
            for k in 0..3 {
                let r = ext + vd / 2.0 + clr + w + k as f64 * (vd / 2.0);
                for dd in dirs {
                    let xy = (snap(p.x + dd.0 * r), snap(p.y + dd.1 * r));
                    let (ok_v, _) = obs.check_via(xy, vd, vdr, &p.net, &all, rules);
                    if !ok_v {
                        continue;
                    }
                    let (ok_t, _) = obs.check_track((p.x, p.y), xy, w, &p.net, &layer, rules);
                    if !ok_t {
                        continue;
                    }
                    let mut rt = Routes::new();
                    rt.insert(p.net.clone(), NetRoute { segs: vec![Seg { layer: layer.clone(), a: (p.x, p.y), b: xy, w }], vias: vec![NewVia { xy, d: vd, drill: vdr, layers: None }] });
                    let items = conn::route_items(&obs, &rt);
                    let mut it2 = items;
                    it2.push(crate::obstacles::Item { shape: crate::geom::Shape::Point(xy), r: vdr / 2.0, net: p.net.clone(), layer: None, kind: crate::obstacles::Kind::Hole, refd: "newvia".into(), clr: None, tag: Some("fanout".into()) });
                    obs.add(it2);
                    out.push((b.of_fp[fi], rt));
                    done = true;
                    break;
                }
                if done {
                    break;
                }
            }
        }
    }
    let _ = off;
    out
}

// ------------------------------------------------------------------------------------------- physics
struct World<'a> {
    b: &'a Bodies,
    halo: Vec<f64>,
    springs: Vec<(usize, usize, f64)>,
    /// routing-channel halos are soft: scaled down (1 -> 0) before a stage is declared infeasible
    hscale: f64,
}

impl<'a> World<'a> {
    fn aabb(&self, i: usize, off: &[P]) -> [f64; 4] {
        let u = union(&self.b.bodies[i].rects);
        let h = self.halo[i] * self.hscale;
        [u[0] + off[i].0 - h, u[1] + off[i].1 - h, u[2] + off[i].0 + h, u[3] + off[i].1 + h]
    }

    /// minimum translation (on body j, away from i) to separate the halo-inflated rect sets, or None
    fn mtv(&self, i: usize, j: usize, off: &[P]) -> Option<P> {
        let (hi, hj) = (self.halo[i] * self.hscale, self.halo[j] * self.hscale);
        let mut best: Option<(f64, P)> = None;
        for a in &self.b.bodies[i].rects {
            let a = [a[0] + off[i].0 - hi, a[1] + off[i].1 - hi, a[2] + off[i].0 + hi, a[3] + off[i].1 + hi];
            for c in &self.b.bodies[j].rects {
                let c = [c[0] + off[j].0 - hj, c[1] + off[j].1 - hj, c[2] + off[j].0 + hj, c[3] + off[j].1 + hj];
                let ox = a[2].min(c[2]) - a[0].max(c[0]);
                let oy = a[3].min(c[3]) - a[1].max(c[1]);
                if ox <= 0.0 || oy <= 0.0 {
                    continue;
                }
                let (cxa, cya) = ((a[0] + a[2]) / 2.0, (a[1] + a[3]) / 2.0);
                let (cxc, cyc) = ((c[0] + c[2]) / 2.0, (c[1] + c[3]) / 2.0);
                let v = if ox < oy { (if cxc >= cxa { ox } else { -ox }, 0.0) } else { (0.0, if cyc >= cya { oy } else { -oy }) };
                let pen = ox.min(oy);
                if best.map(|b| pen > b.0).unwrap_or(true) {
                    best = Some((pen, v));
                }
            }
        }
        best.map(|b| b.1)
    }

    fn tree(&self, off: &[P]) -> RTree<GeomWithData<Rectangle<[f64; 2]>, usize>> {
        RTree::bulk_load(
            (0..self.b.bodies.len())
                .map(|i| {
                    let a = self.aabb(i, off);
                    GeomWithData::new(Rectangle::from_corners([a[0], a[1]], [a[2], a[3]]), i)
                })
                .collect::<Vec<_>>(),
        )
    }

    /// overlapping (halo-inflated) body pairs
    fn overlaps(&self, off: &[P]) -> usize {
        let tree = self.tree(off);
        let mut n = 0;
        for i in 0..self.b.bodies.len() {
            let a = self.aabb(i, off);
            for e in tree.locate_in_envelope_intersecting(&AABB::from_corners([a[0], a[1]], [a[2], a[3]])) {
                if e.data > i && !(self.b.bodies[i].fixed && self.b.bodies[e.data].fixed) && self.mtv(i, e.data, off).is_some() {
                    n += 1;
                }
            }
        }
        n
    }

    /// one separation sweep (minimum translation, split by movability) + canvas clamp; true if anything moved
    fn separate(&self, off: &mut [P], canvas: [f64; 4]) -> bool {
        let n = self.b.bodies.len();
        let tree = self.tree(off);
        let mut moved = false;
        for i in 0..n {
            let a = self.aabb(i, off);
            let near: Vec<usize> = tree.locate_in_envelope_intersecting(&AABB::from_corners([a[0] - 1.0, a[1] - 1.0], [a[2] + 1.0, a[3] + 1.0])).map(|e| e.data).filter(|&j| j > i).collect();
            for j in near {
                if let Some(v) = self.mtv(i, j, off) {
                    let (fi, fj) = (self.b.bodies[i].fixed, self.b.bodies[j].fixed);
                    if fi && fj {
                        continue;
                    }
                    let (wi, wj) = if fi { (0.0, 1.0) } else if fj { (1.0, 0.0) } else { (0.5, 0.5) };
                    let e = 1.0 + 1e-3;
                    off[i].0 -= v.0 * wi * e + if v.0 != 0.0 { v.0.signum() * 1e-5 * wi } else { 0.0 };
                    off[i].1 -= v.1 * wi * e + if v.1 != 0.0 { v.1.signum() * 1e-5 * wi } else { 0.0 };
                    off[j].0 += v.0 * wj * e + if v.0 != 0.0 { v.0.signum() * 1e-5 * wj } else { 0.0 };
                    off[j].1 += v.1 * wj * e + if v.1 != 0.0 { v.1.signum() * 1e-5 * wj } else { 0.0 };
                    moved = true;
                }
            }
        }
        for i in 0..n {
            if self.b.bodies[i].fixed {
                continue;
            }
            let a = self.aabb(i, off);
            if a[0] < canvas[0] {
                off[i].0 += canvas[0] - a[0];
            }
            if a[2] > canvas[2] {
                off[i].0 -= a[2] - canvas[2];
            }
            if a[1] < canvas[1] {
                off[i].1 += canvas[1] - a[1];
            }
            if a[3] > canvas[3] {
                off[i].1 -= a[3] - canvas[3];
            }
        }
        moved
    }

    /// position-based relaxation toward targets with springs and collisions; returns overlaps left
    fn relax(&self, off: &mut [P], target: &[P], canvas: [f64; 4], steps: usize) -> usize {
        let n = self.b.bodies.len();
        let left;
        for step in 0..steps {
            // forces
            let mut f = vec![(0.0, 0.0); n];
            for i in 0..n {
                if self.b.bodies[i].fixed {
                    continue;
                }
                f[i].0 += 0.15 * (target[i].0 - off[i].0);
                f[i].1 += 0.15 * (target[i].1 - off[i].1);
            }
            for &(a, b, k) in &self.springs {
                let ca = (self.b.bodies[a].center0.0 + off[a].0, self.b.bodies[a].center0.1 + off[a].1);
                let cb = (self.b.bodies[b].center0.0 + off[b].0, self.b.bodies[b].center0.1 + off[b].1);
                let (dx, dy) = (cb.0 - ca.0, cb.1 - ca.1);
                if !self.b.bodies[a].fixed {
                    f[a].0 += 0.02 * k * dx;
                    f[a].1 += 0.02 * k * dy;
                }
                if !self.b.bodies[b].fixed {
                    f[b].0 -= 0.02 * k * dx;
                    f[b].1 -= 0.02 * k * dy;
                }
            }
            for i in 0..n {
                let (fx, fy) = f[i];
                let mag = (fx * fx + fy * fy).sqrt();
                let cap = 0.5;
                let s = if mag > cap { cap / mag } else { 1.0 };
                off[i].0 += fx * s;
                off[i].1 += fy * s;
            }
            // collisions, a few sweeps per step
            for _ in 0..4 {
                if !self.separate(off, canvas) {
                    break;
                }
            }
            if step > steps / 2 && self.overlaps(off) == 0 {
                break;
            }
        }
        // settle: collisions only (no forces) until nothing overlaps or the canvas makes it impossible
        for _ in 0..400 {
            if !self.separate(off, canvas) {
                break;
            }
        }
        left = self.overlaps(off);
        for o in off.iter_mut() {
            *o = (snap(o.0), snap(o.1));
        }
        left
    }
}

fn content_area(b: &Bodies, off: &[P]) -> (f64, [f64; 4]) {
    let rs: Vec<[f64; 4]> = b.bodies.iter().enumerate().flat_map(|(i, bd)| bd.rects.iter().map(move |r| [r[0] + off[i].0, r[1] + off[i].1, r[2] + off[i].0, r[3] + off[i].1])).collect();
    let u = union(&rs);
    (((u[2] - u[0]) * (u[3] - u[1]) * 1000.0).round() / 1000.0, u)
}

/// all copper of a stage as Routes (for the exact check against pads)
fn all_copper(m: &Model) -> Routes {
    let mut r = Routes::new();
    let names = m.layer_names();
    for t in &m.tracks {
        let pts = match t.mid {
            Some(mid) => crate::obstacles::arc_pts(t.a, mid, t.b, 16),
            None => vec![t.a, t.b],
        };
        let e = r.entry(t.net.clone()).or_default();
        for w in pts.windows(2) {
            e.segs.push(Seg { layer: t.layer.clone(), a: w[0], b: w[1], w: t.w });
        }
    }
    for v in &m.vias {
        let ls = crate::obstacles::via_layers(&names, &v.top, &v.bot);
        r.entry(v.net.clone()).or_default().vias.push(NewVia { xy: (v.x, v.y), d: v.d, drill: v.drill, layers: Some(ls.iter().map(|&i| names[i].clone()).collect()) });
    }
    r
}

fn violations(m: &Model, rules: &Rules) -> usize {
    let pads_only = Obstacles::new(m, rules, &|_| true, true);
    let r = all_copper(m);
    check_new_copper(&pads_only, &r, rules).values().map(|v| v.len()).sum::<usize>() / 2
}

struct StageResult {
    routes: Routes,
    unrouted: BTreeMap<String, usize>,
    viol: usize,
    model: Model,
}

#[allow(clippy::too_many_arguments)]
fn route_stage(m0: &Model, rules: &Rules, b: &Bodies, off: &[P], c: P, s: f64, bc: &BodyCopper, nets: &[String], all_nets: &[String], o: &RouteOpts, run: &Runner, label: &str, planes: &BTreeMap<String, Vec<usize>>) -> anyhow::Result<StageResult> {
    let extra = bc.at(off);
    let m = stage_model(m0, b, off, c, s, &extra);
    let obs = Obstacles::new(&m, rules, &|_| false, true);
    let layers: Vec<String> = o.layers.as_deref().map(|s| s.split(',').filter(|x| !x.is_empty()).map(|x| x.to_string()).collect()).unwrap_or_else(|| m.layer_names());
    let budget = run.slice(None).max(1.0);
    let sub = run.work.join("stages").join(label);
    let mut r2 = Runner::new(&sub, Some("unrouted,vias,length"), budget, run.tick, run.progress_s, Some(budget / 2.0), true)?;
    r2.set_phase(label);
    let sel: Vec<String> = nets.to_vec();
    let make = |routes: &Routes, mt: &Metrics| Edits { engine: "kopt-rs".into(), routes: routes.clone(), metrics: mt.clone(), ..Default::default() };
    let res = if sel.is_empty() {
        general::RouteResult { routes: Routes::new(), reason: "empty".into(), report: json!({}), diag: None, improved: false, blockers: Default::default(), state: None, dead: vec![] }
    } else {
        general::route(&m, rules, &obs, &sel, &layers, o, &mut r2, &|_: RipItem| false, m.outline_bbox, &make)
    };
    r2.close();
    let mut full = m.clone();
    for (n, r) in &res.routes {
        for sg in &r.segs {
            full.tracks.push(Track { net: n.clone(), layer: sg.layer.clone(), a: sg.a, b: sg.b, w: sg.w, locked: false, uuid: None, mid: None });
        }
        for v in &r.vias {
            full.vias.push(Via { net: n.clone(), x: v.xy.0, y: v.xy.1, d: v.d, drill: v.drill, kind: "through".into(), top: m.layers[0].name.clone(), bot: m.layers.last().unwrap().name.clone(), locked: false, uuid: None });
        }
    }
    let obs_full = Obstacles::new(&full, rules, &|_| false, true);
    let unrouted = conn::unrouted(&obs_full, &Routes::new(), all_nets, planes);
    let viol = violations(&full, rules);
    Ok(StageResult { routes: res.routes, unrouted, viol, model: full })
}

pub fn run(m0: &Model, cfg: &Config, eo: &ExplodeOpts, run: &mut Runner, trial: &mut Trial) -> anyhow::Result<(Value, Option<Value>, Option<Value>, Edits)> {
    let rules = Rules::new(m0, cfg);
    if run.order == crate::rank::parse(None) {
        run.order = crate::rank::parse(Some("unrouted,drc,outside,area,length,vias"));
        trial.attach(&run.order);
    }
    let freeze = match &eo.freeze {
        Some(p) => Some(rx(p)?),
        None => None,
    };
    let b = bodies(m0, &rules, freeze.as_ref());
    let nb = b.bodies.len();
    let movable = b.bodies.iter().filter(|x| !x.fixed).count();
    run.log("bodies", json!({"bodies": nb, "movable": movable, "fixed": nb - movable, "footprints": m0.footprints.len(),
                             "stray_tracks_ripped": b.stray_tracks.len(), "stray_vias_ripped": b.stray_vias.len()}));
    trial.set_instance_extra("bodies", json!(nb));
    // centroid of content
    let (_, u0) = content_area(&b, &vec![(0.0, 0.0); nb]);
    let c = ((u0[0] + u0[2]) / 2.0, (u0[1] + u0[3]) / 2.0);
    let home: Vec<P> = b.bodies.iter().map(|x| (x.center0.0 - c.0, x.center0.1 - c.1)).collect();
    // nets: all routable (non-zone) nets with >= 2 pads; zone nets via fan-out + planes
    let mut o = eo.route.clone();
    let all_nets = general::select_nets(m0, &RouteOpts { include_zone_nets: true, ..o.clone() });
    let route_nets = general::select_nets(m0, &o);
    let zn = m0.zone_nets();
    let lname = m0.layer_names();
    let mut planes: BTreeMap<String, Vec<usize>> = BTreeMap::new();
    for z in &m0.zones {
        let e = planes.entry(z.net.clone()).or_default();
        for l in &z.layers {
            if let Some(i) = lname.iter().position(|x| x == l) {
                if !e.contains(&i) {
                    e.push(i);
                }
            }
        }
    }
    // net -> bodies
    let mut net_bodies: HashMap<String, BTreeSet<usize>> = HashMap::new();
    for (fi, f) in m0.footprints.iter().enumerate() {
        for p in &f.pads {
            if !p.net.is_empty() {
                net_bodies.entry(p.net.clone()).or_default().insert(b.of_fp[fi]);
            }
        }
    }
    let inter: Vec<String> = route_nets.iter().filter(|n| net_bodies.get(*n).map(|s| s.len() > 1).unwrap_or(false)).cloned().collect();
    let intra: Vec<String> = route_nets.iter().filter(|n| !inter.contains(n)).cloned().collect();
    // springs and halos (routing channel ~ sqrt of inter-body pin demand)
    let mut spring: HashMap<(usize, usize), f64> = HashMap::new();
    let mut demand = vec![0usize; nb];
    for n in &inter {
        let v: Vec<usize> = net_bodies[n].iter().cloned().collect();
        for &x in &v {
            demand[x] += 1;
        }
        for i in 0..v.len() {
            for j in (i + 1)..v.len() {
                *spring.entry((v[i], v[j])).or_insert(0.0) += 1.0 / (v.len() - 1) as f64;
            }
        }
    }
    let pitch_tc = route_nets.iter().map(|n| rules.width(n) + rules.clearance(Some(n), None)).fold(0.0, f64::max).max(0.2);
    let halo: Vec<f64> = (0..nb).map(|i| (rules.copper_edge.max(rules.max_clearance_all()) + pitch_tc * (demand[i] as f64).sqrt() * 0.5) / 2.0).collect();
    let mut world = World { b: &b, halo, springs: spring.into_iter().map(|((a, bb), k)| (a, bb, k)).collect(), hscale: 1.0 };
    // relax with the full channel halo, then smaller ones (the router gates every stage anyway)
    let mut relax_adaptive = |off: &mut Vec<P>, target: &[P], canvas: [f64; 4]| -> (usize, f64) {
        let mut last = (usize::MAX, 1.0);
        for hs in [1.0, 0.6, 0.35, 0.15, 0.0] {
            world.hscale = hs;
            let mut o = off.clone();
            let left = world.relax(&mut o, target, canvas, eo.physics_steps);
            if left == 0 {
                *off = o;
                world.hscale = 1.0;
                return (0, hs);
            }
            last = (left, hs);
        }
        world.hscale = 1.0;
        last
    };

    // 1) explode
    let f = eo.factor.max(1.0);
    let mut off: Vec<P> = (0..nb).map(|i| if b.bodies[i].fixed { (0.0, 0.0) } else { ((f - 1.0) * home[i].0, (f - 1.0) * home[i].1) }).collect();
    let ob = m0.outline_bbox;
    let canvas_at = |s: f64| {
        let s = s.max(1.0);
        let (a, bb) = (scale_pt((ob[0], ob[1]), c, s), scale_pt((ob[2], ob[3]), c, s));
        let e = rules.copper_edge;
        [a.0 + e, a.1 + e, bb.0 - e, bb.1 - e]
    };
    let target_at = |s: f64| -> Vec<P> { (0..nb).map(|i| if b.bodies[i].fixed { (0.0, 0.0) } else { ((s - 1.0) * home[i].0, (s - 1.0) * home[i].1) }).collect() };
    let (left, _) = relax_adaptive(&mut off, &target_at(f), canvas_at(f));
    run.log("explode", json!({"factor": f, "overlaps_left": left, "area": content_area(&b, &off).0}));
    // 2) fan-out of plane nets (body copper)
    let mut bc = BodyCopper::default();
    if eo.fanout {
        let m_ex = stage_model(m0, &b, &off, c, f, &Routes::new());
        let fo = fanouts(&m_ex, &rules, &b, &off);
        let n_fo = fo.len();
        for (bi, r) in fo {
            bc.routes.push((bi, off[bi], r));
        }
        run.log("fanout", json!({"vias": n_fo}));
    }
    // 3) route everything exploded: intra-body nets once (become body copper), inter-body nets per stage
    o.rip = "none".into();
    let st0 = route_stage(m0, &rules, &b, &off, c, f, &bc, &intra, &all_nets, &o, run, "intra", &planes)?;
    // split intra routes per body
    for (n, r) in &st0.routes {
        if let Some(&bi) = net_bodies.get(n).and_then(|s| s.iter().next()) {
            let mut one = Routes::new();
            one.insert(n.clone(), r.clone());
            bc.routes.push((bi, off[bi], one));
        }
    }
    let first = route_stage(m0, &rules, &b, &off, c, f, &bc, &inter, &all_nets, &o, run, "s00-explode", &planes)?;
    let base_viol = violations(&stage_model(m0, &b, &vec![(0.0, 0.0); nb], c, 1.0, &Routes::new()), &rules);
    let metrics_of = |st: &StageResult, off: &[P]| -> Metrics {
        let (area, _) = content_area(&b, off);
        let mut len = 0.0;
        let mut vias = 0usize;
        for r in st.routes.values() {
            len += r.segs.iter().map(|s| crate::geom::dist(s.a, s.b)).sum::<f64>();
            vias += r.vias.len();
        }
        // content outside the original board (minus copper-to-edge) is only allowed when the outline is rewritten
        let (_, u) = content_area(&b, off);
        let e = rules.copper_edge;
        let outside = eo.outline_margin.is_none() && (u[0] < ob[0] + e - 1e-6 || u[1] < ob[1] + e - 1e-6 || u[2] > ob[2] - e + 1e-6 || u[3] > ob[3] - e + 1e-6);
        [("unrouted", st.unrouted.values().sum::<usize>() as f64), ("unrouted_nets", st.unrouted.len() as f64), ("drc", st.viol.saturating_sub(base_viol) as f64),
         ("outside", if outside { 1.0 } else { 0.0 }), ("area", area), ("length", (len * 1e4).round() / 1e4), ("vias", vias as f64)]
            .into_iter()
            .map(|(k, x)| (k.to_string(), x))
            .collect()
    };
    let mk_edits = |st: &StageResult, off: &[P], mt: &Metrics| -> Edits {
        let mut routes = bc.at(off);
        merge_into(&mut routes, &st.routes);
        let moves = m0.footprints.iter().enumerate().filter(|(i, _)| off[b.of_fp[*i]] != (0.0, 0.0)).map(|(i, f)| {
            let d = off[b.of_fp[i]];
            Move { reference: f.reference.clone(), x: snap(f.x + d.0), y: snap(f.y + d.1), rot: f.rot, side: f.side.clone() }
        }).collect();
        let mut cm = vec![];
        for (ti, t) in m0.tracks.iter().enumerate() {
            if let (Some(u), Some(&bi)) = (&t.uuid, b.of_track.get(&ti)) {
                if bi < nb && off[bi] != (0.0, 0.0) {
                    cm.push(CopperMove { uuid: u.clone(), dx: off[bi].0, dy: off[bi].1 });
                }
            }
        }
        for (vi, v) in m0.vias.iter().enumerate() {
            if let (Some(u), Some(&bi)) = (&v.uuid, b.of_via.get(&vi)) {
                if bi < nb && off[bi] != (0.0, 0.0) {
                    cm.push(CopperMove { uuid: u.clone(), dx: off[bi].0, dy: off[bi].1 });
                }
            }
        }
        let outline = eo.outline_margin.map(|mg| {
            let (_, u) = content_area(&b, off);
            [snap(u[0] - mg), snap(u[1] - mg), snap(u[2] + mg), snap(u[3] + mg)]
        });
        let rip_uuids: Vec<String> = b.stray_tracks.iter().filter_map(|&i| m0.tracks[i].uuid.clone()).chain(b.stray_vias.iter().filter_map(|&i| m0.vias[i].uuid.clone())).collect();
        Edits { no_merge: false, engine: "kopt-rs explode".into(), rip_nets: vec![], rip_mode: "none".into(), rip_uuids, moves, copper_moves: cm, routes, outline, metrics: mt.clone() }
    };
    let mut best_off = off.clone();
    let mut best_st = first;
    let mut best_s = f;
    let mt0 = metrics_of(&best_st, &best_off);
    let floor_unrouted = mt0["unrouted"];
    run.log("routed-exploded", json!({"unrouted": mt0["unrouted"], "drc": mt0["drc"], "area": mt0["area"], "inter_nets": inter.len(), "intra_nets": intra.len()}));
    let ed0 = mk_edits(&best_st, &best_off, &mt0);
    run.offer(mt0, json!({"stage": 0, "s": f}), Some(Box::new(move |p: &std::path::Path| Ok(std::fs::write(p, serde_json::to_vec(&ed0)?)?))), "exploded");
    // 4) compaction schedule
    let s_min = 0.55;
    let mut step_ratio = (s_min / f).powf(1.0 / (eo.stages.max(2) - 1) as f64);
    let mut k = 0;
    let mut fails = 0;
    while best_s > s_min + 1e-6 && !run.should_stop() {
        k += 1;
        let s = (best_s * step_ratio).max(s_min);
        let mut off_s = best_off.clone();
        let (left, hs) = relax_adaptive(&mut off_s, &target_at(s), canvas_at(s));
        let label = format!("s{:02}", k);
        let st = route_stage(m0, &rules, &b, &off_s, c, s, &bc, &inter, &all_nets, &o, run, &label, &planes)?;
        let mt = metrics_of(&st, &off_s);
        let ok = left == 0 && mt["unrouted"] <= floor_unrouted + 1e-9 && mt["drc"] <= 0.0;
        run.log("stage", json!({"k": k, "s": (s * 1000.0).round() / 1000.0, "overlaps": left, "halo_scale": hs, "unrouted": mt["unrouted"], "drc": mt["drc"], "area": mt["area"],
                                 "length": mt["length"], "accepted": ok}));
        if ok {
            let ed = mk_edits(&st, &off_s, &mt);
            let v = run.offer(mt, json!({"stage": k, "s": s}), Some(Box::new(move |p: &std::path::Path| Ok(std::fs::write(p, serde_json::to_vec(&ed)?)?))), &label);
            if v.is_some() {
                best_off = off_s;
                best_st = st;
                best_s = s;
                fails = 0;
                continue;
            }
        }
        // back off: smaller step from the last accepted state
        fails += 1;
        step_ratio = step_ratio.sqrt();
        if fails >= 4 || (1.0 - step_ratio) < 0.01 {
            run.log("compaction-limit", json!({"s": best_s, "reason": if ok { "rank" } else { "connectivity/clearance" }}));
            break;
        }
    }
    let mt = metrics_of(&best_st, &best_off);
    let ed = mk_edits(&best_st, &best_off, &mt);
    // outcomes for telemetry
    let mut nets = Map::new();
    for n in &all_nets {
        let u = best_st.unrouted.get(n).copied().unwrap_or(0);
        nets.insert(n.clone(), json!({"class": m0.nets.get(n).map(|x| x.class.clone()), "zone": zn.contains(n), "unrouted": u, "routed": u == 0,
            "inter_body": inter.contains(n)}));
    }
    let mut moves = Map::new();
    for mv in &ed.moves {
        let f0 = m0.footprints.iter().find(|f| f.reference == mv.reference).unwrap();
        moves.insert(mv.reference.clone(), json!({"dx": mv.x - f0.x, "dy": mv.y - f0.y, "drot": 0.0, "flip": false, "pads": f0.pads.len()}));
    }
    let (area0, _) = content_area(&b, &vec![(0.0, 0.0); nb]);
    let report = json!({"engine": "kopt-rs explode", "bodies": nb, "movable": movable, "factor": f, "final_scale": best_s,
        "content_area_input": area0, "metrics": mt, "inter_body_nets": inter.len(), "intra_body_nets": intra.len(),
        "unrouted_nets": best_st.unrouted.keys().collect::<Vec<_>>(), "outline": ed.outline, "stages": k,
        "fits_board": mt["outside"] == 0.0});
    let _ = best_st.model.footprints.len();
    let _: HashSet<usize> = HashSet::new();
    Ok((report, Some(Value::Object(nets)), Some(Value::Object(moves)), ed))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn physics_separates_and_compacts() {
        // three movable unit boxes stacked on one spot separate; gravity pulls them toward the centre
        let mk = |x: f64| Body { fps: vec![], fixed: false, rects: vec![[x, 0.0, x + 1.0, 1.0]], center0: (x + 0.5, 0.5), halo: 0.0 };
        let b = Bodies { bodies: vec![mk(0.0), mk(0.2), mk(0.4)], of_fp: vec![], of_track: HashMap::new(), of_via: HashMap::new(), stray_tracks: vec![], stray_vias: vec![] };
        let w = World { b: &b, halo: vec![0.1; 3], springs: vec![(0, 2, 1.0)], hscale: 1.0 };
        let mut off = vec![(0.0, 0.0); 3];
        let left = w.relax(&mut off, &[(0.0, 0.0); 3], [-20.0, -20.0, 20.0, 20.0], 300);
        assert_eq!(left, 0);
        for i in 0..3 {
            for j in (i + 1)..3 {
                assert!(w.mtv(i, j, &off).is_none());
            }
        }
        let (area, _) = content_area(&b, &off);
        assert!(area < 4.0, "compact: {}", area);
    }
}
