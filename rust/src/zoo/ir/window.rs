//! IR: the **window normal form**. `crop(board, rect, layers)` cuts a small, self-contained `Board` out of a
//! rectangle; `splice(original, solved_small, map)` puts the window's changed copper back.
//!
//! ## What the small board holds
//!
//! * **outline**: the board outline clipped to the rectangle grown by the copper-to-edge clearance, so that new
//!   copper that keeps the edge clearance of the small board lies inside the rectangle (on the real board edge the
//!   real edge stays);
//! * **mutable copper** (unlocked in the small board): unlocked straight tracks with both ends in the rectangle,
//!   the inside part of unlocked straight tracks that cross the border (inside length >= width), unlocked vias with
//!   the centre in the rectangle; with `layers` given only tracks on those layers (and no via) are mutable;
//! * **fixed copper** (locked, never spliced back): everything else that lies within a clearance margin of the
//!   rectangle — the outside parts of crossing tracks (clipped to the margin), arcs, locked tracks, vias outside,
//!   pads, zone fills and keepouts clipped to the margin;
//! * **ports**: a round pad (footprint `~WINDOW`) of the copper's net where copper crosses the border: at the
//!   crossing point moved w/2 inwards along the track (diameter w), at the inside end of a fixed track that leaves
//!   the rectangle, and on a fixed via outside the rectangle that reaches into it (the via's own disk). A port is a
//!   terminal: whatever reaches it in the small board reaches the outside copper on the full board (the port disk is
//!   covered by that copper there), and the router sees it as a pad;
//! * **connectivity requirements**: per signal net the window's copper falls into pieces (copper connected inside
//!   the window, ports included). Pieces that must be joined share a net name; the others get a *virtual* net
//!   `NET~wK` (same net class), so the router does not re-join pieces that are already connected outside. `Joins`
//!   says which pieces must be joined: `Through` keeps exactly what the window connects now (a track running
//!   through the window joins its two ports), `All` also joins every full-board component of the net present in
//!   the window (one representative piece each: the one nearest another component), `Points` joins the pieces
//!   nearest given point pairs. Pieces of a signal net that lie only in the margin become net `""` (obstacles).
//!   Zone nets keep their names (their pieces join through fills).
//! * the routing / plane layer classification of the full board (`derive::routing_layers`) is kept: a routing
//!   layer that would look like a plane in the window gets a locked marker track outside the outline, a plane
//!   layer that would look like a routing layer gets a no-tracks keepout.
//!
//! ## Splice
//!
//! `splice` diffs the solved small board against the cropped one by content. Changed nets (real names) get their
//! mutable copper inside the window ripped on the full board, the outside parts of their crossing tracks restored
//! (plus the port stub from the border to the port centre where the solution does not cover it), and the solved
//! board's unlocked copper of those nets added. Unchanged copper keeps its uuid. The result must pass the legality
//! guard (`guard::legality`: new copper against the full board, across the border); otherwise `try_splice` fails
//! and `splice` returns the original. `splice(b, crop(b, r)) == b`.
//!
//! Window selection: `failed_connections` + `window_around` (box of the two nearest components of a net plus a
//! margin in grid steps), `hotspot_windows` (densest cells), `tiling` (overlapping tiles).

use std::collections::{BTreeMap, BTreeSet, HashMap};
use std::sync::Arc;

use crate::config::Config;
use crate::geom::{bbox_of, dist, snap, snap_pt, Shape, P};
use crate::model::{Footprint, Model, Pad, PolyH, RuleArea, Track, Via};
use crate::obstacles::{pad_items, track_shape, via_layers, Item, Kind as ItemKind, Obstacles};
use crate::route::conn::{self, Dsu};
use crate::rules::Rules;
use crate::zoo::canon::{self, track_key, via_key};
use crate::zoo::ir::obstacles::ObsParams;
use crate::zoo::{derive, guard, score, Board, BoardHash, Ctx};

/// `[x0, y0, x1, y1]` in mm (as `Model::outline_bbox`)
pub type Rect = [f64; 4];

/// reference of the footprint that holds the ports
pub const PORT_REF: &str = "~WINDOW";
const VSEP: &str = "~w";

pub fn expand(r: Rect, d: f64) -> Rect {
    [r[0] - d, r[1] - d, r[2] + d, r[3] + d]
}

pub fn overlaps(a: Rect, b: Rect) -> bool {
    a[0] <= b[2] && b[0] <= a[2] && a[1] <= b[3] && b[1] <= a[3]
}

fn in_rect(p: P, r: Rect) -> bool {
    p.0 >= r[0] && p.0 <= r[2] && p.1 >= r[1] && p.1 <= r[3]
}

fn bbox_rect(b: (f64, f64, f64, f64), grow: f64) -> Rect {
    [b.0 - grow, b.1 - grow, b.2 + grow, b.3 + grow]
}

/// Liang-Barsky: the parameter interval of segment ab inside `r`.
fn clip_seg(a: P, b: P, r: Rect) -> Option<(f64, f64)> {
    let (dx, dy) = (b.0 - a.0, b.1 - a.1);
    let (mut t0, mut t1) = (0.0f64, 1.0f64);
    for (p, q) in [(-dx, a.0 - r[0]), (dx, r[2] - a.0), (-dy, a.1 - r[1]), (dy, r[3] - a.1)] {
        if p.abs() < 1e-15 {
            if q < 0.0 {
                return None;
            }
        } else {
            let t = q / p;
            if p < 0.0 {
                if t > t1 {
                    return None;
                }
                t0 = t0.max(t);
            } else {
                if t < t0 {
                    return None;
                }
                t1 = t1.min(t);
            }
        }
    }
    Some((t0, t1))
}

fn lerp(a: P, b: P, t: f64) -> P {
    snap_pt((a.0 + t * (b.0 - a.0), a.1 + t * (b.1 - a.1)))
}

/// Sutherland-Hodgman clip of a ring against a rectangle.
fn clip_ring(ring: &[P], r: Rect) -> Vec<P> {
    let mut out: Vec<P> = ring.to_vec();
    // (inside test, intersection) per side
    for side in 0..4 {
        if out.is_empty() {
            break;
        }
        let ins = |p: P| match side {
            0 => p.0 >= r[0],
            1 => p.0 <= r[2],
            2 => p.1 >= r[1],
            _ => p.1 <= r[3],
        };
        let cut = |p: P, q: P| -> P {
            let (k, v) = match side {
                0 => (0, r[0]),
                1 => (0, r[2]),
                2 => (1, r[1]),
                _ => (1, r[3]),
            };
            let (pk, qk) = if k == 0 { (p.0, q.0) } else { (p.1, q.1) };
            let t = if (qk - pk).abs() < 1e-15 { 0.0 } else { (v - pk) / (qk - pk) };
            let x = (p.0 + t * (q.0 - p.0), p.1 + t * (q.1 - p.1));
            if k == 0 {
                snap_pt((v, x.1))
            } else {
                snap_pt((x.0, v))
            }
        };
        let inp = std::mem::take(&mut out);
        for i in 0..inp.len() {
            let (p, q) = (inp[i], inp[(i + 1) % inp.len()]);
            match (ins(p), ins(q)) {
                (true, true) => out.push(q),
                (true, false) => out.push(cut(p, q)),
                (false, true) => {
                    out.push(cut(p, q));
                    out.push(q);
                }
                (false, false) => {}
            }
        }
        out.dedup();
        if out.len() > 1 && out.first() == out.last() {
            out.pop();
        }
    }
    if out.len() < 3 || crate::geom::poly_area(&out).abs() < 1e-12 {
        return vec![];
    }
    out
}

fn clip_poly(p: &PolyH, r: Rect) -> Option<PolyH> {
    let outer = clip_ring(&p.outer, r);
    if outer.is_empty() {
        return None;
    }
    let holes = p.holes.iter().map(|h| clip_ring(h, r)).filter(|h| !h.is_empty()).collect();
    Some(PolyH { outer, holes })
}

fn clip_polys(ps: &[PolyH], r: Rect) -> Vec<PolyH> {
    ps.iter().filter_map(|p| clip_poly(p, r)).collect()
}

/// What the window does with a track.
#[derive(Clone, Copy, Debug, PartialEq)]
enum TClass {
    /// mutable, both ends in the rectangle
    Inside,
    /// mutable, crosses the border: the part [t0, t1] is inside
    Crossing(f64, f64),
    /// fixed copper within the margin (locked in the small board)
    Fixed,
}

fn layer_ok(layers: Option<&[String]>, l: &str) -> bool {
    layers.map(|ls| ls.iter().any(|x| x == l)).unwrap_or(true)
}

/// Class of track `t` for window `rect` (margin rectangle `outer`); None = not in the window at all.
fn classify(t: &Track, rect: Rect, outer: Rect, layers: Option<&[String]>) -> Option<TClass> {
    let shape = track_shape(t);
    if !overlaps(bbox_rect(shape.bbox(), t.w / 2.0), outer) {
        return None;
    }
    let mutable = !t.locked && t.mid.is_none() && layer_ok(layers, &t.layer);
    if t.mid.is_none() {
        let (ia, ib) = (in_rect(t.a, rect), in_rect(t.b, rect));
        if ia && ib {
            return Some(if mutable { TClass::Inside } else { TClass::Fixed });
        }
        if mutable {
            if let Some((t0, t1)) = clip_seg(t.a, t.b, rect) {
                if (t1 - t0) * dist(t.a, t.b) >= t.w {
                    return Some(TClass::Crossing(t0, t1));
                }
            }
        }
        // outside, or only touching the rectangle: obstacle if its copper reaches the margin
        return clip_seg(t.a, t.b, expand(outer, t.w / 2.0)).map(|_| TClass::Fixed);
    }
    Some(TClass::Fixed)
}

/// The geometry of a crossing track: inside part, outside parts (full length), ports (border point, centre).
struct Cross {
    inside: (P, P),
    outside: Vec<(P, P)>,
    ports: Vec<(P, P)>,
}

fn crossing(t: &Track, t0: f64, t1: f64, rect: Rect) -> Cross {
    let (a, b) = (t.a, t.b);
    let (p0, p1) = (lerp(a, b, t0), lerp(a, b, t1));
    let len = dist(a, b);
    let u = ((b.0 - a.0) / len, (b.1 - a.1) / len);
    let h = t.w / 2.0;
    let mut outside = vec![];
    let mut ports = vec![];
    if !in_rect(a, rect) {
        outside.push((a, p0));
        ports.push((p0, snap_pt((p0.0 + h * u.0, p0.1 + h * u.1))));
    }
    if !in_rect(b, rect) {
        outside.push((p1, b));
        ports.push((p1, snap_pt((p1.0 - h * u.0, p1.1 - h * u.1))));
    }
    Cross { inside: (p0, p1), outside, ports }
}

fn via_mutable(v: &Via, rect: Rect, layers: Option<&[String]>) -> bool {
    !v.locked && layers.is_none() && in_rect((v.x, v.y), rect)
}

fn pad_bbox(p: &Pad) -> Rect {
    match &p.poly {
        Some(poly) if poly.len() >= 3 => bbox_rect(bbox_of(poly), 0.0),
        _ => {
            let r = p.w.max(p.h) / 2.0;
            [p.x - r, p.y - r, p.x + r, p.y + r]
        }
    }
}

/// Which pieces of a signal net the solver must join (see the module doc).
#[derive(Clone, Debug, PartialEq, Default)]
pub enum Joins {
    /// only what the window's copper connects now
    Through,
    /// also every full-board component of the net present in the window
    #[default]
    All,
    /// also, per (net, a, b): the piece nearest a with the piece nearest b
    Points(Vec<(String, P, P)>),
}

#[derive(Clone, Debug, Default, PartialEq)]
pub struct CropOpts {
    /// layers whose tracks the solver may change (None: all, and vias too)
    pub layers: Option<Vec<String>>,
    pub joins: Joins,
}

/// How to put a solved small board back (`splice`).
#[derive(Clone)]
pub struct WindowMap {
    /// the window (snapped to 1 nm)
    pub rect: Rect,
    /// the margin rectangle: fixed copper within it is in the small board
    pub outer: Rect,
    pub layers: Option<Vec<String>>,
    /// the small board as `crop` returned it
    pub small: Board,
    /// virtual net -> real net
    pub real: BTreeMap<String, String>,
    /// the full board's rules (legality check of the splice)
    pub rules: Arc<Rules>,
    /// hash of the board it was cropped from
    pub orig: BoardHash,
    /// number of ports
    pub ports: usize,
}

impl WindowMap {
    pub fn real_net<'a>(&'a self, n: &'a str) -> &'a str {
        self.real.get(n).map(|s| s.as_str()).unwrap_or(n)
    }
}

/// Copper object of a model, for connectivity.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord)]
enum Obj {
    Pad(usize, usize),
    Track(usize),
    Via(usize),
}

/// Items (per layer) of every copper object of the nets in `nets`.
fn net_items(m: &Model, nets: &BTreeSet<String>) -> BTreeMap<String, Vec<(Obj, Item)>> {
    let layers = m.layer_names();
    let mut out: BTreeMap<String, Vec<(Obj, Item)>> = BTreeMap::new();
    for (fi, f) in m.footprints.iter().enumerate() {
        for (pi, p) in f.pads.iter().enumerate() {
            if nets.contains(&p.net) {
                for it in pad_items(f, p, &layers).into_iter().filter(|it| it.kind != ItemKind::Hole) {
                    out.entry(p.net.clone()).or_default().push((Obj::Pad(fi, pi), it));
                }
            }
        }
    }
    for (ti, t) in m.tracks.iter().enumerate() {
        if nets.contains(&t.net) {
            if let Some(li) = layers.iter().position(|x| *x == t.layer) {
                let it = Item { shape: track_shape(t), r: t.w / 2.0, net: t.net.clone(), layer: Some(li), kind: ItemKind::Track, refd: String::new(), clr: None, tag: None };
                out.entry(t.net.clone()).or_default().push((Obj::Track(ti), it));
            }
        }
    }
    for (vi, v) in m.vias.iter().enumerate() {
        if nets.contains(&v.net) {
            for li in via_layers(&layers, &v.top, &v.bot) {
                let it = Item { shape: Shape::Point((v.x, v.y)), r: v.d / 2.0, net: v.net.clone(), layer: Some(li), kind: ItemKind::Via, refd: String::new(), clr: None, tag: None };
                out.entry(v.net.clone()).or_default().push((Obj::Via(vi), it));
            }
        }
    }
    out
}

/// Connected components (KiCad's anchor rule, `conn::touches`) of one net's objects: object -> component id
/// (smallest object of the component).
fn components(items: &[(Obj, Item)]) -> BTreeMap<Obj, Obj> {
    let objs: Vec<Obj> = items.iter().map(|x| x.0).collect::<BTreeSet<_>>().into_iter().collect();
    let idx: BTreeMap<Obj, usize> = objs.iter().enumerate().map(|(i, o)| (*o, i)).collect();
    let mut d = Dsu::new(objs.len());
    let bbs: Vec<Rect> = items.iter().map(|(_, it)| bbox_rect(it.shape.bbox(), it.r + 1e-5)).collect();
    for i in 0..items.len() {
        for j in i + 1..items.len() {
            let (a, b) = (&items[i], &items[j]);
            if a.0 == b.0 || a.1.layer != b.1.layer || !overlaps(bbs[i], bbs[j]) {
                continue;
            }
            if conn::touches(&a.1, &b.1) {
                d.union(idx[&a.0], idx[&b.0]);
            }
        }
    }
    let mut rep: BTreeMap<usize, Obj> = BTreeMap::new();
    for (i, o) in objs.iter().enumerate() {
        rep.entry(d.find(i)).or_insert(*o);
    }
    objs.iter().enumerate().map(|(i, o)| (*o, rep[&d.find(i)])).collect()
}

/// Anchor points of an object (pad / via centre, track ends).
fn anchors(m: &Model, o: Obj) -> Vec<P> {
    match o {
        Obj::Pad(f, p) => vec![(m.footprints[f].pads[p].x, m.footprints[f].pads[p].y)],
        Obj::Track(t) => vec![m.tracks[t].a, m.tracks[t].b],
        Obj::Via(v) => vec![(m.vias[v].x, m.vias[v].y)],
    }
}

fn set_dist(a: &[P], b: &[P]) -> f64 {
    let mut best = f64::INFINITY;
    for p in a {
        for q in b {
            best = best.min(dist(*p, *q));
        }
    }
    best
}

/// Where a small-board object came from on the full board (for the full-board component of a piece).
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord)]
enum Origin {
    Pad(usize, usize),
    Track(usize),
    Via(usize),
    None,
}

/// `crop_with` with the default joins (`All`) and the board's own rules (no config).
pub fn crop(b: &Board, rect: Rect, layers: Option<&[String]>) -> (Board, WindowMap) {
    let rules = Arc::new(Rules::new(b.model(), &Config::default()));
    crop_with(b, rect, &CropOpts { layers: layers.map(|l| l.to_vec()), joins: Joins::All }, rules)
}

/// The window normal form of `b` in `rect` (see the module doc). `rules`: the full board's rules (`ctx.rules(b)`).
pub fn crop_with(b: &Board, rect: Rect, o: &CropOpts, rules: Arc<Rules>) -> (Board, WindowMap) {
    let m = b.model();
    let rect = [snap(rect[0].min(rect[2])), snap(rect[1].min(rect[3])), snap(rect[0].max(rect[2])), snap(rect[1].max(rect[3]))];
    let layers = o.layers.as_deref();
    let cu = m.layer_names();
    let max_r = m.tracks.iter().map(|t| t.w / 2.0).chain(m.vias.iter().map(|v| v.d / 2.0)).fold(0.0, f64::max);
    let clr = rules.max_clearance_all().max(rules.hole_clearance).max(rules.hole_to_hole).max(rules.copper_edge);
    let outer = expand(rect, snap(clr + 2.0 * max_r + 1e-3));
    let edge = rules.copper_edge.max(0.0);

    let mut sm = Model { board: String::new(), kicad: String::new(), footprints: vec![], tracks: vec![], vias: vec![], zones: vec![], rule_areas: vec![], outline: vec![], ..m.clone() };
    sm.outline = clip_polys(&m.outline, expand(rect, edge));
    sm.outline_bbox = if sm.outline.is_empty() { rect } else { bbox_rect(bbox_of(&sm.outline.iter().flat_map(|p| p.outer.iter().cloned()).collect::<Vec<_>>()), 0.0) };

    // tracks
    let mut t_org: Vec<Origin> = vec![];
    // ports: (net, layers, centre, diameter, origin)
    let mut ports: Vec<(String, Vec<String>, P, f64, Origin)> = vec![];
    for (ti, t) in m.tracks.iter().enumerate() {
        let Some(c) = classify(t, rect, outer, layers) else { continue };
        match c {
            TClass::Inside => {
                sm.tracks.push(t.clone());
                t_org.push(Origin::Track(ti));
            }
            TClass::Crossing(t0, t1) => {
                let x = crossing(t, t0, t1, rect);
                sm.tracks.push(Track { a: x.inside.0, b: x.inside.1, uuid: None, ..t.clone() });
                t_org.push(Origin::Track(ti));
                for (p, q) in x.outside {
                    if let Some((u0, u1)) = clip_seg(p, q, outer) {
                        let (s0, s1) = (lerp(p, q, u0), lerp(p, q, u1));
                        sm.tracks.push(Track { a: s0, b: s1, uuid: None, locked: true, ..t.clone() });
                        t_org.push(Origin::Track(ti));
                    }
                }
                for (_, c) in x.ports {
                    ports.push((t.net.clone(), vec![t.layer.clone()], c, t.w, Origin::Track(ti)));
                }
            }
            TClass::Fixed => {
                let whole_inside = t.mid.is_none() && in_rect(t.a, rect) && in_rect(t.b, rect);
                let reaches = clip_seg(t.a, t.b, rect).is_some() || t.mid.is_some();
                if t.mid.is_none() && !reaches {
                    // only an obstacle: clip it to the margin
                    if let Some((u0, u1)) = clip_seg(t.a, t.b, expand(outer, t.w / 2.0)) {
                        sm.tracks.push(Track { a: lerp(t.a, t.b, u0), b: lerp(t.a, t.b, u1), uuid: None, locked: true, ..t.clone() });
                        t_org.push(Origin::Track(ti));
                    }
                    continue;
                }
                sm.tracks.push(Track { locked: true, ..t.clone() });
                t_org.push(Origin::Track(ti));
                if !whole_inside {
                    for e in [t.a, t.b] {
                        if in_rect(e, rect) {
                            ports.push((t.net.clone(), vec![t.layer.clone()], e, t.w, Origin::Track(ti)));
                        }
                    }
                }
            }
        }
    }
    // vias
    let mut v_org: Vec<Origin> = vec![];
    for (vi, v) in m.vias.iter().enumerate() {
        let bb = [v.x - v.d / 2.0, v.y - v.d / 2.0, v.x + v.d / 2.0, v.y + v.d / 2.0];
        if !overlaps(bb, outer) {
            continue;
        }
        let mutable = via_mutable(v, rect, layers);
        sm.vias.push(Via { locked: v.locked || !mutable, ..v.clone() });
        v_org.push(Origin::Via(vi));
        if !in_rect((v.x, v.y), rect) && overlaps(bb, rect) {
            let ls: Vec<String> = via_layers(&cu, &v.top, &v.bot).into_iter().map(|i| cu[i].clone()).collect();
            ports.push((v.net.clone(), ls, (v.x, v.y), v.d, Origin::Via(vi)));
        }
    }
    // footprints: the pads within the margin, rule areas clipped
    let mut p_org: BTreeMap<(usize, usize), Origin> = BTreeMap::new();
    for (fi, f) in m.footprints.iter().enumerate() {
        let pads: Vec<(usize, &Pad)> = f.pads.iter().enumerate().filter(|(_, p)| overlaps(pad_bbox(p), outer)).collect();
        let ras: Vec<RuleArea> = f.rule_areas.iter().filter_map(|ra| clip_area(ra, outer)).collect();
        if pads.is_empty() && ras.is_empty() {
            continue;
        }
        let nf = sm.footprints.len();
        for (k, (pi, _)) in pads.iter().enumerate() {
            p_org.insert((nf, k), Origin::Pad(fi, *pi));
        }
        sm.footprints.push(Footprint { pads: pads.into_iter().map(|x| x.1.clone()).collect(), rule_areas: ras, ..f.clone() });
    }
    let mut pref = PORT_REF.to_string();
    while m.footprints.iter().any(|f| f.reference == pref) {
        pref.push('~');
    }
    if !ports.is_empty() {
        let fi = sm.footprints.len();
        let pads: Vec<Pad> = ports
            .iter()
            .enumerate()
            .map(|(k, (net, ls, c, d, _))| Pad { num: format!("{k}"), net: net.clone(), x: c.0, y: c.1, w: *d, h: *d, layers: ls.clone(), kind: "smd".into(), ..Default::default() })
            .collect();
        for (k, p) in ports.iter().enumerate() {
            p_org.insert((fi, k), p.4);
        }
        sm.footprints.push(Footprint { reference: pref.clone(), x: rect[0], y: rect[1], side: "F".into(), locked: true, bbox: rect, pads, ..Default::default() });
    }
    // zones and keepouts clipped to the margin
    sm.zones = m
        .zones
        .iter()
        .map(|z| {
            let mut z = z.clone();
            z.outline = clip_polys(&z.outline, outer);
            for ps in z.fills.values_mut() {
                *ps = clip_polys(ps, outer);
            }
            z
        })
        .collect();
    sm.rule_areas = m.rule_areas.iter().filter_map(|ra| clip_area(ra, outer)).collect();

    // pieces of the signal nets and their join requirements
    let sig: BTreeSet<String> = derive::signal_nets(m).into_iter().collect();
    let by_net = net_items(&sm, &sig);
    let origin = |o: Obj| match o {
        Obj::Pad(f, p) => p_org.get(&(f, p)).copied().unwrap_or(Origin::None),
        Obj::Track(t) => t_org[t],
        Obj::Via(v) => v_org[v],
    };
    let touches_rect = |sm: &Model, o: Obj| match o {
        Obj::Pad(f, p) => overlaps(pad_bbox(&sm.footprints[f].pads[p]), rect),
        Obj::Track(t) => {
            let t = &sm.tracks[t];
            t.mid.is_some() && overlaps(bbox_rect(track_shape(t).bbox(), 0.0), rect) || t.mid.is_none() && clip_seg(t.a, t.b, rect).is_some()
        }
        Obj::Via(v) => {
            let v = &sm.vias[v];
            overlaps([v.x - v.d / 2.0, v.y - v.d / 2.0, v.x + v.d / 2.0, v.y + v.d / 2.0], rect)
        }
    };
    let mut rename: BTreeMap<Obj, String> = BTreeMap::new();
    let mut real: BTreeMap<String, String> = BTreeMap::new();
    let mut full_comp: Option<BTreeMap<String, BTreeMap<Obj, Obj>>> = None;
    for (net, items) in &by_net {
        let comp = components(items);
        let mut pieces: BTreeMap<Obj, Vec<Obj>> = BTreeMap::new();
        for (o, c) in &comp {
            pieces.entry(*c).or_default().push(*o);
        }
        // margin-only pieces: obstacles of no net
        let (inside, margin): (Vec<(Obj, Vec<Obj>)>, Vec<(Obj, Vec<Obj>)>) = pieces.into_iter().partition(|(_, os)| os.iter().any(|o| touches_rect(&sm, *o)));
        for (_, os) in margin {
            for o in os {
                rename.insert(o, String::new());
            }
        }
        if inside.len() < 2 {
            continue;
        }
        let pts: Vec<Vec<P>> = inside.iter().map(|(_, os)| os.iter().flat_map(|o| anchors(&sm, *o)).collect()).collect();
        let mut d = Dsu::new(inside.len());
        match &o.joins {
            Joins::Through => {}
            Joins::Points(v) => {
                for (n, a, b) in v.iter().filter(|x| &x.0 == net) {
                    let _ = n;
                    let near = |p: P| (0..inside.len()).min_by(|&i, &j| set_dist(&pts[i], &[p]).total_cmp(&set_dist(&pts[j], &[p])).then(i.cmp(&j)));
                    if let (Some(i), Some(j)) = (near(*a), near(*b)) {
                        d.union(i, j);
                    }
                }
            }
            Joins::All => {
                let fc = full_comp.get_or_insert_with(|| {
                    let nets: BTreeSet<String> = by_net.keys().cloned().collect();
                    net_items(m, &nets).iter().map(|(n, its)| (n.clone(), components(its))).collect()
                });
                let Some(fcn) = fc.get(net) else { continue };
                let comp_of = |os: &Vec<Obj>| -> Option<Obj> {
                    os.iter().find_map(|o| match origin(*o) {
                        Origin::Pad(f, p) => fcn.get(&Obj::Pad(f, p)).copied(),
                        Origin::Track(t) => fcn.get(&Obj::Track(t)).copied(),
                        Origin::Via(v) => fcn.get(&Obj::Via(v)).copied(),
                        Origin::None => None,
                    })
                };
                let cs: Vec<Option<Obj>> = inside.iter().map(|(_, os)| comp_of(os)).collect();
                let distinct: BTreeSet<Obj> = cs.iter().flatten().cloned().collect();
                if distinct.len() >= 2 {
                    // one representative piece per full-board component: the one nearest a piece of another
                    let mut reps = vec![];
                    for c in &distinct {
                        let mine: Vec<usize> = (0..inside.len()).filter(|&i| cs[i] == Some(*c)).collect();
                        let near_other = |i: usize| (0..inside.len()).filter(|&j| cs[j].is_some() && cs[j] != Some(*c)).map(|j| set_dist(&pts[i], &pts[j])).fold(f64::INFINITY, f64::min);
                        if let Some(r) = mine.iter().copied().min_by(|&i, &j| near_other(i).total_cmp(&near_other(j)).then(i.cmp(&j))) {
                            reps.push(r);
                        }
                    }
                    for w in reps.windows(2) {
                        d.union(w[0], w[1]);
                    }
                }
            }
        }
        let mut groups: BTreeMap<usize, Vec<usize>> = BTreeMap::new();
        for i in 0..inside.len() {
            groups.entry(d.find(i)).or_default().push(i);
        }
        if groups.len() < 2 {
            continue;
        }
        let pads_of = |g: &Vec<usize>| g.iter().map(|&i| inside[i].1.iter().filter(|o| matches!(o, Obj::Pad(..))).count()).sum::<usize>();
        let gs: Vec<Vec<usize>> = groups.into_values().collect();
        let keep = (0..gs.len()).max_by(|&i, &j| pads_of(&gs[i]).cmp(&pads_of(&gs[j])).then(j.cmp(&i))).unwrap();
        let mut k = 0;
        for (gi, g) in gs.iter().enumerate() {
            if gi == keep {
                continue;
            }
            let name = loop {
                let n = format!("{net}{VSEP}{k}");
                k += 1;
                if !m.nets.contains_key(&n) {
                    break n;
                }
            };
            real.insert(name.clone(), net.clone());
            sm.nets.insert(name.clone(), m.nets.get(net).cloned().unwrap_or_default());
            for &i in g {
                for o in &inside[i].1 {
                    rename.insert(*o, name.clone());
                }
            }
        }
    }
    for (o, n) in &rename {
        match *o {
            Obj::Pad(f, p) => sm.footprints[f].pads[p].net = n.clone(),
            Obj::Track(t) => sm.tracks[t].net = n.clone(),
            Obj::Via(v) => sm.vias[v].net = n.clone(),
        }
    }
    // keep the full board's routing / plane layer classification
    let (rl_full, rl_small): (BTreeSet<String>, BTreeSet<String>) = (derive::routing_layers(m).into_iter().collect(), derive::routing_layers(&sm).into_iter().collect());
    for l in rl_full.difference(&rl_small) {
        let (x, y) = (outer[2], outer[3]);
        let w = rules.setup.get("min_track").copied().unwrap_or(0.1).max(0.01);
        sm.tracks.push(Track { net: String::new(), layer: l.clone(), a: (x, y), b: (snap(x + w), y), w, locked: true, uuid: Some("~window-layer-marker".into()), mid: None });
    }
    for l in rl_small.difference(&rl_full) {
        let ring = vec![(outer[0], outer[1]), (outer[2], outer[1]), (outer[2], outer[3]), (outer[0], outer[3])];
        sm.rule_areas.push(RuleArea { name: "~window-plane".into(), layers: vec![l.clone()], outline: vec![PolyH { outer: ring, holes: vec![] }], no_tracks: true, ..Default::default() });
    }
    let nports = ports.len();
    let small = Board::new(sm);
    let map = WindowMap { rect, outer, layers: o.layers.clone(), small: small.clone(), real, rules, orig: *b.hash(), ports: nports };
    (small, map)
}

fn clip_area(ra: &RuleArea, r: Rect) -> Option<RuleArea> {
    let outline = clip_polys(&ra.outline, r);
    (!outline.is_empty()).then(|| RuleArea { outline, ..ra.clone() })
}

/// `try_splice`, or the original when the solution cannot go back legally.
pub fn splice(original: &Board, solved: &Board, map: &WindowMap) -> Board {
    try_splice(original, solved, map).unwrap_or_else(|_| original.clone())
}

/// Put the window's changed copper back into `original` (see the module doc). Err: why not (the solution touched
/// fixed copper, left the window, or is illegal on the full board).
pub fn try_splice(original: &Board, solved: &Board, map: &WindowMap) -> Result<Board, String> {
    if original.hash() != &map.orig {
        return Err("not the board the window was cropped from".into());
    }
    let (s0, s1) = (map.small.model(), solved.model());
    let d = canon::diff(s0, s1);
    if !d.moved.is_empty() {
        return Err(format!("footprints moved: {:?}", d.moved));
    }
    let win = expand(map.rect, 1e-5);
    let mut changed: BTreeSet<String> = BTreeSet::new();
    for &i in &d.removed_tracks {
        let t = &s0.tracks[i];
        if t.locked {
            return Err("fixed track removed".into());
        }
        changed.insert(map.real_net(&t.net).to_string());
    }
    for &i in &d.removed_vias {
        let v = &s0.vias[i];
        if v.locked {
            return Err("fixed via removed".into());
        }
        changed.insert(map.real_net(&v.net).to_string());
    }
    for &i in &d.added_tracks {
        let t = &s1.tracks[i];
        if t.net.is_empty() || t.locked || !layer_ok(map.layers.as_deref(), &t.layer) {
            return Err("new track of no net, locked or on a fixed layer".into());
        }
        if !track_shape(t).bbox().0.is_finite() || !in_rect(t.a, win) || !in_rect(t.b, win) || t.mid.map(|q| !in_rect(q, win)).unwrap_or(false) {
            return Err("new track outside the window".into());
        }
        changed.insert(map.real_net(&t.net).to_string());
    }
    for &i in &d.added_vias {
        let v = &s1.vias[i];
        if v.net.is_empty() || map.layers.is_some() || !in_rect((v.x, v.y), win) {
            return Err("new via of no net, with fixed layers or outside the window".into());
        }
        changed.insert(map.real_net(&v.net).to_string());
    }
    if changed.is_empty() {
        return Ok(original.clone());
    }
    let out = rebuild(original, solved, map, &changed);
    let (_, ev) = guard::legality(original, &out, &map.rules);
    if !ev.is_empty() {
        return Err(format!("illegal on the full board: {ev:?}"));
    }
    Ok(out)
}

/// The union of `ts` (same line, same layer) covers segment pq.
fn covered(p: P, q: P, ts: &[&Track]) -> bool {
    let len = dist(p, q);
    if len < 1e-9 {
        return true;
    }
    let mut iv: Vec<(f64, f64)> = vec![];
    for t in ts {
        if t.mid.is_some() {
            continue;
        }
        let off = |x: P| ((x.0 - p.0) * (q.1 - p.1) - (x.1 - p.1) * (q.0 - p.0)).abs() / len;
        if off(t.a) > 1e-6 || off(t.b) > 1e-6 {
            continue;
        }
        let pr = |x: P| ((x.0 - p.0) * (q.0 - p.0) + (x.1 - p.1) * (q.1 - p.1)) / len;
        let (u, v) = (pr(t.a), pr(t.b));
        iv.push((u.min(v), u.max(v)));
    }
    iv.sort_by(|a, b| a.0.total_cmp(&b.0));
    let mut reach = 0.0f64;
    for (u, v) in iv {
        if u > reach + 1e-6 {
            break;
        }
        reach = reach.max(v);
    }
    reach >= len - 1e-6
}

/// The full board with the window copper of `changed` nets (real names) replaced by `solved`'s.
fn rebuild(original: &Board, solved: &Board, map: &WindowMap, changed: &BTreeSet<String>) -> Board {
    let m = original.model();
    let s1 = solved.model();
    let layers = map.layers.as_deref();
    let mut out = m.clone();
    // solved unlocked copper of the changed nets, real names
    let new_t: Vec<Track> = s1.tracks.iter().filter(|t| !t.locked && changed.contains(map.real_net(&t.net))).map(|t| Track { net: map.real_net(&t.net).to_string(), uuid: None, ..t.clone() }).collect();
    let new_v: Vec<Via> = s1.vias.iter().filter(|v| !v.locked && changed.contains(map.real_net(&v.net))).map(|v| Via { net: map.real_net(&v.net).to_string(), uuid: None, ..v.clone() }).collect();
    let mut new_t = new_t;
    let mut tracks = vec![];
    for t in &m.tracks {
        if !changed.contains(&t.net) {
            tracks.push(t.clone());
            continue;
        }
        match classify(t, map.rect, map.outer, layers) {
            Some(TClass::Inside) => {}
            Some(TClass::Crossing(t0, t1)) => {
                let x = crossing(t, t0, t1, map.rect);
                // the solution kept the inside part as it was: the original track stays as it is (a re-split diagonal
                // track would not merge back exactly on the nm grid)
                let ik = track_key(&Track { a: x.inside.0, b: x.inside.1, uuid: None, ..t.clone() });
                if let Some(j) = new_t.iter().position(|n| track_key(n) == ik) {
                    new_t.remove(j);
                    tracks.push(t.clone());
                    continue;
                }
                for (p, q) in x.outside {
                    tracks.push(Track { a: p, b: q, uuid: None, ..t.clone() });
                }
                let same: Vec<&Track> = new_t.iter().filter(|n| n.net == t.net && n.layer == t.layer && (n.w - t.w).abs() < 1e-9).collect();
                for (p, c) in x.ports {
                    if !covered(p, c, &same) {
                        tracks.push(Track { a: p, b: c, uuid: None, ..t.clone() });
                    }
                }
            }
            _ => tracks.push(t.clone()),
        }
    }
    tracks.extend(new_t);
    let mut vias: Vec<Via> = m.vias.iter().filter(|v| !(changed.contains(&v.net) && via_mutable(v, map.rect, layers))).cloned().collect();
    vias.extend(new_v);
    out.tracks = tracks;
    out.vias = vias;
    let b1 = Board::new(out);
    // unchanged copper keeps its identity
    let tk: HashMap<canon::TrackKey, &Track> = m.tracks.iter().map(|t| (track_key(t), t)).collect();
    let vk: HashMap<canon::ViaKey, &Via> = m.vias.iter().map(|v| (via_key(v), v)).collect();
    b1.with_model(|mm| {
        for t in mm.tracks.iter_mut() {
            if let Some(o) = tk.get(&track_key(t)) {
                t.uuid = o.uuid.clone();
                t.locked = o.locked;
            }
        }
        for v in mm.vias.iter_mut() {
            if let Some(o) = vk.get(&via_key(v)) {
                v.uuid = o.uuid.clone();
                v.locked = o.locked;
            }
        }
    })
}

/// The small board without its mutable copper on the routed nets (what LNS hands the router).
pub fn rip_mutable(small: &Board) -> Board {
    let sel: BTreeSet<String> = derive::signal_nets(small.model()).into_iter().collect();
    small.with_model(|m| {
        m.tracks.retain(|t| t.locked || !sel.contains(&t.net));
        m.vias.retain(|v| v.locked || !sel.contains(&v.net));
    })
}

// ------------------------------------------------------------------------------------------- window selection

/// The router's default grid step on `b` (half of the smallest width + clearance of its signal nets).
pub fn grid_step(b: &Board, rules: &Rules) -> f64 {
    let nets = derive::signal_nets(b.model());
    let (cls, _) = crate::route::grid::route_classes(rules, &nets);
    let p = crate::route::grid::default_pitch(&cls);
    if p.is_finite() && p > 0.0 {
        p
    } else {
        ((rules.width("") + rules.clearance(None, None)) / 2.0).max(0.05)
    }
}

/// A missing connection: net and the nearest points of two of its components.
#[derive(Clone, Debug, PartialEq)]
pub struct Failed {
    pub net: String,
    pub a: P,
    pub b: P,
}

/// The missing connections of the signal nets of `b`: per incomplete net, the edges of the minimum spanning tree
/// over its copper components (nearest anchor points). Sorted by net, then distance.
pub fn failed_connections(b: &Board, ctx: &Ctx) -> Vec<Failed> {
    let open = score::fast(b, ctx);
    let sig: BTreeSet<String> = derive::signal_nets(b.model()).into_iter().filter(|n| open.per_net.contains_key(n)).collect();
    if sig.is_empty() {
        return vec![];
    }
    let obs = ctx.ir::<Obstacles>(b, &ObsParams::default());
    let mut by: BTreeMap<&str, Vec<&Item>> = BTreeMap::new();
    for it in &obs.items {
        if sig.contains(&it.net) {
            by.entry(it.net.as_str()).or_default().push(it);
        }
    }
    let mut out = vec![];
    for (net, items) in by {
        let comps = conn::components(&items);
        if comps.len() < 2 {
            continue;
        }
        let pts: Vec<Vec<P>> = comps
            .iter()
            .map(|c| {
                c.iter()
                    .flat_map(|&i| match &items[i].shape {
                        Shape::Line(v) if !v.is_empty() => vec![v[0], *v.last().unwrap()],
                        s => vec![s.centroid()],
                    })
                    .collect()
            })
            .collect();
        // Prim over components with the nearest point pair as edge
        let n = comps.len();
        let pair = |i: usize, j: usize| {
            let mut best = (f64::INFINITY, (0.0, 0.0), (0.0, 0.0));
            for p in &pts[i] {
                for q in &pts[j] {
                    let d = dist(*p, *q);
                    if d < best.0 {
                        best = (d, *p, *q);
                    }
                }
            }
            best
        };
        let mut done = vec![false; n];
        done[0] = true;
        let mut edges = vec![];
        for _ in 1..n {
            let mut best: Option<(f64, P, P, usize)> = None;
            for i in (0..n).filter(|&i| done[i]) {
                for j in (0..n).filter(|&j| !done[j]) {
                    let (d, p, q) = pair(i, j);
                    if best.map(|b| d < b.0).unwrap_or(true) {
                        best = Some((d, p, q, j));
                    }
                }
            }
            let Some((d, p, q, j)) = best else { break };
            done[j] = true;
            edges.push((d, p, q));
        }
        ctx.budget.spend((pts.iter().map(|p| p.len()).sum::<usize>() as u64).min(10_000));
        edges.sort_by(|a, b| a.0.total_cmp(&b.0));
        out.extend(edges.into_iter().map(|(_, a, b)| Failed { net: net.to_string(), a, b }));
    }
    out
}

/// Window around a missing connection: the box of its two points grown by `margin_steps` grid steps, clipped to
/// the board.
pub fn window_around(f: &Failed, step: f64, margin_steps: f64, board: Rect) -> Rect {
    let r = expand([f.a.0.min(f.b.0), f.a.1.min(f.b.1), f.a.0.max(f.b.0), f.a.1.max(f.b.1)], margin_steps * step);
    [r[0].max(board[0]), r[1].max(board[1]), r[2].min(board[2]), r[3].min(board[3])]
}

/// Up to `k` congestion hot-spots: cells of `cell_steps` grid steps ranked by copper density (track area, pad
/// area) plus one per end of a missing connection; each window is the cell grown by one cell. Picked cells are
/// at least two cells apart.
pub fn hotspot_windows(b: &Board, ctx: &Ctx, cell_steps: f64, k: usize) -> Vec<Rect> {
    let m = b.model();
    let rules = ctx.rules(b);
    let cell = (cell_steps * grid_step(b, &rules)).max(1e-3);
    let bb = m.outline_bbox;
    let (nx, ny) = (((bb[2] - bb[0]) / cell).ceil().max(1.0) as usize, ((bb[3] - bb[1]) / cell).ceil().max(1.0) as usize);
    let mut dens = vec![0.0f64; nx * ny];
    let at = |p: P| -> Option<usize> {
        let (i, j) = (((p.0 - bb[0]) / cell).floor(), ((p.1 - bb[1]) / cell).floor());
        (i >= 0.0 && j >= 0.0 && (i as usize) < nx && (j as usize) < ny).then(|| j as usize * nx + i as usize)
    };
    let area = cell * cell;
    for t in &m.tracks {
        let len = dist(t.a, t.b);
        let n = (len / (cell / 2.0)).ceil().max(1.0) as usize;
        for s in 0..n {
            if let Some(c) = at(lerp(t.a, t.b, (s as f64 + 0.5) / n as f64)) {
                dens[c] += t.w * len / n as f64 / area;
            }
        }
    }
    for f in &m.footprints {
        for p in &f.pads {
            if let Some(c) = at((p.x, p.y)) {
                dens[c] += p.w * p.h / area;
            }
        }
    }
    for f in failed_connections(b, ctx) {
        for p in [f.a, f.b] {
            if let Some(c) = at(p) {
                dens[c] += 1.0;
            }
        }
    }
    let mut order: Vec<usize> = (0..dens.len()).filter(|&c| dens[c] > 0.0).collect();
    order.sort_by(|&a, &b| dens[b].total_cmp(&dens[a]).then(a.cmp(&b)));
    let mut picked: Vec<usize> = vec![];
    for c in order {
        if picked.len() >= k {
            break;
        }
        let (x, y) = ((c % nx) as i64, (c / nx) as i64);
        if picked.iter().any(|&q| ((q % nx) as i64 - x).abs() < 2 && ((q / nx) as i64 - y).abs() < 2) {
            continue;
        }
        picked.push(c);
    }
    picked.into_iter().map(|c| expand([bb[0] + (c % nx) as f64 * cell, bb[1] + (c / nx) as f64 * cell, bb[0] + (c % nx + 1) as f64 * cell, bb[1] + (c / nx + 1) as f64 * cell], cell)).collect()
}

/// Tiles of side `side` (mm) covering `bbox`, neighbours overlapping by `overlap` (fraction of a side, 0..0.9),
/// row by row.
pub fn tiling(bbox: Rect, side: f64, overlap: f64) -> Vec<Rect> {
    let (w, h) = (bbox[2] - bbox[0], bbox[3] - bbox[1]);
    if !(w > 0.0 && h > 0.0 && side > 0.0) {
        return vec![];
    }
    let ov = overlap.clamp(0.0, 0.9);
    let count = |len: f64| if len <= side { 1 } else { ((len - side) / (side * (1.0 - ov))).ceil() as usize + 1 };
    let (nx, ny) = (count(w), count(h));
    let pos = |i: usize, n: usize, len: f64, s: f64| if n == 1 { 0.0 } else { (len - s) * i as f64 / (n - 1) as f64 };
    let (sx, sy) = (side.min(w), side.min(h));
    let mut out = vec![];
    for j in 0..ny {
        for i in 0..nx {
            let (x, y) = (bbox[0] + pos(i, nx, w, sx), bbox[1] + pos(j, ny, h, sy));
            out.push([x, y, x + sx, y + sy]);
        }
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::zoo::{fixtures, Stage};

    fn lcg(s: &mut u64) -> f64 {
        *s = s.wrapping_mul(6364136223846793005).wrapping_add(1442695040888963407);
        ((*s >> 11) as f64) / ((1u64 << 53) as f64)
    }

    fn rand_rect(bb: Rect, s: &mut u64) -> Rect {
        let (w, h) = (bb[2] - bb[0], bb[3] - bb[1]);
        let (x0, y0) = (bb[0] - 0.1 * w + lcg(s) * 1.1 * w, bb[1] - 0.1 * h + lcg(s) * 1.1 * h);
        let (dx, dy) = (0.05 * w + lcg(s) * 0.6 * w, 0.05 * h + lcg(s) * 0.6 * h);
        [x0, y0, x0 + dx, y0 + dy]
    }

    /// every net with mutable copper in the window, as if the solver had touched them all
    fn all_window_nets(b: &Board, map: &WindowMap) -> BTreeSet<String> {
        let m = b.model();
        let mut s: BTreeSet<String> = m.tracks.iter().filter(|t| matches!(classify(t, map.rect, map.outer, map.layers.as_deref()), Some(TClass::Inside | TClass::Crossing(..)))).map(|t| t.net.clone()).collect();
        s.extend(m.vias.iter().filter(|v| via_mutable(v, map.rect, map.layers.as_deref())).map(|v| v.net.clone()));
        s
    }

    fn boards() -> Vec<(String, Board)> {
        let mut v: Vec<(String, Board)> = fixtures::all().into_iter().map(|(n, m)| (n.to_string(), Board::new(m))).collect();
        // a routed crossing board (pathfinder output) for copper that crosses windows
        let ctx = Ctx::plain(1);
        let pf = crate::zoo::algos::pathfinder_v1::PathfinderV1::default();
        for f in ["crossing", "ball_field"] {
            let b = v.iter().find(|x| x.0 == f).unwrap().1.clone();
            v.push((format!("{f}-routed"), pf.run(&b, &ctx).unwrap()));
        }
        v
    }

    #[test]
    fn splice_of_the_crop_is_the_board() {
        let mut seed = 42u64;
        for (name, b) in boards() {
            for k in 0..25 {
                let r = rand_rect(b.model().outline_bbox, &mut seed);
                let (small, map) = crop(&b, r, None);
                assert_eq!(splice(&b, &small, &map).hex(), b.hex(), "{name} #{k} {r:?}");
                // also through the full rip / restore / re-add path
                let nets = all_window_nets(&b, &map);
                let out = rebuild(&b, &small, &map, &nets);
                assert_eq!(out.hex(), b.hex(), "{name} #{k} {r:?}: rebuild of {nets:?}");
            }
        }
    }

    #[test]
    fn splice_of_the_crop_is_the_board_on_the_corpus() {
        let dir = crate::zoo::fixtures::work_corpus();
        let Ok(rd) = std::fs::read_dir(&dir) else { return };
        let mut files: Vec<_> = rd.flatten().map(|e| e.path()).filter(|p| p.extension().map(|x| x == "json").unwrap_or(false)).collect();
        files.sort();
        let mut seed = 7u64;
        for f in files {
            let Ok(mut b) = Board::load(&f) else { continue };
            // the canonical form is not always reached in one pass (core: `canon::normalise_group` merges before
            // dropping the duplicates its split made); start from the fixpoint
            for _ in 0..4 {
                let c = Board::new(b.model().clone());
                if c.hash() == b.hash() {
                    break;
                }
                b = c;
            }
            let n = if b.model().tracks.len() > 1000 { 4 } else { 10 };
            for _ in 0..n {
                let r = rand_rect(b.model().outline_bbox, &mut seed);
                let (small, map) = crop(&b, r, None);
                assert_eq!(splice(&b, &small, &map).hex(), b.hex(), "{f:?} {r:?}");
                let nets = all_window_nets(&b, &map);
                let out = rebuild(&b, &small, &map, &nets);
                eprintln!("{f:?}: {} nets, {} ports, {} tracks in the window", nets.len(), map.ports, small.model().tracks.len());
                if out.hex() != b.hex() {
                    let d = canon::diff(b.model(), out.model());
                    for &i in &d.removed_tracks { eprintln!("removed {:?}", b.model().tracks[i]); }
                    for &i in &d.added_tracks { eprintln!("added {:?}", out.model().tracks[i]); }
                    for &i in &d.removed_vias { eprintln!("removed {:?}", b.model().vias[i]); }
                    for &i in &d.added_vias { eprintln!("added {:?}", out.model().vias[i]); }
                    eprintln!("rect {:?}", map.rect);
                }
                assert_eq!(out.hex(), b.hex(), "{f:?} {r:?}: rebuild");
            }
        }
    }

    #[test]
    fn a_routed_connection_through_the_window_survives_crop() {
        let ctx = Ctx::plain(0);
        let b = Board::new(fixtures::routed());
        // the window cuts the middle of the SIG1 track: both pads are outside
        let (small, map) = crop(&b, [13.0, 8.0, 17.0, 12.0], None);
        assert_eq!(map.ports, 2);
        let sm = small.model();
        assert_eq!(sm.pad_counts().get("SIG1"), Some(&2), "two ports");
        assert_eq!(score::fast(&small, &ctx).unrouted, 0, "connected through the window");
        // ripped: the two ports must be joined again
        let ripped = rip_mutable(&small);
        assert_eq!(score::fast(&ripped, &ctx).per_net.get("SIG1"), Some(&1));
        let pf = crate::zoo::algos::pathfinder_v1::PathfinderV1::default();
        let solved = pf.run(&ripped, &ctx).unwrap();
        assert_eq!(score::fast(&solved, &ctx).unrouted, 0);
        let out = try_splice(&b, &solved, &map).unwrap();
        assert_eq!(score::fast(&out, &ctx).unrouted, 0, "still routed on the full board");
        let (_, ev) = guard::legality(&b, &out, &ctx.rules(&out));
        assert!(ev.is_empty());
        // a window holding a pad and part of the track: one piece, nothing to join
        let (small, _) = crop(&b, [8.0, 8.0, 14.0, 12.0], None);
        assert_eq!(score::fast(&small, &ctx).unrouted, 0);
    }

    #[test]
    fn joins_through_all_and_points() {
        // two_nets: SIG1 pads at 10.825 and 19.175 (unrouted): All joins them, Through does not
        let b = Board::new(fixtures::two_nets());
        let rules = Arc::new(Rules::new(b.model(), &Config::default()));
        let r = [5.0, 5.0, 25.0, 15.0];
        let (s_all, _) = crop_with(&b, r, &CropOpts { layers: None, joins: Joins::All }, rules.clone());
        assert_eq!(s_all.model().pad_counts().get("SIG1"), Some(&2));
        let (s_thr, m_thr) = crop_with(&b, r, &CropOpts { layers: None, joins: Joins::Through }, rules.clone());
        assert_eq!(s_thr.model().pad_counts().get("SIG1"), Some(&1));
        assert_eq!(m_thr.real.values().collect::<Vec<_>>(), vec!["SIG1"]);
        let (s_pt, _) = crop_with(&b, r, &CropOpts { layers: None, joins: Joins::Points(vec![("SIG1".into(), (10.8, 10.0), (19.2, 10.0))]) }, rules);
        assert_eq!(s_pt.model().pad_counts().get("SIG1"), Some(&2));
        // a pad of SIG1 only in the margin: an obstacle of no net
        let (s, _) = crop(&b, [12.0, 5.0, 18.9, 15.0], None);
        assert!(s.model().footprints.iter().flat_map(|f| f.pads.iter()).all(|p| p.net != "SIG1" || p.x > 15.0));
    }

    #[test]
    fn splice_is_legal_or_the_original() {
        // solve random windows of the fixtures (rip + route) and splice: either legal on the full board, or the original
        let ctx = Ctx::plain(3);
        let mut seed = 9u64;
        let mut accepted = 0;
        let pf = crate::zoo::algos::pathfinder_v1::PathfinderV1::default();
        for (name, b) in boards() {
            if b.model().nets.is_empty() {
                continue;
            }
            for k in 0..6 {
                let r = rand_rect(b.model().outline_bbox, &mut seed);
                let (small, map) = crop_with(&b, r, &CropOpts::default(), ctx.rules(&b));
                let solved = pf.run(&rip_mutable(&small), &ctx).unwrap();
                let (_, ev_small) = guard::legality(&small, &solved, &ctx.rules(&solved));
                let out = splice(&b, &solved, &map);
                let (_, ev) = guard::legality(&b, &out, &ctx.rules(&out));
                assert!(ev.is_empty(), "{name} #{k}: illegal after splice {ev:?}");
                if ev_small.is_empty() && out.hash() != b.hash() {
                    accepted += 1;
                }
            }
        }
        eprintln!("spliced back: {accepted}");
        assert!(accepted > 0, "no window solve was spliced back");
    }

    #[test]
    fn splice_rejects_copper_illegal_across_the_border() {
        let b = Board::new(fixtures::routed());
        let (small, map) = crop(&b, [13.0, 8.0, 17.0, 12.0], None);
        // a new FAST_A track inside the window on top of the SIG1 port: illegal on both boards
        let bad = small.with_model(|m| m.tracks.push(Track { net: "FAST_A".into(), layer: "F.Cu".into(), a: (13.2, 9.5), b: (13.2, 10.5), w: 0.2, ..Default::default() }));
        assert!(try_splice(&b, &bad, &map).is_err());
        assert_eq!(splice(&b, &bad, &map).hex(), b.hex());
        // removing fixed copper is refused
        let bad = small.with_model(|m| m.tracks.retain(|t| !t.locked));
        assert!(try_splice(&b, &bad, &map).is_err());
    }

    #[test]
    fn window_helpers() {
        let ctx = Ctx::plain(0);
        let b = Board::new(fixtures::two_nets());
        let f = failed_connections(&b, &ctx);
        assert_eq!(f.len(), 1);
        assert_eq!(f[0].net, "SIG1");
        let rules = ctx.rules(&b);
        let w = window_around(&f[0], grid_step(&b, &rules), 4.0, b.model().outline_bbox);
        assert!(w[0] < 10.9 && w[2] > 19.1);
        assert!(failed_connections(&Board::new(fixtures::routed()), &ctx).is_empty());
        let t = tiling([0.0, 0.0, 30.0, 30.0], 12.0, 0.25);
        assert_eq!(t.len(), 9);
        assert!(t.iter().any(|r| r[2] >= 30.0 && r[3] >= 30.0));
        let h = hotspot_windows(&Board::new(fixtures::crossing_n(10, 1.5)), &ctx, 16.0, 3);
        assert!(!h.is_empty() && h.len() <= 3);
    }
}

