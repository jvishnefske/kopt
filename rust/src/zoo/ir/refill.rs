//! IR `Refill`: an approximate KiCad zone refill in Rust (polygon clipping with `i_overlay`).
//!
//! After an algorithm adds copper, KiCad refills the zones: fills are cut by the new tracks and vias (plus
//! clearance), thin necks are pruned (minimum width), islands are removed and thermal spokes can starve. The stored
//! fills of a model (`Zone::fills`) are the last-known ones; `score::fast` with the refill switch on scores the board
//! on refilled fills instead (`score::FillMode`).
//!
//! Two engines (validation against KiCad 10 on train boards: `scripts/refill_truth.py`):
//! * [`full`]: every fill from scratch, per zone and copper layer, zones in descending priority, in KiCad's order:
//!   `F = outline ∩ board − K − T` where K are the clearance holes (pads / tracks / vias / teardrop fills / copper
//!   graphics of other nets ⊕ their clearance: the pad's own override when it has one, else max(net-class pair,
//!   zone clearance); holes not of the zone's net ⊕ hole clearance, bare NPTH holes being holes only; the board
//!   edge ⊕ copper-to-edge clearance; `no_zones` rule areas; fills of higher-priority zones ⊕ clearance, of the
//!   same net without clearance) and T the thermal reliefs of same-net pads (pad ⊕ thermal gap; connection
//!   none: pad ⊕ clearance; solid: nothing); then thermal spokes (pad centre to the edge of the relief, at pad
//!   orientation + spoke angle, at most as wide as the pad) where the spoke end lies in `F`, minus K again (a
//!   spoke squeezed between foreign copper is cut); then the open by half the zone's minimum width (KiCad's
//!   deflate / inflate, with i_overlay's round-join offsets: it also drops spokes cut thinner than the minimum);
//!   then the drills of thermal through-hole pads; then islands: pieces touched by no same-net pad / via (shape
//!   overlap) or track end are removed per the zone's island mode, unless no piece of that zone layer is
//!   connected at all (KiCad keeps such fills, e.g. the planes of a ripped board).
//! * [`delta`] (the scorer's default): the stored fills are trusted (they are KiCad's for the copper they were
//!   filled with). Foreign copper that now violates its clearance to a stored fill (new tracks / vias; found with
//!   an R-tree of the fill edges) is subtracted with its clearance, the open by the minimum width is re-applied in
//!   windows around the cuts (merged boxes), islands are recomputed. With a `base` board (whose stored fills are
//!   the trusted ones), copper removed since the base is also handled: the fill regrows there from a local full
//!   refill. [`delta_opts`] without the open is the cheaper `Mode::DeltaCut`.
//!
//! The scorer reads refilled fills with KiCad-like connectivity: pads and vias join a fill piece by shape overlap
//! (`score::score_opts`), tracks by their ends (`place::plane_nets`).
//!
//! Not modelled (residuals): hatched fills (filled solid), zone corner smoothing, pad-level thermal gap / spoke
//! width overrides, KiCad's exact spoke test point (a corner of the spoke end) and its "spoke hits another
//! spoke" rule, unused-pad removal on inner layers, custom DRC rules on zones, regrowth into space freed by
//! ripped copper when no base is given (`delta` without a base only cuts), arc approximation (5 µm,
//! circumscribed polygons).

use i_overlay::core::fill_rule::FillRule;
use i_overlay::core::overlay_rule::OverlayRule;
use i_overlay::float::overlay::FloatOverlay;
use i_overlay::mesh::float::outline::offset::OutlineOffset;
use i_overlay::mesh::float::style::{LineJoin, OutlineStyle};
use rstar::{primitives::GeomWithData, primitives::Rectangle, RTree, AABB};
use std::collections::{BTreeMap, BTreeSet};
use std::f64::consts::PI;

use crate::geom::{Shape, P};
use crate::model::{Model, PolyH, Zone};
use crate::obstacles::{pad_items, same_copper, via_layers, Item, Kind, Obstacles};
use crate::rules::Rules;
use crate::zoo::{Board, Ctx, Ir};

type Pt = [f64; 2];
type Ring = Vec<Pt>;
/// i_overlay shapes: per shape, outer ring then holes
type Shapes = Vec<Vec<Ring>>;

/// arc approximation error (KiCad ARC_HIGH_DEF), mm
const ARC_TOL: f64 = 0.005;
/// default minimum fill width when the model does not carry it (KiCad's default)
pub const DEFAULT_MIN_WIDTH: f64 = 0.25;
/// polygons below this area (mm^2) are dropped
const MIN_AREA: f64 = 1e-6;

// ------------------------------------------------------------------------------------------- geometry
fn signed_area(r: &[Pt]) -> f64 {
    let n = r.len();
    let mut s = 0.0;
    for i in 0..n {
        let (a, b) = (r[i], r[(i + 1) % n]);
        s += a[0] * b[1] - b[0] * a[1];
    }
    s / 2.0
}

fn oriented(mut r: Ring, positive: bool) -> Ring {
    if (signed_area(&r) > 0.0) != positive {
        r.reverse();
    }
    r
}

fn ring_of(v: &[P]) -> Ring {
    v.iter().map(|p| [p.0, p.1]).collect()
}

/// segments of a full circle of radius r for the arc tolerance
fn nseg(r: f64) -> usize {
    if r <= ARC_TOL {
        return 8;
    }
    let a = (1.0 - ARC_TOL / r).clamp(-1.0, 1.0).acos();
    ((PI / a).ceil() as usize).clamp(8, 64)
}

/// circumscribed circle polygon (contains the true disk), positive orientation
fn circle(c: P, r: f64) -> Ring {
    let n = nseg(r);
    let rr = r / (PI / n as f64).cos();
    (0..n).map(|i| {
        let a = 2.0 * PI * i as f64 / n as f64;
        [c.0 + rr * a.cos(), c.1 + rr * a.sin()]
    })
    .collect()
}

/// circumscribed stadium of segment a-b with radius r, positive orientation
fn capsule(a: P, b: P, r: f64) -> Ring {
    let (dx, dy) = (b.0 - a.0, b.1 - a.1);
    let l = (dx * dx + dy * dy).sqrt();
    if l < 1e-9 {
        return circle(a, r);
    }
    let k = (nseg(r) / 2).max(4);
    let step = PI / k as f64;
    let rr = r / (step / 2.0).cos();
    let t0 = dy.atan2(dx) - PI / 2.0; // right normal (positive orientation walks b's cap from -n to +n)
    let mut out = Vec::with_capacity(2 * k + 4);
    for (c, base) in [(b, t0), (a, t0 + PI)] {
        out.push([c.0 + r * base.cos(), c.1 + r * base.sin()]);
        for i in 0..k {
            let t = base + (i as f64 + 0.5) * step;
            out.push([c.0 + rr * t.cos(), c.1 + rr * t.sin()]);
        }
        let e = base + PI;
        out.push([c.0 + r * e.cos(), c.1 + r * e.sin()]);
    }
    oriented(out, true)
}

/// rectangle of width w along a-b (thermal spoke), positive orientation
fn bar(a: P, b: P, w: f64) -> Ring {
    let (dx, dy) = (b.0 - a.0, b.1 - a.1);
    let l = (dx * dx + dy * dy).sqrt().max(1e-12);
    let (nx, ny) = (-dy / l * w / 2.0, dx / l * w / 2.0);
    oriented(vec![[a.0 + nx, a.1 + ny], [b.0 + nx, b.1 + ny], [b.0 - nx, b.1 - ny], [a.0 - nx, a.1 - ny]], true)
}

/// A convex polygon dilated by r as one ring (circumscribed corner arcs), None when it is not convex.
fn offset_convex(v: &[P], r: f64) -> Option<Ring> {
    let mut ring: Ring = vec![];
    for p in v {
        if ring.last().map(|q: &Pt| (q[0] - p.0).abs() + (q[1] - p.1).abs() > 1e-9).unwrap_or(true) {
            ring.push([p.0, p.1]);
        }
    }
    while ring.len() > 1 && (ring[0][0] - ring[ring.len() - 1][0]).abs() + (ring[0][1] - ring[ring.len() - 1][1]).abs() <= 1e-9 {
        ring.pop();
    }
    let n = ring.len();
    if n < 3 {
        return None;
    }
    let ring = oriented(ring, true);
    let cross = |i: usize| {
        let (a, b, c) = (ring[(i + n - 1) % n], ring[i], ring[(i + 1) % n]);
        (b[0] - a[0]) * (c[1] - b[1]) - (b[1] - a[1]) * (c[0] - b[0])
    };
    if (0..n).any(|i| cross(i) < -1e-12) {
        return None;
    }
    let normal = |a: Pt, b: Pt| {
        let (dx, dy) = (b[0] - a[0], b[1] - a[1]);
        dy.atan2(dx) - PI / 2.0
    };
    let full = nseg(r) as f64;
    let mut out = Vec::with_capacity(n * 2 + nseg(r) + 4);
    for i in 0..n {
        let (a, b, c) = (ring[(i + n - 1) % n], ring[i], ring[(i + 1) % n]);
        let a0 = normal(a, b);
        let mut sw = normal(b, c) - a0;
        while sw < 0.0 {
            sw += 2.0 * PI;
        }
        while sw >= 2.0 * PI {
            sw -= 2.0 * PI;
        }
        out.push([b[0] + r * a0.cos(), b[1] + r * a0.sin()]);
        let k = (sw / (2.0 * PI / full)).ceil() as usize;
        if k > 0 {
            let step = sw / k as f64;
            let rr = r / (step / 2.0).cos();
            for j in 0..k {
                let t = a0 + (j as f64 + 0.5) * step;
                out.push([b[0] + rr * t.cos(), b[1] + rr * t.sin()]);
            }
            let t = a0 + sw;
            out.push([b[0] + r * t.cos(), b[1] + r * t.sin()]);
        }
    }
    Some(out)
}

/// Rings (NonZero union semantics: outers positive, holes negative) of `shape` dilated by `r`.
fn dilated(shape: &Shape, r: f64, out: &mut Vec<Ring>) {
    if let (Shape::Poly(o, holes), true) = (shape, r > 0.0) {
        if holes.is_empty() {
            if let Some(ring) = offset_convex(o, r) {
                out.push(ring);
                return;
            }
        }
    }
    match shape {
        Shape::Point(p) => {
            if r > 0.0 {
                out.push(circle(*p, r));
            }
        }
        Shape::Line(v) => {
            if r > 0.0 {
                for w in v.windows(2) {
                    out.push(capsule(w[0], w[1], r));
                }
                if v.len() == 1 {
                    out.push(circle(v[0], r));
                }
            }
        }
        Shape::Poly(o, holes) => {
            if o.len() < 3 {
                return;
            }
            out.push(oriented(ring_of(o), true));
            for h in holes.iter().filter(|h| h.len() >= 3) {
                out.push(oriented(ring_of(h), false));
            }
            if r > 0.0 {
                for ring in std::iter::once(o).chain(holes.iter()) {
                    let n = ring.len();
                    for i in 0..n {
                        out.push(capsule(ring[i], ring[(i + 1) % n], r));
                    }
                }
            }
        }
    }
}

/// `dilated` for an obstacle item: a piece of a split big polygon (`obstacles::is_piece`) is dilated as one
/// outline offset (round joins) instead of its ring plus a capsule per edge: the pieces of a 44 000-vertex graphic
/// would give 44 000 overlapping capsules (1.6 M points) to one boolean op. Other items: `dilated`, unchanged.
fn dilated_item(it: &Item, r: f64, out: &mut Vec<Ring>) {
    match (&it.shape, crate::obstacles::is_piece(it) && r > 0.0) {
        (Shape::Poly(o, holes), true) if o.len() >= 3 && !(holes.is_empty() && offset_convex(o, r).is_some()) => {
            let mut sh = vec![ring_of(o)];
            sh.extend(holes.iter().filter(|h| h.len() >= 3).map(|h| ring_of(h)));
            out.extend(flat(&offset(&vec![sh], r)));
        }
        _ => dilated(&it.shape, r, out),
    }
}

/// shapes -> rings with outers positive and holes negative (safe to mix with `dilated` rings under NonZero)
fn flat(s: &Shapes) -> Vec<Ring> {
    let mut out = vec![];
    for sh in s {
        for (i, r) in sh.iter().enumerate() {
            if r.len() >= 3 {
                out.push(oriented(r.clone(), i == 0));
            }
        }
    }
    out
}

fn clean(s: Shapes) -> Shapes {
    s.into_iter()
        .filter_map(|sh| {
            let mut it = sh.into_iter();
            let outer = it.next()?;
            if outer.len() < 3 || signed_area(&outer).abs() < MIN_AREA {
                return None;
            }
            let mut v = vec![outer];
            v.extend(it.filter(|h| h.len() >= 3 && signed_area(h).abs() >= MIN_AREA * 1e-3));
            Some(v)
        })
        .collect()
}

fn op(subj: &[Ring], clip: &[Ring], rule: OverlayRule) -> Shapes {
    if subj.is_empty() && clip.is_empty() {
        return vec![];
    }
    let subj: Vec<Ring> = subj.to_vec();
    let clip: Vec<Ring> = clip.to_vec();
    clean(FloatOverlay::with_subj_and_clip(&subj, &clip).overlay(rule, FillRule::NonZero))
}

/// shapes offset by d (positive grows, negative shrinks) with round joins
fn offset(s: &Shapes, d: f64) -> Shapes {
    if s.is_empty() || d == 0.0 {
        return s.clone();
    }
    let r = d.abs();
    let step = if r > ARC_TOL { 2.0 * (1.0 - ARC_TOL / r).clamp(-1.0, 1.0).acos() } else { PI / 4.0 };
    // round joins (KiCad inflates with round corners); bevel joins are 35 % faster but agreed with KiCad on fewer
    // train cases (A/B on 36 flow outputs: within 2 connections 34 vs 35, exact 22 vs 27)
    let style = OutlineStyle::new(d).line_join(LineJoin::Round(step.clamp(0.02, PI / 4.0)));
    // rings normalised (outer positive, holes negative) and regrouped by i_overlay itself
    let u = union(&flat(s));
    clean(u.outline(&style))
}

fn union(rings: &[Ring]) -> Shapes {
    if rings.is_empty() {
        return vec![];
    }
    op(rings, &[], OverlayRule::Subject)
}

fn diff(subj: &[Ring], clip: &[Ring]) -> Shapes {
    if subj.is_empty() {
        return vec![];
    }
    if clip.is_empty() {
        return union(subj);
    }
    op(subj, clip, OverlayRule::Difference)
}

fn inter(subj: &[Ring], clip: &[Ring]) -> Shapes {
    if subj.is_empty() || clip.is_empty() {
        return vec![];
    }
    op(subj, clip, OverlayRule::Intersect)
}


fn polyh_of(sh: &[Ring]) -> PolyH {
    let pts = |r: &Ring| r.iter().map(|p| (p[0], p[1])).collect::<Vec<P>>();
    PolyH { outer: pts(&sh[0]), holes: sh[1..].iter().map(pts).collect() }
}

fn rings_of_polyh(p: &PolyH, out: &mut Vec<Ring>) {
    if p.outer.len() >= 3 {
        out.push(oriented(ring_of(&p.outer), true));
        for h in p.holes.iter().filter(|h| h.len() >= 3) {
            out.push(oriented(ring_of(h), false));
        }
    }
}

fn shapes_of_polyhs(ps: &[PolyH]) -> Shapes {
    ps.iter()
        .filter(|p| p.outer.len() >= 3)
        .map(|p| std::iter::once(ring_of(&p.outer)).chain(p.holes.iter().filter(|h| h.len() >= 3).map(|h| ring_of(h))).collect())
        .collect()
}

fn in_ring(p: P, r: &[Pt]) -> bool {
    let n = r.len();
    let mut inside = false;
    for i in 0..n {
        let (a, b) = (r[i], r[(i + 1) % n]);
        if (a[1] > p.1) != (b[1] > p.1) && p.0 < (b[0] - a[0]) * (p.1 - a[1]) / (b[1] - a[1] + 1e-300) + a[0] {
            inside = !inside;
        }
    }
    inside
}

fn in_shape(p: P, sh: &[Ring]) -> bool {
    !sh.is_empty() && in_ring(p, &sh[0]) && !sh[1..].iter().any(|h| in_ring(p, h))
}

fn shape_area(sh: &[Ring]) -> f64 {
    sh.first().map(|o| signed_area(o).abs()).unwrap_or(0.0) - sh.iter().skip(1).map(|h| signed_area(h).abs()).sum::<f64>()
}

/// Area (mm^2) of a set of fill polygons (outer minus holes).
pub fn area(ps: &[PolyH]) -> f64 {
    shapes_of_polyhs(ps).iter().map(|s| shape_area(s)).sum()
}

/// Area of the symmetric difference of two fill polygon sets (mm^2).
pub fn xor_area(a: &[PolyH], b: &[PolyH]) -> f64 {
    let mut ra = vec![];
    let mut rb = vec![];
    for p in a {
        rings_of_polyh(p, &mut ra);
    }
    for p in b {
        rings_of_polyh(p, &mut rb);
    }
    if ra.is_empty() && rb.is_empty() {
        return 0.0;
    }
    op(&ra, &rb, OverlayRule::Xor).iter().map(|s| shape_area(s)).sum()
}

/// Pieces of `a` not covered by `b`: (area, bbox), largest first (diagnostics).
pub fn diff_pieces(a: &[PolyH], b: &[PolyH]) -> Vec<(f64, BBox)> {
    let mut ra = vec![];
    let mut rb = vec![];
    for p in a {
        rings_of_polyh(p, &mut ra);
    }
    for p in b {
        rings_of_polyh(p, &mut rb);
    }
    let mut v: Vec<(f64, BBox)> = diff(&ra, &rb).iter().map(|s| (shape_area(s), bb_of_rings(&s[..1]))).collect();
    v.sort_by(|x, y| y.0.partial_cmp(&x.0).unwrap());
    v
}

type BBox = (f64, f64, f64, f64);

fn bb_of_rings(rs: &[Ring]) -> BBox {
    let mut b = (f64::INFINITY, f64::INFINITY, f64::NEG_INFINITY, f64::NEG_INFINITY);
    for r in rs {
        for p in r {
            b = (b.0.min(p[0]), b.1.min(p[1]), b.2.max(p[0]), b.3.max(p[1]));
        }
    }
    b
}

fn bb_meet(a: BBox, b: BBox, m: f64) -> bool {
    a.0 - m <= b.2 && b.0 - m <= a.2 && a.1 - m <= b.3 && b.1 - m <= a.3
}

fn item_bb(it: &Item) -> BBox {
    let (x0, y0, x1, y1) = it.shape.bbox();
    (x0 - it.r, y0 - it.r, x1 + it.r, y1 + it.r)
}

// ------------------------------------------------------------------------------------------- zone settings
fn min_width(z: &Zone) -> f64 {
    z.min_thickness.filter(|w| *w >= 0.0).unwrap_or(DEFAULT_MIN_WIDTH)
}

/// effective pad connection of a pad to zone z: 0 none, 1 thermal, 2 solid
fn pad_conn(z: &Zone, p: &crate::model::Pad) -> i64 {
    let c = match p.zone_conn {
        Some(c) if c >= 0 => c,
        _ => z.pad_connection.unwrap_or(1),
    };
    match c {
        3 => {
            if p.drill > 0.0 {
                1
            } else {
                2
            }
        }
        c @ 0..=2 => c,
        _ => 1,
    }
}

/// Thermal spokes of a same-net thermal pad: (pad centre, spoke end) pairs. Like KiCad's `buildThermalSpokes`: four
/// spokes at the pad orientation + spoke angle, each from the pad centre to the edge of the thermal relief (the
/// pad's extent along the spoke + gap + a small epsilon); the end is the liveness test point (in the fill or not).
fn spokes_of(z: &Zone, fp: &crate::model::Footprint, p: &crate::model::Pad, layers: &[String], li: usize) -> Vec<(P, P)> {
    let (Some(tw), Some(tg)) = (z.thermal_width, z.thermal_gap) else { return vec![] };
    if tw <= 0.0 {
        return vec![];
    }
    let items: Vec<Item> = pad_items(fp, p, layers).into_iter().filter(|it| it.layer == Some(li) && it.kind == Kind::Pad).collect();
    let c = (p.x, p.y);
    let ang = p.spoke_angle.unwrap_or(90.0);
    (0..4)
        .map(|k| {
            let a = (p.rot + ang + 90.0 * k as f64).to_radians();
            let d = (a.cos(), -a.sin());
            // support of the pad copper in direction d (from the pad centre)
            let mut sup: f64 = 0.0;
            for it in &items {
                let pts: Vec<P> = match &it.shape {
                    Shape::Point(q) => vec![*q],
                    Shape::Line(v) | Shape::Poly(v, _) => v.clone(),
                };
                for q in pts {
                    sup = sup.max((q.0 - c.0) * d.0 + (q.1 - c.1) * d.1 + it.r);
                }
            }
            if items.is_empty() {
                sup = p.w.max(p.h) / 2.0;
            }
            let len = sup + tg + ARC_TOL;
            (c, (c.0 + len * d.0, c.1 + len * d.1))
        })
        .collect()
}

/// Everything the refill reads from a board, built once.
struct Ctx2<'a> {
    m: &'a Model,
    rules: &'a Rules,
    obs: Obstacles,
    /// item bounding boxes (with r)
    bbs: Vec<BBox>,
    /// per layer index: item indices on that layer (copper, not spokes / zone fills of non-teardrops)
    per_layer: Vec<Vec<usize>>,
    holes: Vec<usize>,
    board: Vec<Ring>,
}

impl<'a> Ctx2<'a> {
    fn new(m: &'a Model, rules: &'a Rules) -> Ctx2<'a> {
        let mut obs = Obstacles::new(m, rules, &|_| false, true);
        // pads as KiCad's filler sees them: a non-plated hole without copper around it is a hole only (hole
        // clearance), not copper of no net (which would take the zone clearance)
        let layers = obs.layers.clone();
        let mut items: Vec<Item> = obs.items.drain(..).filter(|it| it.kind != Kind::Pad && !(it.kind == Kind::Hole && it.refd != "" && it.tag.is_some() && it.refd != "newvia")).collect();
        for fp in &m.footprints {
            for p in &fp.pads {
                let npth_bare = p.drill > 0.0 && p.net.is_empty() && (p.kind == "npth" || p.kind == "np_thru_hole") && p.w.max(p.h) <= p.drill.max(p.drill_y) + 1e-6;
                items.extend(pad_items(fp, p, &layers).into_iter().filter(|it| !(npth_bare && it.kind == Kind::Pad)));
            }
        }
        obs.items = items;
        let bbs: Vec<BBox> = obs.items.iter().map(item_bb).collect();
        let mut per_layer = vec![vec![]; obs.layers.len()];
        let mut holes = vec![];
        for (i, it) in obs.items.iter().enumerate() {
            if it.refd == "spoke" {
                continue;
            }
            match (it.kind, it.layer) {
                (Kind::Hole, _) => holes.push(i),
                (_, Some(l)) => per_layer[l].push(i),
                _ => {}
            }
        }
        let mut board = vec![];
        for o in &m.outline {
            rings_of_polyh(o, &mut board);
        }
        Ctx2 { m, rules, obs, bbs, per_layer, holes, board }
    }

    /// clearance between zone z and foreign item it: the item's own override (pads / footprints: KiCad lets it
    /// win over the zone's clearance, also when smaller), else the larger of the net-class and zone clearances
    fn clr(&self, z: &Zone, it: &Item) -> f64 {
        match it.clr {
            Some(c) if c > 0.0 && it.kind == Kind::Pad => c,
            _ => self.rules.clr(&z.net, &it.net).max(z.clearance.unwrap_or(0.0)).max(it.clr.unwrap_or(0.0)),
        }
    }

    /// Knock-out rings of zone z on layer li within `win` (bbox), every one dilated by `extra` on top of its own
    /// clearance. `fills`: current fills of the other zones (higher priority ones are knocked out).
    fn knockouts(&self, zi: usize, li: usize, win: BBox, extra: f64, fills: &[BTreeMap<String, Vec<PolyH>>], out: &mut Vec<Ring>, out_th: &mut Vec<Ring>) {
        let m = self.m;
        let z = &m.zones[zi];
        let lname = &self.obs.layers[li];
        let reach = self.obs.max_clr + extra + 0.01;
        for &i in &self.per_layer[li] {
            if !bb_meet(self.bbs[i], win, reach) {
                continue;
            }
            let it = &self.obs.items[i];
            if same_copper(it, &z.net) {
                continue; // same-net pads: below
            }
            let c = self.clr(z, it);
            dilated_item(it, it.r + c + extra, out);
        }
        for &i in &self.holes {
            let it = &self.obs.items[i];
            if (!z.net.is_empty() && it.net == z.net) || !bb_meet(self.bbs[i], win, reach) {
                continue;
            }
            let c = self.rules.hole_clearance.max(it.clr.unwrap_or(0.0));
            dilated(&it.shape, it.r + c + extra, out);
        }
        // same-net pads: thermal gap or clearance (connection none)
        if !z.net.is_empty() {
            for fp in &m.footprints {
                if !bb_meet((fp.bbox[0], fp.bbox[1], fp.bbox[2], fp.bbox[3]), win, reach + 5.0) && fp.bbox != [0.0; 4] {
                    continue;
                }
                for p in fp.pads.iter().filter(|p| p.net == z.net && p.layers.iter().any(|l| l == lname)) {
                    let g = match pad_conn(z, p) {
                        0 => self.rules.clr(&z.net, &z.net).max(z.clearance.unwrap_or(0.0)),
                        1 => z.thermal_gap.unwrap_or(0.5),
                        _ => continue,
                    };
                    for it in pad_items(fp, p, &self.obs.layers).iter().filter(|it| it.layer == Some(li)) {
                        if bb_meet(item_bb(it), win, reach) {
                            dilated(&it.shape, it.r + g + extra, out_th);
                        }
                    }
                }
            }
        }
        // higher-priority zones of other nets on this layer: their (current) fill + clearance
        for (zj, z2) in m.zones.iter().enumerate() {
            if zj == zi || z2.teardrop || z2.priority <= z.priority {
                continue;
            }
            let Some(ps) = fills[zj].get(lname) else { continue };
            // a higher-priority zone of the same net owns its area (knocked out without clearance)
            let same = !z.net.is_empty() && z2.net == z.net;
            let c = if same { 0.0 } else { self.rules.clr(&z.net, &z2.net).max(z.clearance.unwrap_or(0.0)).max(z2.clearance.unwrap_or(0.0)) };
            let near: Vec<PolyH> = ps.iter().filter(|p| bb_meet(poly_bb(p), win, reach)).cloned().collect();
            if !near.is_empty() {
                let sh = shapes_of_polyhs(&near);
                out.extend(flat(&if c + extra > 0.0 { offset(&sh, c + extra) } else { union(&flat(&sh)) }));
            }
        }
        // keep-outs (rule areas without zones)
        for ra in m.rule_areas.iter().filter(|ra| ra.no_zones && (ra.layers.is_empty() || ra.layers.iter().any(|l| l == lname))) {
            for o in &ra.outline {
                dilated(&Shape::Poly(o.outer.clone(), o.holes.clone()), extra, out);
            }
        }
    }

    /// board edge knock-out within win (capsules along the outline, copper-to-edge clearance + extra)
    fn edge_rings(&self, win: BBox, extra: f64, out: &mut Vec<Ring>) {
        let r = self.rules.copper_edge + extra;
        if r <= 0.0 {
            return;
        }
        for ring in &self.board {
            let n = ring.len();
            for i in 0..n {
                let (a, b) = (ring[i], ring[(i + 1) % n]);
                let bb = (a[0].min(b[0]), a[1].min(b[1]), a[0].max(b[0]), a[1].max(b[1]));
                if bb_meet(bb, win, r) {
                    out.push(capsule((a[0], a[1]), (b[0], b[1]), r));
                }
            }
        }
    }

    /// The fill area of zone zi on layer li before thermal spokes and islands, restricted to `clip` (rings,
    /// None = everywhere): `((outline ∩ board ∩ clip) ⊖ h − K ⊕ h) ⊕ h`.
    fn body(&self, zi: usize, li: usize, clip: Option<&[Ring]>, fills: &[BTreeMap<String, Vec<PolyH>>]) -> (Shapes, Vec<Ring>) {
        let z = &self.m.zones[zi];
        let h = (min_width(z) / 2.0 - 1e-4).max(0.0);
        let mut outline = vec![];
        for o in &z.outline {
            rings_of_polyh(o, &mut outline);
        }
        if outline.is_empty() {
            return (vec![], vec![]);
        }
        let mut base = if self.board.is_empty() { union(&outline) } else { inter(&outline, &self.board) };
        if let Some(c) = clip {
            base = inter(&flat(&base), c);
        }
        if base.is_empty() {
            return (vec![], vec![]);
        }
        let win = bb_of_rings(&flat(&base));
        let mut k = vec![];
        self.edge_rings(win, 0.0, &mut k);
        let mut th = vec![];
        self.knockouts(zi, li, win, 0.0, fills, &mut k, &mut th);
        let n = k.len();
        k.extend(th);
        let f = diff(&flat(&base), &k);
        k.truncate(n);
        let _ = h;
        (f, k)
    }

    /// KiCad's order after the knock-outs: thermal spokes whose end lies in the fill are added, the clearance
    /// holes `clear` are subtracted again (a spoke squeezed between foreign copper is cut), then the open by the
    /// minimum width (which also drops spokes cut thinner than it), then the drills of thermal through-hole pads.
    fn with_spokes(&self, zi: usize, li: usize, f: Shapes, clear: &[Ring]) -> Shapes {
        let m = self.m;
        let z = &m.zones[zi];
        let lname = &self.obs.layers[li];
        let h = (min_width(z) / 2.0 - 1e-4).max(0.0);
        let mut add = vec![];
        let mut drills = vec![];
        if !z.net.is_empty() {
            for fp in &m.footprints {
                for p in fp.pads.iter().filter(|p| p.net == z.net && p.layers.iter().any(|l| l == lname) && pad_conn(z, p) == 1) {
                    let mut live = 0;
                    for (a, e) in spokes_of(z, fp, p, &self.obs.layers, li) {
                        if f.iter().any(|s| in_shape(e, s)) {
                            live += 1;
                            // the bar reaches h into the fill, so that the open keeps it attached
                            let l = crate::geom::dist(a, e).max(1e-9);
                            let e2 = (e.0 + (e.0 - a.0) / l * h, e.1 + (e.1 - a.1) / l * h);
                            // KiCad: a spoke is never wider than the pad (then the open may remove it)
                            let tw = z.thermal_width.unwrap_or(0.0).min(p.w.min(p.h));
                            add.push(bar(a, e2, tw));
                        }
                    }
                    if live > 0 && p.drill > 0.0 {
                        drills.push(circle((p.x, p.y), p.drill.max(p.drill_y) / 2.0));
                    }
                }
            }
        }
        let mut shapes = f;
        if !add.is_empty() {
            let add = if clear.is_empty() { add } else { flat(&diff(&add, clear)) };
            let mut rs = flat(&shapes);
            rs.extend(add);
            shapes = union(&rs);
        }
        shapes = open(&shapes, h);
        if !drills.is_empty() && !shapes.is_empty() {
            shapes = diff(&flat(&shapes), &drills);
        }
        shapes
    }

    /// Island removal of the fill pieces of zone zi on layer li (per the zone's island mode).
    fn finish(&self, zi: usize, li: usize, shapes: Shapes) -> Vec<PolyH> {
        let m = self.m;
        let z = &m.zones[zi];
        let lname = &self.obs.layers[li];
        let mut joins: Vec<P> = vec![];
        let mut pad_rings: Vec<Ring> = vec![];
        if !z.net.is_empty() {
            for fp in &m.footprints {
                for p in fp.pads.iter().filter(|p| p.net == z.net && p.layers.iter().any(|l| l == lname)) {
                    for it in pad_items(fp, p, &self.obs.layers).iter().filter(|it| it.layer == Some(li)) {
                        joins.push(it.shape.centroid());
                        // island test by overlap (KiCad's connectivity collides shapes): the pad's outline
                        let mut r = vec![];
                        dilated(&it.shape, it.r + 1e-6, &mut r);
                        if let Some(r0) = r.into_iter().next() {
                            pad_rings.push(r0);
                        }
                    }
                }
            }
            for t in m.tracks.iter().filter(|t| t.net == z.net && &t.layer == lname) {
                joins.push(t.a);
                joins.push(t.b);
            }
            for v in m.vias.iter().filter(|v| v.net == z.net) {
                if via_layers(&self.obs.layers, &v.top, &v.bot).contains(&li) {
                    joins.push((v.x, v.y));
                }
            }
        }
        let mode = z.island_mode.unwrap_or(0);
        let min_a = z.island_area.unwrap_or(0.0);
        // pieces touched by a join point (inside, ray-cast parity per piece) or crossed by a pad outline
        let mut con = vec![false; shapes.len()];
        if !shapes.is_empty() && (!joins.is_empty() || !pad_rings.is_empty()) {
            let mut v = vec![];
            for (pi, sh) in shapes.iter().enumerate() {
                for ring in sh {
                    let n = ring.len();
                    for k in 0..n {
                        let (a, b) = (ring[k], ring[(k + 1) % n]);
                        v.push(GeomWithData::new(Rectangle::from_corners([a[0].min(b[0]), a[1].min(b[1])], [a[0].max(b[0]), a[1].max(b[1])]), (pi, a, b)));
                    }
                }
            }
            let tree = RTree::bulk_load(v);
            let inside = |p: P, con: &mut Vec<bool>| {
                let mut par: BTreeMap<usize, bool> = BTreeMap::new();
                for e in tree.locate_in_envelope_intersecting(&AABB::from_corners([p.0, p.1], [f64::MAX, p.1])) {
                    let (pi, a, b) = e.data;
                    if (a[1] > p.1) != (b[1] > p.1) && p.0 < (b[0] - a[0]) * (p.1 - a[1]) / (b[1] - a[1] + 1e-300) + a[0] {
                        let x = par.entry(pi).or_insert(false);
                        *x = !*x;
                    }
                }
                for (pi, odd) in par {
                    if odd {
                        con[pi] = true;
                    }
                }
            };
            for &p in &joins {
                inside(p, &mut con);
            }
            for r in &pad_rings {
                let pb = bb_of_rings(std::slice::from_ref(r));
                let pad = Shape::Poly(r.iter().map(|q| (q[0], q[1])).collect(), vec![]);
                for e in tree.locate_in_envelope_intersecting(&AABB::from_corners([pb.0, pb.1], [pb.2, pb.3])) {
                    let (pi, a, b) = e.data;
                    if !con[pi] && pad.distance(&Shape::seg((a[0], a[1]), (b[0], b[1]))) <= 1e-9 {
                        con[pi] = true;
                    }
                }
            }
        }
        // KiCad keeps the fill of a zone layer that connects to nothing at all (e.g. a plane of a ripped board)
        let any = con.iter().any(|c| *c);
        let keep = |i: usize| -> bool { z.net.is_empty() || mode == 1 || !any || con[i] || (mode == 2 && shape_area(&shapes[i]) >= min_a) };
        (0..shapes.len()).filter(|&i| keep(i)).map(|i| polyh_of(&shapes[i])).collect()
    }
}

/// zones in fill order: descending priority, then model order
fn fill_order(m: &Model) -> Vec<usize> {
    let mut v: Vec<usize> = (0..m.zones.len()).filter(|&i| !m.zones[i].teardrop).collect();
    v.sort_by(|&a, &b| m.zones[b].priority.cmp(&m.zones[a].priority).then(a.cmp(&b)));
    v
}

/// Refilled fills of every zone (index-aligned with `m.zones`; teardrops keep their stored fill).
#[derive(Clone, Debug, Default)]
pub struct Fills {
    pub zones: Vec<BTreeMap<String, Vec<PolyH>>>,
    /// polygon vertices processed (a deterministic work measure)
    pub work: u64,
}

impl Fills {
    /// `m` with these fills.
    pub fn apply(&self, m: &Model) -> Model {
        let mut out = m.clone();
        for (z, f) in out.zones.iter_mut().zip(self.zones.iter()) {
            z.fills = f.clone();
        }
        out
    }
}

/// Full refill of every (non-teardrop) zone from scratch.
pub fn full(m: &Model, rules: &Rules) -> Fills {
    let c = Ctx2::new(m, rules);
    let mut fills: Vec<BTreeMap<String, Vec<PolyH>>> = m.zones.iter().map(|z| if z.teardrop { z.fills.clone() } else { BTreeMap::new() }).collect();
    let mut work = 0u64;
    for zi in fill_order(m) {
        let z = &m.zones[zi];
        for lname in &z.layers {
            let Some(li) = c.obs.layer_index(lname) else { continue };
            let (body, kc) = c.body(zi, li, None, &fills);
            let body = c.with_spokes(zi, li, body, &kc);
            work += body.iter().map(|s| s.iter().map(|r| r.len() as u64).sum::<u64>()).sum::<u64>();
            let f = c.finish(zi, li, body);
            fills[zi].insert(lname.clone(), f);
        }
    }
    Fills { zones: fills, work }
}

// ------------------------------------------------------------------------------------------- delta
/// R-tree over the edges of the stored fills of one layer (per zone index) for conflict tests.
struct EdgeTree {
    tree: RTree<GeomWithData<Rectangle<[f64; 2]>, (usize, P, P)>>,
}

impl EdgeTree {
    fn new(fills: &[(usize, &PolyH)]) -> EdgeTree {
        let mut v = vec![];
        for &(zi, p) in fills {
            for ring in std::iter::once(&p.outer).chain(p.holes.iter()) {
                let n = ring.len();
                for i in 0..n {
                    let (a, b) = (ring[i], ring[(i + 1) % n]);
                    v.push(GeomWithData::new(Rectangle::from_corners([a.0.min(b.0), a.1.min(b.1)], [a.0.max(b.0), a.1.max(b.1)]), (zi, a, b)));
                }
            }
        }
        EdgeTree { tree: RTree::bulk_load(v) }
    }

    /// is p inside the fill (even-odd over every ring in the tree: pieces of one zone layer do not overlap)
    fn contains(&self, p: P) -> bool {
        let env = AABB::from_corners([p.0, p.1], [f64::MAX, p.1]);
        let mut inside = false;
        for e in self.tree.locate_in_envelope_intersecting(&env) {
            let (_, a, b) = e.data;
            if (a.1 > p.1) != (b.1 > p.1) && p.0 < (b.0 - a.0) * (p.1 - a.1) / (b.1 - a.1 + 1e-300) + a.0 {
                inside = !inside;
            }
        }
        inside
    }

    /// zones with a fill edge closer than d to the item shape
    fn near(&self, s: &Shape, d: f64, out: &mut BTreeSet<usize>) {
        let (x0, y0, x1, y1) = s.bbox();
        let env = AABB::from_corners([x0 - d, y0 - d], [x1 + d, y1 + d]);
        for e in self.tree.locate_in_envelope_intersecting(&env) {
            let (zi, a, b) = e.data;
            if out.contains(&zi) {
                continue;
            }
            if s.distance(&Shape::seg(a, b)) < d {
                out.insert(zi);
            }
        }
    }
}

/// Delta refill. The stored fills of `base` (default: `m` itself) are trusted; `m`'s copper differs from the
/// copper they were filled with by new items (detected: foreign copper closer than its clearance to a stored fill)
/// and, with a base, by removed items. Fills of `m` are cut by the new copper (with clearance), opened by the
/// minimum width in windows around the cuts, regrown from a local full refill where copper was removed, and their
/// islands recomputed.
pub fn delta(m: &Model, rules: &Rules, base: Option<&Model>) -> Fills {
    delta_opts(m, rules, base, true)
}

/// `delta`; `open`: re-apply the minimum-width open around the cuts (else only cut and islands).
pub fn delta_opts(m: &Model, rules: &Rules, base: Option<&Model>, open_necks: bool) -> Fills {
    delta_memo(m, rules, base, open_necks, None)
}

/// Content key of a fill-polygon set (exact f64 bits).
fn hash_polys<H: std::hash::Hasher>(ps: &[PolyH], h: &mut H) {
    use std::hash::Hash;
    ps.len().hash(h);
    for p in ps {
        for r in std::iter::once(&p.outer).chain(p.holes.iter()) {
            r.len().hash(h);
            for q in r {
                q.0.to_bits().hash(h);
                q.1.to_bits().hash(h);
            }
        }
    }
}

fn hash_rings<H: std::hash::Hasher>(rs: &[Ring], h: &mut H) {
    use std::hash::Hash;
    rs.len().hash(h);
    for r in rs {
        r.len().hash(h);
        for q in r {
            q[0].to_bits().hash(h);
            q[1].to_bits().hash(h);
        }
    }
}

/// `delta_opts` with a memo (`IrCache::memo`, shared by the boards of one run): the edge tree of a stored fill
/// and the cut-and-open of a zone layer are pure functions of (stored fill, cut rings, cut boxes, minimum width),
/// and between nearly identical boards most zone layers see the same ones; those are reused, the rest computed.
/// Results are bit-identical with and without the memo (`delta_memo_is_exact`).
pub fn delta_memo(m: &Model, rules: &Rules, base: Option<&Model>, open_necks: bool, memo: Option<&crate::zoo::IrCache>) -> Fills {
    use std::hash::{Hash, Hasher};
    let c = Ctx2::new(m, rules);
    let mut fills: Vec<BTreeMap<String, Vec<PolyH>>> = match base {
        Some(b) => map_fills(m, b),
        None => m.zones.iter().map(|z| z.fills.clone()).collect(),
    };
    let nl = c.obs.layers.len();
    // removed copper (needs the base): regrow windows per layer
    let mut regrow: Vec<Vec<BBox>> = vec![vec![]; nl];
    if let Some(b) = base {
        for (li, bb) in removed_items(m, b, rules) {
            if li < nl {
                regrow[li].push(bb);
            } else {
                for r in regrow.iter_mut() {
                    r.push(bb);
                }
            }
        }
    }
    let mut work = 0u64;
    let mut grown: BTreeMap<(usize, usize), Vec<BBox>> = BTreeMap::new();
    for zi in fill_order(m) {
        let z = &m.zones[zi];
        if z.layers.is_empty() {
            continue;
        }
        let h = (min_width(z) / 2.0 - 1e-4).max(0.0);
        for lname in &z.layers {
            let Some(li) = c.obs.layer_index(lname) else { continue };
            let stored = fills[zi].get(lname).cloned().unwrap_or_default();
            // 1. foreign copper that violates the clearance to the stored fill (and higher-priority fills, which
            //    may have grown or moved in this refill: re-cut against their current fill)
            let skey = memo.map(|_| {
                let mut hs = std::collections::hash_map::DefaultHasher::new();
                zi.hash(&mut hs);
                hash_polys(&stored, &mut hs);
                format!("{}:{}", stored.len(), hs.finish())
            });
            let et_arc = match (memo, &skey) {
                (Some(mc), Some(k)) => mc.memo(&format!("edgetree {k}"), || EdgeTree::new(&stored.iter().map(|p| (zi, p)).collect::<Vec<_>>())),
                _ => std::sync::Arc::new(EdgeTree::new(&stored.iter().map(|p| (zi, p)).collect::<Vec<_>>())),
            };
            let et: &EdgeTree = &et_arc;
            let shapes0 = shapes_of_polyhs(&stored);
            let mut cut: Vec<Ring> = vec![];
            let mut cut_bb: Vec<BBox> = vec![];
            let probe = |it: &Item, r: f64, cut: &mut Vec<Ring>, cut_bb: &mut Vec<BBox>| {
                let s = &it.shape;
                let mut hit = BTreeSet::new();
                et.near(s, r - 1e-6, &mut hit);
                let inside = || {
                    let p = match s {
                        Shape::Point(p) => *p,
                        Shape::Line(v) | Shape::Poly(v, _) => v[0],
                    };
                    et.contains(p)
                };
                if !hit.is_empty() || inside() {
                    dilated_item(it, r, cut);
                    let (x0, y0, x1, y1) = s.bbox();
                    cut_bb.push((x0 - r, y0 - r, x1 + r, y1 + r));
                }
            };
            if !stored.is_empty() {
                let fb = bb_of_rings(&flat(&shapes0));
                for &i in &c.per_layer[li] {
                    let it = &c.obs.items[i];
                    if same_copper(it, &z.net) || !bb_meet(c.bbs[i], fb, c.obs.max_clr) {
                        continue;
                    }
                    probe(it, it.r + c.clr(z, it), &mut cut, &mut cut_bb);
                }
                for &i in &c.holes {
                    let it = &c.obs.items[i];
                    if (!z.net.is_empty() && it.net == z.net) || !bb_meet(c.bbs[i], fb, c.obs.max_clr) {
                        continue;
                    }
                    let cl = c.rules.hole_clearance.max(it.clr.unwrap_or(0.0));
                    probe(it, it.r + cl, &mut cut, &mut cut_bb);
                }
                for (zj, z2) in m.zones.iter().enumerate() {
                    if zj == zi || z2.teardrop || z2.priority <= z.priority || (!z.net.is_empty() && z2.net == z.net) {
                        continue;
                    }
                    // only a fill that regrew in this refill can newly conflict (cuts only shrink fills)
                    let Some(wins) = grown.get(&(zj, li)) else { continue };
                    let Some(ps) = fills[zj].get(lname) else { continue };
                    let cl = c.rules.clr(&z.net, &z2.net).max(z.clearance.unwrap_or(0.0)).max(z2.clearance.unwrap_or(0.0));
                    let near: Vec<PolyH> = ps.iter().filter(|p| wins.iter().any(|w| bb_meet(poly_bb(p), *w, cl))).cloned().collect();
                    if !near.is_empty() {
                        cut.extend(flat(&offset(&shapes_of_polyhs(&near), cl)));
                        cut_bb.extend(wins.iter().map(|w| grow_bb(*w, cl)));
                    }
                }
            }
            let grow: Vec<BBox> = regrow[li].iter().filter(|bb| z.outline.iter().any(|o| bb_meet(**bb, poly_bb(o), 0.0))).cloned().collect();
            if cut.is_empty() && grow.is_empty() {
                continue;
            }
            // 2. cut, then open in windows around the cuts (the stored fill elsewhere is already open)
            work += cut.iter().map(|r| r.len() as u64).sum::<u64>();
            let cut_open = || -> Shapes {
                let mut shapes = if cut.is_empty() { shapes0.clone() } else { diff(&flat(&shapes0), &cut) };
                if open_necks && h > 0.0 && !cut_bb.is_empty() && !shapes.is_empty() {
                // outer windows (opened region) merged first; the inner ones (where the result is used) are the
                // outer ones shrunk back, so that both are plain non-overlapping rectangles
                let outer = merge_boxes(cut_bb.iter().map(|b| grow_bb(*b, 2.0 * h + 2e-3)).collect());
                let wf: Vec<Ring> = outer.iter().map(|b| rect(grow_bb(*b, -(2.0 * h + 1e-3)))).filter(|r| signed_area(r) > 0.0).collect();
                let local = inter(&flat(&shapes), &outer.iter().map(|b| rect(*b)).collect::<Vec<_>>());
                let opened = open(&local, h);
                let keep_out = diff(&flat(&shapes), &wf);
                let keep_in = inter(&flat(&opened), &wf);
                let mut rs = flat(&keep_out);
                rs.extend(flat(&keep_in));
                shapes = union(&rs);
                }
                shapes
            };
            let mut shapes: Shapes = match (memo, &skey) {
                (Some(mc), Some(k)) => {
                    let mut hs = std::collections::hash_map::DefaultHasher::new();
                    hash_rings(&cut, &mut hs);
                    for b in &cut_bb {
                        [b.0, b.1, b.2, b.3].iter().for_each(|v| v.to_bits().hash(&mut hs));
                    }
                    h.to_bits().hash(&mut hs);
                    open_necks.hash(&mut hs);
                    (*mc.memo(&format!("cutopen {k} {} {}", cut.len(), hs.finish()), cut_open)).clone()
                }
                _ => cut_open(),
            };
            // 3. regrow where copper was removed: local full refill in the windows, added
            if !grow.is_empty() {
                let pad = 2.0 * h + c.obs.max_clr + 1e-3;
                let wins: Vec<Ring> = grow.iter().map(|b| rect(grow_bb(*b, pad))).collect();
                let wf = flat(&union(&wins));
                let wins2: Vec<Ring> = grow.iter().map(|b| rect(grow_bb(*b, 3.0 * pad))).collect();
                let (local, kc) = c.body(zi, li, Some(&flat(&union(&wins2))), &fills);
                let local = c.with_spokes(zi, li, local, &kc);
                let add = inter(&flat(&local), &wf);
                if !add.is_empty() {
                    let mut rs = flat(&shapes);
                    rs.extend(flat(&add));
                    shapes = union(&rs);
                }
            }
            if !grow.is_empty() {
                grown.insert((zi, li), grow.clone());
            }
            let f = c.finish(zi, li, shapes);
            fills[zi].insert(lname.clone(), f);
        }
    }
    Fills { zones: fills, work }
}

fn poly_bb(p: &PolyH) -> BBox {
    Shape::Line(p.outer.clone()).bbox()
}

/// Overlapping boxes merged into their bounding boxes, to a fixpoint (a superset of the union, few boxes).
fn merge_boxes(mut v: Vec<BBox>) -> Vec<BBox> {
    loop {
        let n = v.len();
        let tree = RTree::bulk_load(v.iter().enumerate().map(|(i, b)| GeomWithData::new(Rectangle::from_corners([b.0, b.1], [b.2, b.3]), i)).collect::<Vec<_>>());
        let mut d = crate::route::conn::Dsu::new(n);
        for (i, b) in v.iter().enumerate() {
            for e in tree.locate_in_envelope_intersecting(&AABB::from_corners([b.0, b.1], [b.2, b.3])) {
                d.union(i, e.data);
            }
        }
        let mut by: BTreeMap<usize, BBox> = BTreeMap::new();
        for (i, b) in v.iter().enumerate() {
            let r = d.find(i);
            let e = by.entry(r).or_insert(*b);
            *e = (e.0.min(b.0), e.1.min(b.1), e.2.max(b.2), e.3.max(b.3));
        }
        let w: Vec<BBox> = by.into_values().collect();
        if w.len() == n {
            return w;
        }
        v = w;
    }
}

fn grow_bb(b: BBox, d: f64) -> BBox {
    (b.0 - d, b.1 - d, b.2 + d, b.3 + d)
}

fn rect(b: BBox) -> Ring {
    vec![[b.0, b.1], [b.2, b.1], [b.2, b.3], [b.0, b.3]]
}

/// morphological open of s by a disk of radius h (KiCad: deflate, then inflate by half the minimum width)
fn open(s: &Shapes, h: f64) -> Shapes {
    if h <= 0.0 || s.is_empty() {
        return s.clone();
    }
    let e = offset(s, -h);
    if e.is_empty() {
        return e;
    }
    offset(&e, h)
}

/// stored fills of `base` mapped onto the zones of `m` (by net, layers, priority, name and outline)
fn map_fills(m: &Model, base: &Model) -> Vec<BTreeMap<String, Vec<PolyH>>> {
    let key = |z: &Zone| format!("{}|{:?}|{}|{}|{:?}", z.net, z.layers, z.priority, z.name, z.outline.first().and_then(|o| o.outer.first()).map(|p| ((p.0 * 1e4).round(), (p.1 * 1e4).round())));
    let mut by: BTreeMap<String, Vec<usize>> = BTreeMap::new();
    for (i, z) in base.zones.iter().enumerate() {
        by.entry(key(z)).or_default().push(i);
    }
    let mut used: BTreeMap<String, usize> = BTreeMap::new();
    m.zones
        .iter()
        .map(|z| {
            let k = key(z);
            let n = used.entry(k.clone()).or_insert(0);
            let r = by.get(&k).and_then(|v| v.get(*n)).map(|&i| base.zones[i].fills.clone()).unwrap_or_else(|| z.fills.clone());
            *n += 1;
            r
        })
        .collect()
}

/// Copper of `base` not in `m` (tracks, vias, pads by content): (layer index or usize::MAX = all layers, bbox).
fn removed_items(m: &Model, base: &Model, rules: &Rules) -> Vec<(usize, BBox)> {
    let k = |it: &Item| {
        let (x0, y0, x1, y1) = it.shape.bbox();
        let q = |v: f64| (v * 1e5).round() as i64;
        format!("{:?}|{}|{:?}|{}|{}|{}|{}|{}", it.kind, it.net, it.layer, q(x0), q(y0), q(x1), q(y1), q(it.r))
    };
    let om = Obstacles::new(m, rules, &|_| false, true);
    let ob = Obstacles::new(base, rules, &|_| false, true);
    let have: BTreeSet<String> = om.items.iter().filter(|it| it.refd != "spoke").map(k).collect();
    ob.items
        .iter()
        .filter(|it| it.refd != "spoke" && !have.contains(&k(it)))
        .map(|it| (it.layer.unwrap_or(usize::MAX), item_bb(it)))
        .collect()
}

// ------------------------------------------------------------------------------------------- IR
/// How fills are brought up to date before scoring (`score::FillMode`) or for a stage.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Default, serde::Serialize, serde::Deserialize, schemars::JsonSchema)]
#[serde(rename_all = "lowercase")]
pub enum Mode {
    /// the stored fills as they are (today's fast scorer)
    Stale,
    /// `delta` against the stored fills
    #[default]
    Delta,
    /// `full` refill from scratch
    Full,
    /// `delta` without the minimum-width open around the cuts (faster, misses necks thinner than the minimum)
    #[serde(rename = "delta-cut")]
    DeltaCut,
}

impl std::str::FromStr for Mode {
    type Err = anyhow::Error;
    fn from_str(s: &str) -> anyhow::Result<Mode> {
        Ok(match s {
            "stale" | "off" => Mode::Stale,
            "delta" | "on" => Mode::Delta,
            "delta-cut" => Mode::DeltaCut,
            "full" => Mode::Full,
            _ => anyhow::bail!("fill mode: stale | delta | full, not {s:?}"),
        })
    }
}

#[derive(Clone, Debug, Default, PartialEq)]
pub struct RefillParams {
    pub mode: Mode,
}

/// IR: the board with refilled zones (`ctx.ir::<Refill>(&b, &RefillParams { mode })`). `board` is `b` itself for
/// `Mode::Stale` or when nothing changed.
pub struct Refill {
    pub board: Board,
    pub work: u64,
}

/// `b` with its fills refilled by `mode` (pure function of the board and the rules).
pub fn refill_board(b: &Board, rules: &Rules, mode: Mode) -> Refill {
    refill_board_memo(b, rules, mode, None)
}

/// `refill_board`; `Delta` / `DeltaCut` reuse `memo` (`delta_memo`).
pub fn refill_board_memo(b: &Board, rules: &Rules, mode: Mode, memo: Option<&crate::zoo::IrCache>) -> Refill {
    let m = b.model();
    if m.zones.iter().all(|z| z.teardrop) {
        return Refill { board: b.clone(), work: 0 };
    }
    let f = match mode {
        Mode::Stale => return Refill { board: b.clone(), work: 0 },
        Mode::Delta => delta_memo(m, rules, None, true, memo),
        Mode::DeltaCut => delta_memo(m, rules, None, false, memo),
        Mode::Full => full(m, rules),
    };
    let changed = m.zones.iter().zip(f.zones.iter()).any(|(z, n)| z.fills != *n);
    if !changed {
        return Refill { board: b.clone(), work: f.work };
    }
    Refill { board: Board::new(f.apply(m)), work: f.work }
}

impl Ir for Refill {
    type Params = RefillParams;
    fn build(b: &Board, ctx: &Ctx, p: &RefillParams) -> Refill {
        let rules = ctx.rules(b);
        refill_board_memo(b, &rules, p.mode, Some(&ctx.ir))
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::model::{Footprint, Pad, Track};

    fn sq(x0: f64, y0: f64, x1: f64, y1: f64) -> PolyH {
        PolyH { outer: vec![(x0, y0), (x1, y0), (x1, y1), (x0, y1)], holes: vec![] }
    }

    /// 20 x 10 board, GND zone over all of it on F.Cu, two GND pads at the ends, one SIG pad pair in the middle
    fn board(track: bool) -> Model {
        let mut m = crate::obstacles::tests::syn_model();
        m.outline = vec![sq(0.0, 0.0, 20.0, 10.0)];
        m.outline_bbox = [0.0, 0.0, 20.0, 10.0];
        m.nets.insert("GND".into(), Default::default());
        m.nets.insert("SIG".into(), Default::default());
        let pad = |num: &str, net: &str, x: f64, y: f64| Pad { num: num.into(), net: net.into(), x, y, w: 1.0, h: 1.0, layers: vec!["F.Cu".into()], kind: "smd".into(), poly: Some(vec![(x - 0.5, y - 0.5), (x + 0.5, y - 0.5), (x + 0.5, y + 0.5), (x - 0.5, y + 0.5)]), zone_conn: Some(2), ..Default::default() };
        m.footprints = vec![Footprint { reference: "U1".into(), x: 10.0, y: 5.0, pads: vec![pad("1", "GND", 2.0, 5.0), pad("2", "GND", 18.0, 5.0), pad("3", "SIG", 10.0, 0.8), pad("4", "SIG", 10.0, 9.2)], ..Default::default() }];
        m.zones = vec![Zone { net: "GND".into(), layers: vec!["F.Cu".into()], outline: vec![sq(0.0, 0.0, 20.0, 10.0)], clearance: Some(0.2), thermal_gap: Some(0.3), thermal_width: Some(0.3), pad_connection: Some(1), min_thickness: Some(0.2), ..Default::default() }];
        m.tracks.clear();
        m.vias.clear();
        if track {
            m.tracks.push(Track { net: "SIG".into(), layer: "F.Cu".into(), a: (10.0, 0.8), b: (10.0, 9.2), w: 0.25, ..Default::default() });
        }
        let rules = Rules::new(&m, &Default::default());
        // stored fills = a full refill of the board without the track
        let mut m0 = m.clone();
        m0.tracks.clear();
        let f = full(&m0, &rules);
        m.zones[0].fills = f.zones[0].clone();
        m
    }

    /// The memo gives bit-identical fills, also when it was filled by a different (nearly identical) board.
    #[test]
    fn delta_memo_is_exact() {
        let m1 = board(true);
        let mut m2 = m1.clone();
        m2.tracks.push(Track { net: "SIG".into(), layer: "F.Cu".into(), a: (4.0, 2.0), b: (6.0, 2.0), w: 0.25, ..Default::default() });
        let rules = Rules::new(&m1, &Default::default());
        let memo = crate::zoo::IrCache::new();
        for m in [&m1, &m2, &m1, &m2] {
            let plain = delta(m, &rules, None);
            let memoed = delta_memo(m, &rules, None, true, Some(&memo));
            assert_eq!(plain.zones, memoed.zones);
        }
    }

    fn zone_unrouted(m: &Model) -> usize {
        let rules = Rules::new(m, &Default::default());
        let obs = Obstacles::new(m, &rules, &|_| false, true);
        crate::place::plane_nets(m, &obs).iter().map(|p| p.unrouted()).sum()
    }

    #[test]
    fn geometry_basics() {
        let c = circle((0.0, 0.0), 1.0);
        assert!(signed_area(&c) > PI && signed_area(&c) < PI * 1.05);
        let k = capsule((0.0, 0.0), (2.0, 0.0), 0.5);
        let a = signed_area(&k);
        assert!(a > 2.0 + PI * 0.25 && a < (2.0 + PI * 0.25) * 1.03, "{a}");
        let u = union(&[rect((0.0, 0.0, 2.0, 2.0)), rect((1.0, 1.0, 3.0, 3.0))]);
        assert_eq!(u.len(), 1);
        assert!((shape_area(&u[0]) - 7.0).abs() < 1e-6);
        let d = diff(&[rect((0.0, 0.0, 4.0, 2.0))], &[rect((1.9, -1.0, 2.1, 3.0))]);
        assert_eq!(d.len(), 2);
        // convex offset: square 2x2 dilated by 0.5 = 4 + 4*2*0.5 + pi*0.25
        let o = offset_convex(&[(0.0, 0.0), (2.0, 0.0), (2.0, 2.0), (0.0, 2.0)], 0.5).unwrap();
        let a = signed_area(&o);
        assert!(a > 8.0 + PI * 0.25 && a < 8.0 + PI * 0.25 * 1.03, "{a}");
        assert!(offset_convex(&[(0.0, 0.0), (2.0, 0.0), (1.0, 0.5), (2.0, 2.0), (0.0, 2.0)], 0.5).is_none());
        // open removes a neck narrower than 2h
        let neck = union(&[rect((0.0, 0.0, 2.0, 2.0)), rect((2.0, 0.9, 3.0, 1.1)), rect((3.0, 0.0, 5.0, 2.0))]);
        assert_eq!(open(&neck, 0.15).len(), 2);
        assert_eq!(open(&neck, 0.05).len(), 1);
    }

    #[test]
    fn full_refill_of_untouched_board_matches_stored() {
        let m = board(false);
        let rules = Rules::new(&m, &Default::default());
        let f = full(&m, &rules);
        let x = xor_area(&f.zones[0]["F.Cu"], &m.zones[0].fills["F.Cu"]);
        assert!(x < 1e-6, "{x}");
        assert_eq!(f.zones[0]["F.Cu"].len(), 1);
        assert_eq!(zone_unrouted(&m), 0);
    }

    #[test]
    fn new_track_splits_the_fill() {
        let m = board(true);
        let rules = Rules::new(&m, &Default::default());
        // stale fills: the scorer still sees one piece
        assert_eq!(zone_unrouted(&m), 0);
        for f in [full(&m, &rules), delta(&m, &rules, None)] {
            assert_eq!(f.zones[0]["F.Cu"].len(), 2, "split in two");
            assert_eq!(zone_unrouted(&f.apply(&m)), 1);
        }
        // delta against a base without the track: the same
        let mut base = m.clone();
        base.tracks.clear();
        let f = delta(&m, &rules, Some(&base));
        assert_eq!(zone_unrouted(&f.apply(&m)), 1);
        // and back: base with the track (fills split), m without it: the fill regrows
        let cut = full(&m, &rules).apply(&m);
        let mut m2 = cut.clone();
        m2.tracks.clear();
        let f = delta(&m2, &rules, Some(&cut));
        assert_eq!(zone_unrouted(&f.apply(&m2)), 0);
        assert!(xor_area(&f.zones[0]["F.Cu"], &board(false).zones[0].fills["F.Cu"]) < 0.05);
    }

    #[test]
    fn scorer_sees_the_split() {
        // the fast scorer: stale fills keep GND joined across the new track, delta / full split it
        let m = board(true);
        let rules = Rules::new(&m, &Default::default());
        let b = Board::new(m);
        use crate::zoo::score::{score, score_with, FillMode};
        assert_eq!(score(&b, &rules).zone_unrouted, 0);
        assert_eq!(score_with(&b, &rules, FillMode::Delta).zone_unrouted, 1);
        assert_eq!(score_with(&b, &rules, FillMode::Full).zone_unrouted, 1);
        // deterministic, also as an IR
        let ctx = Ctx::plain(0);
        let r1 = ctx.ir::<Refill>(&b, &RefillParams { mode: Mode::Delta });
        let r2 = refill_board(&b, &rules, Mode::Delta);
        assert_eq!(r1.board.hash(), r2.board.hash());
        assert_ne!(r1.board.hash(), b.hash());
        assert_eq!(refill_board(&b, &rules, Mode::Stale).board.hash(), b.hash());
    }

    #[test]
    fn islands_are_removed() {
        // a SIG pad in the corner cuts off a small piece of fill: no GND item in it, so it goes
        let mut m = board(false);
        m.footprints[0].pads[2].x = 0.6;
        m.footprints[0].pads[2].y = 0.6;
        m.footprints[0].pads[2].poly = Some(vec![(0.0, 1.0), (1.0, 0.0), (1.4, 0.4), (0.4, 1.4)]);
        let rules = Rules::new(&m, &Default::default());
        let f = full(&m, &rules);
        assert_eq!(f.zones[0]["F.Cu"].len(), 1);
    }
}
