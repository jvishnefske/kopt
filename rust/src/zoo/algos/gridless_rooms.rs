//! `gridless-rooms`: a shape-based (gridless) maze router in the style of Freerouting's expansion rooms.
//!
//! Free space is not a grid. For the net being routed (track width `w`, its clearances), every layer's free space
//! is the *configuration space* of the track centreline: the board minus every obstacle inflated by
//! `w / 2 + clearance` (exact obstacle model: pads, tracks, vias, holes with hole clearance, copper graphics, the
//! board edge with its copper-edge clearance, track keep-outs, and the new copper of the nets kept so far). It is
//! covered lazily by convex **rooms**: octagons with edges at 0 / 45 / 90 degrees (8 half-planes `u_k . p <= b_k`).
//!
//! * **Room growth.** The room at a seed point starts as a window (`window` x (w + clearance) around the seed,
//!   clipped to the board) and is cut by one half-plane per obstacle that the exact model reports in it
//!   (`Obstacles::copper_conflicts` of the room polygon; the board edge and keep-outs from their own lists): of the
//!   8 directions that separate the seed from the obstacle's inflated convex hull, the cut that keeps the largest
//!   room. Existing rooms of the same layer are cut away too (rooms do not overlap), so neighbouring rooms touch
//!   along shared lines.
//! * **Doors.** A room's neighbours are discovered when the search first expands it: points just outside each of
//!   its edges (sampled along the edge) are looked up in the existing rooms or grow a new room (forced to touch the
//!   edge). A door is a shared boundary segment of two rooms (anything longer than a sliver: in configuration space
//!   a point of free space is enough for the track). A **drill door** is a through via that passes `check_via` on
//!   all layers (and hole-to-hole against the net's own vias) at the entry point of a room or at the room's point
//!   nearest to the target; it leads to the room at that point on every other routing layer.
//! * **Search.** A* over doors: a node is (door, room entered) at the door's point closest to the previous point;
//!   cost = path length through those points + `via_cost` x (w + clearance) per via; heuristic = distance to the
//!   nearest target terminal (admissible). A goal is a target terminal inside an expanded room. The route is the
//!   polyline through the chosen points (every piece lies in one convex room: legal by construction), string-pulled
//!   (farthest visible point, exact `track_ok` probes), legalised to 45 degrees per segment (`geom::path45`) where
//!   both legs pass the exact check, then the whole net is checked (`check_new_copper` + earlier new copper).
//! * **Flow.** Nets with missing connections in the seeded `general::net_order`; each net grows a tree from its
//!   first copper component, joining the nearest remaining one each time (multi-source / multi-target search).
//!   Earlier nets' new copper is an obstacle (an incremental `Obstacles` of new copper, as in `line-probe`).
//!   A net the rooms cannot finish falls back at once to the grid maze (`greedy_lee::Maze`, all new copper
//!   rasterised as walls) on top of its gridless partial route, kept when it passes the exact check (so the nets
//!   after it see the result; measured better than a maze phase at the end: glasgow+w 154 -> 100 unrouted).
//!   Rip-up passes (transactional, as in `astar-ripup`): an incomplete net is searched again with the other nets'
//!   new copper ignored; the nets its route crosses (at most `max_rip`) are ripped, the net is placed, the ripped
//!   nets are re-routed, and the lot is kept only when more components are joined than before (else restored).
//!   Nets still incomplete (or not reached) get a last maze attempt.
//!
//! Departures from Freerouting: rooms are bounded by a window (so sparse areas get several big rooms rather than
//! one huge one, which keeps each room's obstacle query local); obstacles are bounded by the convex hull of their
//! base shape (a concave obstacle hides its concavity); door points are the closest points to the previous point
//! (no door-interval relaxation); drill doors are tried only at two points per room entry; no shove.
//!
//! Budget: one unit per A* node expansion and per door push, one per sample point of a door discovery, a room
//! creation costs 40 + 3 per room or edge segment and 8 + vertices / 2 per obstacle it is cut against, a via check 4 per layer, an exact probe 4; the
//! maze fallback one per node expansion (as `greedy-lee`). Deterministic: BTreeMaps, sorted queries, integer heap
//! keys with sequence tie-break.

use std::cmp::Reverse;
use std::collections::{BTreeMap, BTreeSet, BinaryHeap};

use rstar::{primitives::GeomWithData, primitives::Rectangle, RTree, AABB};

use crate::geom::{dist, path45, snap_pt, Shape, P};
use crate::obstacles::{check_new_copper, Item, Kind as ItemKind, NetRoute, NewVia, Obstacles, Routes, Seg, TOL};
use crate::route::grid::Grid;
use crate::route::{conn, general};
use crate::rules::Rules;
use crate::zoo::algos::greedy_lee::{realise, Maze};
use crate::zoo::ir::grid::GridParams;
use crate::zoo::ir::obstacles::ObsParams;
use crate::zoo::registry::Registry;
use crate::zoo::{derive, score, Board, Ctx, Kind, Stage};

pub struct GridlessRooms {
    pub name: String,
    /// half side of a room's initial window, in units of (w + clearance)
    pub window: f64,
    /// cost of a through via, in units of (w + clearance) of path length
    pub via_cost: f64,
    /// node expansions per search at most: `cap_base + cap_per_unit` x (distance / unit)
    pub cap_base: f64,
    pub cap_per_unit: f64,
    /// rip-up passes (0: none)
    pub rip_passes: usize,
    /// a rip-up transaction rips at most this many nets
    pub max_rip: usize,
    /// a net is ripped at most this many times
    pub max_ripped: u32,
    /// legalise any-angle segments to 45 degrees where both legs fit
    pub oct45: bool,
    /// grid maze fallback for nets the room search cannot finish
    pub fallback: bool,
    /// via cost in grid steps of the maze fallback (as greedy-lee)
    pub maze_via_cost: f64,
}

impl Default for GridlessRooms {
    fn default() -> Self {
        GridlessRooms {
            name: "gridless-rooms".into(),
            window: 16.0,
            via_cost: 20.0,
            cap_base: 5000.0,
            cap_per_unit: 60.0,
            rip_passes: 3,
            max_rip: 3,
            max_ripped: 3,
            oct45: true,
            fallback: true,
            maze_via_cost: 10.0,
        }
    }
}

#[cfg_attr(not(feature = "zoo-research"), allow(unused_variables))]
pub fn register(r: &mut Registry) {
    #[cfg(feature = "zoo-research")]
    r.algo(GridlessRooms::default(), "gridless shape-based maze router: lazy octagonal free-space rooms + doors, A* over doors with via drill doors, string-pulled; rip-up transactions; grid maze fallback");
}

// ------------------------------------------------------------------------------------------------ geometry

const S2: f64 = std::f64::consts::SQRT_2;
/// the 8 constraint normals (unnormalised): u_k . p <= b_k
const U: [(f64, f64); 8] = [(1.0, 0.0), (1.0, 1.0), (0.0, 1.0), (-1.0, 1.0), (-1.0, 0.0), (-1.0, -1.0), (0.0, -1.0), (1.0, -1.0)];
const NRM: [f64; 8] = [1.0, S2, 1.0, S2, 1.0, S2, 1.0, S2];
const BIG: f64 = 1e9;

fn dot(k: usize, p: P) -> f64 {
    U[k].0 * p.0 + U[k].1 * p.1
}

fn nm(p: P) -> (i64, i64) {
    ((p.0 * 1e6).round() as i64, (p.1 * 1e6).round() as i64)
}

/// Keep the part of convex CCW polygon `poly` with u_k . p <= c.
fn clip(poly: &[P], k: usize, c: f64) -> Vec<P> {
    let mut out = Vec::with_capacity(poly.len() + 1);
    let n = poly.len();
    for i in 0..n {
        let (a, b) = (poly[i], poly[(i + 1) % n]);
        let (da, db) = (dot(k, a) - c, dot(k, b) - c);
        if da <= 0.0 {
            out.push(a);
        }
        if (da < 0.0 && db > 0.0) || (da > 0.0 && db < 0.0) {
            let t = da / (da - db);
            out.push((a.0 + t * (b.0 - a.0), a.1 + t * (b.1 - a.1)));
        }
    }
    out.dedup_by(|x, y| (x.0 - y.0).abs() < 1e-12 && (x.1 - y.1).abs() < 1e-12);
    if out.len() > 1 && dist(out[0], *out.last().unwrap()) < 1e-12 {
        out.pop();
    }
    out
}

/// Polygon (CCW) of the octagon `b` (empty when degenerate).
fn oct_poly(b: &[f64; 8]) -> Vec<P> {
    let (x0, x1, y0, y1) = (-b[4], b[0], -b[6], b[2]);
    if !(x1 > x0 && y1 > y0) {
        return vec![];
    }
    let mut p = vec![(x0, y0), (x1, y0), (x1, y1), (x0, y1)];
    for k in [1, 3, 5, 7] {
        if b[k] < BIG / 2.0 {
            p = clip(&p, k, b[k]);
            if p.len() < 3 {
                return vec![];
            }
        }
    }
    p
}

fn area(p: &[P]) -> f64 {
    let n = p.len();
    let mut a = 0.0;
    for i in 0..n {
        let (q, r) = (p[i], p[(i + 1) % n]);
        a += q.0 * r.1 - r.0 * q.1;
    }
    0.5 * a
}

/// Tight bounds of a polygon in the 8 directions.
fn tight(p: &[P]) -> [f64; 8] {
    let mut b = [f64::NEG_INFINITY; 8];
    for v in p {
        for (k, bk) in b.iter_mut().enumerate() {
            *bk = bk.max(dot(k, *v));
        }
    }
    b
}

/// Direction index of the outward normal of CCW edge a -> b (None: not one of the 8).
fn edge_dir(a: P, b: P) -> Option<usize> {
    let (dx, dy) = (b.0 - a.0, b.1 - a.1);
    let l = (dx * dx + dy * dy).sqrt();
    if l < 1e-12 {
        return None;
    }
    let (nx, ny) = (dy / l, -dx / l);
    (0..8).find(|&k| (nx - U[k].0 / NRM[k]).abs() < 1e-6 && (ny - U[k].1 / NRM[k]).abs() < 1e-6)
}

/// Interiors of two octagons overlap (SAT over the 4 axes; touching is not overlapping).
fn overlap(a: &[f64; 8], c: &[f64; 8], tol: f64) -> bool {
    (0..4).all(|k| a[k].min(c[k]) - (-a[k + 4]).max(-c[k + 4]) > tol)
}

fn contains(b: &[f64; 8], p: P, tol: f64) -> bool {
    (0..8).all(|k| dot(k, p) <= b[k] + tol * NRM[k])
}

/// Closest point of convex polygon `poly` to `p` (p itself when inside).
fn closest_in(poly: &[P], b: &[f64; 8], p: P) -> P {
    if contains(b, p, 0.0) {
        return p;
    }
    let n = poly.len();
    let mut best = poly[0];
    let mut bd = f64::INFINITY;
    for i in 0..n {
        let q = proj_seg(p, poly[i], poly[(i + 1) % n]);
        let d = dist(p, q);
        if d < bd {
            bd = d;
            best = q;
        }
    }
    best
}

fn proj_seg(p: P, a: P, b: P) -> P {
    let (dx, dy) = (b.0 - a.0, b.1 - a.1);
    let l2 = dx * dx + dy * dy;
    if l2 < 1e-24 {
        return a;
    }
    let t = (((p.0 - a.0) * dx + (p.1 - a.1) * dy) / l2).clamp(0.0, 1.0);
    (a.0 + t * dx, a.1 + t * dy)
}

fn shape_pts(s: &Shape) -> &[P] {
    match s {
        Shape::Point(p) => std::slice::from_ref(p),
        Shape::Line(v) | Shape::Poly(v, _) => v,
    }
}

fn is_oct(a: P, b: P) -> bool {
    let (dx, dy) = ((b.0 - a.0).abs(), (b.1 - a.1).abs());
    dx < 1e-9 || dy < 1e-9 || (dx - dy).abs() < 1e-9
}

// --------------------------------------------------------------------------------------- legality model

/// Budget meter: charges in chunks of 256 units; dead once the budget says stop.
struct Meter<'a> {
    ctx: &'a Ctx,
    pend: u64,
    dead: bool,
}

impl Meter<'_> {
    fn tick(&mut self, n: u64) -> bool {
        if self.dead {
            return false;
        }
        self.pend += n;
        if self.pend >= 256 {
            self.flush();
        }
        !self.dead
    }
    fn flush(&mut self) {
        if self.pend > 0 {
            if !self.ctx.budget.spend(self.pend) {
                self.dead = true;
            }
            self.pend = 0;
        }
    }
}

/// The exact legality model of a run: the board's obstacles plus the new copper of the nets kept so far.
struct Legal<'a> {
    base: &'a Obstacles,
    new: Obstacles,
    rules: &'a Rules,
    all: Vec<usize>,
}

fn route_items(net: &str, r: &NetRoute, base: &Obstacles, all: &[usize]) -> Vec<Item> {
    let mut v = vec![];
    for s in &r.segs {
        if let Some(l) = base.layer_index(&s.layer) {
            v.push(Item { shape: Shape::seg(s.a, s.b), r: s.w / 2.0, net: net.to_string(), layer: Some(l), kind: ItemKind::New, refd: "new".into(), clr: None, tag: None });
        }
    }
    for via in &r.vias {
        for &l in all {
            v.push(Item { shape: Shape::Point(via.xy), r: via.d / 2.0, net: net.to_string(), layer: Some(l), kind: ItemKind::New, refd: "newvia".into(), clr: None, tag: None });
        }
        v.push(Item { shape: Shape::Point(via.xy), r: via.drill / 2.0, net: net.to_string(), layer: None, kind: ItemKind::Hole, refd: "newvia".into(), clr: None, tag: None });
    }
    v
}

impl Legal<'_> {
    fn track_ok(&self, a: P, b: P, w: f64, net: &str, l: usize, with_new: bool) -> bool {
        let s = Shape::seg(a, b);
        let r = w / 2.0;
        self.base.copper_conflicts(&s, r, net, l, self.rules, None, true).is_empty()
            && self.base.edge_ok(&s, r)
            && self.base.keepout_ok(&s, r, Some(&self.base.layers[l]), "track")
            && (!with_new || self.new.copper_conflicts(&s, r, net, l, self.rules, None, true).is_empty())
    }

    fn via_ok(&self, xy: P, d: f64, drill: f64, net: &str, with_new: bool) -> bool {
        if !self.base.check_via(xy, d, drill, net, &self.all, self.rules).0 {
            return false;
        }
        if !with_new {
            return true;
        }
        let s = Shape::Point(xy);
        self.all.iter().all(|&l| self.new.copper_conflicts(&s, d / 2.0, net, l, self.rules, None, true).is_empty()) && self.new.hole_conflicts(xy, drill / 2.0, net, &self.all).is_empty()
    }

    /// Exact check of a net's whole new copper (also its own vias against each other: hole to hole).
    fn net_ok(&self, net: &str, r: &NetRoute) -> bool {
        let mut one = Routes::new();
        one.insert(net.to_string(), r.clone());
        if !check_new_copper(self.base, &one, self.rules).is_empty() {
            return false;
        }
        for s in &r.segs {
            let Some(l) = self.base.layer_index(&s.layer) else { return false };
            if !self.new.copper_conflicts(&Shape::seg(s.a, s.b), s.w / 2.0, net, l, self.rules, None, true).is_empty() {
                return false;
            }
        }
        r.vias.iter().all(|v| {
            let s = Shape::Point(v.xy);
            self.all.iter().all(|&l| self.new.copper_conflicts(&s, v.d / 2.0, net, l, self.rules, None, true).is_empty()) && self.new.hole_conflicts(v.xy, v.drill / 2.0, net, &self.all).is_empty()
        })
    }

    /// Nets of new copper that `r` (copper of `net`) conflicts with.
    fn crossed(&self, net: &str, r: &NetRoute) -> BTreeSet<String> {
        let mut out = BTreeSet::new();
        for s in &r.segs {
            let Some(l) = self.base.layer_index(&s.layer) else { continue };
            for it in self.new.copper_conflicts(&Shape::seg(s.a, s.b), s.w / 2.0, net, l, self.rules, None, false) {
                out.insert(it.net.clone());
            }
        }
        for v in &r.vias {
            let s = Shape::Point(v.xy);
            for &l in &self.all {
                for it in self.new.copper_conflicts(&s, v.d / 2.0, net, l, self.rules, None, false) {
                    out.insert(it.net.clone());
                }
            }
            for it in self.new.hole_conflicts(v.xy, v.drill / 2.0, net, &self.all) {
                out.insert(it.net.clone());
            }
        }
        out
    }

    fn add(&mut self, net: &str, r: &NetRoute) {
        let items = route_items(net, r, self.base, &self.all);
        self.new.add(items);
    }

    fn rebuild(&mut self, kept: &Routes) {
        self.new.items.clear();
        for (n, r) in kept {
            let items = route_items(n, r, self.base, &self.all);
            self.new.items.extend(items);
        }
        self.new.build();
    }
}

// ----------------------------------------------------------------------------------------- rooms + doors

#[derive(Clone, Debug)]
struct Room {
    layer: usize,
    b: [f64; 8],
    poly: Vec<P>,
    /// doors discovered (the room was expanded once)
    explored: bool,
    doors: Vec<usize>,
}

#[derive(Clone, Debug)]
struct Door {
    rooms: [usize; 2],
    a: P,
    b: P,
}

type RTreeIdx = RTree<GeomWithData<Rectangle<[f64; 2]>, usize>>;

fn rect(b: (f64, f64, f64, f64)) -> Rectangle<[f64; 2]> {
    Rectangle::from_corners([b.0, b.1], [b.2, b.3])
}

/// Board-wide data of a run shared by every net's room space.
struct Board2<'a> {
    md: Legal<'a>,
    /// board edge segments (index) and their tree
    edges: Vec<(P, P)>,
    etree: RTreeIdx,
    /// track keep-outs: (obstacle layer indices, shape)
    keep: Vec<(Vec<usize>, Shape)>,
    bbox: [f64; 4],
    has_edge: bool,
}

/// A terminal of a copper component: a point with the routing layers (obstacle indices) it has copper on.
#[derive(Clone, Debug)]
struct Root {
    p: P,
    layers: Vec<usize>,
    comp: usize,
}

/// The rooms of one net (track width, clearances) on the current board state.
struct Space<'a, 'b> {
    bd: &'a Board2<'b>,
    net: &'a str,
    hw: f64,
    unit: f64,
    margin: f64,
    window: f64,
    via: Option<(f64, f64)>,
    rl: &'a [usize],
    with_new: bool,
    rooms: Vec<Room>,
    trees: Vec<RTreeIdx>,
    doors: Vec<Door>,
    door_of: BTreeMap<(usize, usize), usize>,
    vmemo: BTreeMap<(i64, i64), bool>,
    pmemo: BTreeMap<(usize, (i64, i64)), Option<usize>>,
    max_rooms: usize,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord)]
enum NKey {
    Start(usize, (i64, i64)),
    Door(usize, usize),
    Via(usize, (i64, i64)),
    Goal(usize),
}

#[derive(Clone, Debug)]
struct Node {
    room: usize,
    pt: P,
    g: f64,
    parent: usize,
    via: bool,
    key: NKey,
}

const NONE: usize = usize::MAX;


/// A found connection: per-layer point runs and via points.
#[derive(Clone, Debug, Default)]
struct Found {
    runs: Vec<(usize, Vec<P>)>,
    vias: Vec<P>,
    target: usize,
}

impl<'a, 'b> Space<'a, 'b> {
    #[allow(clippy::too_many_arguments)]
    fn new(bd: &'a Board2<'b>, net: &'a str, w: f64, unit: f64, window: f64, via: Option<(f64, f64)>, rl: &'a [usize], with_new: bool) -> Self {
        let nl = bd.md.base.layers.len();
        Space {
            bd,
            net,
            hw: w / 2.0,
            unit,
            margin: (unit * 1e-3).clamp(2e-5, 1e-3),
            window: window * unit,
            via,
            rl,
            with_new,
            rooms: vec![],
            trees: (0..nl).map(|_| RTree::new()).collect(),
            doors: vec![],
            door_of: BTreeMap::new(),
            vmemo: BTreeMap::new(),
            pmemo: BTreeMap::new(),
            max_rooms: 60_000,
        }
    }

    fn md(&self) -> &Legal<'b> {
        &self.bd.md
    }

    /// Existing room of layer `l` containing `p`.
    fn find(&self, l: usize, p: P) -> Option<usize> {
        let t = 1e-9;
        let env = AABB::from_corners([p.0 - t, p.1 - t], [p.0 + t, p.1 + t]);
        let mut hits: Vec<usize> = self.trees[l].locate_in_envelope_intersecting(&env).map(|e| e.data).filter(|&r| contains(&self.rooms[r].b, p, 1e-9)).collect();
        hits.sort_unstable();
        hits.first().copied()
    }

    /// Is `p` a free centreline point on layer `l` (quick test before growing a room)?
    fn point_free(&self, l: usize, p: P) -> bool {
        let s = Shape::Point(p);
        let r = self.hw + self.margin;
        let md = self.md();
        md.base.copper_conflicts(&s, r, self.net, l, md.rules, None, true).is_empty()
            && md.base.edge_ok(&s, r)
            && md.base.keepout_ok(&s, r, Some(&md.base.layers[l]), "track")
            && (!self.with_new || md.new.copper_conflicts(&s, r, self.net, l, md.rules, None, true).is_empty())
    }

    /// Best half-plane cut of octagon `b` away from points `pts` inflated by `r` (keeping seed `s`): the cut that
    /// keeps the largest room. None: no direction separates the seed.
    fn cut(b: &mut [f64; 8], s: P, pts: &[P], r: f64) -> bool {
        let mut best: Option<(f64, usize, f64)> = None;
        for k in 0..8 {
            let c = pts.iter().map(|q| dot(k, *q)).fold(f64::INFINITY, f64::min) - r * NRM[k];
            if dot(k, s) > c - 1e-9 {
                continue;
            }
            if c >= b[k] {
                // already separated in this direction
                return true;
            }
            let mut nb = *b;
            nb[k] = c;
            let a = area(&oct_poly(&nb));
            if best.map(|(ba, _, _)| a > ba + 1e-15).unwrap_or(true) {
                best = Some((a, k, c));
            }
        }
        match best {
            Some((_, k, c)) => {
                b[k] = c;
                true
            }
            None => false,
        }
    }

    /// Does the obstacle `sh` inflated by `r` still reach into octagon `b`? A quick octagonal separation test first
    /// (the inflated hull lies beyond one of the 8 bounds), then the exact distance.
    fn still_hits(&self, b: &[f64; 8], sh: &Shape, r: f64) -> bool {
        let pts = shape_pts(sh);
        for k in 0..8 {
            let mn = pts.iter().map(|q| dot(k, *q)).fold(f64::INFINITY, f64::min);
            if mn - r * NRM[k] >= b[k] {
                return false;
            }
        }
        Shape::Poly(oct_poly(b), vec![]).distance(sh) < r - 0.5 * self.margin
    }

    /// The room containing `s` on layer `l` (existing or grown). `forced`: a first cut (direction, bound) that
    /// makes the new room touch the room it was discovered from.
    fn room_at(&mut self, l: usize, s: P, forced: Option<(usize, f64)>, m: &mut Meter) -> Option<usize> {
        if let Some(r) = self.find(l, s) {
            return Some(r);
        }
        let key = (l, nm(s));
        if forced.is_none() {
            if let Some(&r) = self.pmemo.get(&key) {
                return r;
            }
        }
        let r = self.grow(l, s, forced, m);
        if forced.is_none() && !m.dead {
            self.pmemo.insert(key, r);
        }
        r
    }

    fn grow(&mut self, l: usize, s: P, forced: Option<(usize, f64)>, m: &mut Meter) -> Option<usize> {
        if self.rooms.len() >= self.max_rooms || !m.tick(40) {
            return None;
        }
        if !self.point_free(l, s) {
            return None;
        }
        let bd = self.bd;
        let ce = if bd.has_edge { bd.md.base.copper_edge + self.hw + self.margin } else { 0.0 };
        let [bx0, by0, bx1, by1] = bd.bbox;
        let lw = self.window;
        let mut b = [BIG; 8];
        b[0] = (s.0 + lw).min(bx1 - ce);
        b[4] = -(s.0 - lw).max(bx0 + ce);
        b[2] = (s.1 + lw).min(by1 - ce);
        b[6] = -(s.1 - lw).max(by0 + ce);
        if !contains(&b, s, -1e-9) {
            return None;
        }
        if let Some((k, c)) = forced {
            b[k] = b[k].min(c);
            if dot(k, s) > c - 1e-12 {
                return None;
            }
        }
        // existing rooms: cut away (nearest first)
        let poly = oct_poly(&b);
        if poly.is_empty() {
            return None;
        }
        let bb = Shape::Poly(poly.clone(), vec![]).bbox();
        let mut others: Vec<(f64, usize)> = self.trees[l]
            .locate_in_envelope_intersecting(&AABB::from_corners([bb.0, bb.1], [bb.2, bb.3]))
            .map(|e| e.data)
            .map(|r| (dist(s, closest_in(&self.rooms[r].poly, &self.rooms[r].b, s)), r))
            .collect();
        others.sort_by(|a, c| a.0.total_cmp(&c.0).then(a.1.cmp(&c.1)));
        m.tick(3 * others.len() as u64);
        for &(_, r) in &others {
            let rb = self.rooms[r].b;
            if !overlap(&b, &rb, 1e-9) {
                continue;
            }
            // c_k = min over the room of u_k . q = -rb[k+4]
            let mut best: Option<(f64, usize, f64)> = None;
            for k in 0..8 {
                let c = -rb[(k + 4) % 8];
                if dot(k, s) > c - 1e-12 || c >= b[k] {
                    continue;
                }
                let mut nb = b;
                nb[k] = c;
                let a = area(&oct_poly(&nb));
                if best.map(|(ba, _, _)| a > ba + 1e-15).unwrap_or(true) {
                    best = Some((a, k, c));
                }
            }
            let (_, k, c) = best?;
            b[k] = c;
        }
        // obstacles reported by the exact model in the current room
        let poly = oct_poly(&b);
        if poly.len() < 3 {
            return None;
        }
        let room_s = Shape::Poly(poly, vec![]);
        let md = &bd.md;
        let rq = self.hw + self.margin;
        let mut obs: Vec<(f64, &Item)> = md.base.copper_conflicts(&room_s, rq, self.net, l, md.rules, None, false).into_iter().map(|it| (0.0, it)).collect();
        if self.with_new {
            obs.extend(md.new.copper_conflicts(&room_s, rq, self.net, l, md.rules, None, false).into_iter().map(|it| (0.0, it)));
        }
        let ps = Shape::Point(s);
        let rad = |it: &Item| -> f64 {
            let c = if it.kind == ItemKind::Hole { md.base.hole_clearance.max(it.clr.unwrap_or(0.0)) } else { md.rules.clr(self.net, &it.net).max(it.clr.unwrap_or(0.0)) };
            it.r + self.hw + c + self.margin
        };
        for o in obs.iter_mut() {
            o.0 = ps.distance(&o.1.shape) - rad(o.1);
        }
        obs.sort_by(|a, c| a.0.total_cmp(&c.0));
        if !m.tick(obs.iter().map(|o| 8 + shape_pts(&o.1.shape).len() as u64 / 2).sum()) {
            return None;
        }
        for &(_, it) in &obs {
            let rr = rad(it);
            if !self.still_hits(&b, &it.shape, rr) {
                continue;
            }
            if !Self::cut(&mut b, s, shape_pts(&it.shape), rr) {
                return None;
            }
        }
        // board edge
        if bd.has_edge {
            let re = bd.md.base.copper_edge + self.hw + self.margin;
            let poly = oct_poly(&b);
            let bb = Shape::Poly(poly, vec![]).bbox();
            let mut es: Vec<usize> = bd.etree.locate_in_envelope_intersecting(&AABB::from_corners([bb.0 - re, bb.1 - re], [bb.2 + re, bb.3 + re])).map(|e| e.data).collect();
            es.sort_by(|&a, &c| crate::geom::pseg(s, bd.edges[a].0, bd.edges[a].1).total_cmp(&crate::geom::pseg(s, bd.edges[c].0, bd.edges[c].1)).then(a.cmp(&c)));
            m.tick(3 * es.len() as u64);
            for e in es {
                let (a, c) = bd.edges[e];
                if !self.still_hits(&b, &Shape::seg(a, c), re) {
                    continue;
                }
                if !Self::cut(&mut b, s, &[a, c], re) {
                    return None;
                }
            }
        }
        // keep-outs
        for (ls, ks) in &bd.keep {
            if !ls.contains(&l) {
                continue;
            }
            let rk = self.hw + self.margin;
            if !self.still_hits(&b, ks, rk) {
                continue;
            }
            if !Self::cut(&mut b, s, shape_pts(ks), rk) {
                return None;
            }
        }
        let poly = oct_poly(&b);
        if poly.len() < 3 || area(&poly) < 1e-12 {
            return None;
        }
        let tb = tight(&poly);
        let id = self.rooms.len();
        let bbox = Shape::Poly(poly.clone(), vec![]).bbox();
        self.trees[l].insert(GeomWithData::new(rect(bbox), id));
        self.rooms.push(Room { layer: l, b: tb, poly, explored: false, doors: vec![] });
        Some(id)
    }

    /// The door between rooms `a` and `c` (a shared boundary segment), created once.
    fn door(&mut self, a: usize, c: usize) -> Option<usize> {
        let key = (a.min(c), a.max(c));
        if let Some(&d) = self.door_of.get(&key) {
            return Some(d);
        }
        let (ra, rc) = (&self.rooms[a], &self.rooms[c]);
        let min_len = self.margin * 4.0;
        let mut best: Option<(f64, P, P)> = None;
        let na = ra.poly.len();
        let nc = rc.poly.len();
        for i in 0..na {
            let (a0, a1) = (ra.poly[i], ra.poly[(i + 1) % na]);
            let Some(k) = edge_dir(a0, a1) else { continue };
            if (ra.b[k] + rc.b[(k + 4) % 8]).abs() > 1e-7 * NRM[k] {
                continue;
            }
            let tau = |p: P| -U[k].1 * p.0 + U[k].0 * p.1;
            for j in 0..nc {
                let (c0, c1) = (rc.poly[j], rc.poly[(j + 1) % nc]);
                if edge_dir(c0, c1) != Some((k + 4) % 8) {
                    continue;
                }
                let (ta0, ta1) = (tau(a0), tau(a1));
                let (lo, hi) = (ta0.min(ta1).max(tau(c0).min(tau(c1))), ta0.max(ta1).min(tau(c0).max(tau(c1))));
                if (hi - lo) / NRM[k] < min_len {
                    continue;
                }
                let at = |t: f64| {
                    let f = (t - ta0) / (ta1 - ta0);
                    (a0.0 + f * (a1.0 - a0.0), a0.1 + f * (a1.1 - a0.1))
                };
                let len = (hi - lo) / NRM[k];
                if best.map(|bb| len > bb.0).unwrap_or(true) {
                    best = Some((len, at(lo), at(hi)));
                }
            }
        }
        let (_, p, q) = best?;
        let id = self.doors.len();
        self.doors.push(Door { rooms: [a, c], a: p, b: q });
        self.door_of.insert(key, id);
        self.rooms[a].doors.push(id);
        self.rooms[c].doors.push(id);
        Some(id)
    }

    /// Discover the neighbours of room `r` (once).
    fn explore(&mut self, r: usize, m: &mut Meter) {
        if self.rooms[r].explored {
            return;
        }
        self.rooms[r].explored = true;
        let l = self.rooms[r].layer;
        let poly = self.rooms[r].poly.clone();
        let b = self.rooms[r].b;
        let n = poly.len();
        let delta = self.margin * 2.0;
        // walk along each edge: a point just outside is looked up / grows a room, then the walk skips that room's
        // extent along the edge; blocked points advance by a fraction of the track pitch
        let step = self.unit / 4.0;
        for i in 0..n {
            let (a0, a1) = (poly[i], poly[(i + 1) % n]);
            let Some(k) = edge_dir(a0, a1) else { continue };
            let len = dist(a0, a1);
            if len < self.margin * 4.0 {
                continue;
            }
            let (tx, ty) = ((a1.0 - a0.0) / len, (a1.1 - a0.1) / len);
            let (ox, oy) = (U[k].0 / NRM[k] * delta, U[k].1 / NRM[k] * delta);
            let end = len - 2.0 * self.margin;
            let mut t = (2.0 * self.margin).min(len / 2.0);
            let mut guard = 0;
            while t <= end + 1e-12 && guard < 4096 {
                guard += 1;
                if !m.tick(1) {
                    return;
                }
                let p = (a0.0 + t * tx + ox, a0.1 + t * ty + oy);
                let c = match self.find(l, p) {
                    Some(c) => Some(c),
                    None => self.grow(l, p, Some(((k + 4) % 8, -b[k])), m),
                };
                let mut next = t + step;
                if let Some(c) = c {
                    if c != r {
                        self.door(r, c);
                    }
                    let ext = self.rooms[c].poly.iter().map(|v| (v.0 - a0.0) * tx + (v.1 - a0.1) * ty).fold(f64::NEG_INFINITY, f64::max);
                    next = next.max(ext + 2.0 * self.margin);
                }
                if t < end && next > end {
                    next = end;
                }
                t = next;
            }
        }
    }

    fn via_here(&mut self, p: P, m: &mut Meter) -> bool {
        let Some((d, dr)) = self.via else { return false };
        if let Some(&v) = self.vmemo.get(&nm(p)) {
            return v;
        }
        m.tick(4 * self.bd.md.all.len() as u64);
        let ok = self.bd.md.via_ok(p, d, dr, self.net, self.with_new);
        if !m.dead {
            self.vmemo.insert(nm(p), ok);
        }
        ok
    }

    /// A* from the `src` roots to the `tgt` roots. `net_vias`: the net's new vias so far (hole to hole).
    fn search(&mut self, src: &[Root], tgt: &[Root], net_vias: &[P], via_cost: f64, cap: u64, m: &mut Meter) -> Option<Found> {
        if tgt.is_empty() || src.is_empty() {
            return None;
        }
        let ttree: RTree<GeomWithData<[f64; 2], usize>> = RTree::bulk_load(tgt.iter().enumerate().map(|(i, t)| GeomWithData::new([t.p.0, t.p.1], i)).collect());
        let h = |p: P| -> f64 { ttree.nearest_neighbor(&[p.0, p.1]).map(|e| dist(p, tgt[e.data].p)).unwrap_or(0.0) };
        let mut nodes: Vec<Node> = vec![];
        let mut best: BTreeMap<NKey, f64> = BTreeMap::new();
        let mut heap: BinaryHeap<Reverse<(u64, usize)>> = BinaryHeap::new();
        let vcost = via_cost * self.unit;
        let push = |nodes: &mut Vec<Node>, best: &mut BTreeMap<NKey, f64>, heap: &mut BinaryHeap<Reverse<(u64, usize)>>, n: Node, hh: f64| {
            if let Some(&g) = best.get(&n.key) {
                if g <= n.g + 1e-12 {
                    return;
                }
            }
            best.insert(n.key, n.g);
            let f = ((n.g + hh) * 1e6) as u64;
            heap.push(Reverse((f, nodes.len())));
            nodes.push(n);
        };
        for s in src {
            for &l in self.rl {
                if !s.layers.contains(&l) {
                    continue;
                }
                let Some(r) = self.room_at(l, s.p, None, m) else { continue };
                let hh = h(s.p);
                push(&mut nodes, &mut best, &mut heap, Node { room: r, pt: s.p, g: 0.0, parent: NONE, via: false, key: NKey::Start(r, nm(s.p)) }, hh);
            }
        }
        let h2h = self.md().rules.hole_to_hole;
        let mut pops = 0u64;
        let mut goal = NONE;
        while let Some(Reverse((_, ni))) = heap.pop() {
            if m.dead {
                return None;
            }
            let nd = nodes[ni].clone();
            if best.get(&nd.key).map(|&g| g + 1e-12 < nd.g).unwrap_or(false) {
                continue;
            }
            if let NKey::Goal(_) = nd.key {
                goal = ni;
                break;
            }
            pops += 1;
            if pops > cap || !m.tick(1) {
                return None;
            }
            let r = nd.room;
            self.explore(r, m);
            let l = self.rooms[r].layer;
            let rb = self.rooms[r].b;
            let x = nd.pt;
            // targets in this room
            let bb = Shape::Poly(self.rooms[r].poly.clone(), vec![]).bbox();
            let mut ts: Vec<usize> = ttree.locate_in_envelope_intersecting(&AABB::from_corners([bb.0 - 1e-9, bb.1 - 1e-9], [bb.2 + 1e-9, bb.3 + 1e-9])).map(|e| e.data).collect();
            ts.sort_unstable();
            for t in ts {
                if tgt[t].layers.contains(&l) && contains(&rb, tgt[t].p, 1e-9) {
                    let g = nd.g + dist(x, tgt[t].p);
                    push(&mut nodes, &mut best, &mut heap, Node { room: r, pt: tgt[t].p, g, parent: ni, via: false, key: NKey::Goal(t) }, 0.0);
                }
            }
            // doors
            let ds = self.rooms[r].doors.clone();
            m.tick(ds.len() as u64);
            for d in ds {
                let dr = &self.doors[d];
                let c = if dr.rooms[0] == r { dr.rooms[1] } else { dr.rooms[0] };
                let len = dist(dr.a, dr.b);
                let inset = (self.margin).min(len / 2.0);
                let (ia, ib) = if len > 1e-12 {
                    let (ux, uy) = ((dr.b.0 - dr.a.0) / len, (dr.b.1 - dr.a.1) / len);
                    ((dr.a.0 + ux * inset, dr.a.1 + uy * inset), (dr.b.0 - ux * inset, dr.b.1 - uy * inset))
                } else {
                    (dr.a, dr.b)
                };
                let y = proj_seg(x, ia, ib);
                let g = nd.g + dist(x, y);
                let hh = h(y);
                push(&mut nodes, &mut best, &mut heap, Node { room: c, pt: y, g, parent: ni, via: false, key: NKey::Door(d, c) }, hh);
            }
            // drill doors
            if let Some((_, drill)) = self.via {
                if self.rl.len() > 1 && !nd.via {
                    let near = ttree.nearest_neighbor(&[x.0, x.1]).map(|e| tgt[e.data].p).unwrap_or(x);
                    let poly = self.rooms[r].poly.clone();
                    let mut cands = vec![snap_pt(x), snap_pt(closest_in(&poly, &rb, near))];
                    cands.dedup_by_key(|p| nm(*p));
                    for v in cands {
                        if !contains(&rb, v, 1e-9) {
                            continue;
                        }
                        if net_vias.iter().any(|q| dist(*q, v) > TOL && dist(*q, v) < drill + h2h + TOL) {
                            continue;
                        }
                        if !self.via_here(v, m) {
                            continue;
                        }
                        for &l2 in self.rl {
                            if l2 == l {
                                continue;
                            }
                            let Some(r2) = self.room_at(l2, v, None, m) else { continue };
                            let g = nd.g + dist(x, v) + vcost;
                            let hh = h(v);
                            push(&mut nodes, &mut best, &mut heap, Node { room: r2, pt: v, g, parent: ni, via: true, key: NKey::Via(r2, nm(v)) }, hh);
                        }
                    }
                }
            }
        }
        if goal == NONE {
            return None;
        }
        // chain
        let mut chain = vec![goal];
        while nodes[*chain.last().unwrap()].parent != NONE {
            chain.push(nodes[*chain.last().unwrap()].parent);
        }
        chain.reverse();
        let mut f = Found::default();
        let NKey::Goal(t) = nodes[goal].key else { unreachable!() };
        f.target = tgt[t].comp;
        let mut cur_l = self.rooms[nodes[chain[0]].room].layer;
        let mut run: Vec<P> = vec![nodes[chain[0]].pt];
        for &ci in &chain[1..] {
            let n = &nodes[ci];
            if n.via {
                run.push(n.pt);
                f.runs.push((cur_l, std::mem::take(&mut run)));
                f.vias.push(n.pt);
                cur_l = self.rooms[n.room].layer;
                run.push(n.pt);
            } else {
                run.push(n.pt);
            }
        }
        f.runs.push((cur_l, run));
        for (_, r) in f.runs.iter_mut() {
            for p in r.iter_mut() {
                *p = snap_pt(*p);
            }
            r.dedup_by_key(|p| nm(*p));
        }
        f.vias.dedup_by_key(|p| nm(*p));
        Some(f)
    }
}

// --------------------------------------------------------------------------------------------- the router

/// Terminals of each copper component of a net (pads, track ends, vias) on the routing layers.
fn net_roots(obs: &Obstacles, net: &str, rl: &[usize]) -> Vec<Vec<Root>> {
    let items: Vec<&Item> = obs.items.iter().filter(|it| it.net == net).collect();
    let mut out = vec![];
    for comp in conn::components(&items) {
        let mut pts: BTreeMap<(i64, i64), (P, BTreeSet<usize>)> = BTreeMap::new();
        for &i in &comp {
            let it = items[i];
            let Some(l) = it.layer else { continue };
            if !rl.contains(&l) {
                continue;
            }
            let ps: Vec<P> = match &it.shape {
                Shape::Point(p) => vec![*p],
                Shape::Line(v) if !v.is_empty() => vec![v[0], *v.last().unwrap()],
                s @ Shape::Poly(..) => {
                    let c = s.centroid();
                    if s.distance(&Shape::Point(c)) - it.r <= 1e-6 {
                        vec![snap_pt(c)]
                    } else {
                        vec![]
                    }
                }
                _ => vec![],
            };
            for p in ps {
                pts.entry(nm(p)).or_insert((p, BTreeSet::new())).1.insert(l);
            }
        }
        let roots: Vec<Root> = pts.into_values().map(|(p, ls)| Root { p, layers: ls.into_iter().collect(), comp: 0 }).collect();
        out.push(roots);
    }
    out.retain(|r| !r.is_empty());
    for (ci, r) in out.iter_mut().enumerate() {
        r.iter_mut().for_each(|x| x.comp = ci);
    }
    out
}

struct NetCtx {
    w: f64,
    unit: f64,
    via: Option<(f64, f64)>,
}

impl GridlessRooms {
    fn cap(&self, src: &[Root], tgt: &[Root], unit: f64) -> u64 {
        let d = src.iter().flat_map(|a| tgt.iter().map(move |b| dist(a.p, b.p))).fold(f64::INFINITY, f64::min);
        let d = if d.is_finite() { d } else { 0.0 };
        (self.cap_base + self.cap_per_unit * d / unit) as u64
    }

    /// String-pull a run (farthest exactly visible point) and legalise its segments to 45 degrees where both legs
    /// pass the exact check.
    fn tidy_run(&self, bd: &Board2, net: &str, w: f64, l: usize, run: &[P], with_new: bool, m: &mut Meter) -> Vec<P> {
        let md = &bd.md;
        let mut out = vec![run[0]];
        let mut i = 0;
        while i + 1 < run.len() {
            let mut j = i + 1;
            let hi = (i + 24).min(run.len() - 1);
            for jj in (i + 2..=hi).rev() {
                m.tick(4);
                if md.track_ok(run[i], run[jj], w, net, l, with_new) {
                    j = jj;
                    break;
                }
            }
            out.push(run[j]);
            i = j;
        }
        if !self.oct45 {
            return out;
        }
        let mut res = vec![out[0]];
        for s in out.windows(2) {
            let (a, b) = (s[0], s[1]);
            if !is_oct(a, b) {
                let mut done = false;
                for df in [true, false] {
                    let p = path45(a, b, df);
                    m.tick(8);
                    if p.windows(2).all(|q| md.track_ok(q[0], q[1], w, net, l, with_new)) {
                        res.extend_from_slice(&p[1..]);
                        done = true;
                        break;
                    }
                }
                if done {
                    continue;
                }
            }
            res.push(b);
        }
        res.dedup_by_key(|p| nm(*p));
        res
    }

    fn to_route(bd: &Board2, runs: &[(usize, Vec<P>)], vias: &[P], w: f64, via: Option<(f64, f64)>) -> NetRoute {
        let names = &bd.md.base.layers;
        let mut segs = vec![];
        for (l, r) in runs {
            for s in r.windows(2) {
                if nm(s[0]) != nm(s[1]) {
                    segs.push(Seg { layer: names[*l].clone(), a: s[0], b: s[1], w });
                }
            }
        }
        let (d, dr) = via.unwrap_or((0.0, 0.0));
        NetRoute { segs, vias: vias.iter().map(|&xy| NewVia { xy, d, drill: dr, layers: None }).collect() }
    }

    /// Route one net with the room search (tree growth). Returns (route, joins).
    #[allow(clippy::too_many_arguments)]
    fn route_net(&self, bd: &Board2, net: &str, nc: &NetCtx, rl: &[usize], comps: &[Vec<Root>], with_new: bool, m: &mut Meter) -> (NetRoute, usize) {
        let mut sp = Space::new(bd, net, nc.w, nc.unit, self.window, nc.via, rl, with_new);
        let mut in_tree = vec![false; comps.len()];
        in_tree[0] = true;
        let mut extra: Vec<Root> = vec![];
        let mut route = NetRoute::default();
        let mut vias: Vec<P> = vec![];
        let mut joins = 0;
        while in_tree.iter().any(|x| !x) && !m.dead {
            let mut src: Vec<Root> = extra.clone();
            let mut tgt: Vec<Root> = vec![];
            for (ci, c) in comps.iter().enumerate() {
                if in_tree[ci] {
                    src.extend(c.iter().cloned());
                } else {
                    tgt.extend(c.iter().cloned());
                }
            }
            let cap = self.cap(&src, &tgt, nc.unit);
            let Some(f) = sp.search(&src, &tgt, &vias, self.via_cost, cap, m) else { break };
            // tidy, then the exact check of the net so far (raw polyline as the fall-back)
            let tidy: Vec<(usize, Vec<P>)> = f.runs.iter().map(|(l, r)| (*l, if r.len() >= 2 { self.tidy_run(bd, net, nc.w, *l, r, with_new, m) } else { r.clone() })).collect();
            let mut ok = None;
            for runs in [&tidy, &f.runs] {
                let add = Self::to_route(bd, runs, &f.vias, nc.w, nc.via);
                let mut trial = route.clone();
                trial.segs.extend(add.segs.iter().cloned());
                for v in &add.vias {
                    if !trial.vias.iter().any(|q| nm(q.xy) == nm(v.xy)) {
                        trial.vias.push(v.clone());
                    }
                }
                m.tick(2 * (trial.segs.len() + trial.vias.len()) as u64 + 4);
                let legal = if with_new { bd.md.net_ok(net, &trial) } else { check_new_copper(bd.md.base, &BTreeMap::from([(net.to_string(), trial.clone())]), bd.md.rules).is_empty() };
                if legal {
                    ok = Some((trial, runs.clone()));
                    break;
                }
            }
            let Some((trial, runs)) = ok else { break };
            route = trial;
            in_tree[f.target] = true;
            joins += 1;
            // the new copper joins the source side: its vertices and points along it
            let sp_step = 4.0 * nc.unit;
            for (l, r) in &runs {
                for s in r.windows(2) {
                    let len = dist(s[0], s[1]);
                    let n = ((len / sp_step).floor() as usize).min(16);
                    for k in 0..=n {
                        let t = if n == 0 { 0.0 } else { k as f64 / (n + 1) as f64 };
                        extra.push(Root { p: snap_pt((s[0].0 + t * (s[1].0 - s[0].0), s[0].1 + t * (s[1].1 - s[0].1))), layers: vec![*l], comp: 0 });
                    }
                    extra.push(Root { p: s[1], layers: vec![*l], comp: 0 });
                }
            }
            for &v in &f.vias {
                if !vias.iter().any(|q| nm(*q) == nm(v)) {
                    vias.push(v);
                    extra.push(Root { p: v, layers: rl.to_vec(), comp: 0 });
                }
            }
            let mut mp: BTreeMap<(i64, i64), Root> = BTreeMap::new();
            for r in extra.drain(..) {
                let e = mp.entry(nm(r.p)).or_insert(Root { p: r.p, layers: vec![], comp: 0 });
                e.layers.extend(r.layers);
                e.layers.sort_unstable();
                e.layers.dedup();
            }
            extra = mp.into_values().collect();
        }
        route.segs = general::split_at_junctions(&route.segs);
        (route, joins)
    }
}

/// Walls for new copper: the cells whose centre lies within `f` pitches of a segment / via.
type Kernels = (Vec<(i64, i64)>, Vec<(i64, i64)>, Vec<(i64, i64)>);

fn wall_route(mz: &mut Maze, r: &NetRoute, kernels: &Kernels, f: f64) {
    let g = mz.g;
    let mut cells = vec![];
    for s in &r.segs {
        let Some(l) = g.layers.iter().position(|x| *x == s.layer) else { continue };
        for (j, i, _) in g.cells_near(&Shape::seg(s.a, s.b), f * g.p + 1e-9) {
            cells.push(g.flat(l, j, i));
        }
    }
    let mut vias = vec![];
    for v in &r.vias {
        for (j, i, _) in g.cells_near(&Shape::Point(v.xy), f * g.p + 1e-9) {
            vias.push(j * g.nx + i);
        }
    }
    mz.wall(&cells, &vias, kernels);
}

/// Maze route of one net (greedy-lee's tree growth) on top of the net's new copper `pre`. Returns (pre + maze
/// route, maze joins) of the longest prefix of the maze joins that passes `ok`.
fn maze_net(mz: &mut Maze, obs: &Obstacles, n: &str, via_cost: f64, ctx: &Ctx, pre: &NetRoute, ok: &dyn Fn(&NetRoute) -> bool) -> Option<(NetRoute, usize)> {
    let g = mz.g;
    let (&k, &ni) = (g.cls_of.get(n)?, g.ni.get(n)?);
    let extra = route_items(n, pre, obs, &(0..obs.layers.len()).collect::<Vec<_>>());
    let items: Vec<&Item> = obs.items.iter().filter(|it| it.net == n).chain(extra.iter().filter(|it| it.kind != ItemKind::Hole)).collect();
    let mut comps: Vec<BTreeSet<usize>> = vec![];
    for comp in conn::components(&items) {
        let mut cs = BTreeSet::new();
        for &i in &comp {
            let it = items[i];
            if it.kind == ItemKind::Hole {
                continue;
            }
            if let Some(li) = it.layer.and_then(|ol| g.lmap.iter().position(|&x| x == ol)) {
                cs.extend(g.copper_cells(it, li).into_iter().filter(|&f| mz.usable(k, ni, f)));
            }
        }
        if !cs.is_empty() {
            comps.push(cs);
        }
    }
    if comps.len() < 2 {
        return None;
    }
    let mut tree: Vec<usize> = comps.remove(0).into_iter().collect();
    let mut paths = vec![];
    while !comps.is_empty() {
        for c in &comps {
            c.iter().for_each(|&f| mz.tgt[f] = true);
        }
        let path = mz.search(k, ni, &tree, via_cost, ctx);
        for c in &comps {
            c.iter().for_each(|&f| mz.tgt[f] = false);
        }
        let Some(path) = path else { break };
        let end = *path.last().unwrap();
        let j = comps.iter().position(|c| c.contains(&end)).unwrap();
        tree.extend(path.iter().cloned());
        tree.extend(comps.remove(j));
        paths.push(path);
    }
    for j in (1..=paths.len()).rev() {
        let mut r = realise(g, k, &paths[..j]);
        let mut segs = pre.segs.clone();
        segs.extend(r.segs);
        r.segs = general::split_at_junctions(&segs);
        for v in &pre.vias {
            if !r.vias.iter().any(|q| nm(q.xy) == nm(v.xy)) {
                r.vias.push(v.clone());
            }
        }
        if ok(&r) {
            return Some((r, j));
        }
    }
    None
}

#[derive(Clone, Debug, Default)]
struct NetSt {
    comps: usize,
    joins: usize,
    ripped: u32,
}

impl Stage for GridlessRooms {
    fn name(&self) -> &str {
        &self.name
    }
    fn kind(&self) -> Kind {
        Kind::Route
    }

    fn run(&self, b: &Board, ctx: &Ctx) -> anyhow::Result<Board> {
        let m = b.model();
        let rules = ctx.rules(b);
        let open = score::fast(b, ctx);
        let nets: Vec<String> = derive::signal_nets(m).into_iter().filter(|n| open.per_net.contains_key(n)).collect();
        if nets.is_empty() {
            return Ok(b.clone());
        }
        let layers = derive::routing_layers(m);
        let obs = ctx.ir::<Obstacles>(b, &ObsParams::default());
        let rl: Vec<usize> = layers.iter().filter_map(|l| obs.layer_index(l)).collect();
        if rl.is_empty() {
            return Ok(b.clone());
        }
        let mut new = (*obs).clone();
        new.items.clear();
        new.build();
        let md = Legal { base: &obs, new, rules: &rules, all: (0..obs.layers.len()).collect() };
        // board box, edge segments, track keep-outs
        let mut bbox = m.outline_bbox;
        if !(bbox[2] > bbox[0] && bbox[3] > bbox[1]) {
            let pts: Vec<P> = m.footprints.iter().flat_map(|f| f.pads.iter().map(|p| (p.x, p.y))).collect();
            if pts.is_empty() {
                return Ok(b.clone());
            }
            let (x0, y0, x1, y1) = crate::geom::bbox_of(&pts);
            bbox = [x0 - 1.0, y0 - 1.0, x1 + 1.0, y1 + 1.0];
        }
        let mut edges = vec![];
        for e in &obs.edge {
            let pts = shape_pts(e);
            for w in pts.windows(2) {
                edges.push((w[0], w[1]));
            }
        }
        let etree = RTree::bulk_load(edges.iter().enumerate().map(|(i, &(a, c))| GeomWithData::new(rect((a.0.min(c.0), a.1.min(c.1), a.0.max(c.0), a.1.max(c.1))), i)).collect());
        let mut keep = vec![];
        for (gs, ra) in &obs.keepouts {
            if !ra.no_tracks {
                continue;
            }
            let ls: Vec<usize> = (0..obs.layers.len()).filter(|&l| ra.layers.iter().any(|x| *x == obs.layers[l])).collect();
            for g in gs {
                keep.push((ls.clone(), g.clone()));
            }
        }
        let has_edge = !obs.edge.is_empty();
        let mut bd = Board2 { md, edges, etree, keep, bbox, has_edge };
        let through = rules.via_type_ok("through");

        let mut meter = Meter { ctx, pend: 0, dead: false };
        let grid_cell: std::cell::OnceCell<std::sync::Arc<Grid>> = std::cell::OnceCell::new();
        let grid = || grid_cell.get_or_init(|| ctx.ir::<Grid>(b, &GridParams { nets: nets.clone(), layers: layers.clone(), pitch: None, obs: ObsParams::default() }));
        let mut maze: Option<(Maze, Kernels)> = None;

        let order = general::net_order(m, &nets, ctx.seed);
        let mut st: BTreeMap<String, NetSt> = BTreeMap::new();
        let mut comps_of: BTreeMap<String, Vec<Vec<Root>>> = BTreeMap::new();
        let mut kept = Routes::new();
        let netctx = |n: &str| {
            let w = rules.width(n);
            let clr = rules.clr(n, n);
            NetCtx { w, unit: w + clr, via: through.then(|| rules.via(n)) }
        };
        let (mut n_rooms, mut n_rip, mut n_maze) = (0usize, 0usize, 0usize);
        // pass 0
        for n in &order {
            if meter.dead {
                break;
            }
            let comps = net_roots(&obs, n, &rl);
            if comps.len() < 2 {
                continue;
            }
            let nc = netctx(n);
            let (mut route, mut joins) = self.route_net(&bd, n, &nc, &rl, &comps, true, &mut meter);
            if joins > 0 {
                n_rooms += 1;
            }
            // the grid maze on top of what the rooms joined, at once (the nets after it see the result)
            if joins + 1 < comps.len() && self.fallback && !meter.dead {
                meter.flush();
                let (mz, _) = maze.get_or_insert_with(|| {
                    let g = grid();
                    let kern = g.kernels(&rules);
                    let mut mz = Maze::new(g);
                    for r in kept.values() {
                        wall_route(&mut mz, r, &kern, 0.75);
                    }
                    (mz, kern)
                });
                let md = &bd.md;
                let okf = |r: &NetRoute| md.net_ok(n, r);
                if let Some((r, j)) = maze_net(mz, &obs, n, self.maze_via_cost, ctx, &route, &okf) {
                    route = r;
                    joins += j;
                    n_maze += 1;
                }
            }
            st.insert(n.clone(), NetSt { comps: comps.len(), joins, ripped: 0 });
            comps_of.insert(n.clone(), comps);
            if joins > 0 {
                meter.tick(route.segs.len() as u64 + 1);
                if let Some((mz, kern)) = maze.as_mut() {
                    wall_route(mz, &route, kern, 0.75);
                }
                bd.md.add(n, &route);
                kept.insert(n.clone(), route);
            }
        }
        // rip-up passes (transactions)
        for _pass in 0..self.rip_passes {
            if meter.dead {
                break;
            }
            let mut improved = false;
            let todo: Vec<String> = order.iter().filter(|n| st.get(*n).map(|s| s.joins + 1 < s.comps).unwrap_or(false)).cloned().collect();
            if todo.is_empty() {
                break;
            }
            for n in &todo {
                if meter.dead {
                    break;
                }
                let s0 = st[n].clone();
                if s0.joins + 1 >= s0.comps {
                    continue;
                }
                let comps = comps_of[n].clone();
                let nc = netctx(n);
                let (free, fj) = self.route_net(&bd, n, &nc, &rl, &comps, false, &mut meter);
                if fj <= s0.joins || meter.dead {
                    continue;
                }
                let crossed: Vec<String> = bd.md.crossed(n, &free).into_iter().filter(|c| c != n).collect();
                if crossed.len() > self.max_rip || crossed.iter().any(|c| st.get(c).map(|s| s.ripped >= self.max_ripped).unwrap_or(true)) {
                    continue;
                }
                // transaction
                let saved: Vec<(String, Option<NetRoute>)> = std::iter::once(n.clone()).chain(crossed.iter().cloned()).map(|c| { let r = kept.remove(&c); (c, r) }).collect();
                bd.md.rebuild(&kept);
                meter.tick(bd.md.new.items.len() as u64 / 8 + 1);
                let before = s0.joins + crossed.iter().map(|c| st[c].joins).sum::<usize>();
                let (rn, jn) = if bd.md.net_ok(n, &free) { (free.clone(), fj) } else { self.route_net(&bd, n, &nc, &rl, &comps, true, &mut meter) };
                let mut after = jn;
                let mut newj: Vec<(String, usize)> = vec![(n.clone(), jn)];
                if jn > 0 {
                    bd.md.add(n, &rn);
                    kept.insert(n.clone(), rn);
                }
                for c in &crossed {
                    let cc = comps_of[c].clone();
                    let cnc = netctx(c);
                    let (rc, jc) = self.route_net(&bd, c, &cnc, &rl, &cc, true, &mut meter);
                    after += jc;
                    newj.push((c.clone(), jc));
                    if jc > 0 {
                        bd.md.add(c, &rc);
                        kept.insert(c.clone(), rc);
                    }
                }
                if after > before && !meter.dead {
                    for (c, j) in newj {
                        let e = st.get_mut(&c).unwrap();
                        e.joins = j;
                        if c != *n {
                            e.ripped += 1;
                        }
                    }
                    n_rip += 1;
                    improved = true;
                } else {
                    for (c, _) in &newj {
                        kept.remove(c);
                    }
                    for (c, r) in saved {
                        if let Some(r) = r {
                            kept.insert(c, r);
                        }
                    }
                    bd.md.rebuild(&kept);
                    meter.tick(bd.md.new.items.len() as u64 / 8 + 1);
                }
            }
            if !improved {
                break;
            }
        }
        meter.flush();
        drop(meter);
        // maze fallback for what is still incomplete after the rip-up passes (and nets not reached)
        if self.fallback && !ctx.budget.exhausted() {
            let todo: Vec<String> = order.iter().filter(|n| st.get(*n).map(|s| s.joins + 1 < s.comps).unwrap_or(true)).cloned().collect();
            let todo: Vec<String> = todo.into_iter().filter(|n| comps_of.get(n).map(|c| c.len() >= 2).unwrap_or_else(|| net_roots(&obs, n, &rl).len() >= 2)).collect();
            if !todo.is_empty() {
                let fresh = maze.is_none();
                let (mz, kern) = maze.get_or_insert_with(|| {
                    let g = grid();
                    let kern = g.kernels(&rules);
                    (Maze::new(g), kern)
                });
                // walls of every kept route (the rip-up passes may have moved some)
                if fresh || n_rip > 0 {
                    for r in kept.values() {
                        wall_route(mz, r, kern, 0.75);
                    }
                }
                for n in &todo {
                    if ctx.budget.exhausted() {
                        break;
                    }
                    let pre = kept.get(n).cloned().unwrap_or_default();
                    let md = &bd.md;
                    let okf = |r: &NetRoute| md.net_ok(n, r);
                    if let Some((r, _)) = maze_net(mz, &obs, n, self.maze_via_cost, ctx, &pre, &okf) {
                        wall_route(mz, &r, kern, 0.75);
                        bd.md.add(n, &r);
                        kept.insert(n.clone(), r);
                        n_maze += 1;
                    }
                }
            }
        }
        ctx.event(self.name(), "done", serde_json::json!({"rooms_nets": n_rooms, "rip_tx": n_rip, "maze_nets": n_maze, "used": ctx.budget.used()}));
        if kept.is_empty() {
            return Ok(b.clone());
        }
        let ed = general::Edits { engine: self.name.clone(), rip_mode: "none".into(), routes: kept, no_merge: true, ..Default::default() };
        Ok(b.apply(&ed))
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::zoo::{fixtures, guard};
    use serde_json::json;

    fn legal(inp: &Board, out: &Board) {
        let ctx = Ctx::plain(0);
        let (_, ev) = guard::legality(inp, out, &ctx.rules(out));
        assert!(ev.is_empty(), "illegal: {ev:?}");
    }

    #[test]
    fn octagon_geometry() {
        let mut b = [BIG; 8];
        b[0] = 2.0;
        b[4] = 2.0;
        b[2] = 2.0;
        b[6] = 2.0;
        let p = oct_poly(&b);
        assert_eq!(p.len(), 4);
        assert!((area(&p) - 16.0).abs() < 1e-9);
        b[1] = 3.0; // x + y <= 3 cuts the corner (2, 2)
        let p = oct_poly(&b);
        assert_eq!(p.len(), 5);
        assert!((area(&p) - 15.5).abs() < 1e-9);
        let t = tight(&p);
        assert!((t[1] - 3.0).abs() < 1e-12 && (t[0] - 2.0).abs() < 1e-12);
        // every edge is one of the 8 directions
        for i in 0..p.len() {
            assert!(edge_dir(p[i], p[(i + 1) % p.len()]).is_some());
        }
        // overlap / touch
        let a = tight(&oct_poly(&[1.0, BIG, 1.0, BIG, 0.0, BIG, 0.0, BIG]));
        let c = tight(&oct_poly(&[2.0, BIG, 1.0, BIG, -1.0, BIG, 0.0, BIG]));
        assert!(!overlap(&a, &c, 1e-9), "touching squares do not overlap");
        let c2 = tight(&oct_poly(&[2.0, BIG, 1.0, BIG, -0.5, BIG, 0.0, BIG]));
        assert!(overlap(&a, &c2, 1e-9));
        // a half-plane cut keeps the seed side
        let mut bb = [1.0, BIG, 1.0, BIG, 1.0, BIG, 1.0, BIG];
        assert!(Space::cut(&mut bb, (0.0, 0.0), &[(0.8, 0.0)], 0.3));
        assert!((bb[0] - 0.5).abs() < 1e-12, "{bb:?}");
        assert!(!Space::cut(&mut bb, (0.0, 0.0), &[(0.1, 0.0)], 0.3), "seed inside the inflated obstacle");
    }

    #[test]
    fn routes_fixtures_legally_and_not_worse_than_greedy_lee() {
        let ctx = Ctx::plain(0);
        for (name, m) in fixtures::all() {
            let b = Board::new(m);
            let out = GridlessRooms::default().run(&b, &Ctx::plain(3)).unwrap();
            legal(&b, &out);
            let gl = crate::zoo::algos::greedy_lee::GreedyLee::default().run(&b, &Ctx::plain(3)).unwrap();
            let (u, ug) = (score::fast(&out, &ctx).unrouted, score::fast(&gl, &ctx).unrouted);
            eprintln!("{name}: gridless-rooms {u} greedy-lee {ug}");
            assert!(u <= ug, "{name}: {u} vs {ug}");
        }
    }

    #[test]
    fn rooms_alone_route_simple_boards() {
        let st = GridlessRooms { fallback: false, ..Default::default() };
        let ctx = Ctx::plain(0);
        for m in [fixtures::two_nets(), fixtures::crossing()] {
            let b = Board::new(m);
            let out = st.run(&b, &Ctx::plain(1)).unwrap();
            legal(&b, &out);
            assert_eq!(score::fast(&out, &ctx).unrouted, 0);
        }
        // a straight net is one segment, no vias
        let b = Board::new(fixtures::two_nets());
        let out = st.run(&b, &Ctx::plain(1)).unwrap();
        assert!(out.model().vias.is_empty());
        assert_eq!(out.model().tracks.iter().filter(|t| t.net == "SIG1").count(), 1, "{:?}", out.model().tracks);
    }

    /// A one-layer board with a channel between two pad rows that fits one track off the grid: the channel's
    /// centre lies between grid lines and the clearance leaves no slack for the grid's quantisation.
    fn channel_board(gap_slack: f64) -> crate::model::Model {
        // track 0.2, clearance 0.2: a track needs a free gap of 0.2 + 2 * 0.2 = 0.6 between copper
        let gap = 0.6 + gap_slack;
        let yc = 10.0 + 0.0371; // off-grid centre line
        let (y_lo, y_hi) = (yc - gap / 2.0, yc + gap / 2.0);
        let mut pads = vec![];
        let mut k = 0;
        // the rows span the board: the channel is the only way between the two SIG pads
        for i in 0..27 {
            let x = 0.65 + i as f64 * 0.7;
            for y in [y_lo - 0.25, y_hi + 0.25] {
                k += 1;
                let net = format!("B{k}");
                pads.push(json!({"num": format!("{k}"), "net": net, "x": x, "y": y, "w": 0.5, "h": 0.5, "layers": ["F.Cu"], "type": "smd",
                    "poly": [[x - 0.25, y - 0.25], [x + 0.25, y - 0.25], [x + 0.25, y + 0.25], [x - 0.25, y + 0.25]]}));
            }
        }
        let mut nets: serde_json::Map<String, serde_json::Value> = (1..=k).map(|i| (format!("B{i}"), json!({"class": "Default"}))).collect();
        nets.insert("SIG".into(), json!({"class": "Default"}));
        let sig = |x: f64| json!({"num": "1", "net": "SIG", "x": x, "y": yc, "w": 0.2, "h": 0.2, "layers": ["F.Cu"], "type": "smd",
            "poly": [[x - 0.1, yc - 0.1], [x + 0.1, yc - 0.1], [x + 0.1, yc + 0.1], [x - 0.1, yc + 0.1]]});
        serde_json::from_value(json!({
            "layers": [{"id": 0, "name": "F.Cu"}],
            "rules": {"copper_edge": 0.3, "hole_clearance": 0.25, "hole_to_hole": 0.25, "min_clearance": 0.0, "min_track": 0.1, "min_via_d": 0.4, "min_drill": 0.2},
            "netclasses": {"Default": {"clearance": 0.2, "track": 0.2, "via_d": 0.6, "via_drill": 0.3}},
            "nets": nets,
            "outline": [{"outer": [[0, 0], [20, 0], [20, 20], [0, 20]], "holes": []}],
            "outline_bbox": [0, 0, 20, 20],
            "footprints": [
                {"ref": "U1", "x": 10.0, "y": 10.0, "side": "F", "bbox": [0.3, 9.0, 19.7, 11.0], "pads": pads},
                {"ref": "J1", "x": 2.0, "y": yc, "side": "F", "bbox": [1.5, yc - 0.5, 2.5, yc + 0.5], "pads": [sig(2.0)]},
                {"ref": "J2", "x": 18.0, "y": yc, "side": "F", "bbox": [17.5, yc - 0.5, 18.5, yc + 0.5], "pads": [sig(18.0)]}
            ],
            "tracks": [], "vias": [], "zones": []
        }))
        .unwrap()
    }

    #[test]
    fn fits_an_off_grid_channel() {
        let m = channel_board(0.004);
        let b = Board::new(m);
        let ctx = Ctx::plain(0);
        let st = GridlessRooms { fallback: false, ..Default::default() };
        let out = st.run(&b, &Ctx::plain(1)).unwrap();
        legal(&b, &out);
        let u = score::fast(&out, &ctx).unrouted;
        let gl = crate::zoo::algos::greedy_lee::GreedyLee::default().run(&b, &Ctx::plain(1)).unwrap();
        let ug = score::fast(&gl, &ctx).unrouted;
        eprintln!("channel: gridless-rooms {u}, greedy-lee {ug}");
        assert_eq!(u, 0, "the room router threads the channel");
    }

    #[test]
    fn earlier_nets_block_later_ones_and_rip_up_is_legal() {
        let mut m = fixtures::crossing_n(3, 4.0);
        m.layers.retain(|l| l.name == "F.Cu");
        let b = Board::new(m);
        let out = GridlessRooms { fallback: false, ..Default::default() }.run(&b, &Ctx::plain(2)).unwrap();
        legal(&b, &out);
        let out = GridlessRooms::default().run(&b, &Ctx::plain(2)).unwrap();
        legal(&b, &out);
    }

    #[test]
    fn deterministic_and_no_change_when_nothing_to_do() {
        let b = Board::new(fixtures::crossing_n(6, 2.0));
        let a = GridlessRooms::default().run(&b, &Ctx::plain(5)).unwrap();
        let c = GridlessRooms::default().run(&b, &Ctx::plain(5)).unwrap();
        assert_eq!(a.hex(), c.hex());
        for m in [fixtures::routed(), fixtures::empty_netlist()] {
            let b = Board::new(m);
            let out = GridlessRooms::default().run(&b, &Ctx::plain(0)).unwrap();
            assert_eq!(out.hex(), b.hex());
        }
    }
}
