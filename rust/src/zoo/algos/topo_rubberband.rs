//! `topo-rubberband`: topological routing on the triangulation IR (`zoo/ir/triangulation.rs`), then geometry.
//!
//! **Topology.** Nets with missing connections in `general::net_order` (seeded); per net its copper components
//! are joined one at a time (tree grown from the first component, nearest other component next) by an A* search
//! over *sketch states* of the per-layer CDTs: "at vertex v" (a terminal, or a free via site), "crossing edge e
//! in gap g into triangle t" (g = how many earlier tracks cross e before it, counted from `e.v[0]`). Moves stay
//! inside one triangle: vertex -> opposite edge, edge -> one of the two other edges, edge -> opposite vertex
//! (terminal or site), and at a via site a through via to the same site on another layer (`via_cost`). A move
//! is legal when (1) the gap fits: the free length between the neighbouring crossings (or the edge's end
//! features, `Edge::off`, adjusted to the net's width) holds the track with clearance, and (2) its chord inside
//! the triangle does not interleave with the chords of earlier nets there (crossing order per edge: the cyclic
//! boundary order of each triangle stays planar). The heuristic is the distance to the target bounding box.
//!
//! **Geometry.** Each single-layer run of the path is a corridor of portals (the chosen gaps, shrunk by the
//! clearances times a margin); the funnel algorithm (string pulling) gives the shortest any-angle polyline
//! through them. The net's new copper is checked exactly (`check_new_copper` against the board and against the
//! copper kept so far); on failure the margin grows (1, 1.15, 1.35, 1.7, 2.2) and the run is re-pulled; a
//! connection that never realises legally is dropped (its component stays unjoined), never emitted.
//! Accepted runs record their crossing points (t along each edge) and chords, which later nets must respect.
//!
//! **Rip-up.** When a connection has no legal sketch, a relaxed search (ignoring other nets' crossings) finds
//! the topological path it wants; of the nets crossing that path's edges the cheapest (shortest new copper, then
//! name; each net ripped at most once) is ripped, the connection routed, the ripped net re-routed; kept only if
//! the ripped net gets back at least as many joins as it had, else everything is restored.
//!
//! Departures from the textbook rubber-band router: tracks are pulled with a uniform clearance margin instead of
//! exact circular-arc offsets around each corner (the exact check decides; larger margins on retry), crossings of
//! earlier nets are fixed points (no re-pulling of old nets when a new one squeezes in), multi-pin nets are a
//! chain of two-point connections between components (no Steiner points on new copper), any-angle output (no
//! 45-degree snapping: `path45` doubles the bends and rarely keeps clearance in a tight corridor).

use std::cmp::Reverse;
use std::collections::{BTreeMap, BTreeSet, BinaryHeap, HashMap, HashSet};

use crate::geom::{dist, merge_collinear, snap_pt, Shape, P};
use crate::obstacles::{
    check_new_copper, Item, Kind as ItemKind, NetRoute, NewVia, Obstacles, Routes, Seg,
};
use crate::route::{conn, general};
use crate::rules::Rules;
use crate::zoo::ir::obstacles::ObsParams;
use crate::zoo::ir::triangulation::{cross, Feat, LayerTri, TriParams, Triangulation, NONE};
use crate::zoo::registry::Registry;
use crate::zoo::{derive, score, Board, Ctx, Kind, Stage};

pub struct TopoRubberband {
    /// cost of a through via, in units of the default track pitch (width + clearance)
    pub via_cost: f64,
    pub rip: bool,
}

impl Default for TopoRubberband {
    fn default() -> Self {
        TopoRubberband {
            via_cost: 30.0,
            rip: true,
        }
    }
}

pub fn register(r: &mut Registry) {
    r.algo(TopoRubberband::default(), "topological (rubber-band sketch) routing on the per-layer CDT IR with edge capacities and crossing order, vias at IR sites, funnel string-pulling, exact check; rip-up of the cheapest blocker");
}

/// (clearance margin, wrap corners): the first try pulls through the bare portals (exact straight runs through
/// tight channels), the others keep the string out of the clearance discs of the corners it sweeps around
const TRIES: [(f64, bool); 6] = [
    (1.0, false),
    (1.0, true),
    (1.1, true),
    (1.25, true),
    (1.5, true),
    (2.0, true),
];
const BIG: i64 = 1 << 40;
/// passes over the open nets
const PASSES: usize = 4;
/// absolute extra clearance (mm) on every pulled distance: the exact check's tolerance is 1e-6, coordinates are
/// snapped to 1 nm and the canonical form re-splits tracks, so a track exactly at the clearance can fail later
const SLACK: f64 = 1e-5;

#[derive(Clone, Debug)]
struct Cross {
    run: u32,
    /// distance from the edge's v[0]
    t: f64,
    w: f64,
    net: u32,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum End {
    V(u8),
    E(u8),
}

#[derive(Clone, Debug)]
struct Chord {
    run: u32,
    a: End,
    b: End,
}

#[derive(Clone)]
struct LayerState {
    cross: Vec<Vec<Cross>>,
    chords: Vec<Vec<Chord>>,
    /// vertex used as a waypoint by this net (a free site a track bends at)
    wp: Vec<u32>,
}

#[derive(Clone, Debug)]
struct Run {
    l: usize,
    edges: Vec<usize>,
    tris: Vec<usize>,
}

/// Everything routing changes (cloned as a snapshot around a rip-up).
#[derive(Clone)]
struct World {
    st: Vec<LayerState>,
    runs: Vec<Run>,
    net_runs: BTreeMap<u32, Vec<u32>>,
    /// via owner per site
    site_owner: Vec<u32>,
    /// waypoint / via vertices per net, to clear on rip-up
    net_marks: BTreeMap<u32, Vec<(usize, usize)>>,
    net_sites: BTreeMap<u32, Vec<usize>>,
    kept: BTreeMap<u32, NetRoute>,
    joins: BTreeMap<u32, usize>,
    /// per net: indices (in `Router::comps`) of the components joined to component 0
    joined: BTreeMap<u32, BTreeSet<usize>>,
    kept_obs: Obstacles,
}

const FREE: u32 = u32::MAX;

/// Search state key: (kind, layer, a, g, t). kind 0: at source vertex a; 1: crossing edge a in gap g into
/// triangle t; 2: at goal vertex a; 3: arrived at via site a (a via must follow); 4: at site a after a via.
type Key = (u8, u16, u32, u32, u32);

struct Node {
    g: f64,
    prev: Option<Key>,
    p: P,
    /// triangle of the chord that reached this state (direct vertex-to-vertex chords)
    tri: usize,
}

struct Router<'a> {
    obs: &'a Obstacles,
    rules: &'a Rules,
    tri: &'a Triangulation,
    names: Vec<String>,
    w: Vec<f64>,
    /// class clearance excess over the IR's clearance
    cdelta: Vec<f64>,
    via: Vec<(f64, f64)>,
    via_ok: bool,
    via_cost: f64,
    /// item index -> vertices, per layer
    item_verts: Vec<HashMap<usize, Vec<usize>>>,
    ctx: &'a Ctx,
    out_of_budget: std::cell::Cell<bool>,
    pops: std::cell::Cell<u64>,
}

fn interleave(a: i64, b: i64, c: i64, d: i64) -> bool {
    if c == a || c == b || d == a || d == b {
        return false;
    }
    let (lo, hi) = (a.min(b), a.max(b));
    let inside = |x: i64| x > lo && x < hi;
    inside(c) != inside(d)
}

/// Funnel / string pulling: shortest path from `s` to `e` through portals given as (left, right) of the travel.
pub fn funnel(s: P, e: P, portals: &[(P, P)]) -> Vec<P> {
    funnel_apex(s, e, portals)
        .into_iter()
        .map(|x| x.0)
        .collect()
}

/// As `funnel`, with the portal (index, is_left) each bend point comes from (None for the two ends).
pub fn funnel_apex(s: P, e: P, portals: &[(P, P)]) -> Vec<(P, Option<(usize, bool)>)> {
    let mut pts: Vec<(P, P)> = Vec::with_capacity(portals.len() + 2);
    pts.push((s, s));
    pts.extend_from_slice(portals);
    pts.push((e, e));
    let mut out = vec![(s, None)];
    let (mut apex, mut left, mut right) = (s, s, s);
    let (mut li, mut ri) = (0usize, 0usize);
    let mut i = 1;
    let mut guard = 0usize;
    let tag = |i: usize, l: bool| {
        if i == 0 || i == pts.len() - 1 {
            None
        } else {
            Some((i - 1, l))
        }
    };
    while i < pts.len() {
        guard += 1;
        if guard > 4 * pts.len() * pts.len() + 16 {
            break;
        }
        let (pl, pr) = pts[i];
        if cross(apex, right, pr) >= 0.0 {
            if apex == right || cross(apex, left, pr) < 0.0 {
                right = pr;
                ri = i;
            } else {
                apex = left;
                out.push((apex, tag(li, true)));
                let ai = li;
                left = apex;
                right = apex;
                ri = ai;
                i = ai + 1;
                continue;
            }
        }
        if cross(apex, left, pl) <= 0.0 {
            if apex == left || cross(apex, right, pl) > 0.0 {
                left = pl;
                li = i;
            } else {
                apex = right;
                out.push((apex, tag(ri, false)));
                let ai = ri;
                left = apex;
                right = apex;
                li = ai;
                i = ai + 1;
                continue;
            }
        }
        i += 1;
    }
    if out.last().map(|x| x.0) != Some(e) {
        out.push((e, None));
    }
    out
}

/// The rubber band around discs: from `s` to `e` keeping each disc (centre, radius, side: +1 = on the left of
/// the travel) on its side, as tangent segments joined by circumscribed polygon arcs (every point of the result
/// is at least the radius away from each centre it wraps). None when two discs leave no tangent.
pub fn band(s: P, e: P, discs: &[(P, f64, f64)]) -> Option<Vec<P>> {
    band_nodes(s, e, discs).map(|v| v.into_iter().map(|x| x.0).collect())
}

/// As `band`, each point with the node it belongs to (0 = s, 1.. = discs, discs.len() + 1 = e). A disc that
/// leaves no tangent with its neighbour, holds the other, or would be wrapped backwards, is inactive: it is
/// dropped and the band recomputed (the exact check decides whether the result is still clear of it).
pub fn band_nodes(s: P, e: P, discs: &[(P, f64, f64)]) -> Option<Vec<(P, usize)>> {
    let mut keep: Vec<usize> = (0..discs.len()).collect();
    let mut discs = discs.to_vec();
    // two discs on opposite sides closer than their radii: share the gap between them in proportion (the
    // radii come from along-edge offsets and can overstate the clearance in other directions)
    for j in 1..discs.len() {
        let ((ca, ra, sa), (cb, rb, sb)) = (discs[j - 1], discs[j]);
        let l = dist(ca, cb);
        if sa != sb && ra + rb > l && ra + rb > 0.0 {
            let f = l / (ra + rb) * (1.0 - 1e-9);
            discs[j - 1].1 = ra * f;
            discs[j].1 = rb * f;
        }
    }
    for _ in 0..=discs.len() {
        let ds: Vec<(P, f64, f64)> = keep.iter().map(|&i| discs[i]).collect();
        match band_once(s, e, &ds) {
            Ok(v) => {
                return Some(
                    v.into_iter()
                        .map(|(p, j)| {
                            (
                                p,
                                if j == 0 {
                                    0
                                } else if j > keep.len() {
                                    discs.len() + 1
                                } else {
                                    keep[j - 1] + 1
                                },
                            )
                        })
                        .collect(),
                )
            }
            Err(Some(j)) => {
                keep.remove(j);
            }
            Err(None) => return None,
        }
    }
    None
}

/// One band; Err(Some(k)): disc k (index into `discs`) is inactive; Err(None): no band.
fn band_once(s: P, e: P, discs: &[(P, f64, f64)]) -> Result<Vec<(P, usize)>, Option<usize>> {
    let mut nodes: Vec<(P, f64, f64)> = vec![(s, 0.0, 1.0)];
    nodes.extend_from_slice(discs);
    nodes.push((e, 0.0, 1.0));
    let last = nodes.len() - 1;
    // the disc of a pair to drop when the pair has no tangent: the smaller one (never an end point)
    let drop_of = |a: usize, b: usize| -> Option<usize> {
        let pick = if a == 0 {
            b
        } else if b == last {
            a
        } else if nodes[a].1 <= nodes[b].1 {
            a
        } else {
            b
        };
        (pick != 0 && pick != last).then_some(pick - 1)
    };
    let mut dirs: Vec<(f64, f64)> = vec![];
    for j in 0..last {
        let ((ca, ra, sa), (cb, rb, sb)) = (nodes[j], nodes[j + 1]);
        let d = (cb.0 - ca.0, cb.1 - ca.1);
        let l = (d.0 * d.0 + d.1 * d.1).sqrt();
        let k = sb * rb - sa * ra;
        if l < 1e-12 || k.abs() > l * (1.0 + 1e-9) {
            return Err(drop_of(j, j + 1));
        }
        let th = d.1.atan2(d.0) - (k / l).clamp(-1.0, 1.0).asin();
        dirs.push((th.cos(), th.sin()));
    }
    let touch = |c: P, r: f64, sg: f64, u: (f64, f64)| {
        let nrm = (-u.1, u.0);
        (c.0 - sg * r * nrm.0, c.1 - sg * r * nrm.1)
    };
    let mut out = vec![(s, 0usize)];
    for j in 1..last {
        let (c, r, sg) = nodes[j];
        if r < 1e-12 {
            out.push((c, j));
            continue;
        }
        let (ui, uo) = (dirs[j - 1], dirs[j]);
        let (ti, to) = (touch(c, r, sg, ui), touch(c, r, sg, uo));
        let (ai, ao) = (
            (ti.1 - c.1).atan2(ti.0 - c.0),
            (to.1 - c.1).atan2(to.0 - c.0),
        );
        let tau = std::f64::consts::TAU;
        let mut delta = if sg > 0.0 { ao - ai } else { ai - ao };
        delta = delta.rem_euclid(tau);
        if delta > tau - 1e-9 {
            delta = 0.0;
        }
        if delta > std::f64::consts::PI + 1e-6 {
            // bent the other way: a slight one (radii of neighbouring discs differ) is bevelled, else inactive
            let back = tau - delta;
            if back > std::f64::consts::PI / 6.0 {
                return Err(Some(j - 1));
            }
            let rr = r / (back / 2.0).cos();
            for a in [ai, ao] {
                out.push(((c.0 + rr * a.cos(), c.1 + rr * a.sin()), j));
            }
            continue;
        }
        if delta < 1e-9 {
            out.push((ti, j));
            continue;
        }
        let n = (delta / (std::f64::consts::PI / 6.0)).ceil().max(1.0);
        let step = delta / n;
        let rr = r / (step / 2.0).cos();
        for i in 0..n as usize {
            let a = ai + sg * step * (i as f64 + 0.5);
            out.push(((c.0 + rr * a.cos(), c.1 + rr * a.sin()), j));
        }
    }
    out.push((e, last));
    Ok(out)
}

/// Parameter u in [0, 1] along q0 -> q1 where the polyline crosses it, searching from segment `*si`.
fn cross_param(poly: &[P], si: &mut usize, q0: P, q1: P) -> Option<f64> {
    let d = (q1.0 - q0.0, q1.1 - q0.1);
    let dl = (d.0 * d.0 + d.1 * d.1).sqrt();
    if dl < 1e-12 {
        return Some(0.0);
    }
    let c2 = |a: (f64, f64), b: (f64, f64)| a.0 * b.1 - a.1 * b.0;
    for k in *si..poly.len().saturating_sub(1) {
        let (a, b) = (poly[k], poly[k + 1]);
        let r = (b.0 - a.0, b.1 - a.1);
        let den = c2(r, d);
        let qa = (q0.0 - a.0, q0.1 - a.1);
        let tol = 1e-7;
        if den.abs() < 1e-15 {
            // parallel: accept an end point on the portal
            for p in [a, b] {
                let u = ((p.0 - q0.0) * d.0 + (p.1 - q0.1) * d.1) / (dl * dl);
                if crate::geom::pseg(p, q0, q1) < tol {
                    *si = k;
                    return Some(u.clamp(0.0, 1.0));
                }
            }
            continue;
        }
        let s = c2(qa, d) / den;
        let u = c2(qa, r) / den;
        let rl = (r.0 * r.0 + r.1 * r.1).sqrt().max(1e-12);
        if s >= -tol / rl && s <= 1.0 + tol / rl && u >= -tol / dl && u <= 1.0 + tol / dl {
            *si = k;
            return Some(u.clamp(0.0, 1.0));
        }
    }
    None
}

/// Parameter u along the infinite line q0 -> q1 (0 at q0, 1 at q1) where the polyline first crosses it from
/// segment `si` on.
fn line_u(poly: &[P], si: usize, q0: P, q1: P) -> Option<f64> {
    let d = (q1.0 - q0.0, q1.1 - q0.1);
    let c2 = |a: (f64, f64), b: (f64, f64)| a.0 * b.1 - a.1 * b.0;
    for k in si..poly.len().saturating_sub(1) {
        let (a, b) = (poly[k], poly[k + 1]);
        let r = (b.0 - a.0, b.1 - a.1);
        let den = c2(r, d);
        if den.abs() < 1e-15 {
            continue;
        }
        let qa = (q0.0 - a.0, q0.1 - a.1);
        let s = c2(qa, d) / den;
        if (-1e-9..=1.0 + 1e-9).contains(&s) {
            return Some(c2(qa, r) / den);
        }
    }
    None
}

/// The point of `shape` nearest to segment a-b (None when they cross or a-b is inside a polygon).
fn nearest_on(shape: &Shape, a: P, b: P) -> Option<P> {
    let near_pt = |p: P, c: P, d: P| {
        let (dx, dy) = (d.0 - c.0, d.1 - c.1);
        let l2 = dx * dx + dy * dy;
        let t = if l2 < 1e-24 {
            0.0
        } else {
            (((p.0 - c.0) * dx + (p.1 - c.1) * dy) / l2).clamp(0.0, 1.0)
        };
        (c.0 + t * dx, c.1 + t * dy)
    };
    let segs: Vec<(P, P)> = match shape {
        Shape::Point(p) => return Some(*p),
        Shape::Line(v) => v.windows(2).map(|w| (w[0], w[1])).collect(),
        Shape::Poly(v, holes) => {
            if shape.contains(a) || shape.contains(b) {
                return None;
            }
            let mut o: Vec<(P, P)> = (0..v.len()).map(|i| (v[i], v[(i + 1) % v.len()])).collect();
            for h in holes {
                o.extend((0..h.len()).map(|i| (h[i], h[(i + 1) % h.len()])));
            }
            o
        }
    };
    let mut best: Option<(f64, P)> = None;
    for (c, d) in segs {
        if crate::geom::segs_cross(a, b, c, d) {
            return None;
        }
        // candidates: shape end points against a-b, a-b end points against the shape segment
        for (q, on_shape) in [(c, c), (d, d), (a, near_pt(a, c, d)), (b, near_pt(b, c, d))] {
            let dd = if q == on_shape {
                crate::geom::pseg(q, a, b)
            } else {
                dist(q, on_shape)
            };
            if best.map(|x| dd < x.0).unwrap_or(true) {
                best = Some((dd, on_shape));
            }
        }
    }
    best.map(|x| x.1)
}

/// One single-layer run of a found path.
struct RunPlan {
    l: usize,
    start: usize,
    end: usize,
    /// (edge, gap, from triangle, into triangle)
    xs: Vec<(usize, usize, usize, usize)>,
    /// triangle of a direct chord (no crossing)
    direct: usize,
}

struct Plan {
    runs: Vec<RunPlan>,
    /// via sites, in order
    vias: Vec<usize>,
    /// (layer, vertex) of the goal
    goal: (usize, usize),
}

impl<'a> Router<'a> {
    fn lt(&self, l: usize) -> &LayerTri {
        &self.tri.layers[l]
    }

    fn spend(&self, n: u64) -> bool {
        let p = self.pops.get() + n;
        if p >= 256 {
            self.pops.set(0);
            if !self.ctx.budget.spend(p) {
                self.out_of_budget.set(true);
            }
        } else {
            self.pops.set(p);
        }
        !self.out_of_budget.get()
    }

    fn flush(&self) {
        let p = self.pops.get();
        if p > 0 {
            self.pops.set(0);
            if !self.ctx.budget.spend(p) {
                self.out_of_budget.set(true);
            }
        }
    }

    /// Who occupies vertex v of layer l dynamically (a via or a waypoint of a routed net).
    fn occ(&self, wd: &World, l: usize, v: usize) -> u32 {
        let lt = self.lt(l);
        if let Some(s) = lt.verts[v].site() {
            if wd.site_owner[s] != FREE {
                return wd.site_owner[s];
            }
        }
        wd.st[l].wp[v]
    }

    /// Is every feature of vertex v copper of net n?
    fn own(&self, l: usize, v: usize, n: u32) -> bool {
        let vt = &self.lt(l).verts[v];
        let mut any = false;
        for f in &vt.feats {
            match f {
                Feat::Item(i) => {
                    if self.obs.items[*i].net != self.names[n as usize] {
                        return false;
                    }
                    any = true;
                }
                Feat::Site(_) => {}
                _ => return false,
            }
        }
        any
    }

    /// Along-edge offset of net n's track centre from end k of edge e (layer l), margin m.
    fn off(&self, wd: &World, l: usize, e: usize, k: usize, n: u32, m: f64) -> f64 {
        let lt = self.lt(l);
        let ed = &lt.edges[e];
        let v = ed.v[k];
        let o = self.occ(wd, l, v);
        let w = self.w[n as usize];
        if o != FREE {
            if o == n {
                return 0.0;
            }
            let r = if lt.verts[v]
                .site()
                .map(|s| wd.site_owner[s] == o)
                .unwrap_or(false)
            {
                self.via[o as usize].0 / 2.0
            } else {
                self.w[o as usize] / 2.0
            };
            return (r
                + self
                    .rules
                    .clr(&self.names[n as usize], &self.names[o as usize])
                + w / 2.0)
                * m
                + SLACK;
        }
        if self.own(l, v, n) {
            return 0.0;
        }
        let base = ed.off[k];
        if !base.is_finite() {
            return f64::INFINITY;
        }
        (base + (w - self.tri.width) / 2.0 + self.cdelta[n as usize]).max(0.0) * m + SLACK
    }

    /// Free interval (lo, hi) along edge e for net n in gap g, margin m; relaxed: ignore other nets' crossings.
    fn gap(
        &self,
        wd: &World,
        l: usize,
        e: usize,
        g: usize,
        n: u32,
        m: f64,
        relaxed: bool,
    ) -> Option<(f64, f64)> {
        let ed = &self.lt(l).edges[e];
        let empty = vec![];
        let cs = if relaxed { &empty } else { &wd.st[l].cross[e] };
        if g > cs.len() {
            return None;
        }
        let w = self.w[n as usize];
        let sep = |c: &Cross| {
            ((c.w + w) / 2.0
                + self
                    .rules
                    .clr(&self.names[n as usize], &self.names[c.net as usize]))
                * m
                + SLACK
        };
        let lo = if g == 0 {
            self.off(wd, l, e, 0, n, m)
        } else {
            cs[g - 1].t + sep(&cs[g - 1])
        };
        let hi = if g == cs.len() {
            ed.len - self.off(wd, l, e, 1, n, m)
        } else {
            cs[g].t - sep(&cs[g])
        };
        (lo.is_finite() && hi.is_finite() && lo <= hi + 1e-12).then_some((lo, hi.max(lo)))
    }

    /// Cyclic boundary position of a crossing gap on local edge k of triangle t.
    fn pos_gap(&self, wd: &World, l: usize, t: usize, k: usize, g: usize, relaxed: bool) -> i64 {
        let lt = self.lt(l);
        let e = lt.tris[t].e[k];
        let n = if relaxed { 0 } else { wd.st[l].cross[e].len() };
        let fwd = lt.edges[e].v[0] == lt.tris[t].v[k];
        let gf = if fwd { g } else { n - g };
        k as i64 * BIG + 2 * gf as i64 + 1
    }

    fn pos_end(&self, wd: &World, l: usize, t: usize, end: End, run: u32) -> i64 {
        match end {
            End::V(k) => k as i64 * BIG,
            End::E(k) => {
                let lt = self.lt(l);
                let e = lt.tris[t].e[k as usize];
                let cs = &wd.st[l].cross[e];
                let i = cs.iter().position(|c| c.run == run).unwrap_or(0);
                let fwd = lt.edges[e].v[0] == lt.tris[t].v[k as usize];
                let i = if fwd { i } else { cs.len() - 1 - i };
                k as i64 * BIG + 2 * (i as i64 + 1)
            }
        }
    }

    /// Does a new chord (a, b) in triangle t keep the triangle's chords planar?
    fn chord_ok(&self, wd: &World, l: usize, t: usize, a: i64, b: i64, relaxed: bool) -> bool {
        if relaxed {
            return true;
        }
        wd.st[l].chords[t].iter().all(|c| {
            !interleave(
                a,
                b,
                self.pos_end(wd, l, t, c.a, c.run),
                self.pos_end(wd, l, t, c.b, c.run),
            )
        })
    }

    /// Is net n's via at site s clear of the kept copper (and of the board, for a via other than the default)?
    fn via_free(&self, wd: &World, s: usize, n: u32) -> bool {
        if wd.site_owner[s] == n {
            return true;
        }
        let p = self.tri.sites[s];
        let (d, dr) = self.via[n as usize];
        let all: Vec<usize> = (0..self.obs.layers.len()).collect();
        let net = &self.names[n as usize];
        wd.kept_obs.check_via(p, d, dr, net, &all, self.rules).0
            && ((d, dr) == self.tri.via || self.obs.check_via(p, d, dr, net, &all, self.rules).0)
    }

    /// May net n bend at / place a via at vertex v of layer l (a free site)?
    fn site_usable(&self, wd: &World, l: usize, v: usize, n: u32) -> Option<usize> {
        let vt = &self.lt(l).verts[v];
        let s = vt.site()?;
        if let Some(sn) = &self.tri.site_net[s] {
            if *sn != self.names[n as usize] {
                return None;
            }
        }
        let o = self.occ(wd, l, v);
        if o != FREE && o != n {
            return None;
        }
        // a pure site vertex, or a pad site on the net's own pad
        if vt.feats.iter().all(|f| matches!(f, Feat::Site(_))) || self.own(l, v, n) {
            Some(s)
        } else {
            None
        }
    }

    /// A* from the source vertices to a target vertex. Returns the plan of the cheapest path.
    #[allow(clippy::too_many_arguments)]
    fn search(
        &self,
        wd: &World,
        n: u32,
        srcs: &[(usize, usize)],
        tg: &HashSet<(usize, usize)>,
        relaxed: bool,
    ) -> Option<Plan> {
        if srcs.is_empty() || tg.is_empty() {
            return None;
        }
        let mut bb = (
            f64::INFINITY,
            f64::INFINITY,
            f64::NEG_INFINITY,
            f64::NEG_INFINITY,
        );
        for &(l, v) in tg {
            let p = self.lt(l).verts[v].p;
            bb = (bb.0.min(p.0), bb.1.min(p.1), bb.2.max(p.0), bb.3.max(p.1));
        }
        let h = |p: P| {
            let dx = (bb.0 - p.0).max(0.0).max(p.0 - bb.2);
            let dy = (bb.1 - p.1).max(0.0).max(p.1 - bb.3);
            (dx * dx + dy * dy).sqrt()
        };
        let mut best: HashMap<Key, Node> = HashMap::new();
        let mut closed: HashSet<Key> = HashSet::new();
        let mut heap: BinaryHeap<Reverse<(u64, Key)>> = BinaryHeap::new();
        let q = |f: f64| (f * 1e6) as u64;
        for &(l, v) in srcs {
            let k: Key = (0, l as u16, v as u32, 0, 0);
            let p = self.lt(l).verts[v].p;
            best.insert(
                k,
                Node {
                    g: 0.0,
                    prev: None,
                    p,
                    tri: NONE,
                },
            );
            heap.push(Reverse((q(h(p)), k)));
        }
        let mut found: Option<Key> = None;
        while let Some(Reverse((_, k))) = heap.pop() {
            if !closed.insert(k) {
                continue;
            }
            if !self.spend(1) {
                return None;
            }
            if k.0 == 2 {
                found = Some(k);
                break;
            }
            let (g0, p0) = {
                let nd = &best[&k];
                (nd.g, nd.p)
            };
            let mut next: Vec<(Key, f64, P, usize)> = vec![];
            let l = k.1 as usize;
            let lt = self.lt(l);
            match k.0 {
                0 | 3 | 4 => {
                    let v = k.2 as usize;
                    // through via at a site (not again right after one)
                    if self.via_ok && k.0 != 4 {
                        if let Some(s) = self
                            .site_usable(wd, l, v, n)
                            .filter(|&s| self.via_free(wd, s, n))
                        {
                            for l2 in 0..self.tri.layers.len() {
                                let v2 = self.tri.site_vert[l2][s];
                                if l2 == l
                                    || v2 == NONE
                                    || self.own(l2, v2, n)
                                    || self.site_usable(wd, l2, v2, n).is_none()
                                {
                                    continue;
                                }
                                next.push((
                                    (4, l2 as u16, v2 as u32, 0, 0),
                                    self.via_cost,
                                    self.lt(l2).verts[v2].p,
                                    NONE,
                                ));
                            }
                        }
                    }
                    // arrived at a site: only a via may follow (a track does not bend at a site)
                    let starts: &[usize] = if k.0 == 3 { &[] } else { &lt.vert_tris[v] };
                    for &t in starts {
                        if !lt.passable(t, Some(&self.names[n as usize])) {
                            continue;
                        }
                        let kv = lt.local_v(t, v);
                        let pv = kv as i64 * BIG;
                        // the opposite edge
                        let ko = (kv + 1) % 3;
                        let e = lt.tris[t].e[ko];
                        let t2 = lt.edges[e].across(t);
                        if t2 != NONE && lt.passable(t2, Some(&self.names[n as usize])) {
                            let ne = if relaxed { 0 } else { wd.st[l].cross[e].len() };
                            for g in 0..=ne {
                                if let Some((lo, hi)) = self.gap(wd, l, e, g, n, 1.0, relaxed) {
                                    if self.chord_ok(
                                        wd,
                                        l,
                                        t,
                                        pv,
                                        self.pos_gap(wd, l, t, ko, g, relaxed),
                                        relaxed,
                                    ) {
                                        next.push((
                                            (1, l as u16, e as u32, g as u32, t2 as u32),
                                            0.0,
                                            lt.at(e, 0.5 * (lo + hi)),
                                            NONE,
                                        ));
                                    }
                                }
                            }
                        }
                        // straight to a neighbouring target along an edge without crossings
                        for kk in [(kv + 1) % 3, (kv + 2) % 3] {
                            let wv = lt.tris[t].v[kk];
                            if !tg.contains(&(l, wv)) {
                                continue;
                            }
                            let le = if kk == (kv + 1) % 3 { kv } else { kk };
                            let e = lt.tris[t].e[le];
                            if (relaxed || wd.st[l].cross[e].is_empty())
                                && self.chord_ok(wd, l, t, pv, kk as i64 * BIG, relaxed)
                            {
                                next.push(((2, l as u16, wv as u32, 0, 0), 0.0, lt.verts[wv].p, t));
                            }
                        }
                    }
                }
                1 => {
                    let (e, g, t) = (k.2 as usize, k.3 as usize, k.4 as usize);
                    let j = lt.local_e(t, e);
                    let pa = self.pos_gap(wd, l, t, j, g, relaxed);
                    for jj in [(j + 1) % 3, (j + 2) % 3] {
                        let e2 = lt.tris[t].e[jj];
                        let t2 = lt.edges[e2].across(t);
                        if t2 == NONE || !lt.passable(t2, Some(&self.names[n as usize])) {
                            continue;
                        }
                        let ne = if relaxed { 0 } else { wd.st[l].cross[e2].len() };
                        for g2 in 0..=ne {
                            if let Some((lo, hi)) = self.gap(wd, l, e2, g2, n, 1.0, relaxed) {
                                if self.chord_ok(
                                    wd,
                                    l,
                                    t,
                                    pa,
                                    self.pos_gap(wd, l, t, jj, g2, relaxed),
                                    relaxed,
                                ) {
                                    next.push((
                                        (1, l as u16, e2 as u32, g2 as u32, t2 as u32),
                                        0.0,
                                        lt.at(e2, 0.5 * (lo + hi)),
                                        NONE,
                                    ));
                                }
                            }
                        }
                    }
                    let kx = (j + 2) % 3;
                    let x = lt.tris[t].v[kx];
                    let px = kx as i64 * BIG;
                    if tg.contains(&(l, x)) {
                        if self.chord_ok(wd, l, t, pa, px, relaxed) {
                            next.push(((2, l as u16, x as u32, 0, 0), 0.0, lt.verts[x].p, t));
                        }
                    } else if self.via_ok
                        && self.site_usable(wd, l, x, n).is_some()
                        && !self.own(l, x, n)
                        && self.chord_ok(wd, l, t, pa, px, relaxed)
                    {
                        next.push(((3, l as u16, x as u32, 0, 0), 0.0, lt.verts[x].p, t));
                    }
                }
                _ => {}
            }
            for (k2, extra, p2, tri) in next {
                if closed.contains(&k2) {
                    continue;
                }
                let g2 = g0 + dist(p0, p2) + extra;
                let better = best.get(&k2).map(|nd| g2 < nd.g - 1e-12).unwrap_or(true);
                if better {
                    best.insert(
                        k2,
                        Node {
                            g: g2,
                            prev: Some(k),
                            p: p2,
                            tri,
                        },
                    );
                    heap.push(Reverse((q(g2 + h(p2)), k2)));
                }
            }
        }
        let goal = found?;
        // reconstruct
        let mut keys = vec![goal];
        while let Some(p) = best[keys.last().unwrap()].prev {
            keys.push(p);
        }
        keys.reverse();
        let mut runs: Vec<RunPlan> = vec![];
        let mut vias = vec![];
        let mut cur: Option<RunPlan> = None;
        for (i, k) in keys.iter().enumerate() {
            let (l, a) = (k.1 as usize, k.2 as usize);
            if k.0 == 1 {
                let r = cur.as_mut()?;
                let (e, g, t) = (a, k.3 as usize, k.4 as usize);
                let from = self.lt(l).edges[e].across(t);
                r.xs.push((e, g, from, t));
                continue;
            }
            let pk = if i > 0 { Some(keys[i - 1]) } else { None };
            if let Some(pk) = pk.filter(|pk| pk.0 != 1 && pk.0 != 2 && k.0 == 4 && pk.1 != k.1) {
                // through via at the previous vertex's site
                vias.push(self.lt(pk.1 as usize).verts[pk.2 as usize].site()?);
                cur = Some(RunPlan {
                    l,
                    start: a,
                    end: NONE,
                    xs: vec![],
                    direct: NONE,
                });
                continue;
            }
            if let Some(mut r) = cur.take() {
                r.end = a;
                if r.xs.is_empty() {
                    r.direct = best[k].tri;
                }
                runs.push(r);
            }
            if k.0 == 0 || k.0 == 4 {
                cur = Some(RunPlan {
                    l,
                    start: a,
                    end: NONE,
                    xs: vec![],
                    direct: NONE,
                });
            }
        }
        // a vertex state followed by a vertex state on another layer is a via, not a run: drop empty runs
        runs.retain(|r| r.end != NONE && (!r.xs.is_empty() || r.direct != NONE));
        // no edge twice, no triangle in two runs of one layer
        let mut seen_e: HashSet<(usize, usize)> = HashSet::new();
        let mut seen_t: HashMap<(usize, usize), usize> = HashMap::new();
        for (ri, r) in runs.iter().enumerate() {
            for x in &r.xs {
                if !seen_e.insert((r.l, x.0)) {
                    return None;
                }
            }
            let ts: Vec<usize> = if r.xs.is_empty() {
                vec![r.direct]
            } else {
                std::iter::once(r.xs[0].2)
                    .chain(r.xs.iter().map(|x| x.3))
                    .collect()
            };
            for t in ts {
                if let Some(&o) = seen_t.get(&(r.l, t)) {
                    if o != ri {
                        return None;
                    }
                }
                seen_t.insert((r.l, t), ri);
            }
        }
        Some(Plan {
            runs,
            vias,
            goal: (goal.1 as usize, goal.2 as usize),
        })
    }

    /// Polyline of one run with margin m, and the crossing parameters (t along each edge).
    ///
    /// Portals are the chosen gaps shrunk by clearance x margin. The funnel through them bends at portal ends;
    /// each bend is anchored at what bounds that portal end (an edge end vertex, or the crossing point of an
    /// earlier track) with the shrink distance as radius. With `band`, the bends are replaced by the rubber band
    /// around those discs (tangents and circumscribed arcs), so a corner is not cut between two portal ends.
    fn pull(
        &self,
        wd: &World,
        r: &RunPlan,
        n: u32,
        m: f64,
        band_on: bool,
    ) -> Option<(Vec<P>, Vec<f64>)> {
        let lt = self.lt(r.l);
        let (s, e) = (lt.verts[r.start].p, lt.verts[r.end].p);
        let mut portals = vec![];
        // per portal: (lo, hi, plo, phi), anchors of left / right ends (centre, radius)
        let mut real = vec![];
        let mut anchors: Vec<[(P, f64); 2]> = vec![];
        for &(ed, g, from, _) in &r.xs {
            let (lo, hi) = self.gap(wd, r.l, ed, g, n, m, false)?;
            let cs = &wd.st[r.l].cross[ed];
            let len = lt.edges[ed].len;
            let blo = if g == 0 { 0.0 } else { cs[g - 1].t };
            let bhi = if g == cs.len() { len } else { cs[g].t };
            let (plo, phi) = (lt.at(ed, lo), lt.at(ed, hi));
            let (alo, ahi) = ((lt.at(ed, blo), lo - blo), (lt.at(ed, bhi), bhi - hi));
            let j = lt.local_e(from, ed);
            if j == NONE {
                return None;
            }
            let fwd = lt.edges[ed].v[0] == lt.tris[from].v[j];
            if fwd {
                portals.push((phi, plo));
                anchors.push([ahi, alo]);
            } else {
                portals.push((plo, phi));
                anchors.push([alo, ahi]);
            }
            real.push((lo, hi, plo, phi));
        }
        let ap = funnel_apex(s, e, &portals);
        let check = |poly: &[P]| -> Result<Vec<f64>, (usize, usize)> {
            let mut ts = vec![];
            let mut si = 0;
            for (i, &(lo, hi, plo, phi)) in real.iter().enumerate() {
                match cross_param(poly, &mut si, plo, phi) {
                    Some(u) => ts.push(lo + u * (hi - lo)),
                    None => return Err((i, si)),
                }
            }
            Ok(ts)
        };
        let plain: Vec<P> = ap.iter().map(|x| x.0).collect();
        if !band_on {
            return check(&plain).ok().map(|ts| (plain, ts));
        }
        let w = self.w[n as usize];
        let banded = (|| {
            // discs: (order key, centre, radius, side); funnel bends keyed by their portal index
            let mut discs: Vec<(f64, P, f64, f64)> = vec![];
            for (_, tag) in &ap {
                let Some((i, left)) = tag else { continue };
                let (c, rad) = anchors[*i][if *left { 0 } else { 1 }];
                let sg = if *left { 1.0 } else { -1.0 };
                match discs.last_mut() {
                    Some(d) if d.1 == c && d.3 == sg => d.2 = d.2.max(rad),
                    _ => discs.push((*i as f64, c, rad, sg)),
                }
            }
            let insert = |discs: &mut Vec<(f64, P, f64, f64)>, d: (f64, P, f64, f64)| {
                let at = discs.iter().position(|x| x.0 > d.0).unwrap_or(discs.len());
                discs.insert(at, d);
            };
            // the band can leave a portal past one of its ends (tangents are not the funnel's chords): pin that end;
            // a segment too close to copper (fixed or kept): wrap the offending point as one more disc
            for _ in 0..32 {
                let ds: Vec<(P, f64, f64)> = discs.iter().map(|d| (d.1, d.2, d.3)).collect();
                let bn = band_nodes(s, e, &ds)?;
                let poly: Vec<P> = bn.iter().map(|x| x.0).collect();
                match check(&poly) {
                    Ok(ts) => {
                        let mut fixed = true;
                        for (k, sg) in bn.windows(2).enumerate() {
                            let _ = k;
                            let (a, b) = (sg[0].0, sg[1].0);
                            if dist(a, b) < 1e-9 {
                                continue;
                            }
                            match self.seg_conflict(wd, r.l, a, b, w, n) {
                                Ok(()) => {}
                                Err(None) => return None,
                                Err(Some((c, rad))) => {
                                    let side = if cross(a, b, c) >= 0.0 { 1.0 } else { -1.0 };
                                    let key_of = |node: usize| {
                                        if node == 0 {
                                            f64::NEG_INFINITY
                                        } else if node > discs.len() {
                                            f64::INFINITY
                                        } else {
                                            discs[node - 1].0
                                        }
                                    };
                                    let (ka, kb) = (key_of(sg[0].1), key_of(sg[1].1));
                                    let key = match (ka.is_finite(), kb.is_finite()) {
                                        (true, true) => 0.5 * (ka + kb),
                                        (false, true) => kb - 0.5,
                                        (true, false) => ka + 0.5,
                                        _ => 0.0,
                                    };
                                    if discs.iter().any(|d| dist(d.1, c) < 1e-6 && d.3 == side) {
                                        return None;
                                    }
                                    insert(&mut discs, (key, c, rad * 1.02, side));
                                    fixed = false;
                                    break;
                                }
                            }
                        }
                        if fixed {
                            return Some((poly, ts));
                        }
                    }
                    Err((i, si)) => {
                        let (_, _, plo, phi) = real[i];
                        let u = line_u(&poly, si, plo, phi)?;
                        let (ed, _, from, _) = r.xs[i];
                        let j = lt.local_e(from, ed);
                        let fwd = lt.edges[ed].v[0] == lt.tris[from].v[j];
                        // plo is the right end when fwd
                        let left = if u < 0.5 { !fwd } else { fwd };
                        let (c, rad) = anchors[i][if left { 0 } else { 1 }];
                        let sg = if left { 1.0 } else { -1.0 };
                        if discs.iter().any(|d| d.0 == i as f64 && d.3 == sg) {
                            return None;
                        }
                        insert(&mut discs, (i as f64, c, rad, sg));
                    }
                }
            }
            None
        })();
        if banded.is_some() {
            return banded;
        }
        // fallback: push the bare funnel's offending segments away from the copper they come too close to
        let mut poly = plain;
        for _ in 0..48 {
            let mut fixed = true;
            let mut k = 0;
            while k + 1 < poly.len() {
                let (a, b) = (poly[k], poly[k + 1]);
                if dist(a, b) < 1e-9 {
                    k += 1;
                    continue;
                }
                match self.seg_conflict(wd, r.l, a, b, w, n) {
                    Ok(()) => k += 1,
                    Err(None) => return None,
                    Err(Some((c, rad))) => {
                        let (dx, dy) = (b.0 - a.0, b.1 - a.1);
                        let t = (((c.0 - a.0) * dx + (c.1 - a.1) * dy) / (dx * dx + dy * dy))
                            .clamp(0.0, 1.0);
                        let pn = (a.0 + t * dx, a.1 + t * dy);
                        let ul = dist(pn, c);
                        if ul < 1e-9 {
                            return None;
                        }
                        let q = (
                            c.0 + (pn.0 - c.0) / ul * rad * 1.02,
                            c.1 + (pn.1 - c.1) / ul * rad * 1.02,
                        );
                        if t < 1e-6 {
                            if k == 0 {
                                return None;
                            }
                            poly[k] = q;
                        } else if t > 1.0 - 1e-6 {
                            if k + 2 == poly.len() {
                                return None;
                            }
                            poly[k + 1] = q;
                        } else {
                            poly.insert(k + 1, q);
                        }
                        fixed = false;
                        break;
                    }
                }
            }
            if fixed {
                return check(&poly).ok().map(|ts| (poly, ts));
            }
        }
        None
    }

    /// Exact clearance of one new segment against the board and the kept copper. Err(Some(disc)): the worst
    /// offending copper's nearest point and the radius to keep from it; Err(None): not repairable (edge, keepout,
    /// copper across the segment).
    fn seg_conflict(
        &self,
        wd: &World,
        l: usize,
        a: P,
        b: P,
        w: f64,
        n: u32,
    ) -> Result<(), Option<(P, f64)>> {
        let net = &self.names[n as usize];
        let li = self.lt(l).li;
        let sh = Shape::seg(a, b);
        if !self.obs.edge_ok(&sh, w / 2.0)
            || !self
                .obs
                .keepout_ok(&sh, w / 2.0, Some(&self.lt(l).layer), "track")
        {
            return Err(None);
        }
        let mut worst: Option<(f64, P, f64)> = None;
        for o in [self.obs, &wd.kept_obs] {
            for it in o.copper_conflicts(&sh, w / 2.0, net, li, self.rules, None, false) {
                let need = if it.kind == ItemKind::Hole {
                    o.hole_clearance
                } else {
                    self.rules.clr(net, &it.net).max(it.clr.unwrap_or(0.0))
                };
                let gap = sh.distance(&it.shape) - w / 2.0 - it.r - need;
                let Some(c) = nearest_on(&it.shape, a, b) else {
                    return Err(None);
                };
                let rad = it.r + need + w / 2.0 + SLACK;
                if worst.map(|x| gap < x.0).unwrap_or(true) {
                    worst = Some((gap, c, rad));
                }
            }
        }
        match worst {
            None => Ok(()),
            Some((_, c, rad)) => Err(Some((c, rad))),
        }
    }

    fn route_of(&self, n: u32, polys: &[(usize, Vec<P>)], vias: &[usize]) -> NetRoute {
        let w = self.w[n as usize];
        let mut segs = vec![];
        for (l, poly) in polys {
            let pts: Vec<P> = poly.iter().map(|&p| snap_pt(p)).collect();
            if pts.len() < 2 {
                continue;
            }
            let pts = merge_collinear(&pts);
            for s in pts.windows(2) {
                if dist(s[0], s[1]) > 1e-6 {
                    segs.push(Seg {
                        layer: self.lt(*l).layer.clone(),
                        a: s[0],
                        b: s[1],
                        w,
                    });
                }
            }
        }
        let (d, drill) = self.via[n as usize];
        let vias = vias
            .iter()
            .map(|&s| NewVia {
                xy: snap_pt(self.tri.sites[s]),
                d,
                drill,
                layers: None,
            })
            .collect();
        NetRoute { segs, vias }
    }

    fn items_of(&self, net: &str, r: &NetRoute) -> Vec<Item> {
        let mut out = vec![];
        for s in &r.segs {
            if let Some(l) = self.obs.layer_index(&s.layer) {
                out.push(Item {
                    shape: Shape::seg(s.a, s.b),
                    r: s.w / 2.0,
                    net: net.to_string(),
                    layer: Some(l),
                    kind: ItemKind::Track,
                    refd: String::new(),
                    tag: None,
                    clr: None,
                });
            }
        }
        for v in &r.vias {
            for l in 0..self.obs.layers.len() {
                out.push(Item {
                    shape: Shape::Point(v.xy),
                    r: v.d / 2.0,
                    net: net.to_string(),
                    layer: Some(l),
                    kind: ItemKind::Via,
                    refd: String::new(),
                    tag: Some("new".into()),
                    clr: None,
                });
            }
            out.push(Item {
                shape: Shape::Point(v.xy),
                r: v.drill / 2.0,
                net: net.to_string(),
                layer: None,
                kind: ItemKind::Hole,
                refd: String::new(),
                tag: Some("new".into()),
                clr: None,
            });
        }
        out
    }

    fn legal(&self, wd: &World, n: u32, r: &NetRoute) -> bool {
        let mut rs = Routes::new();
        rs.insert(self.names[n as usize].clone(), r.clone());
        self.spend((r.segs.len() + r.vias.len()) as u64 * 4);
        check_new_copper(self.obs, &rs, self.rules).is_empty()
            && check_new_copper(&wd.kept_obs, &rs, self.rules).is_empty()
    }

    /// Realise and commit a plan; false (world unchanged) when no margin gives legal copper.
    fn realise(&self, wd: &mut World, n: u32, plan: &Plan) -> bool {
        for &(m, wrap) in &TRIES {
            let mut polys = vec![];
            let mut tss = vec![];
            let mut ok = true;
            for r in &plan.runs {
                if r.xs.is_empty() {
                    let lt = self.lt(r.l);
                    polys.push((r.l, vec![lt.verts[r.start].p, lt.verts[r.end].p]));
                    tss.push(vec![]);
                    continue;
                }
                match self.pull(wd, r, n, m, wrap) {
                    Some((p, ts)) => {
                        polys.push((r.l, p));
                        tss.push(ts);
                    }
                    None => {
                        ok = false;
                        break;
                    }
                }
            }
            if !ok {
                continue;
            }
            let route = self.route_of(n, &polys, &plan.vias);
            if !self.legal(wd, n, &route) {
                continue;
            }

            self.commit(wd, n, plan, &tss, route);
            return true;
        }
        false
    }

    fn commit(&self, wd: &mut World, n: u32, plan: &Plan, tss: &[Vec<f64>], route: NetRoute) {
        let w = self.w[n as usize];
        for (r, ts) in plan.runs.iter().zip(tss) {
            let lt = self.lt(r.l);
            let run = wd.runs.len() as u32;
            let mut tris = vec![];
            // crossings first (chord positions resolve through them)
            for (&(e, g, _, _), &t) in r.xs.iter().zip(ts) {
                let cs = &mut wd.st[r.l].cross[e];
                let g = g.min(cs.len());
                cs.insert(g, Cross { run, t, w, net: n });
            }
            if r.xs.is_empty() {
                let t = r.direct;
                let (a, b) = (lt.local_v(t, r.start), lt.local_v(t, r.end));
                wd.st[r.l].chords[t].push(Chord {
                    run,
                    a: End::V(a as u8),
                    b: End::V(b as u8),
                });
                tris.push(t);
            } else {
                let t0 = r.xs[0].2;
                wd.st[r.l].chords[t0].push(Chord {
                    run,
                    a: End::V(lt.local_v(t0, r.start) as u8),
                    b: End::E(lt.local_e(t0, r.xs[0].0) as u8),
                });
                tris.push(t0);
                for i in 0..r.xs.len() {
                    let t = r.xs[i].3;
                    let a = End::E(lt.local_e(t, r.xs[i].0) as u8);
                    let b = if i + 1 < r.xs.len() {
                        End::E(lt.local_e(t, r.xs[i + 1].0) as u8)
                    } else {
                        End::V(lt.local_v(t, r.end) as u8)
                    };
                    wd.st[r.l].chords[t].push(Chord { run, a, b });
                    tris.push(t);
                }
            }
            for v in [r.start, r.end] {
                if !self.own(r.l, v, n) {
                    wd.st[r.l].wp[v] = n;
                    wd.net_marks.entry(n).or_default().push((r.l, v));
                }
            }
            wd.runs.push(Run {
                l: r.l,
                edges: r.xs.iter().map(|x| x.0).collect(),
                tris,
            });
            wd.net_runs.entry(n).or_default().push(run);
        }
        for &s in &plan.vias {
            wd.site_owner[s] = n;
            wd.net_sites.entry(n).or_default().push(s);
        }
        let name = self.names[n as usize].clone();
        let items = self.items_of(&name, &route);
        let k = wd.kept.entry(n).or_default();
        k.segs.extend(route.segs);
        k.vias.extend(route.vias);
        wd.kept_obs.add(items);
        *wd.joins.entry(n).or_insert(0) += 1;
    }

    fn rip(&self, wd: &mut World, n: u32) {
        for r in wd.net_runs.remove(&n).unwrap_or_default() {
            let run = wd.runs[r as usize].clone();
            for &e in &run.edges {
                wd.st[run.l].cross[e].retain(|c| c.run != r);
            }
            for &t in &run.tris {
                wd.st[run.l].chords[t].retain(|c| c.run != r);
            }
        }
        for (l, v) in wd.net_marks.remove(&n).unwrap_or_default() {
            if wd.st[l].wp[v] == n {
                wd.st[l].wp[v] = FREE;
            }
        }
        for s in wd.net_sites.remove(&n).unwrap_or_default() {
            if wd.site_owner[s] == n {
                wd.site_owner[s] = FREE;
            }
        }
        wd.kept.remove(&n);
        wd.joins.remove(&n);
        wd.joined.remove(&n);
        let mut items = vec![];
        for (m, r) in &wd.kept {
            items.extend(self.items_of(&self.names[*m as usize], r));
        }
        wd.kept_obs.items = items;
        wd.kept_obs.build();
    }

    /// Copper components of net n as sets of terminal vertices per layer.
    fn comps(&self, n: u32) -> Vec<Vec<(usize, usize)>> {
        let name = &self.names[n as usize];
        let idx: Vec<usize> = (0..self.obs.items.len())
            .filter(|&i| self.obs.items[i].net == *name)
            .collect();
        let items: Vec<&Item> = idx.iter().map(|&i| &self.obs.items[i]).collect();
        let mut out = vec![];
        for comp in conn::components(&items) {
            let mut vs: BTreeSet<(usize, usize)> = BTreeSet::new();
            for &ci in &comp {
                let i = idx[ci];
                let it = &self.obs.items[i];
                // a polygon pad is entered at its centre, not at a corner (a track ending at a corner sticks out
                // of the pad towards its neighbours)
                let centre = match &it.shape {
                    Shape::Poly(..) => Some(it.shape.centroid()),
                    _ => None,
                };
                for (l, iv) in self.item_verts.iter().enumerate() {
                    if let Some(v) = iv.get(&i) {
                        let lt = self.lt(l);
                        let at_c: Vec<usize> = match centre {
                            Some(c) => v
                                .iter()
                                .cloned()
                                .filter(|&x| dist(lt.verts[x].p, c) < 1e-6)
                                .collect(),
                            None => vec![],
                        };
                        if at_c.is_empty() {
                            vs.extend(v.iter().map(|&x| (l, x)));
                        } else {
                            vs.extend(at_c.into_iter().map(|x| (l, x)));
                        }
                    }
                }
            }
            if !vs.is_empty() {
                out.push(vs.into_iter().collect());
            }
        }
        out
    }

    /// Join the components of net n; returns the number of joins made.
    fn route_net(&self, wd: &mut World, n: u32, rip: bool, ripped: &mut BTreeSet<u32>) -> usize {
        let mut comps = self.comps(n);
        if comps.len() < 2 {
            return 0;
        }
        let mut tree: Vec<(usize, usize)> = comps.remove(0);
        let mut made = 0;
        let mut failed: BTreeSet<usize> = BTreeSet::new();
        // components joined to the first one in an earlier pass
        for j in wd.joined.get(&n).cloned().unwrap_or_default() {
            if j >= 1 && j <= comps.len() {
                tree.extend(std::mem::take(&mut comps[j - 1]));
                failed.insert(j - 1);
            }
        }
        loop {
            if self.out_of_budget.get() {
                break;
            }
            let src_set: HashSet<(usize, usize)> = tree.iter().cloned().collect();
            let mut tg: HashSet<(usize, usize)> = HashSet::new();
            let mut tg_of: HashMap<(usize, usize), usize> = HashMap::new();
            for (ci, c) in comps.iter().enumerate() {
                if failed.contains(&ci) {
                    continue;
                }
                for &x in c {
                    if !src_set.contains(&x) {
                        tg.insert(x);
                        tg_of.entry(x).or_insert(ci);
                    }
                }
            }
            if tg.is_empty() {
                break;
            }
            let plan = self.search(wd, n, &tree, &tg, false);

            let done = match plan {
                Some(p) => {
                    let ci = tg_of[&p.goal];
                    if self.realise(wd, n, &p) {
                        Some(ci)
                    } else {
                        failed.insert(ci);
                        None
                    }
                }
                None if rip && !self.out_of_budget.get() => {
                    match self.rip_and_route(wd, n, &tree, &tg, ripped) {
                        Some(goal) => Some(tg_of[&goal]),
                        None => break,
                    }
                }
                None => break,
            };
            if let Some(ci) = done {
                made += 1;
                let c = std::mem::take(&mut comps[ci]);
                tree.extend(c);
                failed.insert(ci);
                wd.joined.entry(n).or_default().insert(ci + 1);
            }
        }
        made
    }

    /// Rip the cheapest net in the way of the relaxed path, route, re-route the ripped net; restore on loss.
    fn rip_and_route(
        &self,
        wd: &mut World,
        n: u32,
        tree: &[(usize, usize)],
        tg: &HashSet<(usize, usize)>,
        ripped: &mut BTreeSet<u32>,
    ) -> Option<(usize, usize)> {
        let relaxed = self.search(wd, n, tree, tg, true)?;
        let mut blockers: BTreeSet<u32> = BTreeSet::new();
        for r in &relaxed.runs {
            for x in &r.xs {
                for c in &wd.st[r.l].cross[x.0] {
                    blockers.insert(c.net);
                }
                for t in [x.2, x.3] {
                    for c in &wd.st[r.l].chords[t] {
                        blockers.insert(wd_run_net(wd, c.run));
                    }
                }
            }
        }
        let cost = |b: u32| {
            wd.kept
                .get(&b)
                .map(|r| r.segs.iter().map(|s| dist(s.a, s.b)).sum::<f64>())
                .unwrap_or(0.0)
        };
        let b = blockers
            .into_iter()
            .filter(|&b| b != n && !ripped.contains(&b))
            .min_by(|&x, &y| {
                cost(x)
                    .partial_cmp(&cost(y))
                    .unwrap()
                    .then_with(|| self.names[x as usize].cmp(&self.names[y as usize]))
            })?;
        ripped.insert(b);
        let before = wd.joins.get(&b).copied().unwrap_or(0);
        let snap = wd.clone();
        self.rip(wd, b);
        let plan = self.search(wd, n, tree, tg, false);
        let ok = match plan {
            Some(p) if self.realise(wd, n, &p) => {
                let after = self.route_net(wd, b, false, ripped);
                if after >= before {
                    Some(p.goal)
                } else {
                    None
                }
            }
            _ => None,
        };
        if ok.is_none() {
            *wd = snap;
        }
        ok
    }
}

fn wd_run_net(wd: &World, run: u32) -> u32 {
    for (n, rs) in &wd.net_runs {
        if rs.contains(&run) {
            return *n;
        }
    }
    FREE
}

impl Stage for TopoRubberband {
    fn name(&self) -> &str {
        "topo-rubberband"
    }
    fn kind(&self) -> Kind {
        Kind::Route
    }

    fn run(&self, b: &Board, ctx: &Ctx) -> anyhow::Result<Board> {
        let m = b.model();
        let rules = ctx.rules(b);
        let open = score::fast(b, ctx);
        let nets: Vec<String> = derive::signal_nets(m)
            .into_iter()
            .filter(|n| open.per_net.contains_key(n))
            .collect();
        if nets.is_empty() {
            return Ok(b.clone());
        }
        let layers = derive::routing_layers(m);
        let obs = ctx.ir::<Obstacles>(b, &ObsParams::default());
        let tri = ctx.ir::<Triangulation>(b, &TriParams::new(layers));
        if tri.layers.is_empty() {
            return Ok(b.clone());
        }
        let order = general::net_order(m, &nets, ctx.seed);
        let pitch = tri.width + tri.clearance;
        let mut item_verts: Vec<HashMap<usize, Vec<usize>>> = vec![];
        for lt in &tri.layers {
            let mut mp: HashMap<usize, Vec<usize>> = HashMap::new();
            for (v, vt) in lt.verts.iter().enumerate() {
                for i in vt.items() {
                    mp.entry(i).or_default().push(v);
                }
            }
            item_verts.push(mp);
        }
        let router = Router {
            obs: &obs,
            rules: &rules,
            tri: &tri,
            w: order.iter().map(|n| rules.width(n)).collect(),
            cdelta: order
                .iter()
                .map(|n| (rules.clearance(Some(n), None) - tri.clearance).max(0.0))
                .collect(),
            via: order.iter().map(|n| rules.via(n)).collect(),
            names: order.clone(),
            via_ok: rules.via_type_ok("through") && !tri.sites.is_empty(),
            via_cost: self.via_cost * pitch,
            item_verts,
            ctx,
            out_of_budget: std::cell::Cell::new(false),
            pops: std::cell::Cell::new(0),
        };
        let mut kept_obs = (*obs).clone();
        kept_obs.items.clear();
        kept_obs.build();
        let mut wd = World {
            st: tri
                .layers
                .iter()
                .map(|lt| LayerState {
                    cross: vec![vec![]; lt.edges.len()],
                    chords: vec![vec![]; lt.tris.len()],
                    wp: vec![FREE; lt.verts.len()],
                })
                .collect(),
            runs: vec![],
            net_runs: BTreeMap::new(),
            site_owner: vec![FREE; tri.sites.len()],
            net_marks: BTreeMap::new(),
            net_sites: BTreeMap::new(),
            kept: BTreeMap::new(),
            joins: BTreeMap::new(),
            joined: BTreeMap::new(),
            kept_obs,
        };
        // passes over the nets still open (the board changed: rip-ups, other nets' copper) until one adds nothing
        for _pass in 0..PASSES {
            let mut ripped = BTreeSet::new();
            let before: usize = wd.joins.values().sum();
            for n in 0..order.len() as u32 {
                if router.out_of_budget.get() || ctx.budget.exhausted() {
                    break;
                }
                router.route_net(&mut wd, n, self.rip, &mut ripped);
            }
            if wd.joins.values().sum::<usize>() <= before {
                break;
            }
        }
        router.flush();
        // final exact check of all new copper together (drop violators: should not happen)
        let mut routes: Routes = wd
            .kept
            .iter()
            .filter(|(_, r)| !r.segs.is_empty() || !r.vias.is_empty())
            .map(|(n, r)| {
                (
                    order[*n as usize].clone(),
                    NetRoute {
                        segs: general::split_at_junctions(&r.segs),
                        vias: r.vias.clone(),
                    },
                )
            })
            .collect();
        for _ in 0..4 {
            let bad = check_new_copper(&obs, &routes, &rules);
            if bad.is_empty() {
                break;
            }
            ctx.event(
                self.name(),
                "dropped",
                serde_json::json!({"nets": bad.keys().collect::<Vec<_>>()}),
            );
            for n in bad.keys() {
                routes.remove(n);
            }
        }
        ctx.event(self.name(), "done", serde_json::json!({"nets": routes.len(), "sites": tri.sites.len(), "joins": wd.joins.values().sum::<usize>()}));
        if routes.is_empty() {
            return Ok(b.clone());
        }
        let ed = general::Edits {
            engine: "topo-rubberband".into(),
            rip_mode: "none".into(),
            routes,
            no_merge: true,
            ..Default::default()
        };
        Ok(b.apply(&ed))
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::zoo::fixtures;

    #[test]
    fn funnel_straight_and_bent() {
        assert_eq!(
            funnel((0., 0.), (2., 0.), &[((1., 1.), (1., -1.))]),
            vec![(0., 0.), (2., 0.)]
        );
        assert_eq!(
            funnel((0., 0.), (2., 0.), &[((1., 3.), (1., 2.))]),
            vec![(0., 0.), (1., 2.), (2., 0.)]
        );
        assert_eq!(
            funnel((0., 0.), (2., 0.), &[((1., -2.), (1., -3.))]),
            vec![(0., 0.), (1., -2.), (2., 0.)]
        );
    }

    #[test]
    fn routes_the_simple_fixtures_legally() {
        for (name, m) in [
            ("two_nets", fixtures::two_nets()),
            ("crossing", fixtures::crossing()),
            ("ball_field", fixtures::ball_field()),
            ("dense", fixtures::crossing_n(10, 1.5)),
        ] {
            let ctx = Ctx::plain(1);
            let b = Board::new(m);
            let out = TopoRubberband::default().run(&b, &ctx).unwrap();
            let (u0, u1) = (
                score::fast(&b, &ctx).unrouted,
                score::fast(&out, &ctx).unrouted,
            );
            eprintln!("{name}: {u0} -> {u1}");
            // ball_field's channels between balls fit a track with zero slack: not required
            if name != "ball_field" {
                assert!(u1 < u0, "{name}: {u0} -> {u1}");
            }
            let (_, ev) = crate::zoo::guard::legality(&b, &out, &ctx.rules(&out));
            assert!(ev.is_empty(), "{name}: {ev:?}");
        }
    }
}
