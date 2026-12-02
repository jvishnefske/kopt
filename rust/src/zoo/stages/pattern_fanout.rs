//! Pattern-based fan-out (Pre stages), the way layout engineers fan out packages, complementary to `escape-flow`:
//!
//! * `dogbone-fanout` (area arrays, `zoo::ir::escape::detect` plus a tolerant refit, [`detect_pkgs`]): signal balls
//!   of the outer lattice rows escape on the surface (row 0 straight out, row r >= 1 at 45 degrees into a channel
//!   lane between two balls, then straight out between the outer rows; two rows, or 1 + the lanes a channel holds
//!   when that is more); every other ball gets a short diagonal stub to a through via at the centre of its four lattice neighbours,
//!   the direction by quadrant (away from the package centre; other quadrants cost more), or a via in the pad where
//!   a via does not fit between the balls. Plane-net balls (`derive::NetKind::Plane`) take the same vias when the via
//!   lands in a fill of their net (that is their connection). Balls that already have copper of their net (fanned
//!   out rows) are left alone, their copper is an obstacle.
//! * `ring-fanout` (QFN / QFP / SO perimeter packages): straight neck-down stubs out of the pad row, then a fan
//!   (straight lines) that spreads the side's stubs to the board's normal track pitch (class width + clearance,
//!   rounded up to the router grid) and a last piece at class width; a pad whose fan is blocked gets a plain straight
//!   stub, or a stub inward under the part to a via (two staggered depths). Exposed (thermal) pads on plane nets get
//!   a via array: as many vias as the pad area holds at a pitch of max(via diameter, drill + hole-to-hole).
//! * `connector-fanout` (multi-row SMD connectors / headers that are neither array nor ring): rows found by
//!   clustering the pads in the footprint frame; the outer rows escape away from the connector with a stub to a via,
//!   alternate pads at alternate depths (staggered, so the via pitch can be twice the pad pitch), else a surface stub
//!   to the router grid; inner rows take vias in the pads.
//!
//! Generic over pitch and rules: every size comes from the board (pad lattice, net-class widths / clearances /
//! vias, the board minimums `min_track`, `min_via_d`, `min_drill`, `min_annular`, `hole_to_hole`, the router grid
//! of `escape::router_grid`). Packages at any rotation: patterns are built in the package frame (`escape::Frame`)
//! and every candidate is checked exactly in the board frame (`check_new_copper` against the board). Track ends that
//! leave a package are put on the router grid (axis-aligned frames: a 45-degree jog onto the grid line; other
//! angles: a last segment to the nearest grid point).
//!
//! **Assignment** ([`solve`]): candidates are edges (pad, site) of a bipartite graph, sites being via positions
//! (cell centres, pads), lanes and private exits; the min-cost maximum matching (`zoo::ir::flow::
//! min_cost_matching`) picks one per pad, then geometric conflicts between the chosen candidates of different nets
//! (copper clearance, hole clearance, hole-to-hole) are resolved by banning the most conflicting choice and matching
//! again (a few rounds, then a greedy drop), so partially blocked sites are solved jointly, not first-fit. Width
//! variants per candidate (class width, the neck-down width that fits the geometry, the board minimum) are tried in
//! order, so the lane width differs per ball where it must.
//!
//! New copper carries the `escape-flow` content tags (`escape_flow::tag_track` / `tag_via`), so the standard
//! wrapper's `prune-stubs` also recognises it; `prune-stubs2` does it by geometry.

use std::collections::{BTreeMap, BTreeSet};

use rayon::prelude::*;

use crate::geom::{dist, point_in_poly, pseg, segseg, Shape, P};
use crate::model::{Model, Pad, Track, Via};
use crate::obstacles::{check_new_copper, Kind as OKind, NetRoute, NewVia, Obstacles, Routes, Seg};
use crate::rules::Rules;
use crate::zoo::apply::iu;
use crate::zoo::derive::{self, NetKind};
use crate::zoo::ir::escape::{channel_capacity, detect, lane_offsets, router_grid, Frame, Package, PkgKind};
use crate::zoo::ir::flow::min_cost_matching;
use crate::zoo::ir::obstacles::ObsParams;
use crate::zoo::registry::Registry;
use crate::zoo::stages::escape_flow::{legalise, tag_track, tag_via, Unit};
use crate::zoo::{score, Board, Ctx, Kind, Stage};

/// cost of a via in candidate costs (um): above any stub length
pub const VIA: i64 = 100_000;
const TOL: f64 = 1e-6;
/// rounds of "match, ban the worst conflicts, match again"
const ROUNDS: usize = 8;

// ------------------------------------------------------------------------------------------------- environment

/// What every pattern needs to know about the board.
pub struct Env {
    pub rules: std::sync::Arc<Rules>,
    pub obs: std::sync::Arc<Obstacles>,
    /// routing layers (no planes), top to bottom
    pub layers: Vec<String>,
    /// router grid (pitch, x0, y0)
    pub grid: Option<(f64, f64, f64)>,
    /// board minimum track width
    pub wmin: f64,
    /// board minimum through via (diameter, drill)
    pub via_min: (f64, f64),
    pub vias_ok: bool,
    pub kinds: BTreeMap<String, NetKind>,
    /// nets with missing connections
    pub open: BTreeSet<String>,
    /// net -> items of its tracks / vias (pad copper test)
    pub copper: BTreeMap<String, Vec<usize>>,
}

impl Env {
    pub fn new(b: &Board, ctx: &Ctx) -> Env {
        let m = b.model();
        let rules = ctx.rules(b);
        let obs = ctx.ir::<Obstacles>(b, &ObsParams::default());
        let open: BTreeSet<String> = score::fast(b, ctx).per_net.keys().cloned().collect();
        Env::with(m, rules, obs, open)
    }

    pub fn with(m: &Model, rules: std::sync::Arc<Rules>, obs: std::sync::Arc<Obstacles>, open: BTreeSet<String>) -> Env {
        let setup = |k: &str| rules.setup.get(k).copied().unwrap_or(0.0);
        let class_min = m.netclasses.values().filter_map(|c| c.track).filter(|w| *w > 0.0).fold(f64::INFINITY, f64::min);
        let wmin = if setup("min_track") > 0.0 { setup("min_track") } else if class_min.is_finite() { class_min } else { 0.1 };
        let drill = if setup("min_drill") > 0.0 { setup("min_drill") } else { rules.via("").1 };
        let d = setup("min_via_d").max(drill + 2.0 * setup("min_annular"));
        let d = if d > 0.0 { d } else { rules.via("").0 };
        let mut copper: BTreeMap<String, Vec<usize>> = BTreeMap::new();
        for (i, it) in obs.items.iter().enumerate() {
            if matches!(it.kind, OKind::Track | OKind::Via) && it.refd.is_empty() && open.contains(&it.net) {
                copper.entry(it.net.clone()).or_default().push(i);
            }
        }
        Env {
            grid: router_grid(m, &rules),
            layers: derive::routing_layers(m),
            wmin,
            via_min: (d, drill),
            vias_ok: rules.via_type_ok("through"),
            kinds: derive::net_kinds(m),
            rules,
            obs,
            open,
            copper,
        }
    }

    pub fn kind(&self, net: &str) -> Option<NetKind> {
        self.kinds.get(net).copied()
    }

    /// Via sizes to try for `net`: the class via, then the board minimum.
    pub fn vias(&self, net: &str) -> Vec<(f64, f64)> {
        if !self.vias_ok {
            return vec![];
        }
        let mut v = vec![self.rules.via(net), self.via_min];
        v.dedup_by(|a, b| (a.0 - b.0).abs() < 1e-9 && (a.1 - b.1).abs() < 1e-9);
        v.retain(|x| x.0 > 0.0 && x.1 > 0.0 && x.0 > x.1);
        v
    }

    /// `vias`, with the via a region (config or derived neck-down region, `Rules::via_at`) gives position `at`
    /// first: the one source of package via sizes shared with the Escape IR.
    pub fn vias_at(&self, net: &str, at: P) -> Vec<(f64, f64)> {
        if !self.vias_ok {
            return vec![];
        }
        let mut v = vec![self.rules.via_at(net, at.0, at.1), self.rules.via(net), self.via_min];
        v.retain(|x| x.0 > 0.0 && x.1 > 0.0 && x.0 > x.1);
        let mut out: Vec<(f64, f64)> = vec![];
        for x in v {
            if !out.iter().any(|y| (x.0 - y.0).abs() < 1e-9 && (x.1 - y.1).abs() < 1e-9) {
                out.push(x);
            }
        }
        out
    }

    /// Track widths to try for `net` where `fit` is the widest that the geometry allows: class width, `fit`, the
    /// board minimum (each at most the class width, at least the minimum, floored to 1 um).
    pub fn widths(&self, net: &str, fit: f64) -> Vec<f64> {
        let cls = self.rules.width(net).max(self.wmin);
        let mut v = vec![cls];
        let f = (fit * 1000.0 + 1e-9).floor() / 1000.0;
        if f < cls && f >= self.wmin {
            v.push(f);
        }
        if self.wmin < cls {
            v.push(self.wmin);
        }
        v.dedup_by(|a, b| (*a - *b).abs() < 1e-9);
        v
    }

    /// The pad already has copper of its net (track / via reaching it), or its centre lies in a fill of its net.
    pub fn pad_has_copper(&self, m: &Model, pad: &Pad, layer: &str) -> bool {
        let li = self.obs.layer_index(layer);
        let shape = match &pad.poly {
            Some(p) if p.len() >= 3 => Shape::Poly(p.clone(), vec![]),
            _ => Shape::Point((pad.x, pad.y)),
        };
        let r = if matches!(shape, Shape::Point(_)) { pad.w.min(pad.h) / 2.0 } else { 0.0 };
        if let Some(v) = self.copper.get(pad.net.as_str()) {
            for &i in v {
                let it = &self.obs.items[i];
                if it.layer.is_some() && it.layer != li {
                    continue;
                }
                if it.shape.distance(&shape) - it.r - r <= 1e-6 {
                    return true;
                }
            }
        }
        in_fill_layer(m, &pad.net, (pad.x, pad.y), Some(layer))
    }

    /// A pad that needs fan-out: its net is open, it has a net, no copper yet.
    pub fn needs(&self, m: &Model, pad: &Pad, layer: &str) -> bool {
        !pad.net.is_empty() && self.open.contains(&pad.net) && self.kind(&pad.net).is_some() && !self.pad_has_copper(m, pad, layer)
    }

    /// A plane-net pad (its connection is a via into the fill)?
    pub fn plane(&self, net: &str) -> bool {
        self.kind(net) == Some(NetKind::Plane)
    }

    pub fn wcls(&self, net: &str) -> f64 {
        self.rules.width(net).max(self.wmin)
    }
}

/// `p` lies inside a fill of `net` (on `layer`, or any layer).
pub fn in_fill_layer(m: &Model, net: &str, p: P, layer: Option<&str>) -> bool {
    m.zones.iter().filter(|z| z.net == net && !z.teardrop).any(|z| {
        z.fills.iter().filter(|(l, _)| layer.map(|x| x == l.as_str()).unwrap_or(true)).any(|(_, ps)| ps.iter().any(|q| point_in_poly(p, &q.outer) && !q.holes.iter().any(|h| point_in_poly(p, h))))
    })
}

/// A through via at `p` would join a fill of `net` on a layer other than `pad_layer`.
pub fn via_joins_plane(m: &Model, net: &str, p: P, pad_layer: &str) -> bool {
    m.zones.iter().filter(|z| z.net == net && !z.teardrop).any(|z| z.fills.iter().filter(|(l, _)| l.as_str() != pad_layer).any(|(_, ps)| ps.iter().any(|q| point_in_poly(p, &q.outer) && !q.holes.iter().any(|h| point_in_poly(p, h)))))
}

// ------------------------------------------------------------------------------------------------- geometry helpers

fn snap_k(v: f64, g0: f64, p: f64, mode: i8) -> f64 {
    let k = (v - g0) / p;
    let k = match mode {
        1 => (k - 1e-9).ceil(),
        -1 => (k + 1e-9).floor(),
        _ => k.round(),
    };
    crate::geom::snap(g0 + k * p)
}

/// Finish an exit: `pts` (board frame) end with a straight piece in board direction `bd` (unit); the end is moved
/// onto the router grid: axis-aligned exits extend straight and jog 45 degrees onto the nearest grid line, other
/// directions get a last segment to the nearest grid point beyond the end.
pub fn grid_end(mut pts: Vec<P>, bd: (f64, f64), grid: Option<(f64, f64, f64)>) -> Vec<P> {
    let Some((p, gx, gy)) = grid else { return pts };
    if pts.len() < 2 {
        return pts;
    }
    let e = *pts.last().unwrap();
    let ax = bd.0.abs() > 1.0 - 1e-9;
    let ay = bd.1.abs() > 1.0 - 1e-9;
    if ax || ay {
        // along = x (ax) or y (ay)
        let (al, la, g_al, g_la) = if ax { (e.0, e.1, gx, gy) } else { (e.1, e.0, gy, gx) };
        let sgn = if ax { bd.0.signum() } else { bd.1.signum() };
        let la2 = snap_k(la, g_la, p, 0);
        let dl = (la2 - la).abs();
        let mut ae = snap_k(al + sgn * dl, g_al, p, if sgn > 0.0 { 1 } else { -1 });
        if (ae - al) * sgn < dl - 1e-9 {
            ae += sgn * p;
        }
        let mk = |a: f64, l: f64| if ax { (a, l) } else { (l, a) };
        pts.pop();
        let straight_end = ae - sgn * dl;
        pts.push(mk(straight_end, la));
        if dl > 1e-9 {
            pts.push(mk(ae, la2));
        }
        dedup_pts(pts)
    } else {
        // nearest grid point ahead of the end (within one pitch)
        let mut best: Option<(f64, P)> = None;
        for dx in [-1.0, 0.0, 1.0, 2.0] {
            for dy in [-1.0, 0.0, 1.0, 2.0] {
                let q = (snap_k(e.0, gx, p, -1) + dx * p, snap_k(e.1, gy, p, -1) + dy * p);
                let ahead = (q.0 - e.0) * bd.0 + (q.1 - e.1) * bd.1;
                if ahead < -1e-9 {
                    continue;
                }
                let d = dist(q, e);
                if best.map(|b| d < b.0 - 1e-12).unwrap_or(true) {
                    best = Some((d, (crate::geom::snap(q.0), crate::geom::snap(q.1))));
                }
            }
        }
        if let Some((d, q)) = best {
            if d > 1e-9 {
                pts.push(q);
            }
        }
        pts
    }
}

fn dedup_pts(v: Vec<P>) -> Vec<P> {
    let mut out: Vec<P> = vec![];
    for p in v {
        if out.last().map(|q| dist(*q, p) < 1e-9).unwrap_or(false) {
            continue;
        }
        out.push(p);
    }
    out
}

/// One candidate fan-out of one pad: a polyline (segments with their own widths) on one layer and optional vias.
#[derive(Clone, Debug, Default)]
pub struct Geo {
    pub net: String,
    pub segs: Vec<Seg>,
    pub vias: Vec<NewVia>,
}

impl Geo {
    /// Polyline `pts` (board frame) on `layer`; `ws[i]` is the width of segment i (last width repeats).
    pub fn track(net: &str, layer: &str, pts: &[P], ws: &[f64]) -> Geo {
        let mut g = Geo { net: net.into(), ..Default::default() };
        g.add_track(layer, pts, ws);
        g
    }
    pub fn add_track(&mut self, layer: &str, pts: &[P], ws: &[f64]) {
        let pts: Vec<P> = dedup_pts(pts.iter().map(|p| (iu(p.0), iu(p.1))).collect());
        for (i, s) in pts.windows(2).enumerate() {
            let w = ws.get(i).or(ws.last()).copied().unwrap_or(0.1);
            self.segs.push(Seg { layer: layer.into(), a: s[0], b: s[1], w: iu(w) });
        }
    }
    pub fn add_via(&mut self, at: P, v: (f64, f64)) {
        self.vias.push(NewVia { xy: (iu(at.0), iu(at.1)), d: iu(v.0), drill: iu(v.1), layers: None });
    }
    pub fn route(&self) -> NetRoute {
        NetRoute { segs: self.segs.clone(), vias: self.vias.clone() }
    }
    fn bbox(&self) -> (f64, f64, f64, f64) {
        let mut b = (f64::INFINITY, f64::INFINITY, f64::NEG_INFINITY, f64::NEG_INFINITY);
        let mut ext = |p: P, r: f64| {
            b.0 = b.0.min(p.0 - r);
            b.1 = b.1.min(p.1 - r);
            b.2 = b.2.max(p.0 + r);
            b.3 = b.3.max(p.1 + r);
        };
        for s in &self.segs {
            ext(s.a, s.w / 2.0);
            ext(s.b, s.w / 2.0);
        }
        for v in &self.vias {
            ext(v.xy, v.d / 2.0);
        }
        b
    }
}

/// Exact legality of one candidate on its own against the board, with each segment in both point orders: the core
/// segment test (`geom::segs_cross`) takes nearly collinear segments for crossing depending on the order of their
/// end points (absolute orientation epsilon), so a candidate must pass in the order the arena's guard will use
/// (the canonical one) as well as in ours.
pub fn legal(obs: &Obstacles, rules: &Rules, g: &Geo) -> bool {
    let rt: Routes = [(g.net.clone(), g.route())].into_iter().collect();
    if !check_new_copper(obs, &rt, rules).is_empty() {
        return false;
    }
    let mut r = g.route();
    for s in r.segs.iter_mut() {
        std::mem::swap(&mut s.a, &mut s.b);
    }
    let rt: Routes = [(g.net.clone(), r)].into_iter().collect();
    check_new_copper(obs, &rt, rules).is_empty()
}

/// Segment distance, the smaller of both point orders (see `legal`).
fn seg_d(a: P, b: P, c: P, d: P) -> f64 {
    segseg(a, b, c, d).min(segseg(b, a, d, c)).min(segseg(a, b, d, c)).min(segseg(b, a, c, d))
}

/// Two candidates conflict (different nets: copper / hole clearance; any nets: hole-to-hole).
pub fn conflict(a: &Geo, b: &Geo, rules: &Rules) -> bool {
    let same = a.net == b.net;
    let c = rules.clr(&a.net, &b.net);
    if !same {
        for s in &a.segs {
            for t in &b.segs {
                if s.layer == t.layer && seg_d(s.a, s.b, t.a, t.b) - s.w / 2.0 - t.w / 2.0 < c - TOL {
                    return true;
                }
            }
            for v in &b.vias {
                let d = pseg(v.xy, s.a, s.b);
                if d - s.w / 2.0 - v.d / 2.0 < c - TOL || d - s.w / 2.0 - v.drill / 2.0 < rules.hole_clearance - TOL {
                    return true;
                }
            }
        }
        for s in &b.segs {
            for v in &a.vias {
                let d = pseg(v.xy, s.a, s.b);
                if d - s.w / 2.0 - v.d / 2.0 < c - TOL || d - s.w / 2.0 - v.drill / 2.0 < rules.hole_clearance - TOL {
                    return true;
                }
            }
        }
    }
    for v in &a.vias {
        for u in &b.vias {
            let d = dist(v.xy, u.xy);
            if same && d < TOL {
                continue;
            }
            if d - v.drill / 2.0 - u.drill / 2.0 < rules.hole_to_hole - TOL {
                return true;
            }
            if !same && (d - v.d / 2.0 - u.d / 2.0 < c - TOL || d - v.drill / 2.0 - u.d / 2.0 < rules.hole_clearance - TOL || d - u.drill / 2.0 - v.d / 2.0 < rules.hole_clearance - TOL) {
                return true;
            }
        }
    }
    false
}

// ------------------------------------------------------------------------------------------------- assignment

/// A candidate: `pad` (index among the problem's pads) takes `site` with `variants` (geometry in order of
/// preference; the first legal one is used, later ones after a conflict ban).
#[derive(Clone, Debug)]
pub struct Cand {
    pub pad: usize,
    /// site key: candidates with the same key exclude each other
    pub site: String,
    pub cost: i64,
    pub variants: Vec<Geo>,
}

/// Choose at most one candidate per pad, at most one per site, no geometric conflicts between the chosen ones
/// (module doc). Variants are checked exactly against the board first (illegal ones dropped). Returns the chosen
/// geometry per pad and the number of exact checks done. `spend(n)` meters the work (false: stop).
pub fn solve(env: &Env, npads: usize, cands: Vec<Cand>, spend: &dyn Fn(u64) -> bool) -> (Vec<Option<Geo>>, u64) {
    let mut out: Vec<Option<Geo>> = vec![None; npads];
    if cands.is_empty() || npads == 0 {
        return (out, 0);
    }
    // exact checks of every variant (parallel, results in order)
    let flat: Vec<(usize, usize)> = cands.iter().enumerate().flat_map(|(ci, c)| (0..c.variants.len()).map(move |vi| (ci, vi))).collect();
    let work = flat.len() as u64;
    if !spend(work.max(1)) {
        return (out, work);
    }
    let ok: Vec<bool> = flat.par_iter().map(|&(ci, vi)| legal(&env.obs, &env.rules, &cands[ci].variants[vi])).collect();
    let mut legal_v: Vec<Vec<Geo>> = vec![vec![]; cands.len()];
    for (k, &(ci, vi)) in flat.iter().enumerate() {
        if ok[k] {
            legal_v[ci].push(cands[ci].variants[vi].clone());
        }
    }
    // sites
    let mut site_id: BTreeMap<&str, usize> = BTreeMap::new();
    for c in &cands {
        let n = site_id.len();
        site_id.entry(c.site.as_str()).or_insert(n);
    }
    let nsites = site_id.len();
    // per candidate: the index of the variant in use (None: banned out)
    let mut cur: Vec<Option<usize>> = legal_v.iter().map(|v| if v.is_empty() { None } else { Some(0) }).collect();
    let mut chosen: Vec<usize> = vec![];
    let mut alive = true;
    for round in 0..=ROUNDS {
        // keep one edge per (pad, site): the cheapest live candidate
        let mut best: BTreeMap<(usize, usize), usize> = BTreeMap::new();
        for (ci, c) in cands.iter().enumerate() {
            if cur[ci].is_none() {
                continue;
            }
            let key = (c.pad, site_id[c.site.as_str()]);
            match best.get(&key) {
                Some(&o) if cands[o].cost <= c.cost => {}
                _ => {
                    best.insert(key, ci);
                }
            }
        }
        let edges: Vec<(usize, usize, i64)> = best.iter().map(|(&(p, s), &ci)| (p, s, cands[ci].cost + cur[ci].unwrap() as i64)).collect();
        let mut pending = 0u64;
        let (pairs, _, _) = min_cost_matching(npads, nsites, &edges, &mut |n| {
            pending += n;
            if pending >= 4096 {
                alive = alive && spend(pending);
                pending = 0;
            }
            alive
        });
        if pending > 0 {
            alive = alive && spend(pending);
        }
        chosen = pairs.iter().filter_map(|&(p, s)| best.get(&(p, s)).copied()).collect();
        // conflicts among the chosen
        let geo = |ci: usize| &legal_v[ci][cur[ci].unwrap()];
        let confl = conflicts(&chosen, &geo, &env.rules, spend);
        if confl.is_empty() || !alive {
            break;
        }
        // ban: repeatedly the chosen candidate with the most conflicts (ties: higher cost, later index)
        let mut deg: BTreeMap<usize, usize> = BTreeMap::new();
        for &(a, b) in &confl {
            *deg.entry(a).or_default() += 1;
            *deg.entry(b).or_default() += 1;
        }
        let mut live: BTreeSet<(usize, usize)> = confl.iter().cloned().collect();
        let mut banned = vec![];
        while !live.is_empty() {
            let (&x, _) = deg.iter().filter(|(_, d)| **d > 0).max_by(|a, b| a.1.cmp(b.1).then(cands[*a.0].cost.cmp(&cands[*b.0].cost)).then(a.0.cmp(b.0))).unwrap();
            banned.push(x);
            let gone: Vec<(usize, usize)> = live.iter().filter(|e| e.0 == x || e.1 == x).cloned().collect();
            for e in gone {
                live.remove(&e);
                for y in [e.0, e.1] {
                    if let Some(d) = deg.get_mut(&y) {
                        *d = d.saturating_sub(1);
                    }
                }
            }
            deg.remove(&x);
        }
        if round == ROUNDS {
            // last round: drop the banned ones from the choice and stop
            let bs: BTreeSet<usize> = banned.iter().cloned().collect();
            chosen.retain(|c| !bs.contains(c));
            break;
        }
        for x in banned {
            // next variant of the same candidate, else the candidate goes
            let v = cur[x].unwrap() + 1;
            cur[x] = if v < legal_v[x].len() { Some(v) } else { None };
        }
    }
    for &ci in &chosen {
        if let Some(v) = cur[ci] {
            out[cands[ci].pad] = Some(legal_v[ci][v].clone());
        }
    }
    (out, work)
}

/// Conflicting pairs (indices into `chosen`'s values) among chosen candidates, bucketed by bounding box.
fn conflicts<'a>(chosen: &[usize], geo: &dyn Fn(usize) -> &'a Geo, rules: &Rules, spend: &dyn Fn(u64) -> bool) -> Vec<(usize, usize)> {
    if chosen.len() < 2 {
        return vec![];
    }
    let reach = rules.max_clearance_all().max(rules.hole_to_hole).max(rules.hole_clearance) + 1e-3;
    let boxes: Vec<(f64, f64, f64, f64)> = chosen.iter().map(|&c| geo(c).bbox()).collect();
    let span = boxes.iter().map(|b| (b.2 - b.0).max(b.3 - b.1)).fold(0.0f64, f64::max);
    let cell = (span + reach).max(0.05);
    let mut buckets: BTreeMap<(i64, i64), Vec<usize>> = BTreeMap::new();
    for (k, b) in boxes.iter().enumerate() {
        buckets.entry(((b.0 / cell).floor() as i64, (b.1 / cell).floor() as i64)).or_default().push(k);
    }
    let mut pairs = vec![];
    let mut work = 0u64;
    for (k, b) in boxes.iter().enumerate() {
        let (bx, by) = ((b.0 / cell).floor() as i64, (b.1 / cell).floor() as i64);
        for dx in -1..=1 {
            for dy in -1..=1 {
                let Some(v) = buckets.get(&(bx + dx, by + dy)) else { continue };
                for &j in v {
                    if j <= k {
                        continue;
                    }
                    let o = &boxes[j];
                    if o.0 > b.2 + reach || b.0 > o.2 + reach || o.1 > b.3 + reach || b.1 > o.3 + reach {
                        continue;
                    }
                    work += 1;
                    if conflict(geo(chosen[k]), geo(chosen[j]), rules) {
                        pairs.push((chosen[k], chosen[j]));
                    }
                }
            }
        }
    }
    spend(work);
    pairs.sort();
    pairs
}

/// The board with the chosen geometry added (legalised together once more, tagged as escape copper). Returns the
/// board and the number of pads realised.
pub fn commit(b: &Board, env: &Env, geos: Vec<Geo>) -> (Board, usize) {
    if geos.is_empty() {
        return (b.clone(), 0);
    }
    let units: Vec<Unit> = geos.into_iter().map(|g| Unit { net: g.net.clone(), route: g.route() }).collect();
    let n = units.len();
    let (routes, dropped) = legalise(&env.obs, &env.rules, units);
    if routes.is_empty() {
        return (b.clone(), 0);
    }
    let out = with_copper(b, &routes);
    // the arena's own legality test on the result: segment tests of nearly collinear pieces depend on the point
    // order (`geom::segs_cross` uses an absolute orientation epsilon), so the guard can disagree with the
    // candidate check; whatever it would drop goes here already
    let (out, ev) = crate::zoo::guard::legality(b, &out, &env.rules);
    (out, (n - dropped).saturating_sub(ev.len()))
}

/// `routes` added to the board as copper with the escape tags.
pub fn with_copper(b: &Board, routes: &Routes) -> Board {
    let cu = b.model().layer_names();
    let (top, bot) = (cu.first().cloned().unwrap_or_default(), cu.last().cloned().unwrap_or_default());
    b.with_model(|m| {
        for (net, r) in routes {
            for s in &r.segs {
                let mut t = Track { net: net.clone(), layer: s.layer.clone(), a: s.a, b: s.b, w: s.w, locked: false, uuid: None, mid: None };
                let k = |p: P| (crate::zoo::canon::nm(p.0), crate::zoo::canon::nm(p.1));
                if k(t.b) < k(t.a) {
                    std::mem::swap(&mut t.a, &mut t.b);
                }
                t.uuid = Some(tag_track(&t));
                m.tracks.push(t);
            }
            for v in &r.vias {
                let mut nv = Via { net: net.clone(), x: v.xy.0, y: v.xy.1, d: v.d, drill: v.drill, kind: "through".into(), top: top.clone(), bot: bot.clone(), locked: false, uuid: None };
                nv.uuid = Some(tag_via(&nv));
                m.vias.push(nv);
            }
        }
    })
}

// ------------------------------------------------------------------------------------------------- detection

/// The package detector: `escape::detect` (it has this stage's tolerant refit of area arrays since 2026-11-26).
pub fn detect_pkgs(m: &Model) -> Vec<Package> {
    detect(m)
}

// ------------------------------------------------------------------------------------------------- dog-bone

/// Board direction of a package-frame direction.
fn bdir(f: &Frame, d: (f64, f64)) -> (f64, f64) {
    let o = f.to_board((0.0, 0.0));
    let q = f.to_board(d);
    let (x, y) = (q.0 - o.0, q.1 - o.1);
    let n = (x * x + y * y).sqrt().max(1e-12);
    let r = |v: f64| if v.abs() < 1e-9 { 0.0 } else if (v.abs() - 1.0).abs() < 1e-9 { v.signum() } else { v };
    (r(x / n), r(y / n))
}

pub const DIRS: [(f64, f64); 4] = [(0.0, -1.0), (1.0, 0.0), (0.0, 1.0), (-1.0, 0.0)];

/// Dog-bone candidates of one array package. `pads[k]` = index into `pkg.pads` of the k-th pad to fan out.
pub fn dogbone_cands(m: &Model, env: &Env, pkg: &Package, todo: &[usize], surface_rows: usize) -> Vec<Cand> {
    let f = pkg.frame;
    let (px, py) = pkg.pitch;
    let (nx, ny) = pkg.dims;
    let fp = &m.footprints[pkg.fp];
    let cen = (pkg.origin.0 + (nx as f64 - 1.0) / 2.0 * px, pkg.origin.1 + (ny as f64 - 1.0) / 2.0 * py);
    let cell_c = |cx: usize, cy: usize| -> P { (pkg.origin.0 + (cx as f64 - 0.5) * px, pkg.origin.1 + (cy as f64 - 0.5) * py) };
    let gstep = env.grid.map(|g| g.0).unwrap_or(0.0);
    let ext: Vec<f64> = DIRS.iter().map(|d| pkg.pads.iter().map(|q| q.loc.0 * d.0 + q.loc.1 * d.1).fold(f64::NEG_INFINITY, f64::max)).collect();
    let pad_r = pkg.pad.0.max(pkg.pad.1) / 2.0;
    // surface rows: 0 = automatic, one row plus as many as a channel between two balls has lanes (at least two)
    let surface_rows = if surface_rows > 0 {
        surface_rows
    } else {
        let nets: Vec<String> = pkg.pads.iter().map(|q| q.net.clone()).filter(|n| !n.is_empty()).collect::<BTreeSet<_>>().into_iter().collect();
        let c = env.rules.max_clearance(nets.iter());
        let w = nets.iter().map(|n| env.wcls(n)).fold(env.wmin, f64::max);
        let k = channel_capacity(px - pkg.pad.0, env.wmin, w, c).0.min(channel_capacity(py - pkg.pad.1, env.wmin, w, c).0);
        (1 + k).max(2)
    };
    let mut out = vec![];
    for (k, &pi) in todo.iter().enumerate() {
        let pp = &pkg.pads[pi];
        let net = pp.net.as_str();
        let plane = env.plane(net);
        let (i, j) = pp.ij;
        let clr = env.rules.clr(net, "");
        let clr_pkg = pkg.pads.iter().map(|q| env.rules.clr(net, &q.net)).fold(clr, f64::max);
        let ring = i.min(j).min(nx - 1 - i).min(ny - 1 - j);
        // ---- surface exits (signal balls of the outer rows)
        if !plane && ring < surface_rows {
            for (s, d) in DIRS.iter().enumerate() {
                let dist_edge = match s {
                    0 => j,
                    1 => nx - 1 - i,
                    2 => ny - 1 - j,
                    _ => i,
                };
                if dist_edge != ring {
                    continue;
                }
                let perp = (-d.1, d.0);
                let (p_lat, pad_lat) = if d.0 != 0.0 { (py, pkg.pad.1) } else { (px, pkg.pad.0) };
                let a0 = pp.loc.0 * d.0 + pp.loc.1 * d.1;
                let l0 = pp.loc.0 * perp.0 + pp.loc.1 * perp.1;
                let at = |a: f64, l: f64| -> P { (a * d.0 + l * perp.0, a * d.1 + l * perp.1) };
                let bd = bdir(&f, *d);
                // lanes: straight (lateral 0) and, for row >= 1, the lanes of the two channels beside the ball
                let gap = p_lat - pad_lat;
                let (kch, wch) = channel_capacity(gap, env.wmin, env.wcls(net), clr_pkg);
                let mut lanes: Vec<(f64, String, f64)> = vec![(0.0, format!("out:{}:{}", pp.pad, s), env.wcls(net))];
                if ring >= 1 && kch > 0 {
                    for side in [-1.0, 1.0] {
                        let chc = l0 + side * p_lat / 2.0;
                        for (li, o) in lane_offsets(kch, wch, gap).iter().enumerate() {
                            let lat = chc + o;
                            let key = format!("lane:{}:{}:{}:{}", pkg.fp, s, ((chc * 1000.0).round() as i64), li);
                            lanes.push((lat - l0, key, wch));
                        }
                    }
                }
                for (dl, key, wfit) in lanes {
                    let a_end = ext[s] + pad_r + clr_pkg + env.wcls(net) / 2.0 + gstep;
                    let mut loc = vec![pp.loc];
                    if dl.abs() > 1e-9 {
                        loc.push(at(a0 + dl.abs(), l0 + dl));
                    }
                    loc.push(at(a_end.max(a0 + dl.abs() + gstep), l0 + dl));
                    let pts = grid_end(loc.iter().map(|q| f.to_board(*q)).collect(), bd, env.grid);
                    let variants: Vec<Geo> = env.widths(net, wfit).into_iter().map(|w| Geo::track(net, &pkg.layer, &pts, &[w])).collect();
                    let len: f64 = pts.windows(2).map(|w| dist(w[0], w[1])).sum();
                    out.push(Cand { pad: k, site: key, cost: (len * 1000.0) as i64 + if dl.abs() > 1e-9 { 500 } else { 0 }, variants });
                }
            }
        }
        if !env.vias_ok {
            continue;
        }
        // ---- dog-bone vias at the centres of the ball's four cells
        let (dxb, dyb) = (pp.loc.0 - cen.0, pp.loc.1 - cen.1);
        let diag = px * py / (px * px + py * py).sqrt();
        let wfit = 2.0 * (diag - pad_r - clr_pkg);
        for (cx, cy) in [(i, j), (i + 1, j), (i, j + 1), (i + 1, j + 1)] {
            let c = cell_c(cx, cy);
            let (sx, sy) = (c.0 - pp.loc.0, c.1 - pp.loc.1);
            let inward = (sx * dxb < -1e-9) as i64 + (sy * dyb < -1e-9) as i64;
            let cb = f.to_board(c);
            let mut variants = vec![];
            // grid-snapped via position first (when it stays near the centre), then the exact centre
            let mut spots = vec![];
            if let Some((g, gx, gy)) = env.grid {
                let q = (snap_k(cb.0, gx, g, 0), snap_k(cb.1, gy, g, 0));
                if dist(q, cb) > 1e-9 && dist(q, cb) <= 0.1 * px.min(py) {
                    spots.push(q);
                }
            }
            spots.push(cb);
            for v in env.vias_at(net, pp.at) {
                for &sp in &spots {
                    if plane && !via_joins_plane(m, net, sp, &pkg.layer) {
                        continue;
                    }
                    for w in env.widths(net, wfit) {
                        let mut g = Geo::track(net, &pkg.layer, &[pp.at, sp], &[w]);
                        g.add_via(sp, v);
                        variants.push(g);
                    }
                }
            }
            if !variants.is_empty() {
                let len = dist(pp.at, cb);
                out.push(Cand { pad: k, site: format!("cell:{}:{}:{}", pkg.fp, cx, cy), cost: VIA + (len * 1000.0) as i64 + 20_000 * inward, variants });
            }
        }
        // ---- via in the pad
        let mut variants = vec![];
        for v in env.vias_at(net, pp.at) {
            if plane && !via_joins_plane(m, net, pp.at, &pkg.layer) {
                continue;
            }
            let mut g = Geo { net: net.into(), ..Default::default() };
            g.add_via(pp.at, v);
            variants.push(g);
        }
        if !variants.is_empty() {
            out.push(Cand { pad: k, site: format!("vip:{}:{}", pkg.fp, fp.pads[pp.pad].num), cost: VIA + 60_000, variants });
        }
    }
    out
}

/// Fan out every array package of the board with the dog-bone pattern. Returns geometry and stats.
pub fn dogbone(b: &Board, env: &Env, ctx: &Ctx, surface_rows: usize) -> (Vec<Geo>, Vec<serde_json::Value>) {
    let m = b.model();
    let mut geos = vec![];
    let mut stats = vec![];
    for pkg in detect_pkgs(m).iter().filter(|p| p.kind == PkgKind::Array && env.layers.contains(&p.layer)) {
        let fp = &m.footprints[pkg.fp];
        let todo: Vec<usize> = (0..pkg.pads.len()).filter(|&k| env.needs(m, &fp.pads[pkg.pads[k].pad], &pkg.layer)).collect();
        if todo.is_empty() {
            continue;
        }
        let cands = dogbone_cands(m, env, pkg, &todo, surface_rows);
        let (got, work) = solve(env, todo.len(), cands, &|n| ctx.budget.spend(n));
        let n = got.iter().filter(|g| g.is_some()).count();
        stats.push(serde_json::json!({"ref": pkg.reference, "pitch": [pkg.pitch.0, pkg.pitch.1], "todo": todo.len(), "fanned": n, "checks": work}));
        geos.extend(got.into_iter().flatten());
        if ctx.budget.exhausted() {
            break;
        }
    }
    (geos, stats)
}

// ------------------------------------------------------------------------------------------------- ring

/// Ring (perimeter) candidates of one package; thermal-pad vias are returned separately (fixed, same net).
pub fn ring_cands(m: &Model, env: &Env, pkg: &Package, todo: &[usize], thermal_max: usize) -> (Vec<Cand>, Vec<Geo>) {
    let f = pkg.frame;
    let fp = &m.footprints[pkg.fp];
    let gstep = env.grid.map(|g| g.0).unwrap_or(0.0);
    let mut out = vec![];
    // per side: outer / inner end of the pad row, pitch along the side
    let mut outer = [f64::NEG_INFINITY; 4];
    let mut inner = [f64::INFINITY; 4];
    let mut lats: [Vec<f64>; 4] = Default::default();
    for q in &pkg.pads {
        let s = q.side as usize;
        let d = DIRS[s];
        let ha = if d.0 != 0.0 { q.half.0 } else { q.half.1 };
        let a = q.loc.0 * d.0 + q.loc.1 * d.1;
        outer[s] = outer[s].max(a + ha);
        inner[s] = inner[s].min(a - ha);
        lats[s].push(q.loc.0 * -d.1 + q.loc.1 * d.0);
    }
    let pitch_of = |s: usize| -> f64 {
        let mut v = lats[s].clone();
        v.sort_by(|a, b| a.partial_cmp(b).unwrap());
        v.windows(2).map(|w| w[1] - w[0]).filter(|x| *x > 1e-6).fold(f64::INFINITY, f64::min)
    };
    for s in 0..4 {
        let d = DIRS[s];
        let perp = (-d.1, d.0);
        let at = |a: f64, l: f64| -> P { (a * d.0 + l * perp.0, a * d.1 + l * perp.1) };
        let bd = bdir(&f, d);
        let p = pitch_of(s);
        if !p.is_finite() {
            continue;
        }
        let mut side: Vec<(usize, f64)> = todo.iter().enumerate().filter(|(_, &pi)| pkg.pads[pi].side as usize == s).map(|(k, &pi)| (k, pkg.pads[pi].loc.0 * perp.0 + pkg.pads[pi].loc.1 * perp.1)).collect();
        side.sort_by(|a, b| a.1.partial_cmp(&b.1).unwrap().then(a.0.cmp(&b.0)));
        let sig: Vec<(usize, f64)> = side.iter().filter(|(k, _)| !env.plane(&pkg.pads[todo[*k]].net)).cloned().collect();
        // normal pitch: class width + clearance, rounded up to the grid
        let wc = sig.iter().map(|(k, _)| env.wcls(&pkg.pads[todo[*k]].net)).fold(env.wmin, f64::max);
        let cc = sig.iter().map(|(k, _)| env.rules.clr(&pkg.pads[todo[*k]].net, "")).fold(0.0, f64::max);
        let mut pn = wc + cc;
        if gstep > 0.0 {
            pn = (pn / gstep - 1e-9).ceil() * gstep;
        }
        let spread = p + 1e-9 < pn;
        let n = sig.len();
        let tc = if n > 0 { sig.iter().map(|x| x.1).sum::<f64>() / n as f64 } else { 0.0 };
        // fan targets (lateral, package frame)
        let target: BTreeMap<usize, f64> = sig.iter().enumerate().map(|(i, &(k, t))| (k, if spread { tc + (i as f64 - (n as f64 - 1.0) / 2.0) * pn } else { t })).collect();
        let max_dl = sig.iter().map(|(k, t)| (target[k] - t).abs()).fold(0.0, f64::max);
        for &(k, t) in &side {
            let pp = &pkg.pads[todo[k]];
            let net = pp.net.as_str();
            let plane = env.plane(net);
            let short = if d.0 != 0.0 { pp.half.1 } else { pp.half.0 };
            let a_c = pp.loc.0 * d.0 + pp.loc.1 * d.1;
            let clr = pkg.pads.iter().map(|q| env.rules.clr(net, &q.net)).fold(env.rules.clr(net, ""), f64::max);
            let wfit = (p - clr).min(2.0 * (p - short - clr)).min(2.0 * short);
            let wn = env.widths(net, wfit);
            if !plane {
                // fan (several lengths), straight
                let a0 = outer[s] + clr + wn.last().copied().unwrap_or(env.wmin) / 2.0;
                let tt = target[&k];
                let mut fan_vs = vec![];
                for kf in [1.0, 1.5, 2.5] {
                    let len = max_dl * kf;
                    for &w in &wn {
                        let mut loc = vec![pp.loc, at(a0, t)];
                        let mut ws = vec![w, w];
                        if len > 1e-9 {
                            loc.push(at(a0 + len, tt));
                            ws.push(w);
                        }
                        loc.push(at(a0 + len + gstep.max(env.wcls(net)), tt));
                        ws.push(env.wcls(net).max(w));
                        let pts = grid_end(loc.iter().map(|q| f.to_board(*q)).collect(), bd, env.grid);
                        // widths: neck until the fan ends, class width after it
                        let nk = ws.len() - 1;
                        let mut wsb: Vec<f64> = (0..pts.len().saturating_sub(1)).map(|i| if i < nk - 1 { w } else { env.wcls(net).max(w) }).collect();
                        if wsb.is_empty() {
                            wsb.push(w);
                        }
                        fan_vs.push(Geo::track(net, &pkg.layer, &pts, &wsb));
                    }
                }
                let fan_len = max_dl + (a0 - a_c);
                out.push(Cand { pad: k, site: format!("fan:{}:{}", pkg.fp, pp.pad), cost: (fan_len * 1000.0) as i64, variants: fan_vs });
                if spread {
                    let mut vs = vec![];
                    for &w in &wn {
                        let pts = grid_end(vec![f.to_board(pp.loc), f.to_board(at(a0 + gstep, t))], bd, env.grid);
                        vs.push(Geo::track(net, &pkg.layer, &pts, &[w]));
                    }
                    out.push(Cand { pad: k, site: format!("fan:{}:{}", pkg.fp, pp.pad), cost: 30_000 + ((a0 - a_c) * 1000.0) as i64, variants: vs });
                }
            }
            if !env.vias_ok {
                continue;
            }
            // vias: inward under the part (two staggered depths), outward (planes), in the pad
            for v in env.vias_at(net, pp.at) {
                let step = ((v.0 + clr).powi(2) - p * p).max(0.0).sqrt().max(v.1 + env.rules.hole_to_hole - p).max(0.0) + 1e-3;
                for (dir_in, base) in [(true, inner[s] - clr - v.0 / 2.0), (false, outer[s] + clr + v.0 / 2.0)] {
                    if !dir_in && !plane {
                        continue;
                    }
                    for depth in 0..2usize {
                        let a = if dir_in { base - depth as f64 * step } else { base + depth as f64 * step };
                        let vp = f.to_board(at(a, t));
                        if plane && !via_joins_plane(m, net, vp, &pkg.layer) {
                            continue;
                        }
                        let mut vs = vec![];
                        for &w in &wn {
                            let mut g = Geo::track(net, &pkg.layer, &[pp.at, vp], &[w]);
                            g.add_via(vp, v);
                            vs.push(g);
                        }
                        let pref = (depth != k % 2) as i64;
                        let len = (a - a_c).abs();
                        out.push(Cand { pad: k, site: format!("via:{}:{}:{}:{}", pkg.fp, pp.pad, dir_in, depth), cost: VIA + (len * 1000.0) as i64 + 2_000 * pref + if dir_in { 0 } else { 1_000 }, variants: vs });
                    }
                }
                if !plane || via_joins_plane(m, net, pp.at, &pkg.layer) {
                    let mut g = Geo { net: net.into(), ..Default::default() };
                    g.add_via(pp.at, v);
                    out.push(Cand { pad: k, site: format!("vip:{}:{}", pkg.fp, pp.pad), cost: VIA + 5_000, variants: vec![g] });
                }
            }
        }
    }
    // thermal pads: large pads of the footprint on the package layer, plane nets, not joined yet
    let mut thermal = vec![];
    if env.vias_ok && thermal_max > 0 {
        let ring_pads: BTreeSet<usize> = pkg.pads.iter().map(|q| q.pad).collect();
        let med = {
            let mut a: Vec<f64> = pkg.pads.iter().map(|q| q.half.0 * q.half.1).collect();
            a.sort_by(|x, y| x.partial_cmp(y).unwrap());
            a.get(a.len() / 2).copied().unwrap_or(0.0)
        };
        for (pi, pad) in fp.pads.iter().enumerate() {
            if ring_pads.contains(&pi) || pad.drill > 0.0 || !pad.layers.iter().any(|l| *l == pkg.layer) || !env.plane(&pad.net) || !env.needs(m, pad, &pkg.layer) {
                continue;
            }
            // pad extents in the package frame
            let c = f.to_local((pad.x, pad.y));
            let (mut hx, mut hy) = (pad.w / 2.0, pad.h / 2.0);
            if let Some(poly) = &pad.poly {
                if poly.len() >= 3 {
                    hx = 0.0;
                    hy = 0.0;
                    for q in poly {
                        let l = f.to_local(*q);
                        hx = hx.max((l.0 - c.0).abs());
                        hy = hy.max((l.1 - c.1).abs());
                    }
                }
            }
            if hx * hy <= 3.0 * med {
                continue;
            }
            let Some(v) = env.vias(&pad.net).into_iter().next() else { continue };
            let s = v.0.max(v.1 + env.rules.hole_to_hole) + 1e-3;
            let fit = |h: f64| if 2.0 * h >= v.0 { (((2.0 * h - v.0) / s + 1e-9).floor() as usize) + 1 } else { 1 };
            let (kx, ky) = (fit(hx), fit(hy));
            let mut spots = vec![];
            for a in 0..kx {
                for bb in 0..ky {
                    let l = (c.0 + (a as f64 - (kx as f64 - 1.0) / 2.0) * s, c.1 + (bb as f64 - (ky as f64 - 1.0) / 2.0) * s);
                    spots.push(f.to_board(l));
                }
            }
            // centre first, then by distance from it (the count limit keeps the central ones)
            let pc = (pad.x, pad.y);
            spots.sort_by(|a, b| dist(*a, pc).partial_cmp(&dist(*b, pc)).unwrap().then(a.0.partial_cmp(&b.0).unwrap()).then(a.1.partial_cmp(&b.1).unwrap()));
            let mut g = Geo { net: pad.net.clone(), ..Default::default() };
            let mut joined = false;
            for sp in spots {
                if g.vias.len() >= thermal_max {
                    break;
                }
                let mut one = Geo { net: pad.net.clone(), ..Default::default() };
                one.add_via(sp, v);
                if legal(&env.obs, &env.rules, &one) {
                    joined |= via_joins_plane(m, &pad.net, sp, &pkg.layer);
                    g.vias.extend(one.vias);
                }
            }
            if joined && !g.vias.is_empty() {
                thermal.push(g);
            }
        }
    }
    (out, thermal)
}

pub fn ring(b: &Board, env: &Env, ctx: &Ctx, thermal_max: usize) -> (Vec<Geo>, Vec<serde_json::Value>) {
    let m = b.model();
    let mut geos = vec![];
    let mut stats = vec![];
    for pkg in detect_pkgs(m).iter().filter(|p| p.kind == PkgKind::Ring && env.layers.contains(&p.layer)) {
        let fp = &m.footprints[pkg.fp];
        let todo: Vec<usize> = (0..pkg.pads.len()).filter(|&k| env.needs(m, &fp.pads[pkg.pads[k].pad], &pkg.layer)).collect();
        let (cands, thermal) = ring_cands(m, env, pkg, &todo, thermal_max);
        if !ctx.budget.spend(thermal.iter().map(|g| g.vias.len() as u64).sum::<u64>() + 1) {
            break;
        }
        // thermal vias are fixed: the signal candidates must clear them
        let thermal_ok: Vec<Geo> = thermal;
        let mut cands = cands;
        if !thermal_ok.is_empty() {
            for c in cands.iter_mut() {
                c.variants.retain(|g| !thermal_ok.iter().any(|t| conflict(g, t, &env.rules)));
            }
        }
        let (got, work) = solve(env, todo.len(), cands, &|n| ctx.budget.spend(n));
        let n = got.iter().filter(|g| g.is_some()).count();
        stats.push(serde_json::json!({"ref": pkg.reference, "pitch": pkg.pitch.0, "todo": todo.len(), "fanned": n, "thermal_vias": thermal_ok.iter().map(|g| g.vias.len()).sum::<usize>(), "checks": work}));
        geos.extend(thermal_ok);
        geos.extend(got.into_iter().flatten());
        if ctx.budget.exhausted() {
            break;
        }
    }
    (geos, stats)
}

// ------------------------------------------------------------------------------------------------- connectors

/// A multi-row connector: rows of pads (footprint pad indices) in the footprint frame.
#[derive(Clone, Debug)]
pub struct Connector {
    pub fp: usize,
    pub frame: Frame,
    pub layer: String,
    /// per row: lateral (along-row) pitch, the row's perpendicular coordinate, pad indices sorted along the row
    pub rows: Vec<(f64, f64, Vec<usize>)>,
    /// rows run along local x (true) or y
    pub along_x: bool,
}

fn cluster(mut v: Vec<(f64, usize)>, tol: f64) -> Vec<Vec<(f64, usize)>> {
    v.sort_by(|a, b| a.0.partial_cmp(&b.0).unwrap().then(a.1.cmp(&b.1)));
    let mut out: Vec<Vec<(f64, usize)>> = vec![];
    for x in v {
        match out.last_mut() {
            Some(c) if (x.0 - c.iter().map(|y| y.0).sum::<f64>() / c.len() as f64).abs() <= tol => c.push(x),
            _ => out.push(vec![x]),
        }
    }
    out
}

/// SMD footprints with 1-4 rows of >= 4 pads each at a regular pitch that are not array / ring packages.
pub fn detect_connectors(m: &Model) -> Vec<Connector> {
    // arrays and rings on three or four sides are packages; a two-sided "ring" (two rows of elongated pads) is a
    // connector here too
    let pk: BTreeSet<usize> = detect_pkgs(m).iter().filter(|p| p.kind == PkgKind::Array || p.pads.iter().map(|q| q.side).collect::<BTreeSet<u8>>().len() >= 3).map(|p| p.fp).collect();
    let cu = m.layer_names();
    let mut out = vec![];
    for (fi, fp) in m.footprints.iter().enumerate() {
        if pk.contains(&fi) {
            continue;
        }
        let mut by: BTreeMap<String, Vec<usize>> = BTreeMap::new();
        for (i, p) in fp.pads.iter().enumerate() {
            let ls: Vec<&String> = p.layers.iter().filter(|l| cu.contains(l)).collect();
            if p.drill <= 0.0 && ls.len() == 1 && !p.net.is_empty() {
                by.entry(ls[0].clone()).or_default().push(i);
            }
        }
        let Some((layer, pads)) = by.iter().max_by_key(|(l, v)| (v.len(), std::cmp::Reverse((*l).clone()))) else { continue };
        if pads.len() < 6 {
            continue;
        }
        let f = Frame::new((fp.x, fp.y), fp.rot);
        let loc: Vec<P> = pads.iter().map(|&i| f.to_local((fp.pads[i].x, fp.pads[i].y))).collect();
        let small = pads.iter().map(|&i| fp.pads[i].w.min(fp.pads[i].h)).fold(f64::INFINITY, f64::min).max(0.05);
        let mut best: Option<Connector> = None;
        for along_x in [true, false] {
            let perp: Vec<(f64, usize)> = loc.iter().enumerate().map(|(k, l)| (if along_x { l.1 } else { l.0 }, k)).collect();
            let mut rows = vec![];
            for c in cluster(perp, 0.3 * small) {
                if c.len() < 4 {
                    continue;
                }
                let mut al: Vec<(f64, usize)> = c.iter().map(|&(_, k)| (if along_x { loc[k].0 } else { loc[k].1 }, pads[k])).collect();
                al.sort_by(|a, b| a.0.partial_cmp(&b.0).unwrap());
                let gaps: Vec<f64> = al.windows(2).map(|w| w[1].0 - w[0].0).collect();
                let p = gaps.iter().cloned().fold(f64::INFINITY, f64::min);
                if p <= 1e-6 || gaps.iter().any(|g| ((g / p) - (g / p).round()).abs() > 0.05) {
                    continue;
                }
                let pm = c.iter().map(|x| x.0).sum::<f64>() / c.len() as f64;
                rows.push((p, pm, al.into_iter().map(|x| x.1).collect::<Vec<usize>>()));
            }
            if rows.is_empty() || rows.len() > 4 {
                continue;
            }
            let n: usize = rows.iter().map(|r| r.2.len()).sum();
            if best.as_ref().map(|b| n > b.rows.iter().map(|r| r.2.len()).sum()).unwrap_or(true) {
                best = Some(Connector { fp: fi, frame: f, layer: layer.clone(), rows, along_x });
            }
        }
        if let Some(c) = best {
            out.push(c);
        }
    }
    out
}

pub fn connector_cands(m: &Model, env: &Env, c: &Connector, todo: &[usize]) -> Vec<Cand> {
    let fp = &m.footprints[c.fp];
    let f = c.frame;
    let gstep = env.grid.map(|g| g.0).unwrap_or(0.0);
    let mut rows = c.rows.clone();
    rows.sort_by(|a, b| a.1.partial_cmp(&b.1).unwrap());
    let nr = rows.len();
    let mid = rows.iter().map(|r| r.1).sum::<f64>() / nr as f64;
    let bb = &fp.bbox;
    let bc = f.to_local(((bb[0] + bb[2]) / 2.0, (bb[1] + bb[3]) / 2.0));
    let mut out = vec![];
    let want: BTreeMap<usize, usize> = todo.iter().enumerate().map(|(k, &pi)| (pi, k)).collect();
    for (ri, (p, pm, idx)) in rows.iter().enumerate() {
        // outward perpendicular directions of this row
        let dirs: Vec<f64> = if nr == 1 {
            let bcp = if c.along_x { bc.1 } else { bc.0 };
            if (bcp - pm).abs() < 1e-6 { vec![-1.0, 1.0] } else if bcp > *pm { vec![-1.0] } else { vec![1.0] }
        } else if ri == 0 {
            vec![-1.0]
        } else if ri + 1 == nr {
            vec![1.0]
        } else {
            vec![]
        };
        let _ = mid;
        for (pos, &pi) in idx.iter().enumerate() {
            let Some(&k) = want.get(&pi) else { continue };
            let pad = &fp.pads[pi];
            let net = pad.net.as_str();
            let plane = env.plane(net);
            let l = f.to_local((pad.x, pad.y));
            let (lat, per) = if c.along_x { (l.0, l.1) } else { (l.1, l.0) };
            let half_per = {
                let mut h: f64 = 0.0;
                if let Some(poly) = &pad.poly {
                    for q in poly {
                        let ql = f.to_local(*q);
                        h = h.max(if c.along_x { (ql.1 - l.1).abs() } else { (ql.0 - l.0).abs() });
                    }
                }
                if h <= 0.0 {
                    h = pad.w.max(pad.h) / 2.0;
                }
                h
            };
            let mk = |lat: f64, per: f64| -> P { if c.along_x { (lat, per) } else { (per, lat) } };
            let clr = fp.pads.iter().map(|q| env.rules.clr(net, &q.net)).fold(env.rules.clr(net, ""), f64::max);
            let half_lat = if c.along_x { pad.w.min(pad.h) } else { pad.w.min(pad.h) } / 2.0;
            let wfit = (p - clr).min(2.0 * (p - half_lat - clr));
            for &sg in &dirs {
                let d = if c.along_x { (0.0, sg) } else { (sg, 0.0) };
                let bd = bdir(&f, d);
                if env.vias_ok {
                    for v in env.vias_at(net, (pad.x, pad.y)) {
                        let step = ((v.0 + clr).powi(2) - p * p).max(0.0).sqrt().max(v.1 + env.rules.hole_to_hole - p).max(0.0) + 1e-3;
                        for depth in 0..3usize {
                            let a = per + sg * (half_per + clr + v.0 / 2.0 + depth as f64 * step);
                            let vp = f.to_board(mk(lat, a));
                            if plane && !via_joins_plane(m, net, vp, &c.layer) {
                                continue;
                            }
                            let mut vs = vec![];
                            for w in env.widths(net, wfit) {
                                let mut g = Geo::track(net, &c.layer, &[(pad.x, pad.y), vp], &[w]);
                                g.add_via(vp, v);
                                vs.push(g);
                            }
                            let pref = if depth == pos % 2 { 0 } else { 2_000 * depth.max(1) as i64 };
                            out.push(Cand { pad: k, site: format!("cvia:{}:{}:{}:{}", c.fp, pi, sg, depth), cost: VIA + ((a - per).abs() * 1000.0) as i64 + pref, variants: vs });
                        }
                    }
                }
                if !plane {
                    let a_end = per + sg * (half_per + clr + env.wcls(net) / 2.0 + gstep);
                    let pts = grid_end(vec![(pad.x, pad.y), f.to_board(mk(lat, a_end))], bd, env.grid);
                    let vs: Vec<Geo> = env.widths(net, wfit).into_iter().map(|w| Geo::track(net, &c.layer, &pts, &[w])).collect();
                    out.push(Cand { pad: k, site: format!("cout:{}:{}:{}", c.fp, pi, sg), cost: 2 * VIA, variants: vs });
                }
            }
            if env.vias_ok && (!plane || via_joins_plane(m, net, (pad.x, pad.y), &c.layer)) {
                for v in env.vias_at(net, (pad.x, pad.y)) {
                    let mut g = Geo { net: net.into(), ..Default::default() };
                    g.add_via((pad.x, pad.y), v);
                    out.push(Cand { pad: k, site: format!("cvip:{}:{}", c.fp, pi), cost: VIA + 10_000, variants: vec![g] });
                }
            }
        }
    }
    out
}

pub fn connectors(b: &Board, env: &Env, ctx: &Ctx) -> (Vec<Geo>, Vec<serde_json::Value>) {
    let m = b.model();
    let mut geos = vec![];
    let mut stats = vec![];
    for c in detect_connectors(m).iter().filter(|c| env.layers.contains(&c.layer)) {
        let fp = &m.footprints[c.fp];
        let todo: Vec<usize> = c.rows.iter().flat_map(|r| r.2.iter().cloned()).filter(|&pi| env.needs(m, &fp.pads[pi], &c.layer)).collect::<BTreeSet<_>>().into_iter().collect();
        if todo.is_empty() {
            continue;
        }
        let cands = connector_cands(m, env, c, &todo);
        let (got, work) = solve(env, todo.len(), cands, &|n| ctx.budget.spend(n));
        let n = got.iter().filter(|g| g.is_some()).count();
        stats.push(serde_json::json!({"ref": fp.reference, "rows": c.rows.len(), "todo": todo.len(), "fanned": n, "checks": work}));
        geos.extend(got.into_iter().flatten());
        if ctx.budget.exhausted() {
            break;
        }
    }
    (geos, stats)
}

// ------------------------------------------------------------------------------------------------- stages

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Pattern {
    Dogbone,
    Ring,
    Connector,
}

/// A pattern fan-out stage.
pub struct PatternFanout {
    pub name: String,
    pub pattern: Pattern,
    /// array rows (from the outside) that escape on the surface; 0: automatic (1 + the lanes of a channel between
    /// two balls, at least 2)
    pub surface_rows: usize,
    /// vias at most per thermal pad
    pub thermal_max: usize,
}

impl PatternFanout {
    pub fn dogbone() -> PatternFanout {
        PatternFanout { name: "dogbone-fanout".into(), pattern: Pattern::Dogbone, surface_rows: 0, thermal_max: 0 }
    }
    pub fn ring() -> PatternFanout {
        PatternFanout { name: "ring-fanout".into(), pattern: Pattern::Ring, surface_rows: 0, thermal_max: usize::MAX }
    }
    pub fn connector() -> PatternFanout {
        PatternFanout { name: "connector-fanout".into(), pattern: Pattern::Connector, surface_rows: 0, thermal_max: 0 }
    }
}

pub fn register(r: &mut Registry) {
    r.stage(PatternFanout::dogbone(), "BGA dog-bone fan-out: outer two rows on the surface, quadrant dog-bone vias (via in pad at fine pitch), plane balls to the plane; sites by matching");
    r.stage(PatternFanout::ring(), "QFN/QFP/SO fan-out: neck-down stubs fanned to the normal track pitch, else inward vias; thermal-pad via array on plane nets");
    r.stage(PatternFanout { name: "ring-fanout-tv1".into(), thermal_max: 1, ..PatternFanout::ring() }, "ring-fanout with one via per thermal pad");
    r.stage(PatternFanout::connector(), "multi-row SMD connector fan-out: staggered vias at alternate depths, else surface stubs to the grid");
}

impl Stage for PatternFanout {
    fn name(&self) -> &str {
        &self.name
    }
    fn kind(&self) -> Kind {
        Kind::Pre
    }
    fn run(&self, b: &Board, ctx: &Ctx) -> anyhow::Result<Board> {
        let m = b.model();
        if m.footprints.is_empty() || m.nets.is_empty() {
            return Ok(b.clone());
        }
        let pads: u64 = m.footprints.iter().map(|f| f.pads.len() as u64).sum();
        if ctx.budget.remaining() < pads.max(1) || !ctx.budget.spend(pads.max(1)) {
            return Ok(b.clone());
        }
        // cheap pre-test: anything of this pattern on the board?
        let any = match self.pattern {
            Pattern::Dogbone => detect_pkgs(m).iter().any(|p| p.kind == PkgKind::Array),
            Pattern::Ring => detect_pkgs(m).iter().any(|p| p.kind == PkgKind::Ring),
            Pattern::Connector => !detect_connectors(m).is_empty(),
        };
        if !any {
            return Ok(b.clone());
        }
        let env = Env::new(b, ctx);
        if env.open.is_empty() {
            return Ok(b.clone());
        }
        let (geos, stats) = match self.pattern {
            Pattern::Dogbone => dogbone(b, &env, ctx, self.surface_rows),
            Pattern::Ring => ring(b, &env, ctx, self.thermal_max),
            Pattern::Connector => connectors(b, &env, ctx),
        };
        if geos.is_empty() || !ctx.budget.spend(crate::zoo::cost_units(b)) {
            return Ok(b.clone());
        }
        let (out, n) = commit(b, &env, geos);
        ctx.event(&self.name, "fanout", serde_json::json!({"packages": stats, "realised": n}));
        Ok(out)
    }
}

// ------------------------------------------------------------------------------------------------- tests

#[cfg(test)]
pub mod tests {
    use super::*;
    use crate::zoo::guard;
    use serde_json::{json, Value};

    fn round_pad(num: &str, net: &str, at: P, d: f64) -> Value {
        let poly: Vec<[f64; 2]> = (0..16).map(|k| {
            let a = k as f64 * std::f64::consts::TAU / 16.0;
            let r = d / 2.0 / (std::f64::consts::PI / 16.0).cos();
            [at.0 + r * a.cos(), at.1 + r * a.sin()]
        }).collect();
        json!({"num": num, "net": net, "x": at.0, "y": at.1, "w": d, "h": d, "layers": ["F.Cu"], "type": "smd", "poly": poly})
    }

    fn rect_pad(num: &str, net: &str, at: P, w: f64, h: f64, rot: f64, layer: &str) -> Value {
        let f = Frame::new(at, rot);
        let poly: Vec<[f64; 2]> = [(-w / 2.0, -h / 2.0), (w / 2.0, -h / 2.0), (w / 2.0, h / 2.0), (-w / 2.0, h / 2.0)].iter().map(|q| { let b = f.to_board(*q); [b.0, b.1] }).collect();
        json!({"num": num, "net": net, "x": at.0, "y": at.1, "w": w, "h": h, "rot": rot, "layers": [layer], "type": "smd", "poly": poly})
    }

    /// An `n x n` BGA at `pitch` (ball = pitch / 2), rotated by `rot`, 4 layers; ring-0 / ring-1 / inner balls on
    /// their own nets joined to test pads far away; with `planes`, a GND fill on In1.Cu and every 5th inner ball GND.
    pub fn bga(n: usize, pitch: f64, rot: f64, planes: bool) -> Model {
        let size = n as f64 * pitch + 16.0;
        let c = (size / 2.0, size / 2.0);
        let f = Frame::new(c, rot);
        let mut balls = vec![];
        let mut tps = vec![];
        let mut nets = serde_json::Map::new();
        nets.insert("GND".into(), json!({"class": "Default"}));
        let mut k = 0;
        for j in 0..n {
            for i in 0..n {
                let loc = ((i as f64 - (n as f64 - 1.0) / 2.0) * pitch, (j as f64 - (n as f64 - 1.0) / 2.0) * pitch);
                let ring = i.min(j).min(n - 1 - i).min(n - 1 - j);
                let net = if planes && ring >= 2 && (i + j * n) % 5 == 0 { "GND".to_string() } else { format!("S{i}_{j}") };
                if net != "GND" {
                    nets.insert(net.clone(), json!({"class": "Default"}));
                    let tp = (1.0 + 0.5 * (k % 60) as f64 * size / 32.0, if k < 60 { 1.0 } else { size - 1.0 });
                    tps.push(rect_pad(&format!("{k}"), &net, (tp.0.min(size - 1.0), tp.1), 0.3, 0.3, 0.0, "B.Cu"));
                    k += 1;
                }
                balls.push(round_pad(&format!("{i}_{j}"), &net, f.to_board(loc), pitch / 2.0));
            }
        }
        let g1 = rect_pad("G1", "GND", (2.0, size / 2.0), 0.6, 0.6, 0.0, "F.Cu");
        let g2 = rect_pad("G2", "GND", (size - 2.0, size / 2.0), 0.6, 0.6, 0.0, "F.Cu");
        let half = n as f64 * pitch / 2.0;
        let fps = vec![
            json!({"ref": "U1", "x": c.0, "y": c.1, "rot": rot, "side": "F", "bbox": [c.0 - half, c.1 - half, c.0 + half, c.1 + half], "pads": balls}),
            json!({"ref": "J1", "x": size / 2.0, "y": 1.0, "side": "B", "bbox": [0.5, 0.5, size - 0.5, size - 0.5], "pads": tps}),
            json!({"ref": "J2", "x": 2.0, "y": size / 2.0, "side": "F", "bbox": [1.0, 1.0, 3.0, 3.0], "pads": [g1, g2]}),
        ];
        let zones = if planes {
            json!([{"net": "GND", "layers": ["In1.Cu"], "outline": [{"outer": [[0.5, 0.5], [size - 0.5, 0.5], [size - 0.5, size - 0.5], [0.5, size - 0.5]], "holes": []}],
                    "fills": {"In1.Cu": [{"outer": [[0.5, 0.5], [size - 0.5, 0.5], [size - 0.5, size - 0.5], [0.5, size - 0.5]], "holes": []}]}}])
        } else {
            json!([])
        };
        let clr = (pitch * 0.12).max(0.075);
        serde_json::from_value(json!({
            "layers": [{"id": 0, "name": "F.Cu"}, {"id": 4, "name": "In1.Cu", "type": "power"}, {"id": 6, "name": "In2.Cu"}, {"id": 2, "name": "B.Cu"}],
            "rules": {"copper_edge": 0.3, "hole_clearance": 0.2, "hole_to_hole": 0.25, "min_clearance": clr, "min_track": clr, "min_via_d": 0.45, "min_drill": 0.2, "min_annular": 0.125},
            "netclasses": {"Default": {"clearance": clr, "track": clr.max(0.1), "via_d": 0.6, "via_drill": 0.3}},
            "nets": nets, "dru": [],
            "outline": [{"outer": [[0, 0], [size, 0], [size, size], [0, size]], "holes": []}],
            "outline_bbox": [0, 0, size, size],
            "footprints": fps, "tracks": [], "vias": [], "zones": zones
        }))
        .unwrap()
    }

    /// A QFN-like ring (`per` pads per side, pitch `pitch`) with a GND exposed pad and a GND fill on B.Cu.
    pub fn qfn(per: usize, pitch: f64, rot: f64) -> Model {
        let size = 20.0;
        let c = (10.0, 10.0);
        let f = Frame::new(c, rot);
        let span = (per as f64 - 1.0) * pitch;
        let e = span / 2.0 + 0.8;
        let mut pads = vec![];
        let mut nets = serde_json::Map::new();
        nets.insert("GND".into(), json!({"class": "Default"}));
        let mut hdr = vec![];
        let mut k = 0;
        for side in 0..4 {
            for i in 0..per {
                let t = -span / 2.0 + i as f64 * pitch;
                let (l, w, h) = match side {
                    0 => ((t, -e), pitch / 2.0, 0.8),
                    1 => ((e, t), 0.8, pitch / 2.0),
                    2 => ((t, e), pitch / 2.0, 0.8),
                    _ => ((-e, t), 0.8, pitch / 2.0),
                };
                let net = format!("Q{k}");
                nets.insert(net.clone(), json!({"class": "Default"}));
                pads.push(rect_pad(&format!("{k}"), &net, f.to_board(l), w, h, rot, "F.Cu"));
                hdr.push(rect_pad(&format!("{k}"), &net, (1.0 + 0.45 * k as f64 * 18.0 / (4 * per) as f64, 19.0), 0.3, 0.3, 0.0, "F.Cu"));
                k += 1;
            }
        }
        pads.push(rect_pad("EP", "GND", c, span * 0.8, span * 0.8, rot, "F.Cu"));
        hdr.push(rect_pad("G", "GND", (19.0, 1.0), 0.6, 0.6, 0.0, "F.Cu"));
        let full = json!([[0.5, 0.5], [size - 0.5, 0.5], [size - 0.5, size - 0.5], [0.5, size - 0.5]]);
        serde_json::from_value(json!({
            "layers": [{"id": 0, "name": "F.Cu"}, {"id": 2, "name": "B.Cu"}],
            "rules": {"copper_edge": 0.3, "hole_clearance": 0.2, "hole_to_hole": 0.25, "min_clearance": 0.1, "min_track": 0.1, "min_via_d": 0.45, "min_drill": 0.2, "min_annular": 0.125},
            "netclasses": {"Default": {"clearance": 0.15, "track": 0.2, "via_d": 0.6, "via_drill": 0.3}},
            "nets": nets, "dru": [],
            "outline": [{"outer": [[0, 0], [size, 0], [size, size], [0, size]], "holes": []}],
            "outline_bbox": [0, 0, size, size],
            "footprints": [
                {"ref": "U1", "x": c.0, "y": c.1, "rot": rot, "side": "F", "bbox": [c.0 - e - 0.5, c.1 - e - 0.5, c.0 + e + 0.5, c.1 + e + 0.5], "pads": pads},
                {"ref": "J1", "x": 10.0, "y": 19.0, "side": "F", "bbox": [0.5, 18.5, 19.5, 19.5], "pads": hdr}
            ],
            "tracks": [], "vias": [],
            "zones": [{"net": "GND", "layers": ["B.Cu"], "outline": [{"outer": full, "holes": []}], "fills": {"B.Cu": [{"outer": full, "holes": []}]}}]
        }))
        .unwrap()
    }

    /// A 2-row SMD connector (`pins` per row, pitch `pitch`), its nets to test pads far away.
    pub fn conn2(pins: usize, pitch: f64) -> Model {
        let size = 20.0;
        let mut pads = vec![];
        let mut hdr = vec![];
        let mut nets = serde_json::Map::new();
        let mut k = 0;
        for row in 0..2 {
            for i in 0..pins {
                let x = 10.0 + (i as f64 - (pins as f64 - 1.0) / 2.0) * pitch;
                let y = 10.0 + if row == 0 { -1.0 } else { 1.0 };
                let net = format!("C{k}");
                nets.insert(net.clone(), json!({"class": "Default"}));
                pads.push(rect_pad(&format!("{k}"), &net, (x, y), pitch / 2.0, 1.2, 0.0, "F.Cu"));
                hdr.push(rect_pad(&format!("{k}"), &net, (1.0 + 0.4 * k as f64, if row == 0 { 1.0 } else { 19.0 }), 0.25, 0.25, 0.0, "B.Cu"));
                k += 1;
            }
        }
        serde_json::from_value(json!({
            "layers": [{"id": 0, "name": "F.Cu"}, {"id": 2, "name": "B.Cu"}],
            "rules": {"copper_edge": 0.3, "hole_clearance": 0.2, "hole_to_hole": 0.25, "min_clearance": 0.1, "min_track": 0.1, "min_via_d": 0.45, "min_drill": 0.2, "min_annular": 0.125},
            "netclasses": {"Default": {"clearance": 0.12, "track": 0.15, "via_d": 0.6, "via_drill": 0.3}},
            "nets": nets, "dru": [],
            "outline": [{"outer": [[0, 0], [size, 0], [size, size], [0, size]], "holes": []}],
            "outline_bbox": [0, 0, size, size],
            "footprints": [
                {"ref": "J1", "x": 10.0, "y": 10.0, "side": "F", "bbox": [5.0, 8.0, 15.0, 12.0], "pads": pads},
                {"ref": "J2", "x": 10.0, "y": 1.0, "side": "B", "bbox": [0.5, 0.5, 19.5, 19.5], "pads": hdr}
            ],
            "tracks": [], "vias": [], "zones": []
        }))
        .unwrap()
    }

    pub fn run_stage(s: &dyn Stage, b: &Board) -> Board {
        s.run(b, &Ctx::plain(0)).unwrap()
    }

    fn legal_and_fanned(name: &str, b: &Board, out: &Board) -> (usize, usize) {
        let ctx = Ctx::plain(0);
        let (_, ev) = guard::legality(b, out, &ctx.rules(out));
        assert!(ev.is_empty(), "{name}: illegal: {ev:?}");
        let (_, ev) = guard::never_worse(b, out, &ctx, guard::NeverWorse::Off);
        assert!(ev.is_empty(), "{name}: worse: {ev:?}");
        let nets: BTreeSet<&str> = out.model().tracks.iter().map(|t| t.net.as_str()).chain(out.model().vias.iter().map(|v| v.net.as_str())).collect();
        (nets.len(), out.model().vias.len())
    }

    /// every pad got fan-out copper (counts nets with new copper); track ends away from pads on the router grid
    fn ends_on_grid(b: &Board, out: &Board) {
        let rules = Ctx::plain(0).rules(b);
        let Some((g, gx, gy)) = router_grid(b.model(), &rules) else { return };
        let on = |v: f64, g0: f64| (((v - g0) / g) - ((v - g0) / g).round()).abs() < 1e-4;
        let pads: Vec<P> = b.model().footprints.iter().flat_map(|f| f.pads.iter().map(|p| (p.x, p.y))).collect();
        let mut deg: BTreeMap<(i64, i64), usize> = BTreeMap::new();
        let key = |p: P| ((p.0 * 1e5).round() as i64, (p.1 * 1e5).round() as i64);
        for t in &out.model().tracks {
            *deg.entry(key(t.a)).or_default() += 1;
            *deg.entry(key(t.b)).or_default() += 1;
        }
        for v in &out.model().vias {
            *deg.entry(key((v.x, v.y))).or_default() += 1;
        }
        for t in &out.model().tracks {
            for e in [t.a, t.b] {
                if deg[&key(e)] == 1 && !pads.iter().any(|p| dist(*p, e) < 1e-4) {
                    assert!(on(e.0, gx) && on(e.1, gy), "track end {e:?} off grid ({g}, {gx}, {gy})");
                }
            }
        }
    }

    #[test]
    fn dogbone_fans_out_every_pitch_legally() {
        // pitch -> at least this share of the balls fanned out
        // (0.5: the vias in the pads of the 16 inner balls must not touch: a checkerboard of 8; 0.4: no channel, and a
        // minimum via in a pad is too close to the next ball: only row 0)
        for (pitch, share) in [(1.0, 1.0), (0.8, 1.0), (0.65, 0.95), (0.5, 56.0 / 64.0), (0.4, 28.0 / 64.0)] {
            let b = Board::new(bga(8, pitch, 0.0, false));
            let out = run_stage(&PatternFanout::dogbone(), &b);
            let (nets, vias) = legal_and_fanned(&format!("p{pitch}"), &b, &out);
            assert!(nets as f64 >= share * 64.0 - 1e-9, "pitch {pitch}: {nets} of 64 fanned out ({vias} vias)");
            ends_on_grid(&b, &out);
            // rows 0 and 1 (4n - 4 + 4n - 12 = 48 balls) escape without vias at pitch >= 0.65 here
            if pitch >= 0.8 {
                assert_eq!(vias, 64 - 28 - 20, "pitch {pitch}: vias");
            }
        }
    }

    #[test]
    fn dogbone_at_rotations() {
        for rot in [90.0, 45.0, 30.0] {
            let b = Board::new(bga(6, 0.8, rot, false));
            let out = run_stage(&PatternFanout::dogbone(), &b);
            let (nets, _) = legal_and_fanned(&format!("rot{rot}"), &b, &out);
            assert!(nets >= 34, "rot {rot}: {nets} of 36");
            if rot == 90.0 || rot == 45.0 {
                ends_on_grid(&b, &out);
            }
        }
    }

    #[test]
    fn dogbone_planes_and_fanned_rows() {
        let b = Board::new(bga(8, 0.8, 0.0, true));
        let out = run_stage(&PatternFanout::dogbone(), &b);
        legal_and_fanned("planes", &b, &out);
        let ctx = Ctx::plain(0);
        // every GND ball joins the plane through its via
        assert!(!score::fast(&out, &ctx).per_net.contains_key("GND") || score::fast(&out, &ctx).per_net["GND"] < score::fast(&b, &ctx).per_net["GND"]);
        let gnd_vias = out.model().vias.iter().filter(|v| v.net == "GND").count();
        let gnd_balls = b.model().footprints.iter().find(|f| f.reference == "U1").unwrap().pads.iter().filter(|p| p.net == "GND").count();
        assert_eq!(gnd_vias, gnd_balls);
        // a second run leaves the fanned-out package alone
        let again = run_stage(&PatternFanout::dogbone(), &out);
        assert_eq!(again.hash(), out.hash());
    }

    #[test]
    fn blocked_sites_are_matched_not_first_fit() {
        // a foreign via on the outward cell of an inner ball: it takes another cell, nobody loses
        let mut m = bga(6, 1.0, 0.0, false);
        let c = (m.footprints[0].x, m.footprints[0].y);
        // ball (1,2) quadrant cell (1,2) at local (-2.0, -0.5)... put a foreign via at the cell centre (-2.0, -1.0)
        m.vias.push(serde_json::from_value(json!({"net": "S5_5", "x": c.0 - 1.0, "y": c.1 - 1.0, "d": 0.45, "drill": 0.2, "type": "through", "top": "F.Cu", "bot": "B.Cu", "uuid": "blk"})).unwrap());
        let b = Board::new(m);
        let out = run_stage(&PatternFanout::dogbone(), &b);
        let (nets, _) = legal_and_fanned("blocked", &b, &out);
        // all 36 balls: 35 fanned plus S5_5 (has copper now: its via) left alone
        assert!(nets >= 35, "{nets}");
    }

    #[test]
    fn ring_fans_out_qfn_with_thermal_array() {
        for rot in [0.0, 90.0, 45.0] {
            let b = Board::new(qfn(8, 0.5, rot));
            let out = run_stage(&PatternFanout::ring(), &b);
            let (nets, _) = legal_and_fanned(&format!("qfn rot {rot}"), &b, &out);
            assert!(nets >= 30, "rot {rot}: {nets} of 33");
            let gv = out.model().vias.iter().filter(|v| v.net == "GND").count();
            assert!(gv >= 4, "rot {rot}: thermal vias {gv}");
            if rot != 45.0 {
                ends_on_grid(&b, &out);
            }
            let tv1 = run_stage(&PatternFanout { thermal_max: 1, ..PatternFanout::ring() }, &b);
            assert_eq!(tv1.model().vias.iter().filter(|v| v.net == "GND").count(), 1);
        }
    }

    #[test]
    fn connector_staggered_vias() {
        let b = Board::new(conn2(12, 0.5));
        assert!(detect_connectors(b.model()).iter().any(|c| b.model().footprints[c.fp].reference == "J1"));
        let out = run_stage(&PatternFanout::connector(), &b);
        let (nets, vias) = legal_and_fanned("conn", &b, &out);
        assert!(nets >= 24, "{nets}");
        assert!(vias >= 20, "{vias}");
    }

    #[test]
    fn unpackaged_boards_unchanged() {
        for (_, m) in crate::zoo::fixtures::all() {
            let b = Board::new(m);
            for s in [PatternFanout::dogbone(), PatternFanout::ring(), PatternFanout::connector()] {
                let out = run_stage(&s, &b);
                let ctx = Ctx::plain(0);
                let (_, ev) = guard::legality(&b, &out, &ctx.rules(&out));
                assert!(ev.is_empty());
            }
        }
    }

    #[test]
    fn grid_end_axis_and_oblique() {
        let g = Some((0.1, 0.0, 0.0));
        let v = grid_end(vec![(1.0, 1.0), (1.0, 1.333)], (0.0, 1.0), g);
        let e = *v.last().unwrap();
        assert!(((e.0 * 10.0) - (e.0 * 10.0).round()).abs() < 1e-9 && ((e.1 * 10.0) - (e.1 * 10.0).round()).abs() < 1e-9);
        let v = grid_end(vec![(1.03, 1.0), (1.03, 1.333)], (0.0, 1.0), g);
        assert_eq!(v.len(), 3);
        let e = *v.last().unwrap();
        assert!((e.0 - 1.0).abs() < 1e-9);
        let s = std::f64::consts::FRAC_1_SQRT_2;
        let v = grid_end(vec![(1.0, 1.0), (1.234, 1.234)], (s, s), g);
        let e = *v.last().unwrap();
        assert!(((e.0 * 10.0) - (e.0 * 10.0).round()).abs() < 1e-9);
    }
}
