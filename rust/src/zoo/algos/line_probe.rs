//! `line-probe`: a gridless line-search router (Mikami-Tabuchi / Hightower family, extended to 45 degrees).
//!
//! Nets are routed one at a time in the seeded order (`general::net_order`); the new copper of every kept net is
//! an obstacle for the nets after it (an incremental `Obstacles` of new copper only, checked like
//! `check_new_copper` checks `Routes`). For one net the copper components are joined one at a time to a growing
//! tree (as `greedy-lee`): escape lines are cast from the tree's terminals (source side) and from the terminals of
//! the other components (target side) in the 8 octilinear directions. How far a line runs is found by probing the
//! exact obstacle model (`Obstacles` R-trees: fixed copper, holes, board edge, keep-outs, earlier new copper) with a
//! track of the net's width: galloping, then bisection to a fraction of width + clearance. Level `k + 1` lines start
//! at base points along level-`k` lines (evenly spaced, the far end included), turning by 45 or 90 degrees on the
//! same layer or, after a through via that passes `check_via` on all layers, in any direction on another routing
//! layer. Levels alternate between the two sides; a beam (best candidates by cost so far + octile distance to the
//! nearest terminal of the other side) bounds each level. When a source line meets a target line (crossing, or
//! collinear overlap) the meeting with the fewest vias, then the shortest length, is taken; its path is re-checked
//! exactly before it is used. A no-via search runs first, the search with vias only when it fails (vias rank above
//! bends and length).
//!
//! Departures from the textbook: base points are sampled (not every grid point, not only obstacle corners), and the
//! line set per level is a beam, so the search is not complete; to make up for that a net that the line search
//! cannot finish within the level limit falls back to `greedy-lee`'s maze search (a copy of it, on the `Grid` IR,
//! with all new copper rasterised as walls); the result that joins more components is kept (ties: the line
//! route). The fallback keeps the result at least as complete as a maze search of that net *on the same board
//! state*; since the line routes of earlier nets lie elsewhere than `greedy-lee`'s would, this is not a guarantee
//! against `greedy-lee` itself on a whole board.
//!
//! Budget: one unit per probe (track or via check against the obstacle model), per intersection test and per eight
//! generated candidates; the maze fallback charges one unit per node expansion as `greedy-lee`.
//!
//! Also registered: `line-probe-then-pathfinder` (line-probe, then `pathfinder-v1` on what remains, `complete`,
//! `tidy`).

use std::cell::OnceCell;
use std::cmp::Reverse;
use std::collections::{BTreeMap, BTreeSet, BinaryHeap};

use rstar::{primitives::GeomWithData, primitives::Rectangle, RTree, AABB};

use crate::geom::{dist, merge_collinear, snap, snap_pt, Shape, P};
use crate::obstacles::{check_new_copper, Item, Kind as ItemKind, NetRoute, NewVia, Obstacles, Routes, Seg, TOL};
use crate::route::grid::{Grid, FREE};
use crate::route::{conn, general};
use crate::rules::Rules;
use crate::zoo::algos::pathfinder_v1::PathfinderV1;
use crate::zoo::ir::grid::GridParams;
use crate::zoo::ir::obstacles::ObsParams;
use crate::zoo::registry::Registry;
use crate::zoo::stages::complete::Complete;
use crate::zoo::stages::tidy::Tidy;
use crate::zoo::{derive, score, Board, Ctx, Kind, Pipeline, Stage};

pub struct LineProbe {
    pub name: String,
    /// highest line level per side (level 0 = lines from the terminals; a path has at most 2 * max_level + 1 bends)
    pub max_level: usize,
    /// lines probed per side and level
    pub beam: usize,
    /// base points per line at most
    pub bases: usize,
    /// via penalty in units of (width + clearance), for the beam ordering only
    pub via_pen: f64,
    /// fall back to the maze search when the line search does not finish a net
    pub fallback: bool,
    /// cost of a via in grid steps in the maze fallback (as greedy-lee)
    pub via_cost: f64,
}

impl Default for LineProbe {
    fn default() -> Self {
        LineProbe { name: "line-probe".into(), max_level: 3, beam: 32, bases: 8, via_pen: 6.0, fallback: true, via_cost: 10.0 }
    }
}

pub fn pipeline() -> Pipeline {
    Pipeline::new("line-probe-then-pathfinder", Kind::Route).then(LineProbe::default(), 1).then(PathfinderV1::default(), 3).then(Complete::default(), 1).then(Tidy, 0)
}

#[cfg_attr(not(feature = "zoo-research"), allow(unused_variables))]
pub fn register(r: &mut Registry) {
    #[cfg(feature = "zoo-research")]
    r.algo(LineProbe::default(), "gridless octilinear line search (Mikami-Tabuchi / Hightower) on the exact obstacles, sequential, maze fallback per net");
    #[cfg(feature = "zoo-research")]
    r.algo(pipeline(), "line-probe, then pathfinder-v1 on what remains, complete, tidy");
}

const NONE: usize = usize::MAX;
/// wall reach of off-grid line routes in the maze fallback, in grid pitches
const LINE_WALL: f64 = 0.75;
const DIRS: [(i8, i8); 8] = [(1, 0), (1, 1), (0, 1), (-1, 1), (-1, 0), (-1, -1), (0, -1), (1, -1)];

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

fn nm(p: P) -> (i64, i64) {
    ((p.0 * 1e6).round() as i64, (p.1 * 1e6).round() as i64)
}

fn at(o: P, d: (i8, i8), t: f64) -> P {
    snap_pt((o.0 + d.0 as f64 * t, o.1 + d.1 as f64 * t))
}

fn dnorm(d: (i8, i8)) -> f64 {
    if d.0 != 0 && d.1 != 0 {
        std::f64::consts::SQRT_2
    } else {
        1.0
    }
}

fn octile(a: P, b: P) -> f64 {
    let (dx, dy) = ((a.0 - b.0).abs(), (a.1 - b.1).abs());
    dx.max(dy) - dx.min(dy) + std::f64::consts::SQRT_2 * dx.min(dy)
}

/// A terminal of a copper component: a point with the routing layers (obstacle indices) it has copper on.
#[derive(Clone, Debug)]
struct Root {
    p: P,
    layers: Vec<usize>,
    comp: usize,
}

#[derive(Clone, Debug)]
struct Line {
    layer: usize,
    o: P,
    d: (i8, i8),
    /// extent in axis units: the end is `at(o, d, len)`
    len: f64,
    /// parent line (NONE: starts at root `root`)
    parent: usize,
    /// a via at `o` (layer change from the parent / root)
    via: bool,
    root: usize,
    /// cost so far (length + via penalties) up to `o`
    g: f64,
    vias: usize,
}

impl Line {
    fn end(&self) -> P {
        at(self.o, self.d, self.len)
    }
}

/// A path: segments (layer, a, b) and via points.
#[derive(Clone, Debug, Default)]
struct Path {
    segs: Vec<(usize, P, P)>,
    vias: Vec<P>,
    target_comp: usize,
}

/// The exact legality model of one run: the board's obstacles plus the new copper of the nets kept so far.
struct Legal<'a> {
    base: &'a Obstacles,
    new: Obstacles,
    rules: &'a Rules,
    all: Vec<usize>,
}

impl Legal<'_> {
    fn track_ok(&self, a: P, b: P, w: f64, net: &str, l: usize) -> bool {
        let s = Shape::seg(a, b);
        let r = w / 2.0;
        self.base.copper_conflicts(&s, r, net, l, self.rules, None, true).is_empty()
            && self.base.edge_ok(&s, r)
            && self.base.keepout_ok(&s, r, Some(&self.base.layers[l]), "track")
            && self.new.copper_conflicts(&s, r, net, l, self.rules, None, true).is_empty()
    }

    fn via_ok(&self, xy: P, d: f64, drill: f64, net: &str) -> bool {
        if !self.base.check_via(xy, d, drill, net, &self.all, self.rules).0 {
            return false;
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

    /// Make a kept net's copper an obstacle for the nets after it.
    fn add(&mut self, net: &str, r: &NetRoute) {
        for s in &r.segs {
            if let Some(l) = self.base.layer_index(&s.layer) {
                self.new.items.push(Item { shape: Shape::seg(s.a, s.b), r: s.w / 2.0, net: net.to_string(), layer: Some(l), kind: ItemKind::New, refd: "new".into(), clr: None, tag: None });
            }
        }
        for v in &r.vias {
            for &l in &self.all {
                self.new.items.push(Item { shape: Shape::Point(v.xy), r: v.d / 2.0, net: net.to_string(), layer: Some(l), kind: ItemKind::New, refd: "newvia".into(), clr: None, tag: None });
            }
            self.new.items.push(Item { shape: Shape::Point(v.xy), r: v.drill / 2.0, net: net.to_string(), layer: None, kind: ItemKind::Hole, refd: "newvia".into(), clr: None, tag: None });
        }
        self.new.build();
    }
}

/// Per-net parameters and memo of the line search.
struct NetSearch<'a, 'b> {
    md: &'a Legal<'b>,
    net: &'a str,
    w: f64,
    via: Option<(f64, f64)>,
    /// routing layers (obstacle indices)
    rl: &'a [usize],
    bbox: [f64; 4],
    /// probe resolution and first step (axis units)
    res: f64,
    step: f64,
    spacing: f64,
    via_pen: f64,
    max_level: usize,
    beam: usize,
    bases: usize,
    ext: BTreeMap<(usize, (i64, i64), (i8, i8)), f64>,
    vmemo: BTreeMap<(i64, i64), bool>,
}

type Tree = RTree<GeomWithData<Rectangle<[f64; 2]>, usize>>;

struct Cand {
    h: f64,
    layer: usize,
    o: P,
    d: (i8, i8),
    parent: usize,
    via: bool,
    root: usize,
    g: f64,
    vias: usize,
}

struct Meet {
    a: usize,
    b: usize,
    x: P,
    vias: usize,
    len: f64,
}

impl NetSearch<'_, '_> {
    fn tmax(&self, o: P, d: (i8, i8)) -> f64 {
        let [x0, y0, x1, y1] = self.bbox;
        let mut t = f64::INFINITY;
        if d.0 > 0 {
            t = t.min(x1 - o.0);
        } else if d.0 < 0 {
            t = t.min(o.0 - x0);
        }
        if d.1 > 0 {
            t = t.min(y1 - o.1);
        } else if d.1 < 0 {
            t = t.min(o.1 - y0);
        }
        t.max(0.0)
    }

    fn probe(&self, a: P, b: P, l: usize, m: &mut Meter) -> bool {
        m.tick(1);
        self.md.track_ok(a, b, self.w, self.net, l)
    }

    /// How far a track of the net's width runs from `o` in direction `d` on layer `l` (axis units, memoised).
    fn extent(&mut self, l: usize, o: P, d: (i8, i8), m: &mut Meter) -> f64 {
        let key = (l, nm(o), d);
        if let Some(&e) = self.ext.get(&key) {
            return e;
        }
        let tmax = self.tmax(o, d);
        let mut lo = 0.0;
        if tmax > self.res && self.probe(o, o, l, m) {
            let mut hi = f64::NAN;
            let mut t = self.step.min(tmax);
            loop {
                if m.dead {
                    break;
                }
                if self.probe(o, at(o, d, t), l, m) {
                    lo = t;
                    if t >= tmax {
                        break;
                    }
                    t = (t * 2.0).min(tmax);
                } else {
                    hi = t;
                    break;
                }
            }
            if hi.is_finite() {
                while hi - lo > self.res && !m.dead {
                    let mid = snap(0.5 * (lo + hi));
                    if mid <= lo || mid >= hi {
                        break;
                    }
                    if self.probe(o, at(o, d, mid), l, m) {
                        lo = mid;
                    } else {
                        hi = mid;
                    }
                }
            }
        }
        if !m.dead {
            self.ext.insert(key, lo);
        }
        lo
    }

    fn via_here(&mut self, p: P, m: &mut Meter) -> bool {
        let Some((d, dr)) = self.via else { return false };
        if let Some(&v) = self.vmemo.get(&nm(p)) {
            return v;
        }
        m.tick(1);
        let ok = self.md.via_ok(p, d, dr, self.net);
        if !m.dead {
            self.vmemo.insert(nm(p), ok);
        }
        ok
    }

    /// Meeting point of two lines on one layer (crossing or collinear overlap), with the parameters on each.
    fn meet(a: &Line, b: &Line) -> Option<P> {
        let eps = 1e-6;
        let (dax, day) = (a.d.0 as f64, a.d.1 as f64);
        let (dbx, dby) = (b.d.0 as f64, b.d.1 as f64);
        let (ox, oy) = (b.o.0 - a.o.0, b.o.1 - a.o.1);
        let den = dax * dby - day * dbx;
        let on = |l: &Line, p: P| -> bool {
            let (px, py) = (p.0 - l.o.0, p.1 - l.o.1);
            let (dx, dy) = (l.d.0 as f64, l.d.1 as f64);
            if (px * dy - py * dx).abs() > eps {
                return false;
            }
            let t = (px * dx + py * dy) / (dx * dx + dy * dy);
            t >= -eps && t <= l.len + eps
        };
        if den.abs() < 1e-12 {
            // parallel: collinear overlap contains an end point of one of them
            for p in [b.o, b.end(), a.o, a.end()] {
                if on(a, p) && on(b, p) {
                    return Some(p);
                }
            }
            return None;
        }
        let t = (ox * dby - oy * dbx) / den;
        let s = (ox * day - oy * dax) / den;
        if t < -eps || t > a.len + eps || s < -eps || s > b.len + eps {
            return None;
        }
        Some(at(a.o, a.d, t.clamp(0.0, a.len)))
    }

    /// Vertices of the chain root -> line `i` (each with the layer of the segment that leaves it) and via points.
    fn chain(lines: &[Line], i: usize) -> Vec<usize> {
        let mut c = vec![i];
        while lines[*c.last().unwrap()].parent != NONE {
            c.push(lines[*c.last().unwrap()].parent);
        }
        c.reverse();
        c
    }

    fn build_path(lines: &[Line], mt: &Meet) -> Path {
        let mut p = Path::default();
        let half = |i: usize, p: &mut Path, rev: bool| {
            let c = Self::chain(lines, i);
            let mut segs = vec![];
            for (k, &li) in c.iter().enumerate() {
                let ln = &lines[li];
                if ln.via {
                    p.vias.push(ln.o);
                }
                let to = if k + 1 < c.len() { lines[c[k + 1]].o } else { mt.x };
                if nm(ln.o) != nm(to) {
                    segs.push((ln.layer, ln.o, to));
                }
            }
            if rev {
                segs.reverse();
            }
            p.segs.extend(segs);
        };
        half(mt.a, &mut p, false);
        half(mt.b, &mut p, true);
        p.vias.sort_by_key(|v| nm(*v));
        p.vias.dedup_by_key(|v| nm(*v));
        p
    }

    /// Line search between the `src` roots (side 0) and the `tgt` roots (side 1). `vias`: allow layer changes.
    fn search(&mut self, roots: &[Vec<Root>; 2], vias: bool, net_vias: &[P], m: &mut Meter) -> Option<Path> {
        let mut lines: Vec<Line> = vec![];
        let nl = self.md.base.layers.len();
        let mut trees: Vec<Vec<Tree>> = (0..2).map(|_| (0..nl).map(|_| RTree::new()).collect()).collect();
        let mut seen: BTreeSet<(usize, (i64, i64), (i8, i8))> = BTreeSet::new();
        let mut by_level: Vec<[Vec<usize>; 2]> = vec![];
        let vias = vias && self.via.is_some();
        let unit = self.w + self.md.rules.clr(self.net, self.net);
        for level in 0..=self.max_level {
            by_level.push([vec![], vec![]]);
            for side in 0..2 {
                if m.dead {
                    return None;
                }
                let other = &roots[1 - side];
                let near = |q: P| other.iter().map(|r| r.p).min_by(|a, b| octile(q, *a).total_cmp(&octile(q, *b))).unwrap_or(q);
                let score = |base: P, d: (i8, i8), g: f64| {
                    let t = near(base);
                    let n = dnorm(d);
                    let (ux, uy) = (d.0 as f64 / n, d.1 as f64 / n);
                    let proj = ((t.0 - base.0) * ux + (t.1 - base.1) * uy).max(0.0);
                    let q = (base.0 + ux * proj, base.1 + uy * proj);
                    g + octile(base, t) + 0.25 * dist(q, t)
                };
                let mut cands: Vec<Cand> = vec![];
                if level == 0 {
                    for (ri, r) in roots[side].iter().enumerate() {
                        for &l in self.rl {
                            let on = r.layers.contains(&l);
                            if !on && !vias {
                                continue;
                            }
                            let g = if on { 0.0 } else { self.via_pen * unit };
                            for d in DIRS {
                                cands.push(Cand { h: score(r.p, d, g), layer: l, o: r.p, d, parent: NONE, via: !on, root: ri, g, vias: !on as usize });
                            }
                        }
                    }
                } else {
                    for &li in &by_level[level - 1][side] {
                        let ln = lines[li].clone();
                        let n = ((ln.len * dnorm(ln.d) / self.spacing).floor() as usize).clamp(1, self.bases);
                        for j in 1..=n {
                            let t = if j == n { ln.len } else { snap(ln.len * j as f64 / n as f64) };
                            let base = at(ln.o, ln.d, t);
                            let g0 = ln.g + t * dnorm(ln.d);
                            for &l in self.rl {
                                let same = l == ln.layer;
                                if !same && !vias {
                                    continue;
                                }
                                let g = if same { g0 } else { g0 + self.via_pen * unit };
                                for d in DIRS {
                                    if same && (d == ln.d || d == (-ln.d.0, -ln.d.1)) {
                                        continue;
                                    }
                                    cands.push(Cand { h: score(base, d, g), layer: l, o: base, d, parent: li, via: !same, root: ln.root, g, vias: ln.vias + !same as usize });
                                }
                            }
                        }
                    }
                }
                if !m.tick(cands.len() as u64 / 8 + 1) {
                    return None;
                }
                let mut order: Vec<usize> = (0..cands.len()).collect();
                order.sort_by(|&a, &b| cands[a].h.total_cmp(&cands[b].h).then(a.cmp(&b)));
                let mut taken = 0;
                let mut meets: Vec<Meet> = vec![];
                for ci in order {
                    if taken >= self.beam || m.dead {
                        break;
                    }
                    let c = &cands[ci];
                    let key = (c.layer, nm(c.o), c.d);
                    if seen.contains(&key) {
                        continue;
                    }
                    if c.via {
                        // through via: no new via within hole-to-hole of another via of this net
                        let dr = self.via.unwrap().1;
                        let h2h = self.md.rules.hole_to_hole;
                        if net_vias.iter().any(|v| dist(*v, c.o) > TOL && dist(*v, c.o) < dr + h2h) {
                            continue;
                        }
                        if !self.via_here(c.o, m) {
                            continue;
                        }
                    }
                    seen.insert(key);
                    let len = self.extent(c.layer, c.o, c.d, m);
                    if len <= self.res {
                        continue;
                    }
                    taken += 1;
                    let ln = Line { layer: c.layer, o: c.o, d: c.d, len, parent: c.parent, via: c.via, root: c.root, g: c.g, vias: c.vias };
                    let e = ln.end();
                    let env = AABB::from_corners([ln.o.0.min(e.0) - 1e-6, ln.o.1.min(e.1) - 1e-6], [ln.o.0.max(e.0) + 1e-6, ln.o.1.max(e.1) + 1e-6]);
                    let mut hits: Vec<usize> = trees[1 - side][ln.layer].locate_in_envelope_intersecting(&env).map(|x| x.data).collect();
                    hits.sort_unstable();
                    let id = lines.len();
                    for &j in &hits {
                        if !m.tick(1) {
                            break;
                        }
                        let o = &lines[j];
                        if let Some(x) = Self::meet(&ln, o) {
                            let len = ln.g + dist(ln.o, x) + o.g + dist(o.o, x);
                            let (a, b) = if side == 0 { (id, j) } else { (j, id) };
                            meets.push(Meet { a, b, x, vias: ln.vias + o.vias, len });
                        }
                    }
                    trees[side][ln.layer].insert(GeomWithData::new(Rectangle::from_corners(env.lower(), env.upper()), id));
                    by_level[level][side].push(id);
                    lines.push(ln);
                }
                if meets.is_empty() {
                    continue;
                }
                meets.sort_by(|a, b| a.vias.cmp(&b.vias).then(a.len.total_cmp(&b.len)).then((a.a, a.b).cmp(&(b.a, b.b))));
                for mt in &meets {
                    let mut p = Self::build_path(&lines, mt);
                    if self.verify(&p, net_vias, m) {
                        p.target_comp = roots[1][lines[mt.b].root].comp;
                        return Some(p);
                    }
                }
            }
        }
        None
    }

    /// Exact re-check of a path (segments and vias, also against the net's earlier vias).
    fn verify(&mut self, p: &Path, net_vias: &[P], m: &mut Meter) -> bool {
        for &(l, a, b) in &p.segs {
            if !self.probe(a, b, l, m) {
                return false;
            }
        }
        let Some((_, dr)) = self.via else { return p.vias.is_empty() };
        let h2h = self.md.rules.hole_to_hole;
        for (i, v) in p.vias.iter().enumerate() {
            if net_vias.iter().chain(p.vias[..i].iter()).any(|q| dist(*q, *v) > TOL && dist(*q, *v) < dr + h2h - TOL) {
                return false;
            }
            m.tick(1);
            let (d, dr) = self.via.unwrap();
            if !self.md.via_ok(*v, d, dr, self.net) {
                return false;
            }
        }
        true
    }
}

/// Terminals of each copper component of a net (pads, track ends, vias) on the routing layers.
fn net_roots(obs: &Obstacles, net: &str, rl: &[usize]) -> Vec<Vec<Root>> {
    let items: Vec<&Item> = obs.items.iter().filter(|it| it.net == net).collect();
    let mut out = vec![];
    for (ci, comp) in conn::components(&items).into_iter().enumerate() {
        let mut pts: BTreeMap<(i64, i64), (P, BTreeSet<usize>)> = BTreeMap::new();
        for &i in &comp {
            let it = items[i];
            let Some(l) = it.layer else { continue };
            if !rl.contains(&l) {
                continue;
            }
            let ps: Vec<P> = match (&it.shape, it.kind) {
                (Shape::Point(p), _) => vec![*p],
                (Shape::Line(v), _) if !v.is_empty() => vec![v[0], *v.last().unwrap()],
                (s @ Shape::Poly(..), _) => {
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
        let roots: Vec<Root> = pts.into_values().map(|(p, ls)| Root { p, layers: ls.into_iter().collect(), comp: ci }).collect();
        out.push(roots);
    }
    out.retain(|r| !r.is_empty());
    for (ci, r) in out.iter_mut().enumerate() {
        r.iter_mut().for_each(|x| x.comp = ci);
    }
    out
}

// ------------------------------------------------------------------ maze fallback (copy of greedy-lee's search)

struct Maze<'a> {
    g: &'a Grid,
    wall_t: Vec<bool>,
    wall_v: Vec<bool>,
    dist: Vec<f64>,
    prev: Vec<usize>,
    tgt: Vec<bool>,
}

type Kernels = (Vec<(i64, i64)>, Vec<(i64, i64)>, Vec<(i64, i64)>);

impl<'a> Maze<'a> {
    fn new(g: &'a Grid) -> Maze<'a> {
        let size = g.l * g.ny * g.nx;
        Maze { g, wall_t: vec![false; size], wall_v: vec![false; g.ny * g.nx], dist: vec![f64::INFINITY; size], prev: vec![NONE; size], tgt: vec![false; size] }
    }

    fn usable(&self, k: usize, ni: i32, f: usize) -> bool {
        let v = self.g.mask[k][f];
        (v == FREE || v == ni) && !self.wall_t[f]
    }

    fn via_ok(&self, k: usize, ni: i32, c: usize) -> bool {
        let v = self.g.vmask[k][c];
        (v == FREE || v == ni) && !self.wall_v[c]
    }

    fn search(&mut self, k: usize, ni: i32, src: &[usize], via_cost: f64, ctx: &Ctx) -> Option<Vec<usize>> {
        let g = self.g;
        let (nx, ny, nl) = (g.nx, g.ny, g.l);
        let plane = nx * ny;
        let mut heap: BinaryHeap<Reverse<(u64, usize)>> = BinaryHeap::new();
        let mut seen: Vec<usize> = vec![];
        for &s in src {
            self.dist[s] = 0.0;
            self.prev[s] = NONE;
            seen.push(s);
            heap.push(Reverse((0, s)));
        }
        let mut found = NONE;
        let mut pops = 0u64;
        while let Some(Reverse((_, u))) = heap.pop() {
            pops += 1;
            if pops % 1024 == 0 && !ctx.budget.spend(1024) {
                break;
            }
            if self.tgt[u] {
                found = u;
                break;
            }
            let (l, y, x) = g.unflat(u);
            let du = self.dist[u];
            let mut relax = |v: usize, c: f64, this: &mut Self, heap: &mut BinaryHeap<Reverse<(u64, usize)>>| {
                if du + c < this.dist[v] {
                    if this.dist[v].is_infinite() {
                        seen.push(v);
                    }
                    this.dist[v] = du + c;
                    this.prev[v] = u;
                    heap.push(Reverse((((du + c) * 1e6) as u64, v)));
                }
            };
            for (dy, dx, c) in [(-1i64, 0i64, 1.0), (1, 0, 1.0), (0, -1, 1.0), (0, 1, 1.0), (-1, -1, 1.5), (-1, 1, 1.5), (1, -1, 1.5), (1, 1, 1.5)] {
                let (yy, xx) = (y as i64 + dy, x as i64 + dx);
                if yy < 0 || xx < 0 || yy >= ny as i64 || xx >= nx as i64 {
                    continue;
                }
                let v = g.flat(l, yy as usize, xx as usize);
                if self.usable(k, ni, v) {
                    relax(v, c, self, &mut heap);
                }
            }
            let p = y * nx + x;
            if self.via_ok(k, ni, p) {
                for l2 in 0..nl {
                    let v = l2 * plane + p;
                    if l2 != l && self.usable(k, ni, v) {
                        relax(v, via_cost, self, &mut heap);
                    }
                }
            }
        }
        ctx.budget.spend(pops % 1024);
        let path = (found != NONE).then(|| {
            let mut p = vec![found];
            while self.prev[*p.last().unwrap()] != NONE {
                p.push(self.prev[*p.last().unwrap()]);
            }
            p.reverse();
            p
        });
        for v in seen {
            self.dist[v] = f64::INFINITY;
            self.prev[v] = NONE;
        }
        path
    }

    fn wall(&mut self, cells: &[usize], vias: &[usize], kernels: &Kernels) {
        let g = self.g;
        let (nx, ny) = (g.nx as i64, g.ny as i64);
        let (kt, kvt, kvv) = kernels;
        let inb = |y: i64, x: i64| y >= 0 && x >= 0 && y < ny && x < nx;
        for &f in cells {
            let (l, y, x) = g.unflat(f);
            for &(dy, dx) in kt {
                if inb(y as i64 + dy, x as i64 + dx) {
                    self.wall_t[g.flat(l, (y as i64 + dy) as usize, (x as i64 + dx) as usize)] = true;
                }
            }
            for &(dy, dx) in kvt {
                if inb(y as i64 + dy, x as i64 + dx) {
                    self.wall_v[((y as i64 + dy) * nx + x as i64 + dx) as usize] = true;
                }
            }
        }
        for &c in vias {
            let (y, x) = ((c / g.nx) as i64, (c % g.nx) as i64);
            for &(dy, dx) in kvt {
                if inb(y + dy, x + dx) {
                    for l in 0..g.l {
                        self.wall_t[g.flat(l, (y + dy) as usize, (x + dx) as usize)] = true;
                    }
                }
            }
            for &(dy, dx) in kvv {
                if inb(y + dy, x + dx) {
                    self.wall_v[((y + dy) * nx + x + dx) as usize] = true;
                }
            }
        }
    }

    /// Walls for new copper: the cells whose centre lies within `f` pitches of a segment / via (0.5: the cells of an
    /// on-grid maze route; more for off-grid line routes, whose nearest cells are up to half a diagonal away).
    fn wall_route(&mut self, r: &NetRoute, kernels: &Kernels, f: f64) {
        let g = self.g;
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
        self.wall(&cells, &vias, kernels);
    }
}

/// Segments and vias of a net's cell paths (copy of greedy-lee's).
fn realise(g: &Grid, k: usize, paths: &[Vec<usize>]) -> NetRoute {
    let mut segs = vec![];
    let mut vias: Vec<NewVia> = vec![];
    for p in paths {
        let mut run: Vec<(f64, f64)> = vec![];
        let mut run_l = usize::MAX;
        let mut run_w = 0.0;
        let flush = |run: &mut Vec<(f64, f64)>, l: usize, w: f64, segs: &mut Vec<Seg>| {
            if run.len() >= 2 {
                for s in merge_collinear(run).windows(2) {
                    segs.push(Seg { layer: g.layers[l].clone(), a: s[0], b: s[1], w });
                }
            }
            run.clear();
        };
        for w in p.windows(2) {
            let ((l0, y0, x0), (l1, y1, x1)) = (g.unflat(w[0]), g.unflat(w[1]));
            if l0 != l1 {
                flush(&mut run, run_l, run_w, &mut segs);
                let (d, dr) = g.via_at(k, y1 * g.nx + x1);
                let xy = g.xy(y1, x1);
                if !vias.iter().any(|v| v.xy == xy) {
                    vias.push(NewVia { xy, d, drill: dr, layers: None });
                }
                continue;
            }
            let sw = g.seg_w(k, w[0], w[1]);
            if l0 != run_l || (sw - run_w).abs() > 1e-12 {
                let last = run.last().copied();
                flush(&mut run, run_l, run_w, &mut segs);
                if let Some(q) = last {
                    if l0 == run_l {
                        run.push(q);
                    }
                }
            }
            if run.is_empty() {
                run.push(g.xy(y0, x0));
            }
            run.push(g.xy(y1, x1));
            run_l = l0;
            run_w = sw;
        }
        flush(&mut run, run_l, run_w, &mut segs);
    }
    NetRoute { segs: general::split_at_junctions(&segs), vias }
}

/// Maze route of one net on the grid (greedy-lee's tree growth), on top of the new copper `pre` of the net (its
/// components count as joined). Returns (pre + maze route, maze joins) of the longest prefix of the maze joins that
/// passes `ok` (the walls of off-grid copper are approximate) with more than `min` joins.
#[allow(clippy::too_many_arguments)]
fn maze_net(mz: &mut Maze, obs: &Obstacles, n: &str, via_cost: f64, ctx: &Ctx, pre: &NetRoute, min: usize, ok: &dyn Fn(&NetRoute) -> bool) -> Option<(NetRoute, usize)> {
    let g = mz.g;
    let (&k, &ni) = (g.cls_of.get(n)?, g.ni.get(n)?);
    let mut extra: Vec<Item> = vec![];
    for s in &pre.segs {
        if let Some(l) = obs.layer_index(&s.layer) {
            extra.push(Item { shape: Shape::seg(s.a, s.b), r: s.w / 2.0, net: n.to_string(), layer: Some(l), kind: ItemKind::New, refd: "new".into(), clr: None, tag: None });
        }
    }
    for v in &pre.vias {
        for l in 0..obs.layers.len() {
            extra.push(Item { shape: Shape::Point(v.xy), r: v.d / 2.0, net: n.to_string(), layer: Some(l), kind: ItemKind::New, refd: "newvia".into(), clr: None, tag: None });
        }
    }
    let items: Vec<&Item> = obs.items.iter().filter(|it| it.net == n).chain(extra.iter()).collect();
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
    if paths.is_empty() {
        return None;
    }
    for j in (min + 1..=paths.len()).rev() {
        let mut r = realise(g, k, &paths[..j]);
        if !pre.segs.is_empty() || !pre.vias.is_empty() {
            let mut segs = pre.segs.clone();
            segs.extend(r.segs);
            r.segs = general::split_at_junctions(&segs);
            for v in &pre.vias {
                if !r.vias.iter().any(|q| nm(q.xy) == nm(v.xy)) {
                    r.vias.push(v.clone());
                }
            }
        }
        if ok(&r) {
            return Some((r, j));
        }
    }
    None
}

// ------------------------------------------------------------------------------------------------- the stage

impl LineProbe {
    /// Line search for one net: joins its components to a tree. Returns (route, joins).
    fn line_net(&self, ns: &mut NetSearch, comps: &[Vec<Root>], m: &mut Meter) -> (NetRoute, usize) {
        let mut in_tree = vec![false; comps.len()];
        in_tree[0] = true;
        let mut extra: Vec<Root> = vec![];
        let mut segs: Vec<Seg> = vec![];
        let mut vias: Vec<P> = vec![];
        let mut joins = 0;
        let names = &ns.md.base.layers;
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
            let roots = [src, tgt];
            let found = ns.search(&roots, false, &vias, m).or_else(|| if ns.via.is_some() { ns.search(&roots, true, &vias, m) } else { None });
            let Some(p) = found else { break };
            in_tree[p.target_comp] = true;
            joins += 1;
            for &(l, a, b) in &p.segs {
                segs.push(Seg { layer: names[l].clone(), a, b, w: ns.w });
                for q in [a, b] {
                    extra.push(Root { p: q, layers: vec![l], comp: 0 });
                }
            }
            for &v in &p.vias {
                if !vias.iter().any(|q| nm(*q) == nm(v)) {
                    vias.push(v);
                    extra.push(Root { p: v, layers: ns.rl.to_vec(), comp: 0 });
                }
            }
            // one root per point (layers merged)
            let mut mp: BTreeMap<(i64, i64), Root> = BTreeMap::new();
            for r in extra.drain(..) {
                let e = mp.entry(nm(r.p)).or_insert(Root { p: r.p, layers: vec![], comp: 0 });
                e.layers.extend(r.layers);
                e.layers.sort_unstable();
                e.layers.dedup();
            }
            extra = mp.into_values().collect();
        }
        let (d, dr) = ns.via.unwrap_or((0.0, 0.0));
        let route = NetRoute { segs: general::split_at_junctions(&segs), vias: vias.into_iter().map(|xy| NewVia { xy, d, drill: dr, layers: None }).collect() };
        (route, joins)
    }
}

impl Stage for LineProbe {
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
        let mut md = Legal { base: &obs, new, rules: &rules, all: (0..obs.layers.len()).collect() };
        let through = rules.via_type_ok("through");
        let mut bbox = m.outline_bbox;
        if !(bbox[2] > bbox[0] && bbox[3] > bbox[1]) {
            let pts: Vec<P> = m.footprints.iter().flat_map(|f| f.pads.iter().map(|p| (p.x, p.y))).collect();
            if pts.is_empty() {
                return Ok(b.clone());
            }
            let (x0, y0, x1, y1) = crate::geom::bbox_of(&pts);
            bbox = [x0 - 1.0, y0 - 1.0, x1 + 1.0, y1 + 1.0];
        }
        let grid_cell: OnceCell<std::sync::Arc<Grid>> = OnceCell::new();
        let mut maze: Option<(Maze, Kernels)> = None;
        let mut kept = Routes::new();
        let mut meter = Meter { ctx, pend: 0, dead: false };
        let (mut n_line, mut n_hybrid, mut n_maze) = (0usize, 0usize, 0usize);
        for n in general::net_order(m, &nets, ctx.seed) {
            if meter.dead || ctx.budget.exhausted() {
                break;
            }
            let comps = net_roots(&obs, &n, &rl);
            if comps.len() < 2 {
                continue;
            }
            let w = rules.width(&n);
            let clr = rules.clr(&n, &n);
            let unit = w + clr;
            let via = through.then(|| rules.via(&n));
            let spacing = via.map(|v| v.0 + clr).unwrap_or(unit).max(unit);
            let mut ns = NetSearch {
                md: &md,
                net: &n,
                w,
                via,
                rl: &rl,
                bbox,
                res: (unit / 8.0).max(1e-4),
                step: unit,
                spacing,
                via_pen: self.via_pen,
                max_level: self.max_level,
                beam: self.beam,
                bases: self.bases,
                ext: BTreeMap::new(),
                vmemo: BTreeMap::new(),
            };
            let (mut route, mut joins) = self.line_net(&mut ns, &comps, &mut meter);
            let mut from_maze = false;
            let mut only_maze = false;
            if joins + 1 < comps.len() && self.fallback && !meter.dead {
                meter.flush();
                if maze.is_none() {
                    let g = grid_cell.get_or_init(|| ctx.ir::<Grid>(b, &GridParams { nets: nets.clone(), layers: layers.clone(), pitch: None, obs: ObsParams::default() }));
                    let kern = g.kernels(&rules);
                    let mut mz = Maze::new(g);
                    for r in kept.values() {
                        mz.wall_route(r, &kern, LINE_WALL);
                    }
                    maze = Some((mz, kern));
                }
                let (mz, _) = maze.as_mut().unwrap();
                let okf = |r: &NetRoute| md.net_ok(&n, r);
                // on top of the line route's joins first, then (if that does not finish) the maze alone
                if joins > 0 {
                    if let Some((mr, mj)) = maze_net(mz, &obs, &n, self.via_cost, ctx, &route, 0, &okf) {
                        route = mr;
                        joins += mj;
                        from_maze = true;
                    }
                }
                if joins + 1 < comps.len() && !ctx.budget.exhausted() {
                    if let Some((mr, mj)) = maze_net(mz, &obs, &n, self.via_cost, ctx, &NetRoute::default(), joins, &okf) {
                        route = mr;
                        joins = mj;
                        from_maze = true;
                        only_maze = true;
                    }
                }
            }
            if joins == 0 || route.segs.is_empty() && route.vias.is_empty() {
                continue;
            }
            if !from_maze && !md.net_ok(&n, &route) {
                ctx.event(self.name(), "rejected", serde_json::json!({"net": n}));
                continue;
            }
            if only_maze {
                n_maze += 1;
            } else if from_maze {
                n_hybrid += 1;
            } else {
                n_line += 1;
            }
            if let Some((mz, kern)) = maze.as_mut() {
                mz.wall_route(&route, kern, if only_maze { 0.5 } else { LINE_WALL });
            }
            md.add(&n, &route);
            kept.insert(n.clone(), route);
        }
        meter.flush();
        ctx.event(self.name(), "done", serde_json::json!({"line": n_line, "hybrid": n_hybrid, "maze": n_maze, "used": ctx.budget.used()}));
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

    fn run(st: &LineProbe, m: crate::model::Model) -> (Board, Board) {
        let ctx = Ctx::plain(1);
        let b = Board::new(m);
        let out = st.run(&b, &ctx).unwrap();
        (b, out)
    }

    fn legal(inp: &Board, out: &Board) {
        let ctx = Ctx::plain(0);
        let (_, ev) = guard::legality(inp, out, &ctx.rules(out));
        assert!(ev.is_empty(), "illegal: {ev:?}");
    }

    #[test]
    fn straight_net_is_one_segment_without_vias() {
        let st = LineProbe { fallback: false, ..Default::default() };
        let (b, out) = run(&st, fixtures::two_nets());
        legal(&b, &out);
        let ctx = Ctx::plain(0);
        assert_eq!(score::fast(&out, &ctx).unrouted, 0);
        assert!(out.model().vias.is_empty());
        let n = out.model().tracks.iter().filter(|t| t.net == "SIG1").count();
        assert_eq!(n, 1, "one straight track: {:?}", out.model().tracks);
    }

    #[test]
    fn crossing_nets_route_with_lines_only() {
        let st = LineProbe { fallback: false, ..Default::default() };
        let (b, out) = run(&st, fixtures::crossing());
        legal(&b, &out);
        let ctx = Ctx::plain(0);
        let (a, z) = (score::fast(&b, &ctx).unrouted, score::fast(&out, &ctx).unrouted);
        assert!(z < a, "{a} -> {z}");
    }

    #[test]
    fn line_meeting_geometry() {
        let mk = |o: P, d: (i8, i8), len: f64| Line { layer: 0, o, d, len, parent: NONE, via: false, root: 0, g: 0.0, vias: 0 };
        // orthogonal crossing
        let x = NetSearch::meet(&mk((0.0, 0.0), (1, 0), 10.0), &mk((5.0, -3.0), (0, 1), 10.0)).unwrap();
        assert_eq!(nm(x), nm((5.0, 0.0)));
        // diagonal vs orthogonal
        let x = NetSearch::meet(&mk((0.0, 0.0), (1, 1), 10.0), &mk((4.0, 0.0), (0, 1), 10.0)).unwrap();
        assert_eq!(nm(x), nm((4.0, 4.0)));
        // collinear, opposite, overlapping
        let x = NetSearch::meet(&mk((0.0, 0.0), (1, 0), 10.0), &mk((15.0, 0.0), (-1, 0), 10.0)).unwrap();
        assert!(x.0 >= 5.0 - 1e-9 && x.0 <= 10.0 + 1e-9 && x.1 == 0.0);
        // parallel apart, short miss
        assert!(NetSearch::meet(&mk((0.0, 0.0), (1, 0), 10.0), &mk((0.0, 1.0), (1, 0), 10.0)).is_none());
        assert!(NetSearch::meet(&mk((0.0, 0.0), (1, 0), 3.0), &mk((5.0, -3.0), (0, 1), 10.0)).is_none());
    }

    #[test]
    fn never_worse_than_greedy_lee_on_fixtures_and_legal() {
        let ctx = Ctx::plain(0);
        for (name, m) in fixtures::all() {
            let b = Board::new(m);
            let lp = LineProbe::default().run(&b, &Ctx::plain(3)).unwrap();
            legal(&b, &lp);
            let gl = crate::zoo::algos::greedy_lee::GreedyLee::default().run(&b, &Ctx::plain(3)).unwrap();
            let (u_lp, u_gl) = (score::fast(&lp, &ctx).unrouted, score::fast(&gl, &ctx).unrouted);
            eprintln!("{name}: line-probe {u_lp} greedy-lee {u_gl}");
            assert!(u_lp <= u_gl, "{name}: line-probe {u_lp} vs greedy-lee {u_gl}");
        }
    }

    #[test]
    fn earlier_nets_block_later_ones() {
        // two nets whose straight lines cross on a one-layer board: the second must detour or fail, never overlap
        let mut m = fixtures::crossing_n(2, 4.0);
        m.layers.retain(|l| l.name == "F.Cu");
        let (b, out) = run(&LineProbe { fallback: false, ..Default::default() }, m);
        legal(&b, &out);
    }
}

