//! `astar-ripup`: sequential A* maze routing with rip-up and re-route, in the style of the batch autorouters
//! (Freerouting-like), on the `Grid` IR.
//!
//! * **Pass 0.** Nets with missing connections in `general::net_order` (seeded). Each net grows a tree from its
//!   first copper component, joining the remaining components one at a time by A* (steps 1 straight / 1.5
//!   diagonal, `via_cost` per through via; heuristic: octile distance to the bounding box of the nearest remaining
//!   component, admissible and consistent). New copper of other nets is a wall (dilated by the grid's exclusion
//!   kernels).
//! * **Rip-up passes.** Every still incomplete net is first retried with walls; if that does not complete it, A*
//!   searches again with other nets' *new* copper passable at a cost: `rip * weight(owner)` per covered cell, where
//!   `rip` grows geometrically from pass to pass and `weight = 1 + times the net was ripped`. If that joins more
//!   components, the crossed nets are ripped, the net is placed and the ripped nets are queued for re-routing in
//!   the same pass (each net is tried at most `tries_per_pass` times a pass). Input copper is never passable (it is
//!   in the grid's masks), so no input copper is ripped and no input-complete net is touched. A snapshot is taken
//!   before every pass: if the board's fast score (`score::fast`) after the pass is worse, the pass is rolled back
//!   (the rip weights are kept, so the next pass differs). Passes stop when every net is complete, after
//!   `stall_passes` passes without improvement, after `max_passes`, or when the budget is out.
//! * **Optimisation pass** (its own `opt_share` of the budget): every net is re-routed alone against all the
//!   others with `opt_via_factor` x the via cost; kept only if it joins at least as many components and has fewer
//!   vias, or as many vias and less length.
//! * Every accepted route is checked exactly (`check_new_copper` against the input copper and the new copper of
//!   the nets near it); a route that fails is not placed (the net's previous route is restored). A final full
//!   `check_new_copper` drops any violator, and the best board seen by the fast score is returned.
//!
//! Departures from the textbook: the rip-up cost is per grid cell covered by the other net's exclusion zone (a
//! crossing costs about its width in cells); the rollback is per pass, not per net (the brief's "never worse" holds
//! trivially for input nets, and the pass rollback bounds the churn among the new routes).

use std::cmp::Reverse;
use std::collections::{BTreeMap, BTreeSet, BinaryHeap, VecDeque};
use std::sync::Arc;

use crate::geom::merge_collinear;
use crate::obstacles::{check_new_copper, Kind as ItemKind, NetRoute, NewVia, Obstacles, Routes, Seg};
use crate::route::grid::{Grid, FREE};
use crate::route::{conn, general};
use crate::zoo::budget::Budget;
use crate::zoo::ir::grid::GridParams;
use crate::zoo::ir::obstacles::ObsParams;
use crate::zoo::registry::Registry;
use crate::zoo::stages::complete::Complete;
use crate::zoo::stages::fanout_v2::FanoutV2;
use crate::zoo::stages::tidy::Tidy;
use crate::zoo::{derive, score, Board, Ctx, Kind, Pipeline, Stage};

pub struct AstarRipup {
    pub name: String,
    /// cost of a through via in grid steps
    pub via_cost: f64,
    /// rip-up cost per covered cell (x the owner's weight) in the first rip-up pass, grid steps
    pub rip_base: f64,
    /// factor of the rip-up cost from one pass to the next
    pub rip_growth: f64,
    pub max_passes: usize,
    /// stop after this many passes in a row without a better fast score
    pub stall_passes: usize,
    pub tries_per_pass: u32,
    /// part of the budget kept for the optimisation pass
    pub opt_share: f64,
    /// via cost factor in the optimisation pass
    pub opt_via_factor: f64,
    /// expansion cap of a rip-up search, x (detour distance in cells + 16)^2 x layers
    pub cap_factor: f64,
    /// apply the expansion cap in pass 0 too
    pub cap_pass0: bool,
}

impl Default for AstarRipup {
    fn default() -> Self {
        AstarRipup { name: "astar-ripup".into(), via_cost: 10.0, rip_base: 1.0, rip_growth: 1.6, max_passes: 12, stall_passes: 3, tries_per_pass: 3, opt_share: 0.15, opt_via_factor: 2.0, cap_factor: 8.0, cap_pass0: false }
    }
}

/// fan-out v2 (kept if the count drops), astar-ripup, fan-out v2 again, the completion pass, tidy
pub fn flow() -> Pipeline {
    Pipeline::new("astar-ripup-flow", Kind::Route)
        .judged(vec![Arc::new(FanoutV2::plain())], 0)
        .then(AstarRipup::default(), 3)
        .judged(vec![Arc::new(FanoutV2::plain())], 0)
        .judged(vec![Arc::new(Complete::default())], 1)
        .then(Tidy, 0)
}

pub fn register(r: &mut Registry) {
    r.algo(AstarRipup::default(), "sequential A* with rip-up and re-route passes (growing rip cost, pass rollback on a worse score), then a via/length optimisation pass");
    #[cfg(feature = "zoo-research")]
    r.algo(flow(), "fanout-v2, astar-ripup, fanout-v2, complete, tidy");
}

const NONE: usize = usize::MAX;
const NOBODY: u32 = u32::MAX;
type Kernels = (Vec<(i64, i64)>, Vec<(i64, i64)>, Vec<(i64, i64)>);

/// A placed route of one net.
#[derive(Clone, Default)]
struct NetSt {
    paths: Vec<Vec<usize>>,
    /// components joined to the tree (0: no route)
    joined: usize,
    route: NetRoute,
    /// copper bbox of the route (segment ends, via centres)
    bbox: [f64; 4],
    /// pen weight it was added with
    w: u32,
    len: f64,
}

/// Result of one routing attempt of a net (not placed yet).
struct Attempt {
    paths: Vec<Vec<usize>>,
    joined: usize,
    crossed: BTreeSet<u32>,
    /// a search found no path at all (the rest of the net is out of reach of its first component)
    dead: bool,
}

struct Maze<'a> {
    g: &'a Grid,
    ker: Kernels,
    plane: usize,
    /// sum of the weights of the nets whose exclusion zone covers a cell: tracks (flat cells), vias (plane cells)
    pen_t: Vec<u32>,
    pen_v: Vec<u32>,
    /// net whose new copper is in a cell
    own_t: Vec<u32>,
    own_v: Vec<u32>,
    stamp_t: Vec<u32>,
    stamp_v: Vec<u32>,
    epoch: u32,
    dist: Vec<f64>,
    prev: Vec<usize>,
    seen: Vec<u32>,
    closed: Vec<u32>,
    sep: u32,
    tgt: Vec<u32>,
    tep: u32,
}

fn octile(dy: i64, dx: i64) -> f64 {
    let (a, b) = (dy.abs().max(dx.abs()), dy.abs().min(dx.abs()));
    a as f64 + 0.5 * b as f64
}

fn box_h(bx: &[i64; 4], y: i64, x: i64) -> f64 {
    let dy = (bx[0] - y).max(y - bx[2]).max(0);
    let dx = (bx[1] - x).max(x - bx[3]).max(0);
    octile(dy, dx)
}

impl<'a> Maze<'a> {
    fn new(g: &'a Grid, ker: Kernels) -> Maze<'a> {
        let plane = g.nx * g.ny;
        let size = g.l * plane;
        Maze {
            g,
            ker,
            plane,
            pen_t: vec![0; size],
            pen_v: vec![0; plane],
            own_t: vec![NOBODY; size],
            own_v: vec![NOBODY; plane],
            stamp_t: vec![0; size],
            stamp_v: vec![0; plane],
            epoch: 0,
            dist: vec![f64::INFINITY; size],
            prev: vec![NONE; size],
            seen: vec![0; size],
            closed: vec![0; size],
            sep: 0,
            tgt: vec![0; size],
            tep: 0,
        }
    }

    fn mask_ok(&self, k: usize, ni: i32, f: usize) -> bool {
        let v = self.g.mask[k][f];
        v == FREE || v == ni
    }

    fn vmask_ok(&self, k: usize, ni: i32, c: usize) -> bool {
        let v = self.g.vmask[k][c];
        v == FREE || v == ni
    }

    fn via_cells(&self, paths: &[Vec<usize>]) -> Vec<usize> {
        let p = self.plane;
        paths.iter().flat_map(|q| q.windows(2).filter(|w| w[0] / p != w[1] / p).map(|w| w[1] % p).collect::<Vec<_>>()).collect()
    }

    /// Visit the exclusion zone of `paths`: `ft(flat cell)` for track cells, `fv(plane cell)` for via cells (with
    /// repeats).
    fn zone(&self, paths: &[Vec<usize>], ft: &mut dyn FnMut(usize), fv: &mut dyn FnMut(usize)) {
        let g = self.g;
        let (nx, ny) = (g.nx as i64, g.ny as i64);
        let (kt, kvt, kvv) = &self.ker;
        let inb = |y: i64, x: i64| y >= 0 && x >= 0 && y < ny && x < nx;
        for f in paths.iter().flatten() {
            let (l, y, x) = g.unflat(*f);
            let (y, x) = (y as i64, x as i64);
            for &(dy, dx) in kt {
                if inb(y + dy, x + dx) {
                    ft(g.flat(l, (y + dy) as usize, (x + dx) as usize));
                }
            }
            for &(dy, dx) in kvt {
                if inb(y + dy, x + dx) {
                    fv(((y + dy) * nx + x + dx) as usize);
                }
            }
        }
        for c in self.via_cells(paths) {
            let (y, x) = ((c / g.nx) as i64, (c % g.nx) as i64);
            for &(dy, dx) in kvt {
                if inb(y + dy, x + dx) {
                    for l in 0..g.l {
                        ft(g.flat(l, (y + dy) as usize, (x + dx) as usize));
                    }
                }
            }
            for &(dy, dx) in kvv {
                if inb(y + dy, x + dx) {
                    fv(((y + dy) * nx + x + dx) as usize);
                }
            }
        }
    }

    /// Add (`sign` true) or remove the exclusion zone and ownership of net `i`'s paths with weight `w`.
    fn occupy(&mut self, i: u32, paths: &[Vec<usize>], w: u32, add: bool) {
        self.epoch = self.epoch.wrapping_add(1);
        if self.epoch == 0 {
            self.stamp_t.iter_mut().for_each(|s| *s = 0);
            self.stamp_v.iter_mut().for_each(|s| *s = 0);
            self.epoch = 1;
        }
        let mut ts = vec![];
        let mut vs = vec![];
        self.zone(paths, &mut |f| ts.push(f), &mut |c| vs.push(c));
        let e = self.epoch;
        for f in ts {
            if self.stamp_t[f] != e {
                self.stamp_t[f] = e;
                self.pen_t[f] = if add { self.pen_t[f] + w } else { self.pen_t[f] - w };
            }
        }
        for c in vs {
            if self.stamp_v[c] != e {
                self.stamp_v[c] = e;
                self.pen_v[c] = if add { self.pen_v[c] + w } else { self.pen_v[c] - w };
            }
        }
        for &f in paths.iter().flatten() {
            if add {
                self.own_t[f] = i;
            } else if self.own_t[f] == i {
                self.own_t[f] = NOBODY;
            }
        }
        for c in self.via_cells(paths) {
            if add {
                self.own_v[c] = i;
            } else if self.own_v[c] == i {
                self.own_v[c] = NOBODY;
            }
        }
    }

    /// Nets (other than `me`) whose new copper conflicts with `paths` on the grid.
    fn crossed(&self, me: u32, paths: &[Vec<usize>]) -> BTreeSet<u32> {
        let g = self.g;
        let (nx, ny) = (g.nx as i64, g.ny as i64);
        let (kt, kvt, kvv) = &self.ker;
        let inb = |y: i64, x: i64| y >= 0 && x >= 0 && y < ny && x < nx;
        let mut out = BTreeSet::new();
        let mut take = |o: u32| {
            if o != NOBODY && o != me {
                out.insert(o);
            }
        };
        for f in paths.iter().flatten() {
            let (l, y, x) = g.unflat(*f);
            let (y, x) = (y as i64, x as i64);
            for &(dy, dx) in kt {
                if inb(y + dy, x + dx) {
                    take(self.own_t[g.flat(l, (y + dy) as usize, (x + dx) as usize)]);
                }
            }
            for &(dy, dx) in kvt {
                if inb(y + dy, x + dx) {
                    take(self.own_v[((y + dy) * nx + x + dx) as usize]);
                }
            }
        }
        for c in self.via_cells(paths) {
            let (y, x) = ((c / g.nx) as i64, (c % g.nx) as i64);
            for &(dy, dx) in kvt {
                if inb(y + dy, x + dx) {
                    for l in 0..g.l {
                        take(self.own_t[g.flat(l, (y + dy) as usize, (x + dx) as usize)]);
                    }
                }
            }
            for &(dy, dx) in kvv {
                if inb(y + dy, x + dx) {
                    take(self.own_v[((y + dy) * nx + x + dx) as usize]);
                }
            }
        }
        out
    }

    /// A* from `src` to any cell marked as target (`tgt[f] == tep`); `boxes`: (y0, x0, y1, x1) of the targets for
    /// the heuristic. `rip`: None = other nets' new copper is a wall, Some(c) = passable at `c * pen` per cell.
    /// At most `cap` expansions. Returns the path (source first) and whether the search space was exhausted (no
    /// path at all, not stopped by the cap or the budget).
    #[allow(clippy::too_many_arguments)]
    fn search(&mut self, k: usize, ni: i32, src: &[usize], boxes: &[[i64; 4]], via_cost: f64, rip: Option<f64>, cap: u64, bud: &Budget) -> (Option<Vec<usize>>, bool) {
        if bud.exhausted() {
            return (None, false);
        }
        const CHUNK: u64 = 256;
        let g = self.g;
        let (nx, ny, nl, plane) = (g.nx, g.ny, g.l, self.plane);
        self.sep = self.sep.wrapping_add(1);
        if self.sep == 0 {
            self.seen.iter_mut().for_each(|s| *s = 0);
            self.closed.iter_mut().for_each(|s| *s = 0);
            self.sep = 1;
        }
        let ep = self.sep;
        let h = |f: usize| {
            let c = f % plane;
            let (y, x) = ((c / nx) as i64, (c % nx) as i64);
            boxes.iter().map(|b| box_h(b, y, x)).fold(f64::INFINITY, f64::min)
        };
        let key = |v: f64| (v * 1e4) as u64;
        let mut heap: BinaryHeap<Reverse<(u64, u64, usize)>> = BinaryHeap::new();
        for &s in src {
            if self.seen[s] != ep {
                self.seen[s] = ep;
                self.dist[s] = 0.0;
                self.prev[s] = NONE;
                let hs = h(s);
                heap.push(Reverse((key(hs), key(hs), s)));
            }
        }
        let mut found = NONE;
        let mut pops = 0u64;
        let mut out_of_budget = false;
        let mut capped = false;
        while let Some(Reverse((_, _, u))) = heap.pop() {
            if self.closed[u] == ep {
                continue;
            }
            self.closed[u] = ep;
            pops += 1;
            if pops % CHUNK == 0 && !bud.spend(CHUNK) {
                out_of_budget = true;
                break;
            }
            if pops > cap {
                capped = true;
                break;
            }
            if self.tgt[u] == self.tep {
                found = u;
                break;
            }
            let l = u / plane;
            let c = u % plane;
            let (y, x) = (c / nx, c % nx);
            let du = self.dist[u];
            let mut nb: [(usize, f64); 8 + 16] = [(NONE, 0.0); 24];
            let mut nn = 0;
            for (dy, dx, st) in [(-1i64, 0i64, 1.0), (1, 0, 1.0), (0, -1, 1.0), (0, 1, 1.0), (-1, -1, 1.5), (-1, 1, 1.5), (1, -1, 1.5), (1, 1, 1.5)] {
                let (yy, xx) = (y as i64 + dy, x as i64 + dx);
                if yy < 0 || xx < 0 || yy >= ny as i64 || xx >= nx as i64 {
                    continue;
                }
                let v = g.flat(l, yy as usize, xx as usize);
                if !self.mask_ok(k, ni, v) {
                    continue;
                }
                let p = self.pen_t[v];
                let cost = match (p, rip) {
                    (0, _) => st,
                    (_, None) => continue,
                    (_, Some(r)) => st + r * p as f64,
                };
                nb[nn] = (v, cost);
                nn += 1;
            }
            if self.vmask_ok(k, ni, c) && (self.pen_v[c] == 0 || rip.is_some()) {
                let vc = via_cost + rip.map(|r| r * self.pen_v[c] as f64).unwrap_or(0.0);
                for l2 in 0..nl.min(16) {
                    let v = l2 * plane + c;
                    if l2 == l || !self.mask_ok(k, ni, v) {
                        continue;
                    }
                    let p = self.pen_t[v];
                    let cost = match (p, rip) {
                        (0, _) => vc,
                        (_, None) => continue,
                        (_, Some(r)) => vc + r * p as f64,
                    };
                    nb[nn] = (v, cost);
                    nn += 1;
                }
            }
            for &(v, cost) in &nb[..nn] {
                if self.closed[v] == ep {
                    continue;
                }
                let nd = du + cost;
                if self.seen[v] != ep || nd < self.dist[v] {
                    self.seen[v] = ep;
                    self.dist[v] = nd;
                    self.prev[v] = u;
                    let hv = h(v);
                    heap.push(Reverse((key(nd + hv), key(hv), v)));
                }
            }
        }
        if !out_of_budget {
            bud.spend(pops % CHUNK);
        }
        let exhausted = found == NONE && !out_of_budget && !capped;
        let path = (found != NONE).then(|| {
            let mut p = vec![found];
            while self.prev[*p.last().unwrap()] != NONE {
                p.push(self.prev[*p.last().unwrap()]);
            }
            p.reverse();
            p
        });
        (path, exhausted)
    }
}

/// Segments and vias of a net's cell paths (region widths / vias where the grid has config regions).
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

fn route_bbox(r: &NetRoute) -> [f64; 4] {
    let mut b = [f64::INFINITY, f64::INFINITY, f64::NEG_INFINITY, f64::NEG_INFINITY];
    let mut add = |p: (f64, f64)| {
        b[0] = b[0].min(p.0);
        b[1] = b[1].min(p.1);
        b[2] = b[2].max(p.0);
        b[3] = b[3].max(p.1);
    };
    for s in &r.segs {
        add(s.a);
        add(s.b);
    }
    for v in &r.vias {
        add(v.xy);
    }
    b
}

fn route_len(r: &NetRoute) -> f64 {
    r.segs.iter().map(|s| crate::geom::dist(s.a, s.b)).sum()
}

/// The routing state of one run.
struct Run<'a> {
    mz: Maze<'a>,
    g: &'a Grid,
    obs: &'a Obstacles,
    rules: &'a crate::rules::Rules,
    nets: Vec<String>,
    k: Vec<usize>,
    ni: Vec<i32>,
    /// sorted terminal cells and grid bbox (y0, x0, y1, x1) of each copper component of each net
    comps: Vec<Vec<(Vec<usize>, [i64; 4])>>,
    st: Vec<NetSt>,
    weight: Vec<u32>,
    /// bbox margin for the exact check's neighbourhood, mm
    margin: f64,
    /// most components a net can join (lowered when a rip-up search finds its rest out of reach)
    reach: Vec<usize>,
    /// rip-up search expansion cap, x (detour distance + 16)^2 x layers
    cap_factor: f64,
}

impl<'a> Run<'a> {
    fn full(&self, i: usize) -> usize {
        self.comps[i].len().saturating_sub(1)
    }

    /// Route net `i` (its own placed route must be removed first) from its first component.
    fn attempt(&mut self, i: usize, via_cost: f64, rip: Option<f64>, bud: &Budget) -> Attempt {
        self.attempt_capped(i, via_cost, rip, rip.is_some(), bud)
    }

    /// `attempt` with the expansion cap on or off.
    fn attempt_capped(&mut self, i: usize, via_cost: f64, rip: Option<f64>, capped: bool, bud: &Budget) -> Attempt {
        let comps = &self.comps[i];
        let mut a = Attempt { paths: vec![], joined: 0, crossed: BTreeSet::new(), dead: false };
        if comps.len() < 2 {
            return a;
        }
        let mut tree: Vec<usize> = comps[0].0.clone();
        let mut rem: Vec<usize> = (1..comps.len()).collect();
        while !rem.is_empty() {
            self.mz.tep = self.mz.tep.wrapping_add(1);
            if self.mz.tep == 0 {
                self.mz.tgt.iter_mut().for_each(|t| *t = 0);
                self.mz.tep = 1;
            }
            let te = self.mz.tep;
            for &j in &rem {
                for &f in &comps[j].0 {
                    self.mz.tgt[f] = te;
                }
            }
            let mut boxes: Vec<[i64; 4]> = rem.iter().map(|&j| comps[j].1).collect();
            if boxes.len() > 32 {
                let u = boxes.iter().fold([i64::MAX, i64::MAX, i64::MIN, i64::MIN], |a, b| [a[0].min(b[0]), a[1].min(b[1]), a[2].max(b[2]), a[3].max(b[3])]);
                boxes = vec![u];
            }
            // rip-up searches always find a path unless the input copper walls the targets off: cap them at a
            // multiple of the area of the straight-line detour region (scale-free: grid steps)
            let cap = match capped {
                false => u64::MAX,
                true => {
                    let h0 = tree.iter().map(|&f| {
                        let c = f % self.mz.plane;
                        let (y, x) = ((c / self.g.nx) as i64, (c % self.g.nx) as i64);
                        boxes.iter().map(|b| box_h(b, y, x)).fold(f64::INFINITY, f64::min)
                    }).fold(f64::INFINITY, f64::min);
                    (self.cap_factor * (h0 + 16.0).powi(2) * self.g.l as f64) as u64
                }
            };
            let (found, dead) = self.mz.search(self.k[i], self.ni[i], &tree, &boxes, via_cost, rip, cap, bud);
            let Some(path) = found else {
                a.dead = dead;
                break;
            };
            let end = *path.last().unwrap();
            let Some(jp) = rem.iter().position(|&j| comps[j].0.binary_search(&end).is_ok()) else { break };
            let j = rem.remove(jp);
            tree.extend(path.iter().cloned());
            tree.extend(comps[j].0.iter().cloned());
            a.paths.push(path);
            a.joined += 1;
        }
        if rip.is_some() {
            a.crossed = self.mz.crossed(i as u32, &a.paths);
        }
        a
    }

    fn take(&mut self, i: usize) -> NetSt {
        let s = std::mem::take(&mut self.st[i]);
        if s.joined > 0 {
            self.mz.occupy(i as u32, &s.paths, s.w, false);
        }
        s
    }

    fn put(&mut self, i: usize, s: NetSt) {
        if s.joined > 0 {
            self.mz.occupy(i as u32, &s.paths, s.w, true);
        }
        self.st[i] = s;
    }

    /// Realise and check an attempt exactly against the input copper and the placed new copper near it.
    fn realise_checked(&self, i: usize, a: &Attempt) -> Option<NetSt> {
        let route = realise(self.g, self.k[i], &a.paths);
        let bbox = route_bbox(&route);
        let m = self.margin;
        let mut sub = Routes::new();
        for (j, s) in self.st.iter().enumerate() {
            if j != i && s.joined > 0 && s.bbox[0] <= bbox[2] + m && s.bbox[2] >= bbox[0] - m && s.bbox[1] <= bbox[3] + m && s.bbox[3] >= bbox[1] - m {
                sub.insert(self.nets[j].clone(), s.route.clone());
            }
        }
        sub.insert(self.nets[i].clone(), route.clone());
        if check_new_copper(self.obs, &sub, self.rules).contains_key(&self.nets[i]) {
            return None;
        }
        let len = route_len(&route);
        Some(NetSt { paths: a.paths.clone(), joined: a.joined, route, bbox, w: self.weight[i], len })
    }

    /// One rip-up step on net `i`. Returns the ripped nets.
    fn step(&mut self, i: usize, via_cost: f64, rip: f64, bud: &Budget) -> Vec<usize> {
        let old = self.take(i);
        // the rip-up search finds the strict path when that is cheapest (crossing nothing)
        let ripa = self.attempt(i, via_cost, Some(rip), bud);
        if ripa.dead {
            self.reach[i] = self.reach[i].min(ripa.joined.max(old.joined));
        }
        if ripa.joined > old.joined && ripa.crossed.is_empty() {
            if let Some(s) = self.realise_checked(i, &ripa) {
                self.put(i, s);
                return vec![];
            }
        }
        if ripa.joined > old.joined && !ripa.crossed.is_empty() {
            let crossed: Vec<usize> = ripa.crossed.iter().map(|&c| c as usize).collect();
            let saved: Vec<NetSt> = crossed.iter().map(|&c| self.take(c)).collect();
            if let Some(s) = self.realise_checked(i, &ripa) {
                // transaction: place the net, re-route the ripped nets at once around it (walls), keep the lot
                // only if more components are joined than before
                let before = old.joined + saved.iter().map(|s| s.joined).sum::<usize>();
                let mut after = s.joined;
                self.put(i, s);
                for &c in &crossed {
                    let a = self.attempt_capped(c, via_cost, None, true, bud);
                    if a.joined > 0 {
                        if let Some(sc) = self.realise_checked(c, &a) {
                            after += sc.joined;
                            self.put(c, sc);
                        }
                    }
                }
                if after > before {
                    for &c in &crossed {
                        self.weight[c] += 1;
                    }
                    return crossed.into_iter().filter(|&c| self.st[c].joined < self.reach[c]).collect();
                }
                for &c in &crossed {
                    self.take(c);
                }
                self.take(i);
            }
            for (&c, s) in crossed.iter().zip(saved) {
                self.put(c, s);
            }
        }
        if ripa.joined <= old.joined {
            self.put(i, old);
            return vec![];
        }
        // the rip-up route failed the exact check: fall back to walls
        let strict = self.attempt(i, via_cost, None, bud);
        if strict.joined > old.joined {
            if let Some(s) = self.realise_checked(i, &strict) {
                self.put(i, s);
                return vec![];
            }
        }
        self.put(i, old);
        vec![]
    }

    fn rebuild(&mut self, st: Vec<NetSt>) {
        self.mz.pen_t.iter_mut().for_each(|p| *p = 0);
        self.mz.pen_v.iter_mut().for_each(|p| *p = 0);
        self.mz.own_t.iter_mut().for_each(|p| *p = NOBODY);
        self.mz.own_v.iter_mut().for_each(|p| *p = NOBODY);
        self.st = vec![NetSt::default(); st.len()];
        for (i, s) in st.into_iter().enumerate() {
            self.put(i, s);
        }
    }

    fn routes(&self) -> Routes {
        self.st.iter().enumerate().filter(|(_, s)| s.joined > 0).map(|(i, s)| (self.nets[i].clone(), s.route.clone())).collect()
    }
}

fn board_of(b: &Board, routes: Routes) -> Board {
    if routes.is_empty() {
        return b.clone();
    }
    let ed = general::Edits { engine: "astar-ripup".into(), rip_mode: "none".into(), routes, no_merge: true, ..Default::default() };
    b.apply(&ed)
}

impl Stage for AstarRipup {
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
        if nets.is_empty() || ctx.budget.exhausted() {
            return Ok(b.clone());
        }
        let layers = derive::routing_layers(m);
        if layers.is_empty() {
            return Ok(b.clone());
        }
        let obs = ctx.ir::<Obstacles>(b, &ObsParams::default());
        let g = ctx.ir::<Grid>(b, &GridParams { nets: nets.clone(), layers, pitch: None, obs: ObsParams::default() });
        if g.nx == 0 || g.ny == 0 || g.l == 0 {
            return Ok(b.clone());
        }
        let ker = g.kernels(&rules);
        let order: Vec<usize> = {
            let idx: BTreeMap<&str, usize> = nets.iter().enumerate().map(|(i, n)| (n.as_str(), i)).collect();
            general::net_order(m, &nets, ctx.seed).iter().map(|n| idx[n.as_str()]).collect()
        };
        // copper components of every net, as terminal cells
        let mut by_net: BTreeMap<&str, Vec<&crate::obstacles::Item>> = BTreeMap::new();
        for it in &obs.items {
            by_net.entry(it.net.as_str()).or_default().push(it);
        }
        let mut comps = vec![];
        let (mut ks, mut nis) = (vec![], vec![]);
        let mz = Maze::new(&g, ker);
        for n in &nets {
            let (k, ni) = (g.cls_of[n], g.ni[n]);
            ks.push(k);
            nis.push(ni);
            let items = by_net.get(n.as_str()).cloned().unwrap_or_default();
            let mut cs = vec![];
            for comp in conn::components(&items) {
                let mut set = BTreeSet::new();
                for &ix in &comp {
                    let it = items[ix];
                    if it.kind == ItemKind::Hole {
                        continue;
                    }
                    if let Some(li) = it.layer.and_then(|ol| g.lmap.iter().position(|&x| x == ol)) {
                        set.extend(g.copper_cells(it, li).into_iter().filter(|&f| mz.mask_ok(k, ni, f)));
                    }
                }
                if !set.is_empty() {
                    let cells: Vec<usize> = set.into_iter().collect();
                    let mut bx = [i64::MAX, i64::MAX, i64::MIN, i64::MIN];
                    for &f in &cells {
                        let (_, y, x) = g.unflat(f);
                        bx = [bx[0].min(y as i64), bx[1].min(x as i64), bx[2].max(y as i64), bx[3].max(x as i64)];
                    }
                    cs.push((cells, bx));
                }
            }
            comps.push(cs);
        }
        let margin = {
            let cs = &g.classes;
            let mut clr: f64 = 0.0;
            for a in cs {
                for c in cs {
                    clr = clr.max(rules.clr(&a.rep, &c.rep));
                }
            }
            let w = cs.iter().map(|c| c.w).fold(0.0, f64::max);
            let d = cs.iter().map(|c| c.via_d).fold(0.0, f64::max);
            let w = w.max(g.reg_w.iter().flatten().cloned().fold(0.0, f64::max));
            let d = d.max(g.reg_via.iter().flatten().map(|v| v.0).fold(0.0, f64::max));
            d.max(w) + clr + rules.hole_clearance.max(rules.hole_to_hole) + d + 1e-3
        };
        let n = nets.len();
        let mut run = Run { mz, g: &g, obs: &obs, rules: &rules, nets, k: ks, ni: nis, comps, st: vec![NetSt::default(); n], weight: vec![1; n], margin, reach: vec![], cap_factor: self.cap_factor };
        run.reach = (0..n).map(|i| run.full(i)).collect();

        let rem = ctx.budget.remaining() as u128;
        let main = ctx.budget.sub(((rem as f64) * (1.0 - self.opt_share)).min(u64::MAX as f64) as u64);

        // pass 0: walls only
        for &i in &order {
            if main.exhausted() {
                break;
            }
            let a = run.attempt_capped(i, self.via_cost, None, self.cap_pass0, &main);
            if a.joined > 0 {
                if let Some(s) = run.realise_checked(i, &a) {
                    run.put(i, s);
                }
            }
        }
        let mut best_board = board_of(b, run.routes());
        let mut best = (*score::fast(&best_board, ctx)).clone();
        let mut stall = 0;
        ctx.event(&self.name, "pass", serde_json::json!({"pass": 0, "unrouted": best.unrouted}));

        // rip-up passes
        for p in 1..=self.max_passes {
            let incomplete: Vec<usize> = order.iter().cloned().filter(|&i| run.st[i].joined < run.reach[i]).collect();
            if incomplete.is_empty() || main.exhausted() {
                break;
            }
            let snap = run.st.clone();
            let rip = self.rip_base * self.rip_growth.powi(p as i32 - 1);
            let mut queue: VecDeque<usize> = incomplete.into_iter().collect();
            let mut tries = vec![0u32; n];
            let mut ripped = 0usize;
            let mut changed = 0usize;
            while let Some(i) = queue.pop_front() {
                if main.exhausted() {
                    break;
                }
                if tries[i] >= self.tries_per_pass || run.st[i].joined >= run.reach[i] {
                    continue;
                }
                tries[i] += 1;
                let before = run.st[i].joined;
                let rr = run.step(i, self.via_cost, rip, &main);
                changed += (run.st[i].joined != before || !rr.is_empty()) as usize;
                for c in rr {
                    ripped += 1;
                    queue.push_back(c);
                }
            }
            let nb = board_of(b, run.routes());
            let sc = (*score::fast(&nb, ctx)).clone();
            let ord = sc.cmp(&best);
            ctx.event(&self.name, "pass", serde_json::json!({"pass": p, "rip": rip, "ripped": ripped, "unrouted": sc.unrouted, "best": best.unrouted, "kept": ord != std::cmp::Ordering::Greater}));
            match ord {
                std::cmp::Ordering::Less => {
                    best = sc;
                    best_board = nb;
                    stall = 0;
                }
                std::cmp::Ordering::Equal => stall += 1,
                std::cmp::Ordering::Greater => {
                    run.rebuild(snap);
                    stall += 1;
                }
            }
            // a pass that placed nothing: widen the searches (x4 expansions), up to 64 x the initial cap
            if changed == 0 {
                if run.cap_factor >= 64.0 * self.cap_factor {
                    break;
                }
                run.cap_factor *= 4.0;
            }
            if stall >= self.stall_passes {
                break;
            }
        }

        // optimisation pass: each net alone against all others
        let opt_via = self.via_cost * self.opt_via_factor;
        let mut improved = 0;
        for &i in &order {
            if ctx.budget.exhausted() {
                break;
            }
            if run.comps[i].len() < 2 {
                continue;
            }
            let old = run.take(i);
            let a = run.attempt_capped(i, opt_via, None, true, &ctx.budget);
            let mut placed = false;
            if a.joined >= old.joined && a.joined > 0 {
                if let Some(s) = run.realise_checked(i, &a) {
                    let (nv, ov) = (s.route.vias.len(), old.route.vias.len());
                    if s.joined > old.joined || nv < ov || (nv == ov && s.len < old.len - 1e-6) {
                        run.put(i, s);
                        placed = true;
                        improved += 1;
                    }
                }
            }
            if !placed {
                run.put(i, old);
            }
        }
        // final exact check of everything; drop violators (should not happen)
        let mut routes = run.routes();
        let bad = check_new_copper(&obs, &routes, &rules);
        for k in bad.keys() {
            routes.remove(k);
        }
        let nb = board_of(b, routes);
        let sc = score::fast(&nb, ctx);
        ctx.event(&self.name, "opt", serde_json::json!({"improved": improved, "dropped": bad.len(), "unrouted": sc.unrouted}));
        if sc.cmp(&best) != std::cmp::Ordering::Greater {
            best_board = nb;
        }
        Ok(best_board)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::zoo::fixtures;

    fn unrouted(b: &Board) -> usize {
        score::fast(b, &Ctx::plain(0)).unrouted
    }

    #[test]
    fn routes_simple_fixtures() {
        for m in [fixtures::two_nets(), fixtures::crossing()] {
            let b = Board::new(m);
            let out = AstarRipup::default().run(&b, &Ctx::plain(1)).unwrap();
            assert_eq!(unrouted(&out), 0);
            let (_, ev) = crate::zoo::guard::legality(&b, &out, &Ctx::plain(0).rules(&out));
            assert!(ev.is_empty(), "{ev:?}");
        }
    }

    #[test]
    fn no_change_on_routed_and_empty() {
        for m in [fixtures::routed(), fixtures::empty_netlist()] {
            let b = Board::new(m);
            let out = AstarRipup::default().run(&b, &Ctx::plain(1)).unwrap();
            assert_eq!(out.hash(), b.hash());
        }
    }

    #[test]
    fn ripup_not_worse_than_greedy_on_dense() {
        let b = Board::new(fixtures::crossing_n(10, 1.5));
        let ctx = || Ctx::new(crate::config::Config::default(), 3, Budget::new(20_000_000, None));
        let ours = unrouted(&AstarRipup::default().run(&b, &ctx()).unwrap());
        let greedy = unrouted(&crate::zoo::algos::greedy_lee::GreedyLee::default().run(&b, &ctx()).unwrap());
        assert!(ours <= greedy, "astar-ripup {ours} vs greedy-lee {greedy}");
    }

    /// One layer, 30 x 20 mm. A barrier at x = 15 (unconnected wall pads) open only between net A's two pads
    /// (15, 7) and (15, 13). Net B joins (10, 10) to (20, 10) and must pass that opening. A is shorter, so it is
    /// routed first, straight through the opening, and walls B off; A can also go round B's left pad. Only a
    /// rip-up router completes both.
    fn ripup_needed() -> crate::model::Model {
        use serde_json::json;
        let pad = |num: &str, net: &str, x: f64, y: f64, w: f64, h: f64| {
            json!({"num": num, "net": net, "x": x, "y": y, "w": w, "h": h, "layers": ["F.Cu"], "type": "smd",
                   "poly": [[x - w / 2.0, y - h / 2.0], [x + w / 2.0, y - h / 2.0], [x + w / 2.0, y + h / 2.0], [x - w / 2.0, y + h / 2.0]]})
        };
        let fp = |r: &str, x: f64, y: f64, pads: Vec<serde_json::Value>| json!({"ref": r, "x": x, "y": y, "side": "F", "bbox": [x - 0.5, y - 0.5, x + 0.5, y + 0.5], "pads": pads});
        let fps = vec![
            fp("W1", 15.0, 3.45, vec![pad("1", "", 15.0, 3.45, 0.4, 5.9)]),
            fp("W2", 15.0, 16.55, vec![pad("1", "", 15.0, 16.55, 0.4, 5.9)]),
            fp("A1", 15.0, 7.0, vec![pad("1", "A", 15.0, 7.0, 0.6, 0.6)]),
            fp("A2", 15.0, 13.0, vec![pad("1", "A", 15.0, 13.0, 0.6, 0.6)]),
            fp("B1", 10.0, 10.0, vec![pad("1", "B", 10.0, 10.0, 0.6, 0.6)]),
            fp("B2", 20.0, 10.0, vec![pad("1", "B", 20.0, 10.0, 0.6, 0.6)]),
        ];
        serde_json::from_value(json!({
            "layers": [{"id": 0, "name": "F.Cu"}],
            "rules": {"copper_edge": 0.3, "hole_clearance": 0.25, "hole_to_hole": 0.25, "min_clearance": 0.0, "min_track": 0.1, "min_via_d": 0.4, "min_drill": 0.2},
            "netclasses": {"Default": {"clearance": 0.2, "track": 0.2, "via_d": 0.6, "via_drill": 0.3}},
            "nets": {"A": {"class": "Default"}, "B": {"class": "Default"}},
            "outline": [{"outer": [[0, 0], [30, 0], [30, 20], [0, 20]], "holes": []}],
            "outline_bbox": [0, 0, 30, 20],
            "footprints": fps, "tracks": [], "vias": [], "zones": []
        }))
        .unwrap()
    }

    #[test]
    fn ripup_completes_what_greedy_cannot() {
        let b = Board::new(ripup_needed());
        assert_eq!(unrouted(&b), 2);
        let ctx = || Ctx::new(crate::config::Config::default(), 0, Budget::new(20_000_000, None));
        let greedy = unrouted(&crate::zoo::algos::greedy_lee::GreedyLee::default().run(&b, &ctx()).unwrap());
        let out = AstarRipup::default().run(&b, &ctx()).unwrap();
        assert_eq!(greedy, 1, "the fixture should defeat a router without rip-up");
        assert_eq!(unrouted(&out), 0);
        let (_, ev) = crate::zoo::guard::legality(&b, &out, &Ctx::plain(0).rules(&out));
        assert!(ev.is_empty(), "{ev:?}");
        // deterministic
        assert_eq!(AstarRipup::default().run(&b, &ctx()).unwrap().hash(), out.hash());
    }

    #[test]
    fn heuristic_is_octile_to_box() {
        assert_eq!(box_h(&[0, 0, 2, 2], 1, 1), 0.0);
        assert_eq!(box_h(&[0, 0, 2, 2], 5, 2), 3.0);
        assert_eq!(box_h(&[0, 0, 2, 2], 5, 6), 4.0 + 1.5);
    }

    #[test]
    fn occupy_add_remove_is_exact() {
        let b = Board::new(fixtures::crossing());
        let ctx = Ctx::plain(0);
        let rules = ctx.rules(&b);
        let nets = derive::signal_nets(b.model());
        let g = ctx.ir::<Grid>(&b, &GridParams { nets, layers: derive::routing_layers(b.model()), pitch: None, obs: ObsParams::default() });
        let mut mz = Maze::new(&g, g.kernels(&rules));
        let plane = g.nx * g.ny;
        let path: Vec<usize> = (10..40).map(|x| 20 * g.nx + x).chain([plane + 20 * g.nx + 40]).collect();
        mz.occupy(3, &[path.clone()], 2, true);
        mz.occupy(4, &[path.clone()], 5, true);
        assert!(mz.pen_t.iter().any(|&p| p == 7));
        assert_eq!(mz.crossed(9, &[path.clone()]), [4u32].into_iter().collect(), "the last owner of a cell");
        mz.occupy(3, &[path.clone()], 2, false);
        mz.occupy(4, &[path], 5, false);
        assert!(mz.pen_t.iter().all(|&p| p == 0) && mz.pen_v.iter().all(|&p| p == 0));
    }
}
