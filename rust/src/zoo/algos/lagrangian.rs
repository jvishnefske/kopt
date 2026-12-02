//! `lagrangian`: routing as an integer multi-commodity flow, solved by Lagrangian relaxation.
//!
//! Resources are the cells of the `Grid` IR (one per layer) plus the through-via sites. Clearance is written as a
//! resource constraint with *half* exclusion kernels: a track cell of a net occupies the cells within half the
//! track-track exclusion radius around it, a via occupies on every layer the cells within (via-track radius minus
//! half the track radius) and, on the via plane, the sites within half the via-via radius. Two nets whose
//! footprints share no resource are (up to the grid discretisation) clear of each other; the constraint is "every
//! resource is occupied by at most one net". Each resource has a multiplier `lambda >= 0`.
//!
//! One iteration:
//! 1. price fields from the multipliers (`P[cell]` = sum of the multipliers of the footprint of a track cell,
//!    `PV[site]` the same for a via), a snapshot shared by all nets;
//! 2. every net is routed independently (rayon; each net only reads the snapshot, so the result does not depend
//!    on the thread count) by A* (octile heuristic) over its copper components, step cost
//!    base (1 straight, 1.5 diagonal, `via_cost` per via) + price of the entered cell / via;
//! 3. the usage of every resource is accumulated in net order and the multipliers take a projected subgradient
//!    step `lambda <- max(0, lambda + t_k (usage - 1))` with the diminishing step `t_k = t0 / sqrt(1 + k)`;
//! 4. the Lagrangian value `sum(net costs) - sum(lambda)` (a dual estimate) is recorded;
//! 5. every `primal_every` iterations (and once at the end) a primal heuristic turns the conflicting solution into
//!    a legal one: nets ordered by (conflicting resources, price paid, seeded net order); of each net the paths
//!    that are anchored (start on its copper or a kept path) and hit no wall of the nets kept before it are kept if
//!    clear of the fixed copper (`check_new_copper`) and walled (full exclusion kernels, `Grid::kernels`); the
//!    nets not fully joined are then completed walls-aware from what was kept (A* with walls, base + price
//!    costs), then the whole set is checked exactly once more (`check_new_copper`; violators dropped). The board
//!    with the best `score::fast` seen is the result.
//!
//! Reachability: before iterating, the FREE cells of each net class are labelled into connected regions
//! (union-find, 8-neighbours + FREE via sites) and each net's components are grouped by the regions their own
//! copper touches; searches only target components of the tree's group, so an unreachable pad (an unescaped
//! BGA ball) costs nothing instead of a capped full-board search every iteration.
//!
//! Stopping: budget, `max_iters`, or the dual test: the best legal solution connects every selected net and its
//! base cost is within `gap` of the best dual estimate.
//!
//! Departures from the textbook method: the per-net subproblem is a Steiner tree grown by successive shortest
//! paths (not exact), and each search is capped in expansions, so the "dual bound" is an estimate, not a proven
//! lower bound; it is only used as a stopping test. Budget: the parallel searches get a deterministic per-net
//! expansion cap from the budget left before the iteration and are charged afterwards in one sum, so the stop
//! point never depends on thread timing.

use std::cmp::Reverse;
use std::collections::{BTreeSet, BinaryHeap, HashMap};
use std::sync::{Arc, Mutex};

use rayon::prelude::*;

use crate::geom::merge_collinear;
use crate::obstacles::{check_new_copper, Kind as ItemKind, NetRoute, NewVia, Obstacles, Routes, Seg};
use crate::route::grid::{kernel, Grid, FREE};
use crate::route::{conn, general};
use crate::rules::Rules;
use crate::zoo::ir::grid::GridParams;
use crate::zoo::ir::obstacles::ObsParams;
use crate::zoo::registry::Registry;
use crate::zoo::stages::complete::Complete;
use crate::zoo::stages::fanout_v2::FanoutV2;
use crate::zoo::stages::tidy::Tidy;
use crate::zoo::{derive, score, Board, Ctx, Kind, Pipeline, Stage};

pub struct Lagrangian {
    pub name: String,
    /// cost of a via in grid steps
    pub via_cost: f64,
    /// initial subgradient step (price units = grid steps per over-used resource)
    pub t0: f64,
    /// primal heuristic every this many iterations
    pub primal_every: usize,
    pub max_iters: usize,
    /// relative primal-dual gap that stops the iterations
    pub gap: f64,
}

impl Default for Lagrangian {
    fn default() -> Self {
        Lagrangian { name: "lagrangian".into(), via_cost: 10.0, t0: 1.0, primal_every: 3, max_iters: 60, gap: 0.01 }
    }
}

/// `fanout-v2` (judged), `lagrangian`, `fanout-v2` (judged), `complete`, `tidy`.
pub fn flow() -> Pipeline {
    Pipeline::new("lagrangian-flow", Kind::Route)
        .judged(vec![Arc::new(FanoutV2::plain())], 0)
        .then(Lagrangian::default(), 3)
        .judged(vec![Arc::new(FanoutV2::plain())], 0)
        .then(Complete::default(), 1)
        .then(Tidy, 0)
}

#[cfg_attr(not(feature = "zoo-research"), allow(unused_variables))]
pub fn register(r: &mut Registry) {
    #[cfg(feature = "zoo-research")]
    r.algo(Lagrangian::default(), "multi-commodity flow by Lagrangian relaxation: symmetric resource prices, all nets re-routed against a price snapshot, subgradient steps, primal legalisation");
    #[cfg(feature = "zoo-research")]
    r.algo(flow(), "fanout-v2, lagrangian, fanout-v2, complete, tidy");
}

const NONE: u32 = u32::MAX;

/// One net to route: its terminal components (usable cells of its copper).
struct Net {
    name: String,
    k: usize,
    ni: i32,
    comps: Vec<Vec<usize>>,
    /// reachability group of each component (components of different groups cannot be joined on the grid)
    group: Vec<usize>,
}

/// A net's routing in one iteration.
#[derive(Clone, Default)]
struct Sol {
    paths: Vec<Vec<usize>>,
    price: f64,
    base: f64,
    exp: u64,
    /// components found unreachable (indices into `Net::comps`)
    dead: Vec<usize>,
    /// every component of the net is in one tree
    joined: bool,
}

/// Per-thread search arrays (stamped, so never cleared).
struct Scratch {
    stamp: Vec<u32>,
    dist: Vec<f32>,
    prev: Vec<u32>,
    tgt: Vec<u32>,
    cur: u32,
}

impl Scratch {
    fn new(n: usize) -> Scratch {
        Scratch { stamp: vec![0; n], dist: vec![0.0; n], prev: vec![0; n], tgt: vec![0; n], cur: 0 }
    }
    fn next(&mut self) -> u32 {
        if self.cur >= u32::MAX - 2 {
            self.stamp.iter_mut().for_each(|s| *s = 0);
            self.tgt.iter_mut().for_each(|s| *s = 0);
            self.cur = 0;
        }
        self.cur += 1;
        self.cur
    }
}

/// Price snapshot and walls a search reads.
struct Costs<'a> {
    p: &'a [f32],
    pv: &'a [f32],
    via_cost: f64,
    wall_t: Option<&'a [bool]>,
    wall_v: Option<&'a [bool]>,
}

fn usable(g: &Grid, c: &Costs, k: usize, ni: i32, f: usize) -> bool {
    let v = g.mask[k][f];
    (v == FREE || v == ni) && !c.wall_t.map(|w| w[f]).unwrap_or(false)
}

fn via_ok(g: &Grid, c: &Costs, k: usize, ni: i32, q: usize) -> bool {
    let v = g.vmask[k][q];
    (v == FREE || v == ni) && !c.wall_v.map(|w| w[q]).unwrap_or(false)
}

fn base_cost(g: &Grid, p: &[usize], via_cost: f64) -> f64 {
    p.windows(2)
        .map(|w| {
            let ((l0, y0, x0), (l1, y1, x1)) = (g.unflat(w[0]), g.unflat(w[1]));
            if l0 != l1 {
                via_cost
            } else if y0 != y1 && x0 != x1 {
                1.5
            } else {
                1.0
            }
        })
        .sum()
}

/// Grow a forest over the net's live components (`dead[i]`: skip component i) by successive A* searches, at most
/// `cap` expansions in all. A failed search from a tree starts a new tree at the next component left; a
/// component that cannot be reached alone (a one-component tree that fails, or the last one left) is reported
/// in `Sol::dead`.
fn route_net(g: &Grid, net: &Net, dead: &[bool], sc: &mut Scratch, c: &Costs, cap: u64) -> Sol {
    let mut sol = Sol::default();
    let comps: Vec<(usize, Vec<usize>)> = net
        .comps
        .iter()
        .enumerate()
        .filter(|(i, _)| !dead[*i])
        .map(|(i, cs)| (i, cs.iter().cloned().filter(|&f| usable(g, c, net.k, net.ni, f)).collect::<Vec<_>>()))
        .filter(|(_, v)| !v.is_empty())
        .collect();
    let live = net.comps.len();
    if comps.len() < 2 {
        sol.joined = comps.len() == live && live <= 1;
        return sol;
    }
    let (nx, ny, nl) = (g.nx, g.ny, g.l);
    let plane = nx * ny;
    let mut owner: HashMap<usize, usize> = HashMap::new();
    for (i, (_, cs)) in comps.iter().enumerate() {
        for &f in cs {
            owner.entry(f).or_insert(i);
        }
    }
    let mut left: BTreeSet<usize> = (1..comps.len()).collect();
    let mut tree: Vec<usize> = comps[0].1.clone();
    let mut tree_g = net.group[comps[0].0];
    let mut tree_orig = comps[0].0;
    let mut tree_n = 1usize;
    let mut trees = 1usize;
    while !left.is_empty() && sol.exp < cap {
        let targets: Vec<usize> = left.iter().cloned().filter(|&i| net.group[comps[i].0] == tree_g).collect();
        if targets.is_empty() {
            // nothing reachable from this tree: start a new one
            let r = *left.iter().next().unwrap();
            left.remove(&r);
            tree = comps[r].1.clone();
            tree_g = net.group[comps[r].0];
            tree_orig = comps[r].0;
            tree_n = 1;
            trees += 1;
            continue;
        }
        let ts = sc.next();
        let mut tmap: HashMap<usize, usize> = HashMap::new();
        let (mut x0, mut x1, mut y0, mut y1) = (usize::MAX, 0, usize::MAX, 0);
        for &i in &targets {
            for &f in &comps[i].1 {
                sc.tgt[f] = ts;
                tmap.entry(f).or_insert(i);
                let q = f % plane;
                let (y, x) = (q / nx, q % nx);
                x0 = x0.min(x);
                x1 = x1.max(x);
                y0 = y0.min(y);
                y1 = y1.max(y);
            }
        }
        let h = |f: usize| -> f64 {
            let q = f % plane;
            let (y, x) = (q / nx, q % nx);
            let dx = if x < x0 { x0 - x } else if x > x1 { x - x1 } else { 0 } as f64;
            let dy = if y < y0 { y0 - y } else if y > y1 { y - y1 } else { 0 } as f64;
            dx.max(dy) + 0.5 * dx.min(dy)
        };
        let mut heap: BinaryHeap<Reverse<(u64, usize)>> = BinaryHeap::new();
        for &s in &tree {
            if sc.stamp[s] != ts && sc.tgt[s] != ts {
                sc.stamp[s] = ts;
                sc.dist[s] = 0.0;
                sc.prev[s] = NONE;
                heap.push(Reverse(((h(s)).to_bits(), s)));
            }
        }
        let mut found = usize::MAX;
        while let Some(Reverse((key, u))) = heap.pop() {
            let du = sc.dist[u] as f64;
            if key > (du + h(u)).to_bits() {
                continue; // stale
            }
            sol.exp += 1;
            if sc.tgt[u] == ts {
                found = u;
                break;
            }
            if sol.exp >= cap {
                break;
            }
            let (l, y, x) = g.unflat(u);
            let relax = |v: usize, cost: f64, sc: &mut Scratch, heap: &mut BinaryHeap<Reverse<(u64, usize)>>| {
                let nd = du + cost;
                if sc.stamp[v] != ts || nd < sc.dist[v] as f64 {
                    sc.stamp[v] = ts;
                    sc.dist[v] = nd as f32;
                    sc.prev[v] = u as u32;
                    heap.push(Reverse(((sc.dist[v] as f64 + h(v)).to_bits(), v)));
                }
            };
            for (dy, dx, s) in [(-1i64, 0i64, 1.0), (1, 0, 1.0), (0, -1, 1.0), (0, 1, 1.0), (-1, -1, 1.5), (-1, 1, 1.5), (1, -1, 1.5), (1, 1, 1.5)] {
                let (yy, xx) = (y as i64 + dy, x as i64 + dx);
                if yy < 0 || xx < 0 || yy >= ny as i64 || xx >= nx as i64 {
                    continue;
                }
                let v = g.flat(l, yy as usize, xx as usize);
                if usable(g, c, net.k, net.ni, v) {
                    relax(v, s + c.p[v] as f64, sc, &mut heap);
                }
            }
            let q = y * nx + x;
            if nl > 1 && via_ok(g, c, net.k, net.ni, q) {
                for l2 in 0..nl {
                    let v = l2 * plane + q;
                    if l2 != l && usable(g, c, net.k, net.ni, v) {
                        relax(v, c.via_cost + c.pv[q] as f64 + c.p[v] as f64, sc, &mut heap);
                    }
                }
            }
        }
        if found == usize::MAX {
            if sol.exp >= cap {
                break;
            }
            // no path from this tree: a lone component is dead, the last target too; go on with a new tree
            if tree_n == 1 {
                sol.dead.push(tree_orig);
            }
            if targets.len() == 1 {
                sol.dead.push(comps[targets[0]].0);
                left.remove(&targets[0]);
                continue;
            }
            let r = targets[0];
            left.remove(&r);
            tree = comps[r].1.clone();
            tree_orig = comps[r].0;
            tree_n = 1;
            trees += 1;
            continue;
        }
        let mut p = vec![found];
        while sc.prev[*p.last().unwrap()] != NONE {
            p.push(sc.prev[*p.last().unwrap()] as usize);
        }
        p.reverse();
        let j = tmap[&found];
        let bc = base_cost(g, &p, c.via_cost);
        sol.price += sc.dist[found] as f64 - bc;
        sol.base += bc;
        tree.extend(p.iter().cloned());
        tree.extend(comps[j].1.iter().cloned());
        left.remove(&j);
        tree_n += 1;
        // a path may pass through other components: they are joined too
        for &f in &p {
            if let Some(&i) = owner.get(&f) {
                if left.remove(&i) {
                    tree.extend(comps[i].1.iter().cloned());
                    tree_n += 1;
                }
            }
        }
        sol.paths.push(p);
    }
    sol.dead.sort_unstable();
    sol.dead.dedup();
    sol.joined = left.is_empty() && trees == 1 && comps.len() == live && sol.dead.is_empty();
    sol
}

fn uf_find(p: &mut [u32], mut x: u32) -> u32 {
    while p[x as usize] != x {
        p[x as usize] = p[p[x as usize] as usize];
        x = p[x as usize];
    }
    x
}

fn uf_union(p: &mut [u32], a: u32, b: u32) {
    let (ra, rb) = (uf_find(p, a), uf_find(p, b));
    if ra != rb {
        // smaller root wins: deterministic labels
        let (lo, hi) = if ra < rb { (ra, rb) } else { (rb, ra) };
        p[hi as usize] = lo;
    }
}

/// Connected regions of the FREE cells of class `k` (8-neighbours on a layer, FREE via sites across layers);
/// `NONE` for cells that are not FREE.
fn free_labels(g: &Grid, k: usize) -> Vec<u32> {
    let (nx, ny, nl) = (g.nx, g.ny, g.l);
    let plane = nx * ny;
    let n = nl * plane;
    let mask = &g.mask[k];
    let mut p: Vec<u32> = (0..n as u32).collect();
    for l in 0..nl {
        for y in 0..ny {
            for x in 0..nx {
                let f = g.flat(l, y, x);
                if mask[f] != FREE {
                    continue;
                }
                for (dy, dx) in [(0i64, 1i64), (1, -1), (1, 0), (1, 1)] {
                    let (yy, xx) = (y as i64 + dy, x as i64 + dx);
                    if yy < 0 || xx < 0 || yy >= ny as i64 || xx >= nx as i64 {
                        continue;
                    }
                    let v = g.flat(l, yy as usize, xx as usize);
                    if mask[v] == FREE {
                        uf_union(&mut p, f as u32, v as u32);
                    }
                }
            }
        }
    }
    if nl > 1 {
        for q in 0..plane {
            if g.vmask[k][q] != FREE {
                continue;
            }
            let mut first: Option<u32> = None;
            for l in 0..nl {
                let f = l * plane + q;
                if mask[f] == FREE {
                    match first {
                        None => first = Some(f as u32),
                        Some(a) => uf_union(&mut p, a, f as u32),
                    }
                }
            }
        }
    }
    (0..n).map(|f| if mask[f] == FREE { uf_find(&mut p, f as u32) } else { NONE }).collect()
}

/// Reachability group of each component of `net`: components whose own-copper regions touch, or that touch
/// the same free region, share a group.
fn groups(g: &Grid, net: &Net, labels: &[u32]) -> Vec<usize> {
    let (nx, ny, nl) = (g.nx, g.ny, g.l);
    let plane = nx * ny;
    let nc = net.comps.len();
    let mask = &g.mask[net.k];
    let mut p: Vec<u32> = (0..nc as u32).collect();
    let mut own: HashMap<usize, u32> = HashMap::new();
    let mut lab_owner: HashMap<u32, u32> = HashMap::new();
    for (i, cs) in net.comps.iter().enumerate() {
        let i = i as u32;
        let mut stack: Vec<usize> = vec![];
        let touch = |f: usize, p: &mut Vec<u32>, own: &mut HashMap<usize, u32>, lab_owner: &mut HashMap<u32, u32>, stack: &mut Vec<usize>| {
            let v = mask[f];
            if v == FREE {
                let lb = labels[f];
                match lab_owner.get(&lb) {
                    Some(&j) => uf_union(p, i, j),
                    None => {
                        lab_owner.insert(lb, i);
                    }
                }
            } else if v == net.ni {
                match own.get(&f) {
                    Some(&j) => uf_union(p, i, j),
                    None => {
                        own.insert(f, i);
                        stack.push(f);
                    }
                }
            }
        };
        for &f in cs {
            touch(f, &mut p, &mut own, &mut lab_owner, &mut stack);
        }
        while let Some(f) = stack.pop() {
            let (l, y, x) = g.unflat(f);
            for (dy, dx) in [(-1i64, 0i64), (1, 0), (0, -1), (0, 1), (-1, -1), (-1, 1), (1, -1), (1, 1)] {
                let (yy, xx) = (y as i64 + dy, x as i64 + dx);
                if yy < 0 || xx < 0 || yy >= ny as i64 || xx >= nx as i64 {
                    continue;
                }
                touch(g.flat(l, yy as usize, xx as usize), &mut p, &mut own, &mut lab_owner, &mut stack);
            }
            let q = y * nx + x;
            let vv = g.vmask[net.k][q];
            if nl > 1 && (vv == FREE || vv == net.ni) {
                for l2 in 0..nl {
                    if l2 != l {
                        touch(l2 * plane + q, &mut p, &mut own, &mut lab_owner, &mut stack);
                    }
                }
            }
        }
    }
    (0..nc as u32).map(|i| uf_find(&mut p, i) as usize).collect()
}

/// Via sites of a set of paths (where the layer changes).
fn via_sites(g: &Grid, paths: &[Vec<usize>]) -> Vec<usize> {
    let plane = g.nx * g.ny;
    paths.iter().flat_map(|p| p.windows(2).filter(|w| w[0] / plane != w[1] / plane).map(|w| w[1] % plane).collect::<Vec<_>>()).collect()
}

/// Offsets `(dy, dx)` applied at plane position `q`, in bounds.
fn around(g: &Grid, q: usize, ker: &[(i64, i64)], mut f: impl FnMut(usize)) {
    let (nx, ny) = (g.nx as i64, g.ny as i64);
    let (y, x) = ((q / g.nx) as i64, (q % g.nx) as i64);
    for &(dy, dx) in ker {
        let (yy, xx) = (y + dy, x + dx);
        if yy >= 0 && xx >= 0 && yy < ny && xx < nx {
            f((yy * nx + xx) as usize);
        }
    }
}

/// Half kernels: track footprint (per layer), via footprint (every layer), via-site footprint (via plane).
struct Feet {
    ht: Vec<(i64, i64)>,
    hv: Vec<(i64, i64)>,
    hvv: Vec<(i64, i64)>,
}

fn feet(g: &Grid, rules: &Rules) -> Feet {
    let cs = &g.classes;
    let mut clr: f64 = 0.0;
    for a in cs {
        for b in cs {
            clr = clr.max(rules.clr(&a.rep, &b.rep));
        }
    }
    let w = cs.iter().map(|c| c.w).fold(0.0, f64::max);
    let d = cs.iter().map(|c| c.via_d).fold(0.0, f64::max);
    let dr = cs.iter().map(|c| c.via_drill).fold(0.0, f64::max);
    let r_tt = (w + clr) / g.p;
    let r_vt = (d / 2.0 + w / 2.0 + clr).max(dr / 2.0 + w / 2.0 + rules.hole_clearance) / g.p;
    let r_vv = (d + clr).max(dr + rules.hole_to_hole).max(d / 2.0 + dr / 2.0 + rules.hole_clearance) / g.p;
    Feet { ht: kernel((r_tt / 2.0).max(0.5)), hv: kernel((r_vt - r_tt / 2.0).max(0.5)), hvv: kernel((r_vv / 2.0).max(0.5)) }
}

/// Resources occupied by a solution: sorted, deduplicated (cells, via sites).
fn footprint(g: &Grid, ft: &Feet, s: &Sol) -> (Vec<u32>, Vec<u32>) {
    let plane = g.nx * g.ny;
    let mut t: Vec<u32> = vec![];
    let mut v: Vec<u32> = vec![];
    for p in &s.paths {
        for &f in p {
            let (l, q) = (f / plane, f % plane);
            around(g, q, &ft.ht, |r| t.push((l * plane + r) as u32));
        }
    }
    for q in via_sites(g, &s.paths) {
        for l in 0..g.l {
            around(g, q, &ft.hv, |r| t.push((l * plane + r) as u32));
        }
        around(g, q, &ft.hvv, |r| v.push(r as u32));
    }
    t.sort_unstable();
    t.dedup();
    v.sort_unstable();
    v.dedup();
    (t, v)
}

/// Multipliers and the price fields derived from them.
struct Prices {
    lam: Vec<f32>,
    lamv: Vec<f32>,
    /// cells / sites with a positive multiplier, ascending
    act: Vec<u32>,
    actv: Vec<u32>,
    p: Vec<f32>,
    pv: Vec<f32>,
    p_touched: Vec<u32>,
    pv_touched: Vec<u32>,
}

impl Prices {
    fn new(n: usize, plane: usize) -> Prices {
        Prices { lam: vec![0.0; n], lamv: vec![0.0; plane], act: vec![], actv: vec![], p: vec![0.0; n], pv: vec![0.0; plane], p_touched: vec![], pv_touched: vec![] }
    }

    /// Projected subgradient step on usage counts (`ut` over cells, `uv` over sites; `tt`/`tv` the touched ones).
    fn step(&mut self, ut: &[u16], uv: &[u16], tt: &[u32], tv: &[u32], t: f64) {
        let upd = |lam: &mut [f32], act: &[u32], u: &[u16], touched: &[u32]| -> Vec<u32> {
            let mut cand: Vec<u32> = act.iter().cloned().chain(touched.iter().cloned().filter(|&r| u[r as usize] > 1)).collect();
            cand.sort_unstable();
            cand.dedup();
            let mut out = vec![];
            for r in cand {
                let x = (lam[r as usize] as f64 + t * (u[r as usize] as f64 - 1.0)).max(0.0);
                lam[r as usize] = x as f32;
                if x > 0.0 {
                    out.push(r);
                }
            }
            out
        };
        self.act = upd(&mut self.lam, &self.act, ut, tt);
        self.actv = upd(&mut self.lamv, &self.actv, uv, tv);
    }

    /// Rebuild `p` / `pv` from the active multipliers (sequential, ascending: deterministic sums).
    fn fields(&mut self, g: &Grid, ft: &Feet) {
        for &r in &self.p_touched {
            self.p[r as usize] = 0.0;
        }
        for &r in &self.pv_touched {
            self.pv[r as usize] = 0.0;
        }
        self.p_touched.clear();
        self.pv_touched.clear();
        let plane = g.nx * g.ny;
        for &r in &self.act {
            let lv = self.lam[r as usize];
            let (l, q) = (r as usize / plane, r as usize % plane);
            let (p, pt) = (&mut self.p, &mut self.p_touched);
            around(g, q, &ft.ht, |s| {
                let f = l * plane + s;
                if p[f] == 0.0 {
                    pt.push(f as u32);
                }
                p[f] += lv;
            });
            let (pv, pvt) = (&mut self.pv, &mut self.pv_touched);
            around(g, q, &ft.hv, |s| {
                if pv[s] == 0.0 {
                    pvt.push(s as u32);
                }
                pv[s] += lv;
            });
        }
        for &r in &self.actv {
            let lv = self.lamv[r as usize];
            let (pv, pvt) = (&mut self.pv, &mut self.pv_touched);
            around(g, r as usize, &ft.hvv, |s| {
                if pv[s] == 0.0 {
                    pvt.push(s as u32);
                }
                pv[s] += lv;
            });
        }
    }

    fn total(&self) -> f64 {
        self.act.iter().map(|&r| self.lam[r as usize] as f64).sum::<f64>() + self.actv.iter().map(|&r| self.lamv[r as usize] as f64).sum::<f64>()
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

/// Walls of kept new copper (full exclusion kernels).
struct Walls {
    t: Vec<bool>,
    v: Vec<bool>,
}

impl Walls {
    fn hits(&self, g: &Grid, paths: &[Vec<usize>]) -> bool {
        paths.iter().flatten().any(|&f| self.t[f]) || via_sites(g, paths).into_iter().any(|q| self.v[q])
    }

    fn add(&mut self, g: &Grid, paths: &[Vec<usize>], ker: &(Vec<(i64, i64)>, Vec<(i64, i64)>, Vec<(i64, i64)>)) {
        let plane = g.nx * g.ny;
        let (kt, kvt, kvv) = ker;
        for &f in paths.iter().flatten() {
            let (l, q) = (f / plane, f % plane);
            let t = &mut self.t;
            around(g, q, kt, |r| t[l * plane + r] = true);
            let v = &mut self.v;
            around(g, q, kvt, |r| v[r] = true);
        }
        for q in via_sites(g, paths) {
            for l in 0..g.l {
                let t = &mut self.t;
                around(g, q, kvt, |r| t[l * plane + r] = true);
            }
            let v = &mut self.v;
            around(g, q, kvv, |r| v[r] = true);
        }
    }
}

/// A legal solution of the primal heuristic.
struct Legal {
    routes: Routes,
    base: f64,
    /// selected nets whose components are all joined
    complete: usize,
}

struct Run<'a> {
    g: &'a Grid,
    obs: &'a Obstacles,
    rules: &'a Rules,
    nets: Vec<Net>,
    ker: (Vec<(i64, i64)>, Vec<(i64, i64)>, Vec<(i64, i64)>),
    via_cost: f64,
}

impl<'a> Run<'a> {
    fn ok_fixed(&self, name: &str, r: &NetRoute) -> bool {
        let mut one = Routes::new();
        one.insert(name.to_string(), r.clone());
        check_new_copper(self.obs, &one, self.rules).is_empty()
    }

    /// Conflict-free subset of `sols` (in priority order) + walls-aware re-route of the rest.
    fn primal(&self, sols: &[Sol], dead: &[Vec<bool>], conflicts: &[usize], order_rank: &[usize], p: &Prices, sc: &mut Scratch, ctx: &Ctx, cap: u64) -> Legal {
        let g = self.g;
        let n = g.l * g.nx * g.ny;
        let nn = self.nets.len();
        let mut walls = Walls { t: vec![false; n], v: vec![false; g.nx * g.ny] };
        let mut ord: Vec<usize> = (0..nn).filter(|&i| !sols[i].paths.is_empty()).collect();
        ord.sort_by(|&a, &b| conflicts[a].cmp(&conflicts[b]).then(sols[a].price.partial_cmp(&sols[b].price).unwrap_or(std::cmp::Ordering::Equal)).then(order_rank[a].cmp(&order_rank[b])));
        // per net: kept paths (anchored, clear of the walls of the nets kept before), base cost, joined
        let mut kept: Vec<(Vec<Vec<usize>>, f64, bool)> = vec![(vec![], 0.0, false); nn];
        let mut work = 0u64;
        for &i in &ord {
            let net = &self.nets[i];
            work += sols[i].paths.iter().map(|p| p.len() as u64).sum::<u64>();
            let mut anchor: std::collections::HashSet<usize> = net.comps.iter().flatten().cloned().collect();
            let mut ps = vec![];
            for path in &sols[i].paths {
                if anchor.contains(&path[0]) && !walls.hits(g, std::slice::from_ref(path)) {
                    anchor.extend(path.iter().cloned());
                    ps.push(path.clone());
                }
            }
            if ps.is_empty() {
                continue;
            }
            let r = realise(g, net.k, &ps);
            if !self.ok_fixed(&net.name, &r) {
                continue;
            }
            walls.add(g, &ps, &self.ker);
            let full = ps.len() == sols[i].paths.len() && sols[i].joined;
            let bc = ps.iter().map(|q| base_cost(g, q, self.via_cost)).sum();
            kept[i] = (ps, bc, full);
        }
        ctx.budget.spend(work);
        // complete the nets that are not joined around the walls, in priority order, from what was kept
        let mut rest: Vec<usize> = (0..nn).filter(|&i| !kept[i].2).collect();
        rest.sort_by_key(|&i| order_rank[i]);
        for i in rest {
            if ctx.budget.exhausted() {
                break;
            }
            let net = &self.nets[i];
            let (tmp, tdead) = merged(net, &dead[i], &kept[i].0);
            if tmp.comps.len() < 2 {
                continue;
            }
            let c = Costs { p: &p.p, pv: &p.pv, via_cost: self.via_cost, wall_t: Some(&walls.t), wall_v: Some(&walls.v) };
            let s = route_net(g, &tmp, &tdead, sc, &c, cap.min(ctx.budget.remaining()));
            let ok = ctx.budget.spend(s.exp);
            if s.paths.is_empty() {
                if !ok {
                    break;
                }
                continue;
            }
            let mut all = kept[i].0.clone();
            all.extend(s.paths.iter().cloned());
            let r = realise(g, net.k, &all);
            if !self.ok_fixed(&net.name, &r) {
                continue;
            }
            walls.add(g, &s.paths, &self.ker);
            let joined = s.joined && !dead[i].iter().any(|&d| d);
            kept[i] = (all, kept[i].1 + s.base, joined);
        }
        // exact check of the whole set; drop violators until clean
        let mut routes: Routes = (0..nn).filter(|&i| !kept[i].0.is_empty()).map(|i| (self.nets[i].name.clone(), realise(g, self.nets[i].k, &kept[i].0))).collect();
        loop {
            let bad = check_new_copper(self.obs, &routes, self.rules);
            if bad.is_empty() {
                let base = (0..nn).filter(|&i| routes.contains_key(&self.nets[i].name)).map(|i| kept[i].1).sum();
                let complete = (0..nn).filter(|&i| routes.contains_key(&self.nets[i].name) && kept[i].2).count();
                return Legal { routes, base, complete };
            }
            // drop the violating net with the highest order rank (the least important) first
            let worst = (0..nn).filter(|&i| routes.contains_key(&self.nets[i].name) && bad.contains_key(&self.nets[i].name)).max_by_key(|&i| order_rank[i]).unwrap();
            routes.remove(&self.nets[worst].name);
        }
    }
}

/// `net` with the components that `paths` join merged (and the paths' cells added to them); dead flags carried.
fn merged(net: &Net, dead: &[bool], paths: &[Vec<usize>]) -> (Net, Vec<bool>) {
    let nc = net.comps.len();
    let mut uf: Vec<u32> = (0..nc as u32).collect();
    let mut cell: HashMap<usize, u32> = HashMap::new();
    for (i, cs) in net.comps.iter().enumerate() {
        for &f in cs {
            cell.entry(f).or_insert(i as u32);
        }
    }
    let mut extra: Vec<Vec<usize>> = vec![vec![]; nc];
    for p in paths {
        let (Some(&a), Some(&b)) = (cell.get(&p[0]), cell.get(p.last().unwrap())) else { continue };
        uf_union(&mut uf, a, b);
        for &f in p {
            cell.entry(f).or_insert(a);
        }
        extra[a as usize].extend(p.iter().cloned());
    }
    let mut roots: Vec<u32> = (0..nc as u32).map(|i| uf_find(&mut uf, i)).collect();
    let mut idx: Vec<u32> = roots.clone();
    idx.sort_unstable();
    idx.dedup();
    let mut comps: Vec<Vec<usize>> = vec![vec![]; idx.len()];
    let mut group = vec![usize::MAX; idx.len()];
    let mut tdead = vec![true; idx.len()];
    for i in 0..nc {
        let j = idx.binary_search(&roots[i]).unwrap();
        comps[j].extend(net.comps[i].iter().cloned());
        comps[j].extend(extra[i].iter().cloned());
        group[j] = group[j].min(net.group[i]);
        tdead[j] &= dead[i];
    }
    for c in comps.iter_mut() {
        c.sort_unstable();
        c.dedup();
    }
    roots.clear();
    (Net { name: net.name.clone(), k: net.k, ni: net.ni, comps, group }, tdead)
}

impl Stage for Lagrangian {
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
        let names: Vec<String> = derive::signal_nets(m).into_iter().filter(|n| open.per_net.contains_key(n)).collect();
        if names.is_empty() {
            return Ok(b.clone());
        }
        let layers = derive::routing_layers(m);
        if layers.is_empty() {
            return Ok(b.clone());
        }
        let obs = ctx.ir::<Obstacles>(b, &ObsParams::default());
        let g = ctx.ir::<Grid>(b, &GridParams { nets: names.clone(), layers, pitch: None, obs: ObsParams::default() });
        let (n, plane) = (g.l * g.ny * g.nx, g.nx * g.ny);
        if n == 0 || n >= u32::MAX as usize - 1 {
            return Ok(b.clone());
        }
        // terminal components of every net
        let mut nets = vec![];
        for name in general::net_order(m, &names, ctx.seed) {
            let (k, ni) = (g.cls_of[&name], g.ni[&name]);
            let items: Vec<&crate::obstacles::Item> = obs.items.iter().filter(|it| it.net == name).collect();
            let mut comps = vec![];
            for comp in conn::components(&items) {
                let mut cs = BTreeSet::new();
                for &i in &comp {
                    let it = items[i];
                    if it.kind == ItemKind::Hole {
                        continue;
                    }
                    if let Some(li) = it.layer.and_then(|ol| g.lmap.iter().position(|&x| x == ol)) {
                        cs.extend(g.copper_cells(it, li).into_iter().filter(|&f| {
                            let v = g.mask[k][f];
                            v == FREE || v == ni
                        }));
                    }
                }
                if !cs.is_empty() {
                    comps.push(cs.into_iter().collect::<Vec<_>>());
                }
            }
            if comps.len() >= 2 {
                nets.push(Net { name, k, ni, comps, group: vec![] });
            }
        }
        if nets.is_empty() {
            return Ok(b.clone());
        }
        // reachability groups: free-space regions per class, joined through each net's own cells
        let classes: BTreeSet<usize> = nets.iter().map(|n| n.k).collect();
        let labels: HashMap<usize, Vec<u32>> = classes.into_iter().map(|k| (k, free_labels(&g, k))).collect();
        ctx.budget.spend(n as u64 * labels.len() as u64 / 16 + 1);
        nets.par_iter_mut().for_each(|net| net.group = groups(&g, net, &labels[&net.k]));
        let nn = nets.len();
        let order_rank: Vec<usize> = (0..nn).collect();
        let ft = feet(&g, &rules);
        let run = Run { g: &g, obs: &obs, rules: &rules, nets, ker: g.kernels(&rules), via_cost: self.via_cost };
        let pool_n = rayon::current_num_threads().clamp(1, 8);
        let pool: Vec<Mutex<Scratch>> = (0..pool_n).map(|_| Mutex::new(Scratch::new(n))).collect();
        let mut prices = Prices::new(n, plane);
        let mut ut: Vec<u16> = vec![0; n];
        let mut uv: Vec<u16> = vec![0; plane];
        let limit0 = ctx.budget.remaining();
        // reserve for the last primal heuristic
        let reserve = (limit0 / 5).min(u64::MAX / 4);
        let per_net_max = (4 * n as u64).max(10_000);

        let mut best: Option<(Arc<score::Score>, Board)> = Some((open.clone(), b.clone()));
        let mut best_dual = f64::NEG_INFINITY;
        let mut last: Option<(Vec<Sol>, Vec<usize>)> = None;
        let mut sc_seq = Scratch::new(n);
        let try_primal = |sols: &[Sol], dead: &[Vec<bool>], conf: &[usize], prices: &Prices, sc: &mut Scratch, best: &mut Option<(Arc<score::Score>, Board)>, it: usize| -> Option<Legal> {
            let rem = ctx.budget.remaining();
            if rem == 0 {
                return None;
            }
            let cap = (rem / (4 * nn as u64 + 1)).clamp(1, per_net_max);
            let leg = run.primal(sols, dead, conf, &order_rank, prices, sc, ctx, cap);
            if leg.routes.is_empty() {
                return Some(leg);
            }
            let ed = general::Edits { engine: self.name.clone(), rip_mode: "none".into(), routes: leg.routes.clone(), no_merge: true, ..Default::default() };
            let out = b.apply(&ed);
            ctx.budget.spend(out.model().tracks.len() as u64 + 1);
            let s = score::fast(&out, ctx);
            ctx.event(&self.name, "primal", serde_json::json!({"iter": it, "nets": leg.routes.len(), "complete": leg.complete, "base": leg.base, "unrouted": s.unrouted}));
            if best.as_ref().map(|(bs, _)| s.cmp(bs) == std::cmp::Ordering::Less).unwrap_or(true) {
                *best = Some((s, out));
            }
            Some(leg)
        };

        let mut dead: Vec<Vec<bool>> = run.nets.iter().map(|n| vec![false; n.comps.len()]).collect();
        let mut it = 0;
        while it < self.max_iters {
            let rem = ctx.budget.remaining();
            if rem <= reserve || ctx.budget.exhausted() {
                break;
            }
            let cap = ((rem - reserve) / (4 * nn as u64)).clamp(1, per_net_max);
            prices.fields(&g, &ft);
            let costs = Costs { p: &prices.p, pv: &prices.pv, via_cost: self.via_cost, wall_t: None, wall_v: None };
            let sols: Vec<Sol> = run
                .nets
                .par_iter()
                .zip(dead.par_iter())
                .map(|(net, dd)| {
                    let slot = rayon::current_thread_index().unwrap_or(0) % pool.len();
                    let mut sc = pool[slot].lock().unwrap();
                    route_net(&g, net, dd, &mut sc, &costs, cap)
                })
                .collect();
            let exp: u64 = sols.iter().map(|s| s.exp).sum();
            for (dd, s) in dead.iter_mut().zip(&sols) {
                for &i in &s.dead {
                    dd[i] = true;
                }
            }
            let feetv: Vec<(Vec<u32>, Vec<u32>)> = sols.par_iter().map(|s| footprint(&g, &ft, s)).collect();
            // usage in net order
            let mut tt: Vec<u32> = vec![];
            let mut tv: Vec<u32> = vec![];
            for (t, v) in &feetv {
                for &r in t {
                    if ut[r as usize] == 0 {
                        tt.push(r);
                    }
                    ut[r as usize] = ut[r as usize].saturating_add(1);
                }
                for &r in v {
                    if uv[r as usize] == 0 {
                        tv.push(r);
                    }
                    uv[r as usize] = uv[r as usize].saturating_add(1);
                }
            }
            let conf: Vec<usize> = feetv.iter().map(|(t, v)| t.iter().filter(|&&r| ut[r as usize] > 1).count() + v.iter().filter(|&&r| uv[r as usize] > 1).count()).collect();
            let over: usize = tt.iter().map(|&r| ut[r as usize].saturating_sub(1) as usize).sum::<usize>() + tv.iter().map(|&r| uv[r as usize].saturating_sub(1) as usize).sum::<usize>();
            let dual = sols.iter().map(|s| s.base + s.price).sum::<f64>() - prices.total();
            best_dual = best_dual.max(dual);
            let t = self.t0 / ((1 + it) as f64).sqrt();
            prices.step(&ut, &uv, &tt, &tv, t);
            for &r in &tt {
                ut[r as usize] = 0;
            }
            for &r in &tv {
                uv[r as usize] = 0;
            }
            ctx.event(&self.name, "iter", serde_json::json!({"iter": it, "overuse": over, "dual": dual, "expansions": exp, "active": prices.act.len(), "nets": nn, "cells": n, "cap": cap, "capped": sols.iter().filter(|s| s.exp >= cap).count(), "joined": sols.iter().filter(|s| s.joined).count(), "dead": dead.iter().map(|d| d.iter().filter(|&&x| x).count()).sum::<usize>(), "comps": run.nets.iter().map(|n| n.comps.len()).sum::<usize>()}));
            let ok = ctx.budget.spend(exp.max(1));
            it += 1;
            let do_primal = over == 0 || it % self.primal_every.max(1) == 0;
            let mut stop = !ok;
            if do_primal && ok {
                if let Some(leg) = try_primal(&sols, &dead, &conf, &prices, &mut sc_seq, &mut best, it) {
                    let all = leg.complete == nn;
                    let gap = (leg.base - best_dual) / best_dual.abs().max(1.0);
                    ctx.event(&self.name, "gap", serde_json::json!({"iter": it, "gap": gap, "all": all}));
                    if all && (over == 0 || gap <= self.gap) {
                        stop = true;
                    }
                }
                last = None;
            } else {
                last = Some((sols, conf));
            }
            if stop {
                break;
            }
        }
        if let Some((sols, conf)) = last {
            try_primal(&sols, &dead, &conf, &prices, &mut sc_seq, &mut best, it);
        } else if it == 0 {
            // no Lagrangian iteration ran: one primal pass from nothing (walls-aware greedy)
            let empty = vec![Sol::default(); nn];
            try_primal(&empty, &dead, &vec![0; nn], &prices, &mut sc_seq, &mut best, 0);
        }
        Ok(best.map(|(_, bb)| bb).unwrap_or_else(|| b.clone()))
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::zoo::{fixtures, Budget};

    fn run_on(m: crate::model::Model, units: u64, threads: usize) -> (Board, Board, u64) {
        let b = Board::new(m);
        let pool = rayon::ThreadPoolBuilder::new().num_threads(threads).build().unwrap();
        pool.install(|| {
            let ctx = Ctx::new(crate::config::Config::default(), 3, Budget::new(units, None));
            let out = Lagrangian::default().run(&b, &ctx).unwrap();
            (b.clone(), out, ctx.budget.used())
        })
    }

    #[test]
    fn routes_the_crossing_fixture_legally() {
        let (b, out, used) = run_on(fixtures::crossing(), 20_000_000, 2);
        let ctx = Ctx::plain(0);
        let (s0, s1) = (score::fast(&b, &ctx), score::fast(&out, &ctx));
        assert!(s1.unrouted < s0.unrouted, "{} -> {}", s0.unrouted, s1.unrouted);
        assert!(used <= 21_000_000);
    }

    #[test]
    fn same_result_on_one_and_four_threads() {
        let (_, a, ua) = run_on(fixtures::crossing_n(10, 1.5), 3_000_000, 1);
        let (_, c, uc) = run_on(fixtures::crossing_n(10, 1.5), 3_000_000, 4);
        assert_eq!(a.hash(), c.hash());
        assert_eq!(ua, uc);
    }

    #[test]
    fn subgradient_step_is_projected() {
        let mut p = Prices::new(4, 4);
        let ut = vec![3u16, 1, 0, 2];
        let uv = vec![0u16; 4];
        p.step(&ut, &uv, &[0, 1, 3], &[], 1.0);
        assert_eq!(p.act, vec![0, 3]);
        assert_eq!(p.lam[0], 2.0);
        let ut0 = vec![0u16; 4];
        p.step(&ut0, &uv, &[], &[], 5.0);
        assert!(p.act.is_empty() && p.lam.iter().all(|&x| x == 0.0));
    }
}
