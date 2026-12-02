//! `multilevel`: coarse-to-fine multilevel routing (in the spirit of MR / mSIGMA multilevel full-chip routers).
//!
//! 1. **Pyramid.** Over the `Grid` IR (level 0 = the router grid), level `s` merges `2^s x 2^s` cells, until the
//!    coarsest level has at most `coarse_side` cells per side. A coarse cell's track capacity per layer is the
//!    number of free fine tracks through it (free fine cells / (`2^s` x the track pitch in cells), at least 1); its
//!    via capacity is the free via cells / (via pitch in cells)^2, at least 1. A coarse cell is passable for a net
//!    when one of its fine cells is free for the net's class, or it holds the net's own copper.
//! 2. **Coarsest level.** Every open net is routed (Steiner-like tree grown one copper component at a time, A*,
//!    8 neighbours + through vias) with negotiated congestion: cost `(1 + hist) * (1 + pres * overflow)`,
//!    present factor growing per iteration, history added on overflowed cells; after the first iteration only
//!    nets on overflowed cells are rerouted (deterministic net order).
//! 3. **Refinement.** At each finer level a net is rerouted only inside the footprint of its coarser path
//!    (each coarse cell dilated by 1, per layer), with the same negotiation at that level; a net that does not
//!    fit is retried in a footprint dilated by 3, then unrestricted.
//! 4. **Finest level.** The real grid with exact masks; congestion is the count of other nets' kernel stamps
//!    (the grid's exclusion kernels, as walls in `greedy-lee`), negotiated a few rounds in the level-1 footprints.
//!    Then a commit pass: nets with conflict-free negotiated paths first, each net's negotiated path is kept as is
//!    when it is wall-free, else re-searched around the committed nets' walls (footprint d = 1, d = 3,
//!    unrestricted); each net is checked exactly (`check_new_copper`) before it is kept.
//!
//! Budget: a share `neg_frac` of the budget goes to the negotiation phases, split over the levels in proportion
//! to their estimated search work (nets x footprint area at that level); the commit pass uses the rest. Departures
//! from the textbook method: capacities are cell based (no edge capacities), coarse levels see one capacity
//! map (the class with the most nets), and the finest level ends with a sequential legal commit instead of
//! negotiating to zero overflow (there is no rip-up of committed nets; `multilevel-then-complete` adds the
//! completion pass).

use std::cmp::Reverse;
use std::collections::BinaryHeap;
use std::sync::Arc;

use crate::geom::merge_collinear;
use crate::obstacles::{
    check_new_copper, Kind as ItemKind, NetRoute, NewVia, Obstacles, Routes, Seg,
};
use crate::route::grid::{Grid, FREE};
use crate::route::{conn, general};
use crate::zoo::budget::Budget;
use crate::zoo::ir::grid::GridParams;
use crate::zoo::ir::obstacles::ObsParams;
use crate::zoo::registry::Registry;
#[cfg_attr(not(feature = "zoo-research"), allow(unused_imports))]
use crate::zoo::stages::complete::Complete;
#[cfg_attr(not(feature = "zoo-research"), allow(unused_imports))]
use crate::zoo::stages::fanout_v2::FanoutV2;
#[cfg_attr(not(feature = "zoo-research"), allow(unused_imports))]
use crate::zoo::stages::tidy::Tidy;
#[cfg_attr(not(feature = "zoo-research"), allow(unused_imports))]
use crate::zoo::{derive, score, Board, Ctx, Kind, Pipeline, Stage};

pub struct Multilevel {
    /// cost of a through via in fine grid steps
    pub via_cost: f64,
    /// coarsen until the coarsest level has at most this many cells per side
    pub coarse_side: usize,
    /// share of the budget for the negotiation phases (the commit pass gets the rest)
    pub neg_frac: f64,
    /// negotiation iteration caps: coarsest level, intermediate levels, finest level
    pub iters: (usize, usize, usize),
}

impl Default for Multilevel {
    fn default() -> Self {
        Multilevel {
            via_cost: 10.0,
            coarse_side: 64,
            neg_frac: 0.6,
            iters: (30, 10, 6),
        }
    }
}

#[cfg_attr(not(feature = "zoo-research"), allow(unused_variables))]
pub fn register(r: &mut Registry) {
    #[cfg(feature = "zoo-research")]
    r.algo(Multilevel::default(), "coarse-to-fine multilevel router: negotiated congestion on a capacity pyramid, refined level by level inside coarse footprints, exact legal commit");
    #[cfg(feature = "zoo-research")]
    let p = Pipeline::new("multilevel-then-complete", Kind::Route)
        .judged(vec![Arc::new(FanoutV2::plain())], 0)
        .then(Multilevel::default(), 3)
        .judged(vec![Arc::new(Complete::default())], 1)
        .judged(vec![Arc::new(FanoutV2::plain())], 0)
        .then(Tidy, 0);
    #[cfg(feature = "zoo-research")]
    r.algo(
        p,
        "fan-out v2 (judged), multilevel, completion pass (judged), fan-out v2 (judged), tidy",
    );
}

const NONE: usize = usize::MAX;
const PRES0: f64 = 0.5;
const PRES_GROWTH: f64 = 1.6;
const HIST: f64 = 0.4;
/// commit rounds at most (a round that joins no more connections than the best one ends them)
const MAX_ROUNDS: usize = 4;

#[derive(Clone, Copy)]
struct Dims {
    nl: usize,
    ny: usize,
    nx: usize,
}

impl Dims {
    fn plane(&self) -> usize {
        self.ny * self.nx
    }
    fn size(&self) -> usize {
        self.nl * self.plane()
    }
    /// the level `sh` steps coarser than this one
    fn coarser(&self, sh: u32) -> Dims {
        let c = |n: usize| (n + (1 << sh) - 1) >> sh;
        Dims {
            nl: self.nl,
            ny: c(self.ny),
            nx: c(self.nx),
        }
    }
}

/// A* scratch of one level.
struct Scratch {
    dist: Vec<f64>,
    prev: Vec<usize>,
    seen: Vec<usize>,
    /// expansions not yet charged (< 1024)
    carry: u64,
    /// target stamps: `tgt[v] - base` is the index of the target component holding v
    tgt: Vec<u32>,
    base: u32,
}

impl Scratch {
    fn new(n: usize) -> Scratch {
        Scratch {
            dist: vec![f64::INFINITY; n],
            prev: vec![NONE; n],
            seen: vec![],
            carry: 0,
            tgt: vec![0; n],
            base: 1,
        }
    }
    fn flush(&mut self, budget: &Budget) {
        budget.spend(self.carry);
        self.carry = 0;
    }
}

enum Found {
    Path(Vec<usize>),
    NoPath,
    /// the expansion limit was reached first
    Limit,
    Out,
}

/// A* from `src` to the cells stamped as targets (`tgt[v] in base..base+nt`) in the bbox `tb` = [y0, y1, x0, x1].
/// `enter(v)` = None (blocked) or (cost per unit step length, additive cost); `via(plane cell)` = None or the
/// through-via cost (a via hop also pays the destination's congestion: `enter - 1` + additive).
fn search(
    d: Dims,
    sc: &mut Scratch,
    src: &[usize],
    nt: u32,
    tb: [i64; 4],
    enter: &dyn Fn(usize) -> Option<(f64, f64)>,
    via: &dyn Fn(usize) -> Option<f64>,
    budget: &Budget,
    limit: u64,
) -> Found {
    if budget.exhausted() {
        return Found::Out;
    }
    let plane = d.plane();
    let heur = |y: i64, x: i64| {
        let hx = (tb[2] - x).max(0).max(x - tb[3]) as f64;
        let hy = (tb[0] - y).max(0).max(y - tb[1]) as f64;
        hx.max(hy) + 0.5 * hx.min(hy)
    };
    let key = |c: f64| (c * 1e6) as u64;
    let base = sc.base;
    let mut heap: BinaryHeap<Reverse<(u64, usize)>> = BinaryHeap::new();
    for &s in src {
        if sc.dist[s] != 0.0 {
            if sc.dist[s].is_infinite() {
                sc.seen.push(s);
            }
            sc.dist[s] = 0.0;
            sc.prev[s] = NONE;
            let p = s % plane;
            heap.push(Reverse((
                key(heur((p / d.nx) as i64, (p % d.nx) as i64)),
                s,
            )));
        }
    }
    let mut found = NONE;
    let mut out = false;
    let mut pops = 0u64;
    let mut lim_hit = false;
    while let Some(Reverse((kk, u))) = heap.pop() {
        let p = u % plane;
        let (y, x, l) = ((p / d.nx) as i64, (p % d.nx) as i64, u / plane);
        let du = sc.dist[u];
        if kk > key(du + heur(y, x)) {
            continue;
        }
        sc.carry += 1;
        pops += 1;
        if pops > limit {
            lim_hit = true;
            break;
        }
        if sc.carry >= 1024 {
            sc.carry -= 1024;
            if !budget.spend(1024) {
                out = true;
                break;
            }
        }
        let t = sc.tgt[u];
        if t >= base && t - base < nt {
            found = u;
            break;
        }
        let relax = |v: usize,
                     c: f64,
                     yy: i64,
                     xx: i64,
                     sc: &mut Scratch,
                     heap: &mut BinaryHeap<Reverse<(u64, usize)>>| {
            if c < sc.dist[v] - 1e-12 {
                if sc.dist[v].is_infinite() {
                    sc.seen.push(v);
                }
                sc.dist[v] = c;
                sc.prev[v] = u;
                heap.push(Reverse((key(c + heur(yy, xx)), v)));
            }
        };
        for (dy, dx, len) in [
            (-1i64, 0i64, 1.0),
            (1, 0, 1.0),
            (0, -1, 1.0),
            (0, 1, 1.0),
            (-1, -1, 1.5),
            (-1, 1, 1.5),
            (1, -1, 1.5),
            (1, 1, 1.5),
        ] {
            let (yy, xx) = (y + dy, x + dx);
            if yy < 0 || xx < 0 || yy >= d.ny as i64 || xx >= d.nx as i64 {
                continue;
            }
            let v = l * plane + yy as usize * d.nx + xx as usize;
            if let Some((m, a)) = enter(v) {
                relax(v, du + len * m + a, yy, xx, sc, &mut heap);
            }
        }
        if d.nl > 1 {
            if let Some(vc) = via(p) {
                for l2 in 0..d.nl {
                    if l2 == l {
                        continue;
                    }
                    let v = l2 * plane + p;
                    if let Some((m, a)) = enter(v) {
                        relax(v, du + vc + (m - 1.0).max(0.0) + a, y, x, sc, &mut heap);
                    }
                }
            }
        }
    }
    let res = if found != NONE {
        let mut path = vec![found];
        while sc.prev[*path.last().unwrap()] != NONE {
            path.push(sc.prev[*path.last().unwrap()]);
        }
        path.reverse();
        Found::Path(path)
    } else if out {
        Found::Out
    } else if lim_hit {
        Found::Limit
    } else {
        Found::NoPath
    };
    for &v in &sc.seen {
        sc.dist[v] = f64::INFINITY;
        sc.prev[v] = NONE;
    }
    sc.seen.clear();
    res
}

/// Result of routing one net at one level.
#[derive(Clone, Default)]
struct NetPaths {
    paths: Vec<Vec<usize>>,
    /// every component joined
    complete: bool,
}

impl NetPaths {
    /// unique cells of all paths
    fn cells(&self) -> Vec<usize> {
        let mut c: Vec<usize> = self.paths.iter().flatten().cloned().collect();
        c.sort_unstable();
        c.dedup();
        c
    }
    /// unique cells that are not the net's own copper (`mask[f] != ni`): what other nets must keep clear of (a
    /// track centre inside the net's own pad adds no new exclusion)
    fn free_cells(&self, mask: &[i32], ni: i32) -> Vec<usize> {
        self.cells()
            .into_iter()
            .filter(|&f| mask[f] != ni)
            .collect()
    }
    /// unique plane cells of the layer changes
    fn vias(&self, plane: usize) -> Vec<usize> {
        let mut v: Vec<usize> = self
            .paths
            .iter()
            .flat_map(|p| {
                p.windows(2)
                    .filter(|w| w[0] / plane != w[1] / plane)
                    .map(|w| w[1] % plane)
            })
            .collect();
        v.sort_unstable();
        v.dedup();
        v
    }
}

/// Search from `src` to any of the components `rest`; returns the result and the index of the component reached.
#[allow(clippy::too_many_arguments)]
fn search_to(
    d: Dims,
    sc: &mut Scratch,
    src: &[usize],
    rest: &[&Vec<usize>],
    enter: &dyn Fn(usize) -> Option<(f64, f64)>,
    via: &dyn Fn(usize) -> Option<f64>,
    budget: &Budget,
    limit: u64,
) -> (Found, usize) {
    let plane = d.plane();
    if sc.base > u32::MAX / 2 {
        sc.tgt.iter_mut().for_each(|t| *t = 0);
        sc.base = 1;
    }
    let base = sc.base;
    let mut tb = [i64::MAX, i64::MIN, i64::MAX, i64::MIN];
    for (j, c) in rest.iter().enumerate() {
        for &f in c.iter() {
            sc.tgt[f] = base + j as u32;
            let p = f % plane;
            let (y, x) = ((p / d.nx) as i64, (p % d.nx) as i64);
            tb = [tb[0].min(y), tb[1].max(y), tb[2].min(x), tb[3].max(x)];
        }
    }
    let r = search(d, sc, src, rest.len() as u32, tb, enter, via, budget, limit);
    sc.base = base + rest.len() as u32 + 1;
    let j = match &r {
        Found::Path(p) => (sc.tgt[*p.last().unwrap()] - base) as usize,
        _ => NONE,
    };
    (r, j)
}

/// Grow a tree from `comps[0]`, joining the nearest other component each time. `out` = the budget ran out.
/// A component no search reaches starts a new tree from the next one (joining the others among themselves still
/// lowers the unrouted count). `limit`: expansions per search (a flood towards an unreachable pad stops there).
fn route_tree(
    d: Dims,
    sc: &mut Scratch,
    comps: &[Vec<usize>],
    enter: &dyn Fn(usize) -> Option<(f64, f64)>,
    via: &dyn Fn(usize) -> Option<f64>,
    budget: &Budget,
    limit: u64,
) -> (NetPaths, bool) {
    let mut np = NetPaths::default();
    if comps.len() < 2 {
        np.complete = true;
        return (np, false);
    }
    let mut tree: Vec<usize> = comps[0].clone();
    let mut rest: Vec<&Vec<usize>> = comps[1..].iter().collect();
    let mut complete = true;
    while !rest.is_empty() {
        let (r, j) = search_to(d, sc, &tree, &rest, enter, via, budget, limit);
        match r {
            Found::Path(path) => {
                tree.extend(path.iter().cloned());
                tree.extend(rest.remove(j).iter().cloned());
                np.paths.push(path);
            }
            Found::NoPath | Found::Limit => {
                complete = false;
                tree = rest.remove(0).clone();
            }
            Found::Out => return (np, true),
        }
    }
    np.complete = complete;
    (np, false)
}

/// Expansion cap of an unrestricted search for a net whose terminals span `hp` cells (half perimeter) at a level
/// with `nl` layers: a few times its bounding box area.
fn flood_cap(hp: f64, nl: usize) -> u64 {
    let side = 2.0 * hp + 16.0;
    (2.0 * nl as f64 * side * side) as u64
}

/// Stamp `ep` on the cells of level `fd` under the coarse cells `cc` of level `cd` (one level coarser), each
/// dilated by `dil` coarse cells in its plane.
fn footprint(allow: &mut [u32], ep: u32, cc: &[usize], cd: Dims, fd: Dims, dil: i64) {
    let (cp, fp) = (cd.plane(), fd.plane());
    for &c in cc {
        let (l, p) = (c / cp, c % cp);
        let (cy, cx) = ((p / cd.nx) as i64, (p % cd.nx) as i64);
        for yy in (cy - dil).max(0)..=(cy + dil).min(cd.ny as i64 - 1) {
            for xx in (cx - dil).max(0)..=(cx + dil).min(cd.nx as i64 - 1) {
                for fy in (2 * yy as usize)..(2 * yy as usize + 2).min(fd.ny) {
                    for fx in (2 * xx as usize)..(2 * xx as usize + 2).min(fd.nx) {
                        allow[l * fp + fy * fd.nx + fx] = ep;
                    }
                }
            }
        }
    }
}

/// One net to route: fine copper components (cells usable by the net on the bare grid).
struct NetT {
    name: String,
    k: usize,
    ni: i32,
    comps: Vec<Vec<usize>>,
    /// half perimeter of the terminals' bbox in fine cells (work estimate)
    hp: f64,
}

/// A coarse level of the pyramid.
struct Level {
    sh: u32,
    d: Dims,
    /// free fine cells (per class) under each coarse cell / plane cell
    cnt: Vec<Vec<u32>>,
    vcnt: Vec<Vec<u32>>,
    cap: Vec<f32>,
    vcap: Vec<f32>,
}

fn build_level(
    g: &Grid,
    fd: Dims,
    sh: u32,
    main_k: usize,
    tpc: f64,
    vpc: f64,
    budget: &Budget,
) -> Level {
    let d = fd.coarser(sh);
    let (fp, cp) = (fd.plane(), d.plane());
    let nk = g.mask.len();
    let mut cnt = vec![vec![0u32; d.size()]; nk];
    let mut vcnt = vec![vec![0u32; cp]; nk];
    for k in 0..nk {
        for l in 0..fd.nl {
            for y in 0..fd.ny {
                let row = l * fp + y * fd.nx;
                let crow = l * cp + (y >> sh) * d.nx;
                for x in 0..fd.nx {
                    if g.mask[k][row + x] == FREE {
                        cnt[k][crow + (x >> sh)] += 1;
                    }
                }
            }
        }
        for y in 0..fd.ny {
            for x in 0..fd.nx {
                if g.vmask[k][y * fd.nx + x] == FREE {
                    vcnt[k][(y >> sh) * d.nx + (x >> sh)] += 1;
                }
            }
        }
        budget.spend((fd.size() as u64 >> 6).max(1));
    }
    let s = (1u64 << sh) as f64;
    let cap = cnt[main_k]
        .iter()
        .map(|&c| (c as f64 / (s * tpc)).round().max(1.0) as f32)
        .collect();
    let vcap = vcnt[main_k]
        .iter()
        .map(|&c| (c as f64 / (vpc * vpc)).round().max(1.0) as f32)
        .collect();
    Level {
        sh,
        d,
        cnt,
        vcnt,
        cap,
        vcap,
    }
}

/// Map fine cells to level `sh` cells (sorted, unique).
fn coarse_cells(cells: &[usize], fd: Dims, sh: u32) -> Vec<usize> {
    let cd = fd.coarser(sh);
    let (fp, cp) = (fd.plane(), cd.plane());
    let mut v: Vec<usize> = cells
        .iter()
        .map(|&f| {
            let (l, p) = (f / fp, f % fp);
            l * cp + ((p / fd.nx) >> sh) * cd.nx + ((p % fd.nx) >> sh)
        })
        .collect();
    v.sort_unstable();
    v.dedup();
    v
}

/// Negotiated congestion at a coarse level. `prev`: the paths of the level one coarser (footprints) and its dims.
#[allow(clippy::too_many_arguments)]
fn negotiate_coarse(
    lv: &Level,
    fd: Dims,
    nets: &[NetT],
    order: &[usize],
    prev: Option<(&[NetPaths], Dims)>,
    max_it: usize,
    via_cost: f64,
    budget: &Budget,
) -> (Vec<NetPaths>, usize, usize) {
    let d = lv.d;
    let (n, cp) = (nets.len(), d.plane());
    let mut sc = Scratch::new(d.size());
    let mut occ = vec![0f32; d.size()];
    let mut vocc = vec![0f32; cp];
    let mut hist = vec![0f32; d.size()];
    let mut vhist = vec![0f32; cp];
    let mut own = vec![0u32; d.size()];
    let mut own2 = vec![0u32; cp];
    let mut allow = vec![0u32; d.size()];
    let mut ep = 0u32;
    let comps: Vec<Vec<Vec<usize>>> = nets
        .iter()
        .map(|t| t.comps.iter().map(|c| coarse_cells(c, fd, lv.sh)).collect())
        .collect();
    let terms: Vec<Vec<usize>> = comps
        .iter()
        .map(|cs| {
            let mut v: Vec<usize> = cs.iter().flatten().cloned().collect();
            v.sort_unstable();
            v.dedup();
            v
        })
        .collect();
    let vc = (via_cost / (1u64 << lv.sh) as f64).max(1.0);
    let mut paths = vec![NetPaths::default(); n];
    let mut dirty = vec![true; n];
    let mut pres = PRES0;
    let mut overflow = 0;
    let mut its = 0usize;
    'outer: for _it in 0..max_it {
        for &i in order {
            if !dirty[i] {
                continue;
            }
            let t = &nets[i];
            let (oc, ov) = (paths[i].cells(), paths[i].vias(cp));
            oc.iter().for_each(|&c| occ[c] -= 1.0);
            ov.iter().for_each(|&c| vocc[c] -= 1.0);
            ep += 1;
            for c in comps[i].iter().flatten() {
                own[*c] = ep;
                own2[c % cp] = ep;
            }
            let pp =
                prev.and_then(|(pv, pd)| (!pv[i].paths.is_empty()).then(|| (pv[i].cells(), pd)));
            let atts: Vec<Option<i64>> = if pp.is_some() {
                vec![Some(1), Some(3), None]
            } else {
                vec![None]
            };
            let mut best: Option<NetPaths> = None;
            for a in atts {
                let fe = a.map(|dil| {
                    ep += 1;
                    let (cc, pd) = pp.as_ref().unwrap();
                    footprint(&mut allow, ep, cc, *pd, d, dil);
                    for c in comps[i].iter().flatten() {
                        allow[*c] = ep;
                    }
                    ep
                });
                let (k, oe) = (t.k, own[comps[i][0][0]]);
                let (cnt, vcnt, own_r, own2_r, allow_r, occ_r, hist_r, vocc_r, vhist_r) = (
                    &lv.cnt[k],
                    &lv.vcnt[k],
                    &own,
                    &own2,
                    &allow,
                    &occ,
                    &hist,
                    &vocc,
                    &vhist,
                );
                let enter = |v: usize| -> Option<(f64, f64)> {
                    if let Some(e) = fe {
                        if allow_r[v] != e {
                            return None;
                        }
                    }
                    if cnt[v] == 0 && own_r[v] != oe {
                        return None;
                    }
                    let over = (occ_r[v] + 1.0 - lv.cap[v]).max(0.0) as f64;
                    Some(((1.0 + hist_r[v] as f64) * (1.0 + pres * over), 0.0))
                };
                let via = |c: usize| -> Option<f64> {
                    if vcnt[c] == 0 && own2_r[c] != oe {
                        return None;
                    }
                    let over = (vocc_r[c] + 1.0 - lv.vcap[c]).max(0.0) as f64;
                    Some(vc * (1.0 + vhist_r[c] as f64) * (1.0 + pres * over))
                };
                let lim = if a.is_none() {
                    flood_cap(t.hp / (1u64 << lv.sh) as f64, d.nl)
                } else {
                    u64::MAX
                };
                let (np, out) = route_tree(d, &mut sc, &comps[i], &enter, &via, budget, lim);
                if out {
                    // keep the previous result of this net and stop negotiating at this level
                    oc.iter().for_each(|&c| occ[c] += 1.0);
                    ov.iter().for_each(|&c| vocc[c] += 1.0);
                    break 'outer;
                }
                let better = best
                    .as_ref()
                    .map(|b| np.paths.len() > b.paths.len())
                    .unwrap_or(true);
                let done = np.complete;
                if better {
                    best = Some(np);
                }
                if done {
                    break;
                }
            }
            paths[i] = best.unwrap_or_default();
            paths[i].cells().iter().for_each(|&c| occ[c] += 1.0);
            paths[i].vias(cp).iter().for_each(|&c| vocc[c] += 1.0);
        }
        // overflow, history, dirty nets
        overflow = 0;
        for v in 0..d.size() {
            let o = occ[v] - lv.cap[v];
            if o > 0.0 {
                hist[v] += (HIST * o as f64) as f32;
                overflow += 1;
            }
        }
        for c in 0..cp {
            let o = vocc[c] - lv.vcap[c];
            if o > 0.0 {
                vhist[c] += (HIST * o as f64) as f32;
                overflow += 1;
            }
        }
        budget.spend((d.size() as u64 >> 4).max(1));
        for i in 0..n {
            // overflow on the net's own terminal cells is not the net's to fix (pads of several nets in one cell)
            let term = &terms[i];
            dirty[i] = paths[i]
                .cells()
                .iter()
                .any(|&c| occ[c] > lv.cap[c] && term.binary_search(&c).is_err())
                || paths[i].vias(cp).iter().any(|&c| vocc[c] > lv.vcap[c]);
        }
        its += 1;
        if !dirty.iter().any(|&x| x) {
            break;
        }
        pres *= PRES_GROWTH;
    }
    sc.flush(budget);
    (paths, overflow, its)
}

type Kern = (Vec<(i64, i64)>, Vec<(i64, i64)>, Vec<(i64, i64)>);

/// Add `sign` to the exclusion counts of a net's cells (tracks: same layer; vias: all layers) as `greedy-lee`'s walls.
fn stamp(
    d: Dims,
    pt: &mut [i32],
    pv: &mut [i32],
    cells: &[usize],
    vias: &[usize],
    ker: &Kern,
    sign: i32,
) {
    let (nx, ny, plane) = (d.nx as i64, d.ny as i64, d.plane());
    let (kt, kvt, kvv) = ker;
    let inb = |y: i64, x: i64| y >= 0 && x >= 0 && y < ny && x < nx;
    for &f in cells {
        let (l, p) = (f / plane, f % plane);
        let (y, x) = ((p / d.nx) as i64, (p % d.nx) as i64);
        for &(dy, dx) in kt {
            if inb(y + dy, x + dx) {
                pt[l * plane + ((y + dy) * nx + x + dx) as usize] += sign;
            }
        }
        for &(dy, dx) in kvt {
            if inb(y + dy, x + dx) {
                pv[((y + dy) * nx + x + dx) as usize] += sign;
            }
        }
    }
    for &c in vias {
        let (y, x) = ((c / d.nx) as i64, (c % d.nx) as i64);
        for &(dy, dx) in kvt {
            if inb(y + dy, x + dx) {
                for l in 0..d.nl {
                    pt[l * plane + ((y + dy) * nx + x + dx) as usize] += sign;
                }
            }
        }
        for &(dy, dx) in kvv {
            if inb(y + dy, x + dx) {
                pv[((y + dy) * nx + x + dx) as usize] += sign;
            }
        }
    }
}

/// Segments and vias of a net's cell paths (copy of `greedy-lee`'s `realise`).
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
                    segs.push(Seg {
                        layer: g.layers[l].clone(),
                        a: s[0],
                        b: s[1],
                        w,
                    });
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
                    vias.push(NewVia {
                        xy,
                        d,
                        drill: dr,
                        layers: None,
                    });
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
    NetRoute {
        segs: general::split_at_junctions(&segs),
        vias,
    }
}

/// Budget for one phase: `share` of what is left of the negotiation pool `pool` (u128: no overflow on an unlimited budget).
fn phase_budget(ctx: &Ctx, pool_left: u128, w: f64, w_left: f64) -> Arc<Budget> {
    let units = if w_left <= 0.0 {
        0
    } else {
        ((pool_left as f64) * (w / w_left)).min(u64::MAX as f64) as u64
    };
    ctx.budget.sub(units)
}

impl Stage for Multilevel {
    fn name(&self) -> &str {
        "multilevel"
    }
    fn kind(&self) -> Kind {
        Kind::Route
    }

    fn run(&self, b: &Board, ctx: &Ctx) -> anyhow::Result<Board> {
        let m = b.model();
        let rules = ctx.rules(b);
        let open = score::fast(b, ctx);
        let names: Vec<String> = derive::signal_nets(m)
            .into_iter()
            .filter(|n| open.per_net.contains_key(n))
            .collect();
        if names.is_empty() {
            return Ok(b.clone());
        }
        let layers = derive::routing_layers(m);
        if layers.is_empty() {
            return Ok(b.clone());
        }
        let obs = ctx.ir::<Obstacles>(b, &ObsParams::default());
        let g = ctx.ir::<Grid>(
            b,
            &GridParams {
                nets: names.clone(),
                layers,
                pitch: None,
                obs: ObsParams::default(),
            },
        );
        let ker = g.kernels(&rules);
        let fd = Dims {
            nl: g.l,
            ny: g.ny,
            nx: g.nx,
        };
        let plane = fd.plane();
        if fd.size() == 0 {
            return Ok(b.clone());
        }
        // nets with >= 2 components of usable copper, in the seeded order
        let mut nets: Vec<NetT> = vec![];
        let size = fd.size();
        let mut sc = Scratch::new(size);
        let mut isolated = 0usize;
        for n in general::net_order(m, &names, ctx.seed) {
            let (k, ni) = (g.cls_of[&n], g.ni[&n]);
            let items: Vec<&crate::obstacles::Item> =
                obs.items.iter().filter(|it| it.net == n).collect();
            let mut comps: Vec<Vec<usize>> = vec![];
            for comp in conn::components(&items) {
                let mut cs: Vec<usize> = vec![];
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
                cs.sort_unstable();
                cs.dedup();
                if !cs.is_empty() {
                    comps.push(cs);
                }
            }
            if comps.len() < 2 {
                continue;
            }
            // drop components that cannot reach any other one on the bare grid (a pad walled in by fixed copper):
            // every later search towards them would flood the board in vain
            {
                let (mask, vmask) = (&g.mask[k], &g.vmask[k]);
                let enter = |v: usize| -> Option<(f64, f64)> {
                    let mv = mask[v];
                    (mv == FREE || mv == ni).then_some((1.0, 0.0))
                };
                let via = |c: usize| -> Option<f64> {
                    let mv = vmask[c];
                    (mv == FREE || mv == ni).then_some(self.via_cost)
                };
                let mut keep = vec![true; comps.len()];
                for j in 0..comps.len() {
                    let rest: Vec<&Vec<usize>> = (0..comps.len())
                        .filter(|&o| o != j && keep[o])
                        .map(|o| &comps[o])
                        .collect();
                    if rest.is_empty() {
                        break;
                    }
                    let lim = 4096 + 16 * comps[j].len() as u64;
                    if let (Found::NoPath, _) = search_to(
                        fd,
                        &mut sc,
                        &comps[j],
                        &rest,
                        &enter,
                        &via,
                        &ctx.budget,
                        lim,
                    ) {
                        keep[j] = false;
                    }
                }
                let before = comps.len();
                comps = comps
                    .into_iter()
                    .zip(keep)
                    .filter(|(_, k)| *k)
                    .map(|(c, _)| c)
                    .collect();
                isolated += before - comps.len();
            }
            if comps.len() < 2 {
                continue;
            }
            let (mut y0, mut y1, mut x0, mut x1) = (usize::MAX, 0, usize::MAX, 0);
            for &f in comps.iter().flatten() {
                let p = f % plane;
                let (y, x) = (p / fd.nx, p % fd.nx);
                (y0, y1, x0, x1) = (y0.min(y), y1.max(y), x0.min(x), x1.max(x));
            }
            nets.push(NetT {
                name: n,
                k,
                ni,
                comps,
                hp: ((y1 - y0) + (x1 - x0)) as f64 + 1.0,
            });
        }
        if nets.is_empty() {
            return Ok(b.clone());
        }
        let n = nets.len();
        let order: Vec<usize> = (0..n).collect();
        // pyramid depth and the capacity units
        let mut top = 0u32;
        while top < 10 && (fd.ny.max(fd.nx) >> top) > self.coarse_side.max(2) {
            top += 1;
        }
        let mut per_k = vec![0usize; g.mask.len()];
        nets.iter().for_each(|t| per_k[t.k] += 1);
        let main_k = (0..per_k.len())
            .max_by_key(|&k| (per_k[k], Reverse(k)))
            .unwrap_or(0);
        let radius = |kv: &Vec<(i64, i64)>| {
            kv.iter().map(|&(_, dx)| dx.abs()).max().unwrap_or(0) as f64 + 1.0
        };
        let (tpc, vpc) = (radius(&ker.0), radius(&ker.2));
        // work estimate per level (coarsest: nets x area searched; refined: nets x footprint area) -> budget shares
        let work = |sh: u32| -> f64 {
            let s = (1u64 << sh) as f64;
            let cd = fd.coarser(sh);
            nets.iter()
                .map(|t| {
                    let hp = (t.hp / s).max(1.0);
                    let a = if sh == top {
                        (hp * hp).min(cd.plane() as f64)
                    } else {
                        12.0 * hp
                    };
                    fd.nl as f64 * a
                })
                .sum::<f64>()
        };
        let ws: Vec<f64> = (0..=top).map(work).collect();
        let pool = (ctx.budget.remaining() as f64 * self.neg_frac.clamp(0.0, 1.0)) as u128;
        let pool_start = ctx.budget.used() as u128;
        let pool_left = |ctx: &Ctx| pool.saturating_sub(ctx.budget.used() as u128 - pool_start);
        let mut w_left: f64 = ws.iter().sum();

        // coarse levels, coarsest first
        let mut prev: Option<(Vec<NetPaths>, Dims)> = None;
        for sh in (1..=top).rev() {
            let bud = phase_budget(ctx, pool_left(ctx), ws[sh as usize], w_left);
            w_left -= ws[sh as usize];
            if bud.exhausted() {
                prev = None;
                continue;
            }
            let lv = build_level(&g, fd, sh, main_k, tpc, vpc, &bud);
            let it = if sh == top {
                self.iters.0
            } else {
                self.iters.1
            };
            let (paths, over, its) = negotiate_coarse(
                &lv,
                fd,
                &nets,
                &order,
                prev.as_ref().map(|(p, d)| (&p[..], *d)),
                it,
                self.via_cost,
                &bud,
            );
            ctx.event(self.name(), "level", serde_json::json!({"shift": sh, "nx": lv.d.nx, "ny": lv.d.ny, "overflow": over, "iters": its, "complete": paths.iter().filter(|p| p.complete).count(), "nets": n, "used": bud.used()}));
            prev = Some((paths, lv.d));
        }

        // finest level: negotiation inside the level-1 footprints
        let mut allow = vec![0u32; size];
        let mut ep = 0u32;
        let mut hist = vec![0f32; size];
        let mut pt = vec![0i32; size];
        let mut pv = vec![0i32; plane];
        let mut fine = vec![NetPaths::default(); n];
        let mut conflict = vec![true; n];
        let prev_cells: Vec<Option<Vec<usize>>> = (0..n)
            .map(|i| {
                prev.as_ref()
                    .and_then(|(p, _)| (!p[i].paths.is_empty()).then(|| p[i].cells()))
            })
            .collect();
        let pdims = prev.as_ref().map(|(_, d)| *d);
        {
            let bud = phase_budget(ctx, pool_left(ctx), ws[0], w_left);
            let mut pres = PRES0;
            let mut fits = 0usize;
            'outer: for _it in 0..self.iters.2 {
                if bud.exhausted() {
                    break;
                }
                for &i in &order {
                    if !conflict[i] {
                        continue;
                    }
                    let t = &nets[i];
                    let (oc, ov) = (fine[i].free_cells(&g.mask[t.k], t.ni), fine[i].vias(plane));
                    stamp(fd, &mut pt, &mut pv, &oc, &ov, &ker, -1);
                    let atts: Vec<Option<i64>> = if prev_cells[i].is_some() {
                        vec![Some(1), Some(3), None]
                    } else {
                        vec![None]
                    };
                    let mut best: Option<NetPaths> = None;
                    let mut out = false;
                    for a in atts {
                        let fe = a.map(|dil| {
                            ep += 1;
                            footprint(
                                &mut allow,
                                ep,
                                prev_cells[i].as_ref().unwrap(),
                                pdims.unwrap(),
                                fd,
                                dil,
                            );
                            for &c in t.comps.iter().flatten() {
                                allow[c] = ep;
                            }
                            ep
                        });
                        let (mask, vmask, ni, allow_r, hist_r, pt_r, pv_r) =
                            (&g.mask[t.k], &g.vmask[t.k], t.ni, &allow, &hist, &pt, &pv);
                        let enter = |v: usize| -> Option<(f64, f64)> {
                            let mv = mask[v];
                            if (mv != FREE && mv != ni)
                                || fe.map(|e| allow_r[v] != e).unwrap_or(false)
                            {
                                return None;
                            }
                            Some((
                                1.0 + hist_r[v] as f64,
                                if mv == ni { 0.0 } else { pres * pt_r[v] as f64 },
                            ))
                        };
                        let via = |c: usize| -> Option<f64> {
                            let mv = vmask[c];
                            if mv != FREE && mv != ni {
                                return None;
                            }
                            Some(self.via_cost + pres * pv_r[c] as f64)
                        };
                        let lim = if a.is_none() {
                            flood_cap(t.hp, fd.nl)
                        } else {
                            u64::MAX
                        };
                        let (np, o) = route_tree(fd, &mut sc, &t.comps, &enter, &via, &bud, lim);
                        if o {
                            out = true;
                            break;
                        }
                        let done = np.complete;
                        if best
                            .as_ref()
                            .map(|b| np.paths.len() > b.paths.len())
                            .unwrap_or(true)
                        {
                            best = Some(np);
                        }
                        if done {
                            break;
                        }
                    }
                    if out {
                        stamp(fd, &mut pt, &mut pv, &oc, &ov, &ker, 1);
                        break 'outer;
                    }
                    fine[i] = best.unwrap_or_default();
                    let (c, v) = (fine[i].free_cells(&g.mask[t.k], t.ni), fine[i].vias(plane));
                    stamp(fd, &mut pt, &mut pv, &c, &v, &ker, 1);
                    bud.spend((c.len() as u64 / 8).max(1));
                }
                // conflicts: a net's cells inside another net's exclusion
                let mut any = false;
                for i in 0..n {
                    let (c, v) = (
                        fine[i].free_cells(&g.mask[nets[i].k], nets[i].ni),
                        fine[i].vias(plane),
                    );
                    stamp(fd, &mut pt, &mut pv, &c, &v, &ker, -1);
                    let bad_t: Vec<usize> = c.iter().cloned().filter(|&f| pt[f] > 0).collect();
                    let bad_v = v.iter().any(|&p| pv[p] > 0);
                    stamp(fd, &mut pt, &mut pv, &c, &v, &ker, 1);
                    bud.spend((c.len() as u64 / 4).max(1));
                    conflict[i] = !bad_t.is_empty() || bad_v;
                    for &f in &bad_t {
                        hist[f] += HIST as f32;
                    }
                    for &p in &v {
                        if pv[p] > 1 {
                            for l in 0..fd.nl {
                                hist[l * plane + p] += (HIST * 0.5) as f32;
                            }
                        }
                    }
                    any |= conflict[i];
                }
                fits += 1;
                if !any {
                    break;
                }
                pres *= PRES_GROWTH * 1.25;
            }
            sc.flush(&bud);
            ctx.event(self.name(), "level", serde_json::json!({"shift": 0, "nx": fd.nx, "ny": fd.ny, "conflicted": conflict.iter().filter(|&&c| c).count(), "iters": fits, "nets": n, "used": bud.used()}));
        }
        drop(pt);
        drop(pv);

        // commit rounds: round 0 takes conflict-free nets first, then the rest; a later round takes the nets the
        // best round left incomplete first. Exact check per net; the round joining most connections is kept.
        let mut commit_order: Vec<usize> = order
            .iter()
            .cloned()
            .filter(|&i| !conflict[i])
            .chain(order.iter().cloned().filter(|&i| conflict[i]))
            .collect();
        let mut best: Option<(usize, Routes, (usize, usize, usize), Vec<usize>)> = None;
        let mut rounds = 0;
        for _round in 0..MAX_ROUNDS {
            if ctx.budget.exhausted() {
                break;
            }
            rounds += 1;
            let mut wt = vec![0i32; size];
            let mut wv = vec![0i32; plane];
            let mut kept = Routes::new();
            let mut stats = (0usize, 0usize, 0usize);
            let mut joins = 0usize;
            let mut undone: Vec<usize> = vec![];
            for &i in &commit_order {
                if ctx.budget.exhausted() {
                    undone.push(i);
                    continue;
                }
                let t = &nets[i];
                let (mask, vmask, ni) = (&g.mask[t.k], &g.vmask[t.k], t.ni);
                let comps: Vec<Vec<usize>> = t
                    .comps
                    .iter()
                    .map(|c| {
                        c.iter()
                            .cloned()
                            .filter(|&f| wt[f] == 0 || mask[f] == ni)
                            .collect::<Vec<_>>()
                    })
                    .filter(|c| !c.is_empty())
                    .collect();
                if comps.len() < 2 {
                    undone.push(i);
                    continue;
                }
                let mut cands: Vec<NetPaths> = vec![];
                let fp = &fine[i];
                let clear = !fp.paths.is_empty()
                    && fp.free_cells(mask, ni).iter().all(|&f| wt[f] == 0)
                    && fp.vias(plane).iter().all(|&p| wv[p] == 0)
                    && comps.len() == t.comps.len();
                if clear {
                    cands.push(fp.clone());
                }
                let mut atts: Vec<Option<i64>> = if prev_cells[i].is_some() {
                    vec![Some(1), Some(3), None]
                } else {
                    vec![None]
                };
                let mut ai = 0;
                let mut accepted = false;
                let mut best_partial: Option<NetPaths> = None;
                loop {
                    let cand = if let Some(c) = cands.pop() {
                        c
                    } else if ai < atts.len() {
                        let a = atts[ai];
                        ai += 1;
                        let fe = a.map(|dil| {
                            ep += 1;
                            footprint(
                                &mut allow,
                                ep,
                                prev_cells[i].as_ref().unwrap(),
                                pdims.unwrap(),
                                fd,
                                dil,
                            );
                            for &c in comps.iter().flatten() {
                                allow[c] = ep;
                            }
                            ep
                        });
                        let (allow_r, hist_r, wt_r, wv_r) = (&allow, &hist, &wt, &wv);
                        let enter = |v: usize| -> Option<(f64, f64)> {
                            let mv = mask[v];
                            if (mv != FREE && mv != ni)
                                || (wt_r[v] != 0 && mv != ni)
                                || fe.map(|e| allow_r[v] != e).unwrap_or(false)
                            {
                                return None;
                            }
                            Some((1.0 + hist_r[v] as f64, 0.0))
                        };
                        let via = |c: usize| -> Option<f64> {
                            let mv = vmask[c];
                            if (mv != FREE && mv != ni) || wv_r[c] != 0 {
                                return None;
                            }
                            Some(self.via_cost)
                        };
                        let lim = if a.is_none() {
                            flood_cap(t.hp, fd.nl)
                        } else {
                            u64::MAX
                        };
                        let (np, out) =
                            route_tree(fd, &mut sc, &comps, &enter, &via, &ctx.budget, lim);
                        if out {
                            atts.clear();
                        }
                        if np.paths.is_empty() {
                            continue;
                        }
                        np
                    } else {
                        break;
                    };
                    if !cand.complete {
                        if best_partial
                            .as_ref()
                            .map(|b| cand.paths.len() > b.paths.len())
                            .unwrap_or(true)
                        {
                            best_partial = Some(cand);
                        }
                        continue;
                    }
                    let mut trial = kept.clone();
                    trial.insert(t.name.clone(), realise(&g, t.k, &cand.paths));
                    if check_new_copper(&obs, &trial, &rules).is_empty() {
                        let (c, v) = (cand.free_cells(mask, ni), cand.vias(plane));
                        stamp(fd, &mut wt, &mut wv, &c, &v, &ker, 1);
                        kept = trial;
                        accepted = true;
                        stats.0 += 1;
                        joins += cand.paths.len();
                        break;
                    }
                    ctx.event(self.name(), "rejected", serde_json::json!({"net": t.name}));
                }
                if !accepted {
                    if let Some(cand) = best_partial {
                        let mut trial = kept.clone();
                        trial.insert(t.name.clone(), realise(&g, t.k, &cand.paths));
                        if check_new_copper(&obs, &trial, &rules).is_empty() {
                            let (c, v) = (cand.free_cells(mask, ni), cand.vias(plane));
                            stamp(fd, &mut wt, &mut wv, &c, &v, &ker, 1);
                            kept = trial;
                            stats.1 += 1;
                            joins += cand.paths.len();
                        } else {
                            stats.2 += 1;
                        }
                    } else {
                        stats.2 += 1;
                    }
                    undone.push(i);
                }
            }
            let better = best.as_ref().map(|b| joins > b.0).unwrap_or(true);
            if !better {
                break;
            }
            let no_more = undone.is_empty();
            best = Some((joins, kept, stats, undone));
            if no_more {
                break;
            }
            let und = &best.as_ref().unwrap().3;
            commit_order = und
                .iter()
                .cloned()
                .chain(commit_order.iter().cloned().filter(|i| !und.contains(i)))
                .collect();
        }
        let (_, kept, stats, _) = best.unwrap_or_default();
        sc.flush(&ctx.budget);
        ctx.event(self.name(), "commit", serde_json::json!({"complete": stats.0, "partial": stats.1, "failed": stats.2, "rounds": rounds, "isolated": isolated, "nets": n, "used": ctx.budget.used()}));
        if kept.is_empty() {
            return Ok(b.clone());
        }
        let ed = general::Edits {
            engine: "multilevel".into(),
            rip_mode: "none".into(),
            routes: kept,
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
    fn coarse_capacity_counts_free_tracks() {
        let b = Board::new(fixtures::two_nets());
        let ctx = Ctx::plain(0);
        let m = b.model();
        let g = ctx.ir::<Grid>(
            &b,
            &GridParams {
                nets: vec!["SIG1".into()],
                layers: derive::routing_layers(m),
                pitch: None,
                obs: ObsParams::default(),
            },
        );
        let fd = Dims {
            nl: g.l,
            ny: g.ny,
            nx: g.nx,
        };
        let lv = build_level(&g, fd, 2, 0, 2.0, 4.0, &Budget::unlimited());
        assert_eq!(lv.d.nx, (g.nx + 3) / 4);
        // an open 4x4 block holds 4 / 2 = 2 tracks
        let far = (lv.d.ny * 3 / 4) * lv.d.nx + lv.d.nx / 2;
        assert_eq!(lv.cnt[0][far], 16);
        assert_eq!(lv.cap[far], 2.0);
        assert!(lv.cap.iter().all(|&c| c >= 1.0));
    }

    #[test]
    fn footprint_maps_to_finer_cells() {
        let cd = Dims {
            nl: 1,
            ny: 3,
            nx: 3,
        };
        let fd = Dims {
            nl: 1,
            ny: 5,
            nx: 6,
        };
        let mut allow = vec![0u32; fd.size()];
        footprint(&mut allow, 7, &[4], cd, fd, 0);
        let set: Vec<usize> = (0..fd.size()).filter(|&v| allow[v] == 7).collect();
        assert_eq!(set, vec![2 * 6 + 2, 2 * 6 + 3, 3 * 6 + 2, 3 * 6 + 3]);
        footprint(&mut allow, 8, &[4], cd, fd, 1);
        assert_eq!((0..fd.size()).filter(|&v| allow[v] == 8).count(), 30);
    }

    #[test]
    fn routes_the_crossing_board_legally_and_deterministically() {
        let b = Board::new(fixtures::crossing());
        let before = score::fast(&b, &Ctx::plain(0)).unrouted;
        let run = |s: u64| {
            Multilevel {
                coarse_side: 8,
                ..Default::default()
            }
            .run(&b, &Ctx::plain(s))
            .unwrap()
        };
        let out = run(1);
        assert_eq!(out.hash(), run(1).hash());
        let after = score::fast(&out, &Ctx::plain(0)).unrouted;
        assert!(after < before, "before {before} after {after}");
        assert_eq!(after, 0);
    }

    #[test]
    fn empty_and_routed_boards_are_unchanged() {
        for m in [fixtures::empty_netlist(), fixtures::routed()] {
            let b = Board::new(m);
            let out = Multilevel::default().run(&b, &Ctx::plain(0)).unwrap();
            assert_eq!(out.hash(), b.hash());
        }
    }
}
