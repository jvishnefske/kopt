//! `negotiate-v2`: a negotiated-congestion (PathFinder-style) signal router written for the zoo, with one
//! persistent negotiation state for the whole run, connection-level rip-up, and rip-up of *input* copper as
//! windowed transactions.
//!
//! **Phase A (negotiation, on the input copper).** The signal nets with missing connections (zone nets are left to
//! the wrapper's `zone-connect`) on the `Grid` IR. Each net keeps its copper components (`conn::components`, the
//! order of `Reach`) and a set of *paths*; a path joins one element (component or earlier path) of the net to
//! another, so the net's connectivity is a union-find over components and paths. One `pathfinder::State` holds
//! occupancy, present pressure and history for the whole run (history is never reset). Every iteration:
//!
//! * only *dirty* nets are routed (new nets, nets that lost a path): their open groups are joined one at a time by
//!   A* from the smallest group to every compatible other group (heuristic: octile distance to the nearest target
//!   box). Costs in grid steps: step `(1 + hist) (1 + corridor)`, bend, `pres * pressure`; a through via
//!   `(via_cost + pres * via pressure) (1 + hist)` to any layer (hole-to-hole to the net's own vias is checked).
//!   Searches stay in the net's window (bounding box + margin); a search that fails at the window border is
//!   retried with a larger window, then the whole grid;
//! * **Reach skipping**: two groups are joined only when `Reach` says some free path exists between them; the
//!   other joins are left to phase B instead of flooding the board every iteration;
//! * nets whose windows (dilated by the conflict kernels) are disjoint are routed in parallel (rayon); a batch is
//!   a run of consecutive nets in the order, so the result equals the sequential one whatever the thread count;
//!   the budget of a batch is split evenly before it starts and charged after it;
//! * conflicts (`State::net_conflicts`): history grows on every over-used cell; only the conflicting *paths* are
//!   ripped (connection-level rip-up), the rest of each net stays;
//! * every `legal_every` iterations (and at the end) the state is legalised in place: a path-level conflict graph,
//!   greedy maximum independent set (drop the highest degree first), dangling paths pruned, a completion pass of
//!   the dropped joins with other nets' copper as walls (larger window), then the exact check
//!   (`check_new_copper`, per-pad via limit) drops the offending paths and feeds their cells back as forbidden
//!   cells plus history. The best legal snapshot (missing connections, then vias, then cells) is kept.
//!
//! **Corridors.** The `GlobalGraph` IR gives tile capacities minus the input copper's usage; a tile's scarcity
//! `1 - free / max` (over its four boundaries) scales the step cost by `1 + corr_beta * scarcity`, so long nets go
//! round congested packages.
//!
//! **Phase B (rip input copper, transactions).** For every still missing connection (`window::failed_connections`,
//! nearest first) a window is cropped around it (`window::crop_with`), the cheapest blocking nets are found on the
//! small board (`zoo::rip::blockers`), at most `rip_cap` of them are ripped there, phase A routes the target net
//! then the ripped nets on the small board, and the window is spliced back (`window::try_splice`) only if the
//! small board's score and then the whole board's fast score improve lexicographically and no complete net becomes
//! incomplete.
//!
//! Exactness details that mattered (measured on vesc-bldc4): every path cell carries pressure, including the net's
//! own terminal cells and the cells under pad stubs (a track centred on a pad's edge cell reaches past the pad);
//! the via-track kernel radius is `sqrt(r^2 + 1/2)` cells (a diagonal step passes half a diagonal closer to a via
//! than its end cells; the `Grid::kernels` radius let 30-60 new-vs-new violations per legalisation through); and
//! the exact check runs on the coordinates `Model::apply` will write (`apply::iu` truncates to whole nm, which turns
//! an exact-clearance gap on the grid into a 1 nm violation that the arena's guard drops the whole net for).
//!
//! Departures from the textbook PathFinder: the unit of rip-up is a path (a two-group join), not a net; the
//! present factor grows geometrically but history is never reset; legalisation is periodic and in place (the
//! negotiation continues from a legal state); the whole-grid retry is the last of three window sizes.

use std::cmp::Reverse;
use std::collections::{BTreeMap, BTreeSet, BinaryHeap, HashMap, HashSet};
use std::sync::Arc;

use rayon::prelude::*;

use crate::geom::P;
use crate::obstacles::{check_new_copper, Item, Kind as ItemKind, NetRoute, Obstacles, Reason, Routes, Seg};
use crate::route::general::{self, PadSites};
use crate::route::grid::{Grid, FREE};
use crate::route::pathfinder::{KSel, Kernel, State};
use crate::route::conn;
use crate::zoo::algos::greedy_lee::realise;
use crate::zoo::ir::global_graph::{GlobalGraph, GlobalParams};
use crate::zoo::ir::grid::GridParams;
use crate::zoo::ir::obstacles::ObsParams;
use crate::zoo::ir::reach::Reach;
use crate::zoo::ir::window::{self, CropOpts, Joins};
use crate::zoo::registry::Registry;
use crate::zoo::score::{self, Score};
use crate::zoo::{derive, mix_seed, rip, Board, Ctx, IrCache, Kind, Stage};

/// Settings (defaults: `negotiate-v2`).
#[derive(Clone, Debug)]
pub struct Cfg {
    /// via cost in grid steps
    pub via_cost: f64,
    /// cost of a direction change in grid steps
    pub bend_cost: f64,
    /// present-congestion factor of the first iteration, its growth per iteration and its cap
    pub pres0: f64,
    pub pres_growth: f64,
    pub pres_max: f64,
    /// history added per over-used cell per iteration
    pub hist_fac: f64,
    /// most negotiation iterations of phase A
    pub iters: usize,
    /// stop phase A after this many iterations without a better legal snapshot
    pub stall: usize,
    /// legalise every this many iterations (and at the end)
    pub legal_every: usize,
    /// skip joins that `Reach` says need a rip
    pub reach: bool,
    /// phase B: rip input copper in windowed transactions
    pub rip: bool,
    /// `GlobalGraph` scarcity as a step-cost factor
    pub corridors: bool,
    /// keep the history for the whole run (off: reset it and re-route every net every `round_iters`, as the rounds
    /// of `pathfinder-v1`)
    pub persist: bool,
    pub round_iters: usize,
    pub corr_beta: f64,
    /// step-cost factor near the pads of open zone nets (room for the wrapper's zone-connect); 0 = off
    pub zone_room: f64,
    /// share of the budget for phase A when phase B is on
    pub phase_a_share: f64,
    /// most nets ripped in one transaction
    pub rip_cap: usize,
    /// window margin around a missing connection in phase B, grid steps
    pub margin_steps: f64,
    /// most transactions tried in phase B
    pub max_tx: usize,
}

impl Default for Cfg {
    fn default() -> Self {
        Cfg {
            via_cost: 5.0,
            bend_cost: 0.3,
            pres0: 0.3,
            pres_growth: 1.6,
            pres_max: 1e4,
            hist_fac: 0.4,
            iters: 300,
            stall: 20,
            legal_every: 5,
            reach: true,
            rip: true,
            corridors: true,
            persist: true,
            round_iters: 10,
            corr_beta: 0.5,
            zone_room: 0.0,
            phase_a_share: 0.6,
            rip_cap: 4,
            margin_steps: 20.0,
            max_tx: 400,
        }
    }
}

pub struct NegotiateV2 {
    pub name: String,
    pub cfg: Cfg,
}

impl Default for NegotiateV2 {
    fn default() -> Self {
        NegotiateV2 { name: "negotiate-v2".into(), cfg: Cfg::default() }
    }
}

/// The ablation variants (not registered: add `for a in ablations() { r.algo(a, "ablation") }` to `register` to
/// battle them; the module tests run them on a fixture).
pub fn ablations() -> Vec<NegotiateV2> {
    let d = Cfg::default();
    vec![
        NegotiateV2 { name: "negotiate-v2-noreach".into(), cfg: Cfg { reach: false, ..d.clone() } },
        NegotiateV2 { name: "negotiate-v2-norip".into(), cfg: Cfg { rip: false, ..d.clone() } },
        NegotiateV2 { name: "negotiate-v2-nocorr".into(), cfg: Cfg { corridors: false, ..d.clone() } },
        NegotiateV2 { name: "negotiate-v2-nopersist".into(), cfg: Cfg { persist: false, ..d } },
    ]
}

#[cfg_attr(not(feature = "zoo-research"), allow(unused_variables))]
pub fn register(r: &mut Registry) {
    #[cfg(feature = "zoo-research")]
    r.algo(NegotiateV2::default(), "negotiated congestion, one persistent history, path-level rip-up, Reach skipping, GlobalGraph corridors, parallel disjoint nets; then windowed rip-of-input-copper transactions");
}

// ---------------------------------------------------------------------------------------------------------------
// per-net state

#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Hash)]
enum Elem {
    Comp(u32),
    Path(u32),
}

#[derive(Clone, Debug)]
struct PathRec {
    id: u32,
    /// grid cells, source first
    cells: Vec<usize>,
    from: Option<Elem>,
    to: Option<Elem>,
    /// cells that carry pressure (not the net's own terminal cells), sorted
    tcells: Vec<usize>,
    /// plane cells of its vias, sorted
    vias: Vec<usize>,
}

struct NetSt {
    name: String,
    k: usize,
    ni: i32,
    /// usable terminal cells per component (index as `conn::components` of the net's obstacle items)
    comps: Vec<Vec<usize>>,
    /// reach group per component
    reach: Vec<usize>,
    /// pad centre for terminal cells reached by a stub (pads without a usable cell of their own)
    stub: HashMap<usize, P>,
    paths: Vec<PathRec>,
    next_id: u32,
    forbid: HashSet<usize>,
    forbid_v: HashSet<usize>,
    /// source groups (sorted component lists) that found no path on the static masks
    dead: BTreeSet<Vec<u32>>,
    /// window level: 0 net box + margin, 1 large margin, 2 whole grid
    level: u8,
    /// existing vias of the net (per-pad via limit)
    ex_vias: Vec<P>,
}

struct Grp {
    comps: Vec<u32>,
    cells: Vec<usize>,
    reach: Vec<usize>,
    bb: [i64; 4],
}

/// reach group of a component that `Reach` found stuck (no usable cell of its own; reached by a stub): any
const ANY: usize = usize::MAX;

/// two groups may be joined without a rip: they share a reach group (sorted lists; `ANY` sorts last)
fn reach_ok(a: &[usize], b: &[usize]) -> bool {
    a.last() == Some(&ANY) || b.last() == Some(&ANY) || a.iter().any(|r| b.binary_search(r).is_ok())
}

fn bb_add(bb: &mut [i64; 4], y: i64, x: i64) {
    bb[0] = bb[0].min(y);
    bb[1] = bb[1].max(y);
    bb[2] = bb[2].min(x);
    bb[3] = bb[3].max(x);
}

const BB0: [i64; 4] = [i64::MAX, i64::MIN, i64::MAX, i64::MIN];

impl NetSt {
    fn pos_of(&self) -> HashMap<u32, usize> {
        self.paths.iter().enumerate().map(|(i, p)| (p.id, i)).collect()
    }

    /// Union-find over components (0..nc) and paths (nc..): (root per element index).
    fn dsu(&self) -> Vec<usize> {
        let nc = self.comps.len();
        let pos = self.pos_of();
        let mut d = conn::Dsu::new(nc + self.paths.len());
        let idx = |e: Elem| -> Option<usize> {
            match e {
                Elem::Comp(c) => Some(c as usize),
                Elem::Path(id) => pos.get(&id).map(|&i| nc + i),
            }
        };
        for (i, p) in self.paths.iter().enumerate() {
            for e in [p.from, p.to].into_iter().flatten() {
                if let Some(j) = idx(e) {
                    d.union(nc + i, j);
                }
            }
        }
        (0..nc + self.paths.len()).map(|i| d.find(i)).collect()
    }

    /// missing connections: groups of components - 1
    fn missing(&self) -> usize {
        let r = self.dsu();
        let nc = self.comps.len();
        r[..nc].iter().collect::<BTreeSet<_>>().len().saturating_sub(1)
    }

    fn groups(&self, g: &Grid) -> Vec<Grp> {
        let r = self.dsu();
        let nc = self.comps.len();
        let mut gid: BTreeMap<usize, usize> = BTreeMap::new();
        let mut out: Vec<Grp> = vec![];
        for (e, &root) in r.iter().enumerate() {
            let n = gid.len();
            let gi = *gid.entry(root).or_insert(n);
            if gi == out.len() {
                out.push(Grp { comps: vec![], cells: vec![], reach: vec![], bb: BB0 });
            }
            let gr = &mut out[gi];
            let cells: &[usize] = if e < nc {
                gr.comps.push(e as u32);
                gr.reach.push(self.reach[e]);
                &self.comps[e]
            } else {
                &self.paths[e - nc].cells
            };
            for &f in cells {
                let (_, y, x) = g.unflat(f);
                bb_add(&mut gr.bb, y as i64, x as i64);
            }
            gr.cells.extend_from_slice(cells);
        }
        for gr in out.iter_mut() {
            gr.cells.sort_unstable();
            gr.cells.dedup();
            gr.reach.sort_unstable();
            gr.reach.dedup();
        }
        out
    }

    /// bounding box (y0, y1, x0, x1) of the net's terminal and path cells
    fn bbox(&self, g: &Grid) -> [i64; 4] {
        let mut bb = BB0;
        for f in self.comps.iter().flatten().chain(self.paths.iter().flat_map(|p| p.cells.iter())) {
            let (_, y, x) = g.unflat(*f);
            bb_add(&mut bb, y as i64, x as i64);
        }
        bb
    }

    /// Remove paths that hang on one element only (iteratively); returns the removed ones.
    fn prune(&mut self) -> Vec<PathRec> {
        let mut out = vec![];
        loop {
            let ids: HashSet<u32> = self.paths.iter().map(|p| p.id).collect();
            let present = |e: &Option<Elem>| match e {
                Some(Elem::Comp(_)) => true,
                Some(Elem::Path(id)) => ids.contains(id),
                None => false,
            };
            let mut att: HashMap<u32, usize> = HashMap::new();
            for p in &self.paths {
                for e in [p.from, p.to].into_iter().flatten() {
                    if let Elem::Path(id) = e {
                        *att.entry(id).or_default() += 1;
                    }
                }
            }
            let bad: Vec<usize> = (0..self.paths.len())
                .filter(|&i| {
                    let p = &self.paths[i];
                    present(&p.from) as usize + present(&p.to) as usize + att.get(&p.id).copied().unwrap_or(0) <= 1
                })
                .collect();
            if bad.is_empty() {
                break;
            }
            for &i in bad.iter().rev() {
                out.push(self.paths.remove(i));
            }
            self.unlink(&out.iter().map(|p| p.id).collect());
        }
        out
    }

    /// references to removed paths become dangling
    fn unlink(&mut self, gone: &HashSet<u32>) {
        for p in self.paths.iter_mut() {
            for e in [&mut p.from, &mut p.to] {
                if let Some(Elem::Path(id)) = e {
                    if gone.contains(id) {
                        *e = None;
                    }
                }
            }
        }
    }

    /// Remove the paths with these ids (plus the dangling ones); returns every removed path.
    fn remove(&mut self, ids: &HashSet<u32>) -> Vec<PathRec> {
        let mut out = vec![];
        let mut i = 0;
        while i < self.paths.len() {
            if ids.contains(&self.paths[i].id) {
                out.push(self.paths.remove(i));
            } else {
                i += 1;
            }
        }
        self.unlink(ids);
        out.extend(self.prune());
        out
    }
}

// ---------------------------------------------------------------------------------------------------------------
// search

/// kernel offsets as a lookup table
struct KTab {
    r: i64,
    bits: Vec<bool>,
}

impl KTab {
    fn new(k: &Kernel) -> KTab {
        let r = k.iter().map(|&(a, b)| a.abs().max(b.abs())).max().unwrap_or(0);
        let w = (2 * r + 1) as usize;
        let mut bits = vec![false; w * w];
        for &(dy, dx) in k {
            bits[((dy + r) as usize) * w + (dx + r) as usize] = true;
        }
        KTab { r, bits }
    }
    #[inline]
    fn has(&self, dy: i64, dx: i64) -> bool {
        if dy.abs() > self.r || dx.abs() > self.r || (dy == 0 && dx == 0) {
            return false;
        }
        let w = (2 * self.r + 1) as usize;
        self.bits[((dy + self.r) as usize) * w + (dx + self.r) as usize]
    }
}

/// what every search reads (shared by parallel jobs)
struct Sh<'a> {
    g: &'a Grid,
    st: &'a State,
    corr: &'a [f32],
    pres: f64,
    via_cost: f64,
    bend: f64,
    khh: &'a KTab,
    hh_back: usize,
    reach: bool,
}

const NO: u32 = u32::MAX;
const SQ2: f64 = std::f64::consts::SQRT_2;
const DY: [i64; 8] = [0, 0, 1, -1, 1, 1, -1, -1];
const DX: [i64; 8] = [1, -1, 0, 0, 1, -1, 1, -1];

struct Scratch {
    win: [i64; 4],
    wy: usize,
    wx: usize,
    dist: Vec<f64>,
    prev: Vec<u32>,
    tgt: Vec<u8>,
    vis: Vec<u32>,
    tl: Vec<u32>,
}

impl Scratch {
    fn new(win: [i64; 4], nl: usize) -> Scratch {
        let wy = (win[1] - win[0] + 1).max(1) as usize;
        let wx = (win[3] - win[2] + 1).max(1) as usize;
        let n = nl * wy * wx;
        Scratch { win, wy, wx, dist: vec![f64::INFINITY; n], prev: vec![NO; n], tgt: vec![0; n], vis: vec![], tl: vec![] }
    }
    #[inline]
    fn loc(&self, g: &Grid, f: usize) -> Option<usize> {
        let (l, y, x) = g.unflat(f);
        let (y, x) = (y as i64, x as i64);
        if y < self.win[0] || y > self.win[1] || x < self.win[2] || x > self.win[3] {
            return None;
        }
        Some((l * self.wy + (y - self.win[0]) as usize) * self.wx + (x - self.win[2]) as usize)
    }
    #[inline]
    fn glob(&self, g: &Grid, li: usize) -> usize {
        let x = li % self.wx;
        let t = li / self.wx;
        g.flat(t / self.wy, t % self.wy + self.win[0] as usize, x + self.win[2] as usize)
    }
}

struct SOut {
    path: Option<Vec<usize>>,
    pops: u64,
    touched: bool,
    capped: bool,
}

#[inline]
fn octile_box(b: &[i64; 4], y: i64, x: i64) -> f64 {
    let hy = (b[0] - y).max(0).max(y - b[1]) as f64;
    let hx = (b[2] - x).max(0).max(x - b[3]) as f64;
    hx.max(hy) + (SQ2 - 1.0) * hx.min(hy)
}

#[allow(clippy::too_many_arguments)]
fn search(sh: &Sh, ns: &NetSt, own_v: &[usize], src: &[usize], tgt: &[usize], tboxes: &[[i64; 4]], hard: bool, cap: u64, sc: &mut Scratch) -> SOut {
    let g = sh.g;
    let (nx, ny, nl) = (g.nx, g.ny, g.l);
    let plane = nx * ny;
    let (k, ni) = (ns.k, ns.ni);
    let mask = &g.mask[k];
    let vmask = &g.vmask[k];
    let narrow = &g.breg[k];
    let rvia = &g.vreg[k];
    let st = sh.st;
    let mut out = SOut { path: None, pops: 0, touched: false, capped: false };
    for &f in tgt {
        if let Some(li) = sc.loc(g, f) {
            if sc.tgt[li] == 0 {
                sc.tgt[li] = 1;
                sc.tl.push(li as u32);
            }
        }
    }
    let ok = |v: usize| {
        let m = mask[v];
        (m == FREE || m == ni) && (ns.forbid.is_empty() || !ns.forbid.contains(&v))
    };
    let h = |y: i64, x: i64| tboxes.iter().map(|b| octile_box(b, y, x)).fold(f64::INFINITY, f64::min);
    let mut heap: BinaryHeap<Reverse<(u64, u32)>> = BinaryHeap::new();
    if !sc.tl.is_empty() {
        for &f in src {
            if let Some(li) = sc.loc(g, f) {
                if sc.dist[li] != 0.0 {
                    sc.dist[li] = 0.0;
                    sc.prev[li] = NO;
                    sc.vis.push(li as u32);
                    let (_, y, x) = g.unflat(f);
                    heap.push(Reverse((h(y as i64, x as i64).to_bits(), li as u32)));
                }
            } else {
                out.touched = true;
            }
        }
    } else {
        out.touched = true;
    }
    let [wy0, wy1, wx0, wx1] = sc.win;
    let mut found = NO;
    while let Some(Reverse((fb, lu))) = heap.pop() {
        let li = lu as usize;
        let u = sc.glob(g, li);
        let (l, y, x) = g.unflat(u);
        let (y, x) = (y as i64, x as i64);
        let du = sc.dist[li];
        let hu = h(y, x);
        if f64::from_bits(fb) > du + hu + 1e-9 {
            continue;
        }
        out.pops += 1;
        if out.pops > cap {
            out.capped = true;
            break;
        }
        if sc.tgt[li] != 0 {
            found = lu;
            break;
        }
        // incoming direction (same layer only)
        let pl = sc.prev[li];
        let (mut iny, mut inx) = (9i64, 9i64);
        if pl != NO {
            let pu = sc.glob(g, pl as usize);
            let (pl_l, py, px) = g.unflat(pu);
            if pl_l == l {
                iny = y - py as i64;
                inx = x - px as i64;
            }
        }
        let base = l * plane;
        for d in 0..8 {
            let (yy, xx) = (y + DY[d], x + DX[d]);
            if yy < wy0 || yy > wy1 || xx < wx0 || xx > wx1 {
                if yy >= 0 && xx >= 0 && (yy as usize) < ny && (xx as usize) < nx {
                    out.touched = true;
                }
                continue;
            }
            let v = base + yy as usize * nx + xx as usize;
            if !ok(v) {
                continue;
            }
            let diag = d >= 4;
            if diag && (!ok(base + yy as usize * nx + x as usize) || !ok(base + y as usize * nx + xx as usize)) {
                continue;
            }
            let lv = sc.loc(g, v).unwrap();
            let px = if narrow.is_empty() || narrow[v] == 0 { st.press_xt[v] } else { 0 };
            let pr = st.press_t[v] + px;
            if hard && pr > 0 && sc.tgt[lv] == 0 {
                continue;
            }
            let step = if diag { SQ2 } else { 1.0 };
            let bp = if iny != 9 && (iny != DY[d] || inx != DX[d]) { sh.bend } else { 0.0 };
            let cf = if sh.corr.is_empty() { 1.0 } else { 1.0 + sh.corr[v] as f64 };
            let c = du + bp + step * (1.0 + st.hist[v] as f64) * cf + sh.pres * pr as f64;
            if c < sc.dist[lv] - 1e-12 {
                if sc.dist[lv] == f64::INFINITY {
                    sc.vis.push(lv as u32);
                }
                sc.dist[lv] = c;
                sc.prev[lv] = lu;
                heap.push(Reverse(((c + h(yy, xx)).to_bits(), lv as u32)));
            }
        }
        if nl < 2 {
            continue;
        }
        let cell = y as usize * nx + x as usize;
        let vm = vmask[cell];
        if !(vm == FREE || vm == ni) || (!ns.forbid_v.is_empty() && ns.forbid_v.contains(&cell)) {
            continue;
        }
        let pxv = if rvia.is_empty() || rvia[cell] == 0 { st.press_xv[cell] } else { 0 };
        let pv = st.press_v[cell] + pxv;
        if hard && pv > 0 {
            continue;
        }
        // hole-to-hole with the net's own vias and the vias earlier on this path
        let close = |q: usize| q != cell && sh.khh.has((q / nx) as i64 - y, (q % nx) as i64 - x);
        if own_v.iter().any(|&q| close(q)) {
            continue;
        }
        let mut bad = false;
        let mut cur = li;
        for _ in 0..sh.hh_back {
            let pc = sc.prev[cur];
            if pc == NO {
                break;
            }
            let (gc, gp) = (sc.glob(g, cur), sc.glob(g, pc as usize));
            if gc / plane != gp / plane && close(gc % plane) {
                bad = true;
                break;
            }
            cur = pc as usize;
        }
        if bad {
            continue;
        }
        let vc = sh.via_cost + sh.pres * pv as f64;
        for l2 in 0..nl {
            if l2 == l {
                continue;
            }
            let v = l2 * plane + cell;
            if !ok(v) {
                continue;
            }
            let lv = sc.loc(g, v).unwrap();
            if hard && sc.tgt[lv] == 0 && st.press_t[v] + (if narrow.is_empty() || narrow[v] == 0 { st.press_xt[v] } else { 0 }) > 0 {
                continue;
            }
            let c = du + vc * (1.0 + st.hist[v] as f64);
            if c < sc.dist[lv] - 1e-12 {
                if sc.dist[lv] == f64::INFINITY {
                    sc.vis.push(lv as u32);
                }
                sc.dist[lv] = c;
                sc.prev[lv] = lu;
                heap.push(Reverse(((c + hu).to_bits(), lv as u32)));
            }
        }
    }
    if found != NO {
        let mut p = vec![];
        let mut c = found;
        while c != NO {
            p.push(sc.glob(g, c as usize));
            c = sc.prev[c as usize];
        }
        p.reverse();
        out.path = Some(p);
        out.touched = false;
    }
    if out.capped {
        out.touched = false;
    }
    for &v in &sc.vis {
        sc.dist[v as usize] = f64::INFINITY;
        sc.prev[v as usize] = NO;
    }
    for &v in &sc.tl {
        sc.tgt[v as usize] = 0;
    }
    sc.vis.clear();
    sc.tl.clear();
    out
}

// ---------------------------------------------------------------------------------------------------------------
// jobs: join the open groups of one net

#[derive(Default)]
struct JobOut {
    paths: Vec<PathRec>,
    pops: u64,
    grow: bool,
    capped: bool,
    dead: Vec<Vec<u32>>,
}

fn make_path(g: &Grid, ns: &NetSt, cells: Vec<usize>, from: Option<Elem>, to: Option<Elem>, id: u32) -> PathRec {
    let plane = g.nx * g.ny;
    // every cell carries pressure (a track centred on a pad's edge cell reaches past the pad), and so do the cells
    // under a stub from a pad centre to its nearest usable cell
    let mut tcells: Vec<usize> = cells.clone();
    for f in [cells[0], *cells.last().unwrap()] {
        if let Some(s) = ns.stub.get(&f) {
            let (l, y, x) = g.unflat(f);
            let q = g.xy(y, x);
            let steps = ((crate::geom::dist(*s, q) / (g.p / 2.0)) as usize).max(1);
            for i in 0..=steps {
                let t = i as f64 / steps as f64;
                let (yy, xx) = g.cell_of(s.0 + t * (q.0 - s.0), s.1 + t * (q.1 - s.1));
                if yy >= 0 && xx >= 0 && (yy as usize) < g.ny && (xx as usize) < g.nx {
                    tcells.push(g.flat(l, yy as usize, xx as usize));
                }
            }
        }
    }
    tcells.sort_unstable();
    tcells.dedup();
    let mut vias: Vec<usize> = cells.windows(2).filter(|w| w[0] / plane != w[1] / plane).map(|w| w[0] % plane).collect();
    vias.sort_unstable();
    vias.dedup();
    PathRec { id, cells, from, to, tcells, vias }
}

fn window_of(g: &Grid, bb: [i64; 4], level: u8) -> [i64; 4] {
    let full = [0, g.ny as i64 - 1, 0, g.nx as i64 - 1];
    if level >= 2 || bb[0] > bb[1] {
        return full;
    }
    let (m0, fr) = if level == 0 { (10, 0.25) } else { (40, 1.0) };
    let my = m0.max((fr * (bb[1] - bb[0]) as f64) as i64);
    let mx = m0.max((fr * (bb[3] - bb[2]) as f64) as i64);
    [(bb[0] - my).max(0), (bb[1] + my).min(g.ny as i64 - 1), (bb[2] - mx).max(0), (bb[3] + mx).min(g.nx as i64 - 1)]
}

fn job(sh: &Sh, ns: &NetSt, hard: bool, level: u8, cap: u64) -> JobOut {
    let g = sh.g;
    let mut out = JobOut::default();
    let mut grps = ns.groups(g);
    let compat = |a: &Grp, b: &Grp| !sh.reach || reach_ok(&a.reach, &b.reach);
    let live = |gr: &Grp| !gr.cells.is_empty() && !gr.comps.is_empty();
    // quick exit: nothing to join
    {
        let lv: Vec<&Grp> = grps.iter().filter(|x| live(x)).collect();
        if !lv.iter().enumerate().any(|(i, a)| lv.iter().skip(i + 1).any(|b| compat(a, b))) {
            return out;
        }
    }
    let win = window_of(g, ns.bbox(g), level);
    let mut sc = Scratch::new(win, g.l);
    let mut elem: HashMap<usize, Elem> = HashMap::new();
    for p in &ns.paths {
        for &c in &p.cells {
            elem.insert(c, Elem::Path(p.id));
        }
    }
    for (ci, cs) in ns.comps.iter().enumerate() {
        for &c in cs {
            elem.insert(c, Elem::Comp(ci as u32));
        }
    }
    let mut own_v: Vec<usize> = ns.paths.iter().flat_map(|p| p.vias.iter().cloned()).collect();
    let mut failed: BTreeSet<Vec<u32>> = BTreeSet::new();
    let mut next_id = ns.next_id;
    loop {
        let mut order: Vec<usize> = (0..grps.len()).filter(|&i| live(&grps[i])).collect();
        order.sort_by_key(|&i| (grps[i].cells.len(), grps[i].comps[0]));
        let pick = order.iter().copied().find(|&i| {
            let key = &grps[i].comps;
            !failed.contains(key) && !ns.dead.contains(key) && order.iter().any(|&j| j != i && compat(&grps[i], &grps[j]))
        });
        let Some(s) = pick else { break };
        let tg: Vec<usize> = order.iter().copied().filter(|&j| j != s && compat(&grps[s], &grps[j])).collect();
        let tcells: Vec<usize> = tg.iter().flat_map(|&j| grps[j].cells.iter().cloned()).collect();
        let mut tboxes: Vec<[i64; 4]> = tg.iter().map(|&j| grps[j].bb).collect();
        if tboxes.len() > 8 {
            let mut u = BB0;
            for b in &tboxes {
                bb_add(&mut u, b[0], b[2]);
                bb_add(&mut u, b[1], b[3]);
            }
            tboxes = vec![u];
        }
        let left = cap.saturating_sub(out.pops);
        if left == 0 {
            out.capped = true;
            break;
        }
        let r = search(sh, ns, &own_v, &grps[s].cells, &tcells, &tboxes, hard, left, &mut sc);
        out.pops += r.pops;
        let key = grps[s].comps.clone();
        match r.path {
            Some(p) => {
                let end = *p.last().unwrap();
                let Some(j) = tg.iter().copied().find(|&j| grps[j].cells.binary_search(&end).is_ok()) else {
                    failed.insert(key);
                    continue;
                };
                let from = elem.get(&p[0]).copied();
                let to = elem.get(&end).copied();
                let id = next_id;
                next_id += 1;
                let rec = make_path(g, ns, p, from, to, id);
                own_v.extend(rec.vias.iter().cloned());
                for &c in &rec.cells {
                    elem.entry(c).or_insert(Elem::Path(id));
                }
                let gj = std::mem::replace(&mut grps[j], Grp { comps: vec![], cells: vec![], reach: vec![], bb: BB0 });
                let gs = &mut grps[s];
                gs.comps.extend(gj.comps);
                gs.comps.sort_unstable();
                gs.cells.extend(gj.cells);
                gs.cells.extend(rec.cells.iter().cloned());
                gs.cells.sort_unstable();
                gs.cells.dedup();
                gs.reach.extend(gj.reach);
                gs.reach.sort_unstable();
                gs.reach.dedup();
                bb_add(&mut gs.bb, gj.bb[0], gj.bb[2]);
                bb_add(&mut gs.bb, gj.bb[1], gj.bb[3]);
                for &c in &rec.cells {
                    let (_, y, x) = g.unflat(c);
                    bb_add(&mut gs.bb, y as i64, x as i64);
                }
                out.paths.push(rec);
            }
            None => {
                if r.capped {
                    out.capped = true;
                    break;
                }
                if r.touched {
                    out.grow = true;
                } else if !hard {
                    // no path on the static masks (a hard search is walled in by other nets' copper: no verdict)
                    out.dead.push(key.clone());
                }
                failed.insert(key);
            }
        }
    }
    out
}

// ---------------------------------------------------------------------------------------------------------------
// the engine

struct Ks {
    kt: Kernel,
    kvt: Kernel,
    kvv: Kernel,
    kr: Option<(Kernel, Kernel, Kernel)>,
    kd: Option<(Kernel, Kernel, Kernel)>,
}

fn sel<'b>(ks: &'b Ks, g: &'b Grid, k: usize) -> KSel<'b> {
    KSel { kt: &ks.kt, kvt: &ks.kvt, kvv: &ks.kvv, r: ks.kr.as_ref().map(|x| (&x.0, &x.1, &x.2)), d: ks.kd.as_ref().map(|x| (&x.0, &x.1, &x.2)), narrow: &g.breg[k], rvia: &g.vreg[k] }
}

/// best legal state seen
struct Snap {
    missing: usize,
    vias: usize,
    cells: usize,
    routes: Routes,
}

struct Eng<'a> {
    cfg: &'a Cfg,
    g: &'a Grid,
    obs: &'a Obstacles,
    rules: &'a crate::rules::Rules,
    st: State,
    ks: Ks,
    khh: KTab,
    hh_back: usize,
    corr: Vec<f32>,
    nets: Vec<NetSt>,
    pads: PadSites,
    pres: f64,
    rad: i64,
    reach: bool,
    /// legalisation statistics (events only)
    lg: Vec<serde_json::Value>,
    /// nets that lost paths since the last look (only they can have new open joins)
    touched: BTreeSet<usize>,
}

/// charge `n` units without overrunning the budget; false when nothing is left
fn charge(ctx: &Ctx, n: u64) -> bool {
    let r = ctx.budget.remaining();
    if r == 0 {
        return false;
    }
    ctx.budget.spend(n.min(r))
}

fn overlap(a: &[i64; 4], b: &[i64; 4], d: i64) -> bool {
    a[0] - d <= b[1] && b[0] - d <= a[1] && a[2] - d <= b[3] && b[2] - d <= a[3]
}

impl<'a> Eng<'a> {
    fn commit(&mut self, ni: usize, p: &PathRec, sign: i32) {
        let k = self.nets[ni].k;
        let s = sel(&self.ks, self.g, k);
        self.st.add_net(&p.tcells, &p.vias, &s, sign);
        self.st.add_press(&p.tcells, &p.vias, &s, sign);
    }

    fn uncommit_all(&mut self, ni: usize, ps: &[PathRec]) {
        for p in ps {
            self.commit(ni, p, -1);
        }
    }

    /// Route the open groups of nets `todo` (indices, in order): batches of nets with disjoint windows run in
    /// parallel; nets that failed at a window border are retried alone with a larger window.
    fn route_nets(&mut self, todo: &[usize], hard: bool, ctx: &Ctx) -> bool {
        let mut i = 0;
        let mut grow: Vec<usize> = vec![];
        while i < todo.len() {
            if ctx.budget.exhausted() {
                return false;
            }
            // the batch: consecutive nets whose windows (dilated by the conflict reach) are pairwise disjoint
            let mut batch: Vec<usize> = vec![];
            let mut wins: Vec<[i64; 4]> = vec![];
            while i < todo.len() && batch.len() < 512 {
                let ni = todo[i];
                let ns = &self.nets[ni];
                let lvl = if hard { ns.level.max(1) } else { ns.level };
                let w = window_of(self.g, ns.bbox(self.g), lvl);
                if wins.iter().any(|o| overlap(o, &w, self.rad)) {
                    break;
                }
                wins.push(w);
                batch.push(ni);
                i += 1;
            }
            let rem = ctx.budget.remaining();
            let cap = (rem / batch.len() as u64).max(1);
            let outs: Vec<JobOut> = {
                let sh = Sh { g: self.g, st: &self.st, corr: &self.corr, pres: self.pres, via_cost: self.cfg.via_cost, bend: self.cfg.bend_cost, khh: &self.khh, hh_back: self.hh_back, reach: self.reach };
                let nets = &self.nets;
                if batch.len() == 1 {
                    let ns = &nets[batch[0]];
                    vec![job(&sh, ns, hard, if hard { ns.level.max(1) } else { ns.level }, cap)]
                } else {
                    batch.par_iter().map(|&ni| {
                        let ns = &nets[ni];
                        job(&sh, ns, hard, if hard { ns.level.max(1) } else { ns.level }, cap)
                    }).collect()
                }
            };
            let mut capped = false;
            for (ni, o) in batch.iter().copied().zip(outs) {
                self.apply_job(ni, o.paths, &o.dead);
                let mut p = o.pops;
                while p > 0 {
                    let c = p.min(1 << 20);
                    ctx.budget.spend(c);
                    p -= c;
                }
                capped |= o.capped;
                if o.grow {
                    grow.push(ni);
                }
            }
            if capped {
                return false;
            }
        }
        // larger windows for the nets that hit a border
        for ni in grow {
            loop {
                if ctx.budget.exhausted() {
                    return false;
                }
                let ns = &mut self.nets[ni];
                if ns.level >= 2 {
                    break;
                }
                ns.level += 1;
                let lvl = if hard { ns.level.max(1) } else { ns.level };
                let o = {
                    let sh = Sh { g: self.g, st: &self.st, corr: &self.corr, pres: self.pres, via_cost: self.cfg.via_cost, bend: self.cfg.bend_cost, khh: &self.khh, hh_back: self.hh_back, reach: self.reach };
                    job(&sh, &self.nets[ni], hard, lvl, ctx.budget.remaining().max(1))
                };
                let mut p = o.pops;
                while p > 0 {
                    let c = p.min(1 << 20);
                    ctx.budget.spend(c);
                    p -= c;
                }
                self.apply_job(ni, o.paths, &o.dead);
                if o.capped {
                    return false;
                }
                if !o.grow {
                    break;
                }
            }
        }
        true
    }

    fn apply_job(&mut self, ni: usize, paths: Vec<PathRec>, dead: &[Vec<u32>]) {
        for p in &paths {
            self.commit(ni, p, 1);
        }
        let ns = &mut self.nets[ni];
        if let Some(m) = paths.iter().map(|p| p.id).max() {
            ns.next_id = ns.next_id.max(m + 1);
        }
        ns.paths.extend(paths);
        ns.dead.extend(dead.iter().cloned());
    }

    /// Conflicting paths per net (and history on over-used cells when `hist`).
    fn conflicts(&mut self, hist: bool, ctx: &Ctx) -> Vec<(usize, u32)> {
        let plane = self.g.nx * self.g.ny;
        let mut out = vec![];
        let hf = self.cfg.hist_fac as f32;
        let mut work = 0u64;
        for ni in 0..self.nets.len() {
            let ns = &self.nets[ni];
            if ns.paths.is_empty() {
                continue;
            }
            let mut cells = vec![];
            let mut vias = vec![];
            let mut rng = vec![];
            for p in &ns.paths {
                rng.push((cells.len(), cells.len() + p.tcells.len(), vias.len(), vias.len() + p.vias.len()));
                cells.extend_from_slice(&p.tcells);
                vias.extend_from_slice(&p.vias);
            }
            work += (cells.len() + vias.len()) as u64;
            let s = sel(&self.ks, self.g, ns.k);
            let (cc, vc) = self.st.net_conflicts(&cells, &vias, &s);
            for (pi, &(a, b, c, d)) in rng.iter().enumerate() {
                if cc[a..b].iter().any(|&x| x > 0) || vc[c..d].iter().any(|&x| x > 0) {
                    out.push((ni, ns.paths[pi].id));
                }
            }
            if hist {
                for (i, &f) in cells.iter().enumerate() {
                    if cc[i] > 0 {
                        self.st.hist[f] += hf;
                    }
                }
                for (i, &f) in vias.iter().enumerate() {
                    if vc[i] > 0 {
                        for l in 0..self.g.l {
                            self.st.hist[l * plane + f] += hf;
                        }
                    }
                }
            }
        }
        charge(ctx, work * 4);
        out
    }

    /// rip these paths (and what hangs on them only); returns the nets touched
    fn rip_paths(&mut self, ps: &[(usize, u32)]) -> BTreeSet<usize> {
        let mut by: BTreeMap<usize, HashSet<u32>> = BTreeMap::new();
        for &(ni, id) in ps {
            by.entry(ni).or_default().insert(id);
        }
        let mut touched = BTreeSet::new();
        for (ni, ids) in by {
            let gone = self.nets[ni].remove(&ids);
            self.uncommit_all(ni, &gone);
            touched.insert(ni);
            self.touched.insert(ni);
        }
        touched
    }

    /// conflict graph between the conflicting paths (global kernels)
    fn path_edges(&self, conf: &[(usize, u32)]) -> BTreeSet<((u32, u32), (u32, u32))> {
        let g = self.g;
        let (nx, ny, nl) = (g.nx as i64, g.ny as i64, g.l);
        let plane = g.nx * g.ny;
        let mut town: HashMap<usize, Vec<(u32, u32)>> = HashMap::new();
        let mut vown: HashMap<usize, Vec<(u32, u32)>> = HashMap::new();
        for (ni, ns) in self.nets.iter().enumerate() {
            for p in &ns.paths {
                for &f in &p.tcells {
                    town.entry(f).or_default().push((ni as u32, p.id));
                }
                for &c in &p.vias {
                    vown.entry(c).or_default().push((ni as u32, p.id));
                }
            }
        }
        let mut out = BTreeSet::new();
        let mut add = |a: (u32, u32), b: (u32, u32)| {
            if a.0 != b.0 {
                out.insert(if a < b { (a, b) } else { (b, a) });
            }
        };
        let inb = |y: i64, x: i64| y >= 0 && x >= 0 && y < ny && x < nx;
        for &(ni, id) in conf {
            let me = (ni as u32, id);
            let Some(p) = self.nets[ni].paths.iter().find(|p| p.id == id) else { continue };
            for &f in &p.tcells {
                let (l, y, x) = g.unflat(f);
                for &(dy, dx) in &self.ks.kt {
                    let (yy, xx) = (y as i64 + dy, x as i64 + dx);
                    if inb(yy, xx) {
                        if let Some(v) = town.get(&g.flat(l, yy as usize, xx as usize)) {
                            v.iter().for_each(|&o| add(me, o));
                        }
                    }
                }
                for &(dy, dx) in &self.ks.kvt {
                    let (yy, xx) = (y as i64 + dy, x as i64 + dx);
                    if inb(yy, xx) {
                        if let Some(v) = vown.get(&(yy as usize * g.nx + xx as usize)) {
                            v.iter().for_each(|&o| add(me, o));
                        }
                    }
                }
            }
            for &c in &p.vias {
                let (y, x) = ((c / g.nx) as i64, (c % g.nx) as i64);
                for &(dy, dx) in &self.ks.kvt {
                    let (yy, xx) = (y + dy, x + dx);
                    if inb(yy, xx) {
                        for l in 0..nl {
                            if let Some(v) = town.get(&(l * plane + yy as usize * g.nx + xx as usize)) {
                                v.iter().for_each(|&o| add(me, o));
                            }
                        }
                    }
                }
                for &(dy, dx) in &self.ks.kvv {
                    let (yy, xx) = (y + dy, x + dx);
                    if inb(yy, xx) {
                        if let Some(v) = vown.get(&(yy as usize * g.nx + xx as usize)) {
                            v.iter().for_each(|&o| add(me, o));
                        }
                    }
                }
            }
        }
        out
    }

    /// Segments and vias of a net's paths, plus the stubs to pads reached through a nearest cell.
    fn realise_net(&self, ns: &NetSt) -> NetRoute {
        self.realise_paths(ns, &ns.paths.iter().collect::<Vec<_>>())
    }

    fn realise_paths(&self, ns: &NetSt, ps: &[&PathRec]) -> NetRoute {
        let paths: Vec<Vec<usize>> = ps.iter().map(|p| p.cells.clone()).collect();
        let mut r = realise(self.g, ns.k, &paths);
        let w = self.g.classes[ns.k].w;
        let mut extra = vec![];
        let mut seen = HashSet::new();
        for p in ps {
            for f in [p.cells[0], *p.cells.last().unwrap()] {
                if let Some(s) = ns.stub.get(&f) {
                    let (l, y, x) = self.g.unflat(f);
                    let q = self.g.xy(y, x);
                    if seen.insert(f) && crate::geom::dist(*s, q) > 1e-6 {
                        extra.push(Seg { layer: self.g.layers[l].clone(), a: *s, b: q, w });
                    }
                }
            }
        }
        if !extra.is_empty() {
            r.segs.extend(extra);
            r.segs = general::split_at_junctions(&r.segs);
        }
        r
    }

    /// paths of `ns` that own the cell of point `a` on layer `layer` (track) or a via at `a` (via)
    fn paths_at(&self, ns: &NetSt, layer: Option<&str>, a: P) -> Vec<u32> {
        let g = self.g;
        let (y, x) = g.cell_of(a.0, a.1);
        if y < 0 || x < 0 || y as usize >= g.ny || x as usize >= g.nx {
            return vec![];
        }
        let c = y as usize * g.nx + x as usize;
        match layer {
            Some(ln) => {
                let Some(l) = g.layers.iter().position(|n| n == ln) else { return vec![] };
                let f = l * g.nx * g.ny + c;
                ns.paths.iter().filter(|p| p.cells.contains(&f)).map(|p| p.id).collect()
            }
            None => ns.paths.iter().filter(|p| p.vias.contains(&c)).map(|p| p.id).collect(),
        }
    }

    /// Exact check of the current paths: offending paths are ripped (forbidden cells + history as feedback).
    fn exact(&mut self, ctx: &Ctx) {
        let g = self.g;
        let routes: Routes = self.nets.iter().filter(|n| !n.paths.is_empty()).map(|n| (n.name.clone(), self.realise_net(n))).collect();
        let items: usize = routes.values().map(|r| r.segs.len() + r.vias.len()).sum();
        charge(ctx, items as u64 * 50);
        // checked as `Model::apply` will write them (coordinates truncated to whole nm by `apply::iu`): a gap of
        // exactly the clearance on the grid can lose a nanometre there
        let bad = check_new_copper(self.obs, &as_applied(&routes), self.rules);
        let mut kinds: BTreeMap<String, usize> = BTreeMap::new();
        for why in bad.values() {
            for w in why {
                let k = format!("{w:?}");
                let k: String = k.chars().take_while(|c| c.is_alphanumeric()).collect();
                *kinds.entry(k).or_default() += 1;
            }
        }
        if !kinds.is_empty() {
            self.lg.push(serde_json::json!({"exact": kinds}));
        }
        let by_name: HashMap<&str, usize> = self.nets.iter().enumerate().map(|(i, n)| (n.name.as_str(), i)).collect();
        let mut drop: Vec<(usize, u32)> = vec![];
        let hf = 3.0 * self.cfg.hist_fac as f32;
        let plane = g.nx * g.ny;
        let mut fb_t: Vec<(usize, usize)> = vec![];
        let mut fb_v: Vec<(usize, usize)> = vec![];
        let mut pairs: BTreeSet<(usize, usize)> = BTreeSet::new();
        for (n, why) in &bad {
            let Some(&ni) = by_name.get(n.as_str()) else { continue };
            let ns = &self.nets[ni];
            for w in why {
                let ids: Vec<u32> = match w {
                    Reason::Fixed { layer, a, b, .. } => {
                        if let Some(li) = g.layers.iter().position(|x| x == layer) {
                            let len = crate::geom::dist(*a, *b);
                            let steps = ((len / (g.p / 2.0)) as usize).max(1);
                            for s in 0..=steps {
                                let t = s as f64 / steps as f64;
                                let (y, x) = g.cell_of(a.0 + t * (b.0 - a.0), a.1 + t * (b.1 - a.1));
                                if y >= 0 && x >= 0 && (y as usize) < g.ny && (x as usize) < g.nx {
                                    fb_t.push((ni, g.flat(li, y as usize, x as usize)));
                                }
                            }
                        }
                        let mut v = self.paths_at(ns, Some(layer), *a);
                        v.extend(self.paths_at(ns, Some(layer), *b));
                        v
                    }
                    Reason::FixedVia { xy, .. } => {
                        let (y, x) = g.cell_of(xy.0, xy.1);
                        if y >= 0 && x >= 0 && (y as usize) < g.ny && (x as usize) < g.nx {
                            fb_v.push((ni, y as usize * g.nx + x as usize));
                        }
                        self.paths_at(ns, None, *xy)
                    }
                    Reason::New { other, .. } | Reason::NewHole { other } | Reason::H2H { other } => {
                        if let Some(&oi) = by_name.get(other.as_str()) {
                            pairs.insert((ni.min(oi), ni.max(oi)));
                            continue;
                        }
                        vec![]
                    }
                    _ => vec![],
                };
                if ids.is_empty() {
                    drop.extend(ns.paths.iter().map(|p| (ni, p.id)));
                } else {
                    drop.extend(ids.into_iter().map(|id| (ni, id)));
                }
            }
        }
        // new-vs-new conflicts the grid did not see: find the paths of each side that clash with the other net and
        // drop the side with less copper in the clash
        for (a, b) in pairs {
            let side = |x: usize, y: usize| -> Vec<u32> {
                let (nx_, ny_) = (&self.nets[x], &self.nets[y]);
                let Some(ry) = routes.get(&ny_.name) else { return vec![] };
                nx_.paths
                    .iter()
                    .filter(|p| {
                        let mut rs = Routes::new();
                        rs.insert(nx_.name.clone(), self.realise_paths(nx_, &[p]));
                        rs.insert(ny_.name.clone(), ry.clone());
                        check_new_copper(self.obs, &as_applied(&rs), self.rules).get(&nx_.name).map(|v| v.iter().any(|w| !matches!(w, Reason::Fixed { .. } | Reason::FixedVia { .. }))).unwrap_or(false)
                    })
                    .map(|p| p.id)
                    .collect()
            };
            charge(ctx, (self.nets[a].paths.len() + self.nets[b].paths.len()) as u64 * 2000);
            let (da, db) = (side(a, b), side(b, a));
            let cost = |x: usize, ids: &[u32]| -> usize { self.nets[x].paths.iter().filter(|p| ids.contains(&p.id)).map(|p| p.cells.len()).sum() };
            let (x, ids) = if da.is_empty() && db.is_empty() {
                // not attributable to single paths: drop the smaller net's new copper
                let (ca, cb) = (self.nets[a].paths.len(), self.nets[b].paths.len());
                if ca <= cb { (a, self.nets[a].paths.iter().map(|p| p.id).collect()) } else { (b, self.nets[b].paths.iter().map(|p| p.id).collect()) }
            } else if db.is_empty() || (!da.is_empty() && cost(a, &da) <= cost(b, &db)) {
                (a, da)
            } else {
                (b, db)
            };
            for id in ids {
                if let Some(p) = self.nets[x].paths.iter().find(|p| p.id == id) {
                    fb_t.extend(p.tcells.iter().map(|&f| (usize::MAX, f)));
                }
                drop.push((x, id));
            }
        }
        // per-pad via limit (existing vias of the net count)
        let lim = 1usize;
        for (ni, ns) in self.nets.iter().enumerate() {
            let Some(r) = routes.get(&ns.name) else { continue };
            if r.vias.is_empty() {
                continue;
            }
            let mut all: Vec<P> = ns.ex_vias.clone();
            all.extend(r.vias.iter().map(|v| v.xy));
            for (_, vs) in general::pad_loads(&self.pads, &ns.name, &all) {
                if vs.len() <= lim {
                    continue;
                }
                let ex = vs.iter().filter(|v| ns.ex_vias.iter().any(|e| crate::geom::dist(*e, **v) < 1e-6)).count();
                let mut allowed = lim.saturating_sub(ex);
                for v in vs.iter().filter(|v| !ns.ex_vias.iter().any(|e| crate::geom::dist(*e, **v) < 1e-6)) {
                    if allowed > 0 {
                        allowed -= 1;
                        continue;
                    }
                    let (y, x) = g.cell_of(v.0, v.1);
                    if y >= 0 && x >= 0 && (y as usize) < g.ny && (x as usize) < g.nx {
                        fb_v.push((ni, y as usize * g.nx + x as usize));
                    }
                    drop.extend(self.paths_at(ns, None, *v).into_iter().map(|id| (ni, id)));
                }
            }
        }
        for (ni, f) in fb_t {
            if ni != usize::MAX {
                self.nets[ni].forbid.insert(f);
            }
            self.st.hist[f] += hf;
        }
        for (ni, c) in fb_v {
            self.nets[ni].forbid_v.insert(c);
            for l in 0..g.l {
                self.st.hist[l * plane + c] += hf;
            }
        }
        if !drop.is_empty() {
            drop.sort_unstable();
            drop.dedup();
            let touched = self.rip_paths(&drop);
            for ni in touched {
                // the forbidden cells change the masks: earlier dead verdicts may not hold any more either way
                self.nets[ni].dead.clear();
            }
        }
    }

    /// Make the state legal in place: MIS over the path conflict graph, completion of the dropped joins with walls,
    /// exact check. Returns the snapshot of the legal state.
    fn legalise(&mut self, order: &[usize], ctx: &Ctx) -> Snap {
        let conf = self.conflicts(false, ctx);
        let np = |e: &Self| e.nets.iter().map(|n| n.paths.len()).sum::<usize>();
        let mut stat = serde_json::json!({"conf": conf.len(), "paths0": np(self)});
        if !conf.is_empty() {
            let edges = self.path_edges(&conf);
            let size: HashMap<(u32, u32), usize> = self.nets.iter().enumerate().flat_map(|(ni, n)| n.paths.iter().map(move |p| ((ni as u32, p.id), p.tcells.len()))).collect();
            let mut adj: BTreeMap<(u32, u32), BTreeSet<(u32, u32)>> = BTreeMap::new();
            for (a, b) in &edges {
                adj.entry(*a).or_default().insert(*b);
                adj.entry(*b).or_default().insert(*a);
            }
            let mut dropped = vec![];
            loop {
                let pick = adj
                    .iter()
                    .filter(|(_, nb)| !nb.is_empty())
                    .max_by(|(an, anb), (bn, bnb)| anb.len().cmp(&bnb.len()).then_with(|| size.get(bn).cmp(&size.get(an))).then_with(|| bn.cmp(an)))
                    .map(|(n, _)| *n);
                let Some(v) = pick else { break };
                let nb = adj.remove(&v).unwrap_or_default();
                for u in nb {
                    if let Some(s) = adj.get_mut(&u) {
                        s.remove(&v);
                    }
                }
                dropped.push((v.0 as usize, v.1));
            }
            charge(ctx, (edges.len() as u64 + 1) * 16);
            stat["edges"] = edges.len().into();
            stat["dropped"] = dropped.len().into();
            let touched = self.rip_paths(&dropped);
            stat["paths_mis"] = np(self).into();
            // completion with walls, larger windows, in the routing order
            let todo: Vec<usize> = order.iter().copied().filter(|n| touched.contains(n)).collect();
            if !ctx.budget.exhausted() {
                self.route_nets(&todo, true, ctx);
            }
            // anything still in conflict (hard searches that ran out, region kernels): drop it
            let rest = self.conflicts(false, ctx);
            stat["paths_comp"] = np(self).into();
            stat["rest"] = rest.len().into();
            if !rest.is_empty() {
                let edges = self.path_edges(&rest);
                let mut adj: BTreeMap<(u32, u32), BTreeSet<(u32, u32)>> = BTreeMap::new();
                for (a, b) in &edges {
                    adj.entry(*a).or_default().insert(*b);
                    adj.entry(*b).or_default().insert(*a);
                }
                let mut d2 = vec![];
                loop {
                    let pick = adj.iter().filter(|(_, nb)| !nb.is_empty()).max_by(|(an, anb), (bn, bnb)| anb.len().cmp(&bnb.len()).then_with(|| bn.cmp(an))).map(|(n, _)| *n);
                    let Some(v) = pick else { break };
                    let nb = adj.remove(&v).unwrap_or_default();
                    for u in nb {
                        if let Some(s) = adj.get_mut(&u) {
                            s.remove(&v);
                        }
                    }
                    d2.push((v.0 as usize, v.1));
                }
                // conflicts the edge kernels did not see (region kernels): drop those paths outright
                if d2.is_empty() {
                    d2 = rest;
                }
                self.rip_paths(&d2);
            }
        }
        self.exact(ctx);
        stat["paths_exact"] = np(self).into();
        stat["missing"] = self.nets.iter().map(|n| n.missing()).sum::<usize>().into();
        self.lg.push(stat);
        let routes: Routes = self.nets.iter().filter(|n| !n.paths.is_empty()).map(|n| (n.name.clone(), self.realise_net(n))).collect();
        Snap {
            missing: self.nets.iter().map(|n| n.missing()).sum(),
            vias: routes.values().map(|r| r.vias.len()).sum(),
            cells: self.nets.iter().flat_map(|n| n.paths.iter()).map(|p| p.cells.len()).sum(),
            routes,
        }
    }

    /// nets with an open join they may still make
    fn open_nets(&self, order: &[usize]) -> Vec<usize> {
        order
            .iter()
            .copied()
            .filter(|&ni| {
                let ns = &self.nets[ni];
                let gs: Vec<Grp> = ns.groups(self.g).into_iter().filter(|x| !x.cells.is_empty() && !x.comps.is_empty()).collect();
                let compat = |a: &Grp, b: &Grp| !self.reach || reach_ok(&a.reach, &b.reach);
                (0..gs.len()).any(|i| !ns.dead.contains(&gs[i].comps) && (0..gs.len()).any(|j| j != i && compat(&gs[i], &gs[j])))
            })
            .collect()
    }
}

/// routes with the coordinates `Model::apply` gives them
fn as_applied(r: &Routes) -> Routes {
    let iu = crate::zoo::apply::iu;
    r.iter()
        .map(|(n, nr)| {
            let segs = nr.segs.iter().map(|s| Seg { layer: s.layer.clone(), a: (iu(s.a.0), iu(s.a.1)), b: (iu(s.b.0), iu(s.b.1)), w: iu(s.w) }).collect();
            let vias = nr.vias.iter().map(|v| crate::obstacles::NewVia { xy: (iu(v.xy.0), iu(v.xy.1)), d: iu(v.d), drill: iu(v.drill), layers: v.layers.clone() }).collect();
            (n.clone(), NetRoute { segs, vias })
        })
        .collect()
}

fn better_snap(a: &Snap, b: &Option<Snap>) -> bool {
    match b {
        None => true,
        Some(b) => (a.missing, a.vias, a.cells) < (b.missing, b.vias, b.cells),
    }
}

/// Scarcity factor per grid cell from the `GlobalGraph` IR (empty when it has no tiles).
fn corridor_costs(g: &Grid, gg: &GlobalGraph, beta: f64) -> Vec<f32> {
    if gg.ntx == 0 || gg.nty == 0 || gg.nl == 0 {
        return vec![];
    }
    let maxe = ((gg.cells as f64 * gg.p) / gg.track_pitch).floor() + 1.0;
    let mut scar = vec![0f32; gg.n_nodes()];
    for l in 0..gg.nl {
        for ty in 0..gg.nty {
            for tx in 0..gg.ntx {
                let mut es = vec![];
                if tx > 0 {
                    es.push(gg.h_edge(l, tx - 1, ty));
                }
                if tx + 1 < gg.ntx {
                    es.push(gg.h_edge(l, tx, ty));
                }
                if ty > 0 {
                    es.push(gg.v_edge(l, tx, ty - 1));
                }
                if ty + 1 < gg.nty {
                    es.push(gg.v_edge(l, tx, ty));
                }
                if es.is_empty() {
                    continue;
                }
                let free: f64 = es.iter().map(|&e| (gg.cap[e] - gg.base.edge[e]).max(0) as f64).sum();
                let s = (1.0 - free / (es.len() as f64 * maxe)).clamp(0.0, 1.0);
                scar[gg.node(l, tx, ty)] = (beta * s) as f32;
            }
        }
    }
    let lmap: Vec<Option<usize>> = g.layers.iter().map(|n| gg.layers.iter().position(|x| x == n)).collect();
    let mut out = vec![0f32; g.l * g.ny * g.nx];
    for y in 0..g.ny {
        for x in 0..g.nx {
            let (tx, ty) = gg.tile_of(g.xy(y, x));
            for (l, gl) in lmap.iter().enumerate() {
                if let Some(gl) = gl {
                    out[g.flat(l, y, x)] = scar[gg.node(*gl, tx, ty)];
                }
            }
        }
    }
    out
}

/// nearest usable cell of class `k` / net `ni` around a pad item on routing layer `li`
fn nearest(g: &Grid, it: &Item, li: usize, k: usize, ni: i32) -> Option<usize> {
    let c = it.shape.centroid();
    let (y, x) = g.cell_of(c.0, c.1);
    let (bx0, by0, bx1, by1) = it.shape.bbox();
    let rr = ((it.r + 2.0 * g.p + (bx1 - bx0).max(by1 - by0)) / g.p).ceil() as i64;
    let mut best: Option<(f64, usize)> = None;
    for dy in -rr..=rr {
        for dx in -rr..=rr {
            let (yy, xx) = (y + dy, x + dx);
            if yy < 0 || xx < 0 || yy >= g.ny as i64 || xx >= g.nx as i64 {
                continue;
            }
            let f = g.flat(li, yy as usize, xx as usize);
            let m = g.mask[k][f];
            if m == FREE || m == ni {
                let d = crate::geom::dist(g.xy(yy as usize, xx as usize), c);
                if best.map(|b| d < b.0).unwrap_or(true) {
                    best = Some((d, f));
                }
            }
        }
    }
    best.map(|b| b.1)
}

/// Phase A on board `b` for the open signal nets (all, or `only` in that order).
fn phase_a(b: &Board, ctx: &Ctx, cfg: &Cfg, only: Option<&[String]>) -> anyhow::Result<Board> {
    let t_setup = std::time::Instant::now();
    let m = b.model();
    let open = score::fast(b, ctx);
    let sig: Vec<String> = derive::signal_nets(m).into_iter().filter(|n| open.per_net.contains_key(n)).collect();
    let order_names: Vec<String> = match only {
        Some(o) => o.iter().filter(|n| sig.contains(n)).cloned().collect(),
        None => general::net_order(m, &sig, ctx.seed),
    };
    if order_names.is_empty() {
        return Ok(b.clone());
    }
    let mut nets_sorted = order_names.clone();
    nets_sorted.sort();
    let rules = ctx.rules(b);
    let layers = derive::routing_layers(m);
    if layers.is_empty() {
        return Ok(b.clone());
    }
    let obs = ctx.ir::<Obstacles>(b, &ObsParams::default());
    let gp = GridParams { nets: nets_sorted.clone(), layers: layers.clone(), pitch: None, obs: ObsParams::default() };
    let g = ctx.ir::<Grid>(b, &gp);
    let reach = if cfg.reach { Some(ctx.ir::<Reach>(b, &gp)) } else { None };
    let mut corr = if cfg.corridors && !ctx.budget.exhausted() {
        let gg = ctx.ir::<GlobalGraph>(b, &GlobalParams { layers: layers.clone(), pitch: Some(g.p), ..Default::default() });
        let c = corridor_costs(&g, &gg, cfg.corr_beta);
        charge(ctx, c.len() as u64 / 16);
        c
    } else {
        vec![]
    };
    if cfg.zone_room > 0.0 {
        // room for the zone nets the wrapper joins after this router: a step cost near the pads of open zone nets
        let zn: BTreeSet<String> = derive::zone_nets_scored(m).into_iter().filter(|n| open.per_net.contains_key(n)).collect();
        if !zn.is_empty() {
            if corr.is_empty() {
                corr = vec![0f32; g.l * g.ny * g.nx];
            }
            let reach = g.classes.iter().map(|c| c.w + c.clr).fold(0.0, f64::max);
            let mut n = 0u64;
            for it in obs.items.iter().filter(|it| it.kind == ItemKind::Pad && zn.contains(&it.net)) {
                let Some(li) = it.layer.and_then(|ol| g.lmap.iter().position(|&x| x == ol)) else { continue };
                for (y, x, _) in g.cells_near(&it.shape, it.r + reach) {
                    let f = g.flat(li, y, x);
                    corr[f] = corr[f].max(cfg.zone_room as f32);
                    n += 1;
                }
            }
            charge(ctx, n);
        }
    }
    // via-track: `Grid::kernels` covers diagonal steps since 2026-11-26 (`grid::kernel_vt`; this file used a
    // private sqrt(r^2 + 1/2) disc before)
    let (kt, kvt, kvv) = g.kernels(&rules);
    let kr = g.region_kernels(&rules);
    let diff = |big: &Kernel, small: &Kernel| -> Kernel {
        let sm: HashSet<(i64, i64)> = small.iter().cloned().collect();
        big.iter().filter(|x| !sm.contains(x)).cloned().collect()
    };
    let kd = kr.as_ref().map(|r| (diff(&kt, &r.0), diff(&kvt, &r.1), diff(&kvv, &r.2)));
    let dr = g.classes.iter().map(|c| c.via_drill).fold(0.0, f64::max);
    let khh = KTab::new(&crate::route::grid::kernel((dr + rules.hole_to_hole) / g.p));
    let hh_back = ((dr + rules.hole_to_hole) / g.p).ceil() as usize * 2 + 2;
    let rad = [&kt, &kvt, &kvv].iter().flat_map(|k| k.iter()).map(|&(a, b)| a.abs().max(b.abs())).max().unwrap_or(0) + 2;
    // per-net terminals
    let mut by_net: HashMap<&str, Vec<&Item>> = HashMap::new();
    for it in &obs.items {
        if g.ni.contains_key(&it.net) {
            by_net.entry(it.net.as_str()).or_default().push(it);
        }
    }
    let mut nets = vec![];
    let mut work = 0u64;
    for n in &order_names {
        let (Some(&k), Some(&ni)) = (g.cls_of.get(n), g.ni.get(n)) else { continue };
        let items = by_net.get(n.as_str()).cloned().unwrap_or_default();
        let comps = conn::components(&items);
        work += items.len() as u64 * 8;
        let mut cells = vec![];
        let mut stub = HashMap::new();
        for comp in &comps {
            let mut cs: BTreeSet<usize> = BTreeSet::new();
            for &i in comp {
                let it = items[i];
                if it.kind == ItemKind::Hole {
                    continue;
                }
                let Some(li) = it.layer.and_then(|ol| g.lmap.iter().position(|&x| x == ol)) else { continue };
                let got: Vec<usize> = g.copper_cells(it, li).into_iter().filter(|&f| g.mask[k][f] == FREE || g.mask[k][f] == ni).collect();
                if got.is_empty() && it.kind == ItemKind::Pad {
                    if let Some(f) = nearest(&g, it, li, k, ni) {
                        let c = it.shape.centroid();
                        stub.insert(f, (crate::geom::snap(c.0), crate::geom::snap(c.1)));
                        cs.insert(f);
                    }
                }
                cs.extend(got);
            }
            cells.push(cs.into_iter().collect::<Vec<_>>());
        }
        if comps.len() < 2 {
            continue;
        }
        let rg: Vec<usize> = match &reach {
            Some(r) => r
                .nets
                .get(n)
                .map(|nr| {
                    let mut v = nr.group.clone();
                    for &c in &nr.stuck {
                        if c < v.len() {
                            v[c] = ANY;
                        }
                    }
                    v
                })
                .unwrap_or_else(|| vec![0; comps.len()]),
            None => vec![0; comps.len()],
        };
        let rg = if rg.len() == comps.len() { rg } else { vec![0; comps.len()] };
        let ex_vias: Vec<P> = m.vias.iter().filter(|v| v.net == *n).map(|v| (v.x, v.y)).collect();
        nets.push(NetSt { name: n.clone(), k, ni, comps: cells, reach: rg, stub, paths: vec![], next_id: 0, forbid: HashSet::new(), forbid_v: HashSet::new(), dead: BTreeSet::new(), level: 0, ex_vias });
    }
    charge(ctx, work);
    if nets.is_empty() {
        return Ok(b.clone());
    }
    let mut e = Eng {
        cfg,
        g: &g,
        obs: &obs,
        rules: &rules,
        st: State::new(g.l, g.ny, g.nx),
        ks: Ks { kt, kvt, kvv, kr, kd },
        khh,
        hh_back,
        corr,
        nets,
        pads: general::pad_sites(&obs),
        pres: cfg.pres0,
        rad,
        reach: cfg.reach,
        lg: vec![],
        touched: BTreeSet::new(),
    };
    let order: Vec<usize> = (0..e.nets.len()).collect();
    let mut best: Option<Snap> = None;
    let mut todo = order.clone();
    let mut it = 0usize;
    let mut last_gain = 0usize;
    // wall seconds (events only): routing, conflicts, legalising, setup
    let mut tm = [0f64; 4];
    tm[3] = t_setup.elapsed().as_secs_f64();
    let mut log = vec![];
    while it < cfg.iters {
        if ctx.budget.exhausted() {
            break;
        }
        e.pres = (cfg.pres0 * cfg.pres_growth.powi(it as i32)).min(cfg.pres_max);
        let t0 = std::time::Instant::now();
        let ran = e.route_nets(&todo, false, ctx);
        tm[0] += t0.elapsed().as_secs_f64();
        let t0 = std::time::Instant::now();
        let conf = e.conflicts(true, ctx);
        tm[1] += t0.elapsed().as_secs_f64();
        log.push(serde_json::json!({"it": it, "todo": todo.len(), "conflicts": conf.len(), "used": ctx.budget.used()}));
        it += 1;
        if !ran {
            break;
        }
        let checkpoint = conf.is_empty() || it % cfg.legal_every.max(1) == 0;
        if checkpoint {
            let t0 = std::time::Instant::now();
            let s = e.legalise(&order, ctx);
            tm[2] += t0.elapsed().as_secs_f64();
            if better_snap(&s, &best) {
                best = Some(s);
                last_gain = it;
            }
            if it - last_gain >= cfg.stall {
                break;
            }
        } else {
            let touched = e.rip_paths(&conf);
            let _ = touched;
        }
        if !cfg.persist && it % cfg.round_iters.max(1) == 0 {
            // pathfinder-v1-like round: history gone, everything re-routed
            e.st.hist.iter_mut().for_each(|h| *h = 0.0);
            let all: Vec<(usize, u32)> = e.nets.iter().enumerate().flat_map(|(ni, n)| n.paths.iter().map(move |p| (ni, p.id))).collect();
            e.rip_paths(&all);
            e.nets.iter_mut().for_each(|n| n.level = 0);
        }
        let t0 = std::time::Instant::now();
        let cand: Vec<usize> = order.iter().copied().filter(|n| e.touched.contains(n)).collect();
        e.touched.clear();
        todo = e.open_nets(&cand);
        tm[1] += t0.elapsed().as_secs_f64();
        if todo.is_empty() {
            break;
        }
    }
    let s = e.legalise(&order, ctx);
    if better_snap(&s, &best) {
        best = Some(s);
    }
    {
        // what is left: joins Reach allows (dead on the masks, or lost to congestion) vs joins that need a rip
        let (mut miss_r, mut miss_u, mut empty) = (0usize, 0usize, 0usize);
        for ns in &e.nets {
            let gs = ns.groups(&g);
            let lv: Vec<&Grp> = gs.iter().filter(|x| !x.cells.is_empty() && !x.comps.is_empty()).collect();
            empty += gs.len() - lv.len();
            let mut d = conn::Dsu::new(lv.len());
            for i in 0..lv.len() {
                for j in i + 1..lv.len() {
                    if reach_ok(&lv[i].reach, &lv[j].reach) {
                        d.union(i, j);
                    }
                }
            }
            let cls = (0..lv.len()).map(|i| d.find(i)).collect::<BTreeSet<_>>().len();
            miss_u += cls.saturating_sub(1);
            miss_r += lv.len() - cls;
        }
        ctx.event("negotiate-v2", "phase_a", serde_json::json!({"iters": log, "missing": best.as_ref().map(|s| s.missing), "vias": best.as_ref().map(|s| s.vias),
            "left_reachable": miss_r, "legalise": e.lg, "wall": tm.iter().map(|x| (x * 100.0).round() / 100.0).collect::<Vec<_>>(), "left_unreachable": miss_u, "left_no_cells": empty}));
    }
    let Some(best) = best else { return Ok(b.clone()) };
    if best.routes.is_empty() {
        return Ok(b.clone());
    }
    let ed = general::Edits { engine: "negotiate-v2".into(), rip_mode: "none".into(), routes: best.routes.clone(), no_merge: true, ..Default::default() };
    let out = b.try_apply(&ed)?;
    Ok(out)
}

// ---------------------------------------------------------------------------------------------------------------
// phase B

fn items(b: &Board) -> u64 {
    let m = b.model();
    (m.tracks.len() + m.vias.len() + m.footprints.iter().map(|f| f.pads.len()).sum::<usize>()) as u64 + 1
}

/// `cand` is better than `cur` and loses no complete net
fn better(cand: &Score, cur: &Score) -> bool {
    cand.cmp(cur) == std::cmp::Ordering::Less && cand.per_net.keys().all(|n| cur.per_net.contains_key(n))
}

fn phase_b(b: &Board, ctx: &Ctx, cfg: &Cfg) -> anyhow::Result<Board> {
    let t_b = std::time::Instant::now();
    let rules = ctx.rules(b);
    let mut cur = b.clone();
    let mut sc = score::fast(&cur, ctx);
    let mut fails = window::failed_connections(&cur, ctx);
    fails.sort_by(|a, b| crate::geom::dist(a.a, a.b).total_cmp(&crate::geom::dist(b.a, b.b)).then_with(|| a.net.cmp(&b.net)));
    let step = window::grid_step(&cur, &rules);
    let bb = cur.model().outline_bbox;
    let n = fails.len().min(cfg.max_tx);
    let mut tried = 0usize;
    let mut kept = 0usize;
    for (i, f) in fails.into_iter().take(n).enumerate() {
        if ctx.budget.exhausted() {
            break;
        }
        if !sc.per_net.contains_key(&f.net) {
            continue;
        }
        let rect = window::window_around(&f, step, cfg.margin_steps, bb);
        if !charge(ctx, items(&cur)) {
            break;
        }
        let (small, map) = window::crop_with(&cur, rect, &CropOpts { layers: None, joins: Joins::All }, rules.clone());
        let left = ctx.budget.remaining();
        let units = (left / (n - i).max(4) as u64).max(left / 64).min(left);
        let sctx = Ctx { cfg: ctx.cfg.clone(), seed: mix_seed(ctx.seed, 7000 + i as u64), budget: ctx.budget.sub(units), ir: Arc::new(IrCache::new()), log: ctx.log.clone() };
        let s0 = score::fast(&small, &sctx);
        if !s0.per_net.contains_key(&f.net) {
            continue;
        }
        let Some(bl) = rip::blockers(&small, &sctx, &f.net, None, 50.0) else { continue };
        if bl.nets.is_empty() || bl.nets.len() > cfg.rip_cap {
            continue;
        }
        tried += 1;
        let rip_nets: Vec<String> = bl.nets.keys().cloned().collect();
        let Ok(ripped) = small.try_apply(&general::Edits { engine: "negotiate-v2-rip".into(), rip_nets: rip_nets.clone(), rip_mode: "existing".into(), ..Default::default() }) else { continue };
        let mut order = vec![f.net.clone()];
        order.extend(rip_nets.iter().filter(|x| **x != f.net).cloned());
        let inner = Cfg { rip: false, corridors: false, ..cfg.clone() };
        let Ok(solved) = phase_a(&ripped, &sctx, &inner, Some(&order)) else { continue };
        let s1 = score::fast(&solved, &sctx);
        if !better(&s1, &s0) {
            continue;
        }
        let Ok(cand) = window::try_splice(&cur, &solved, &map) else { continue };
        let s2 = score::fast(&cand, ctx);
        if better(&s2, &sc) {
            ctx.event("negotiate-v2", "rip", serde_json::json!({"net": f.net, "ripped": rip_nets, "unrouted": s2.unrouted}));
            cur = cand;
            sc = s2;
            kept += 1;
        }
    }
    ctx.event("negotiate-v2", "phase_b", serde_json::json!({"tried": tried, "kept": kept, "fails": n, "wall": (t_b.elapsed().as_secs_f64() * 100.0).round() / 100.0}));
    Ok(cur)
}

impl Stage for NegotiateV2 {
    fn name(&self) -> &str {
        &self.name
    }
    fn kind(&self) -> Kind {
        Kind::Route
    }
    fn run(&self, b: &Board, ctx: &Ctx) -> anyhow::Result<Board> {
        let s_in = score::fast(b, ctx);
        if s_in.signal_unrouted == 0 {
            return Ok(b.clone());
        }
        let total = ctx.budget.remaining();
        let a_units = if self.cfg.rip { (total as f64 * self.cfg.phase_a_share) as u64 } else { total };
        let actx = ctx.with_budget(ctx.budget.sub(a_units));
        let mut cur = phase_a(b, &actx, &self.cfg, None)?;
        if self.cfg.rip && !ctx.budget.exhausted() {
            cur = phase_b(&cur, ctx, &self.cfg)?;
        }
        let s_out = score::fast(&cur, ctx);
        Ok(if better(&s_out, &s_in) { cur } else { b.clone() })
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
    fn routes_the_simple_fixtures() {
        for f in [fixtures::two_nets(), fixtures::crossing(), fixtures::crossing_n(4, 2.0)] {
            let b = Board::new(f);
            let out = NegotiateV2::default().run(&b, &Ctx::plain(0)).unwrap();
            assert!(unrouted(&out) < unrouted(&b));
        }
    }

    #[test]
    fn no_change_on_routed_and_empty() {
        for f in [fixtures::routed(), fixtures::empty_netlist()] {
            let b = Board::new(f);
            assert_eq!(NegotiateV2::default().run(&b, &Ctx::plain(0)).unwrap().hex(), b.hex());
        }
    }

    #[test]
    fn ablations_run() {
        let b = Board::new(fixtures::crossing_n(6, 2.0));
        for a in ablations() {
            let out = a.run(&b, &Ctx::plain(1)).unwrap();
            assert!(unrouted(&out) <= unrouted(&b), "{}", a.name);
        }
    }

    #[test]
    fn ktab_matches_kernel() {
        let k = crate::route::grid::kernel(2.5);
        let t = KTab::new(&k);
        for dy in -4..=4 {
            for dx in -4..=4 {
                assert_eq!(t.has(dy, dx), (dy, dx) != (0, 0) && k.contains(&(dy, dx)));
            }
        }
    }
}
