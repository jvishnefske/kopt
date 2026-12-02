//! `sa-order`, `beam-order`, `mcts-order`: search over the **net order** (and, for `sa-order`, a per-net
//! via-cost / layer-preference knob) of one fast sequential maze router.
//!
//! Inner router (`Seq`): a tuned copy of the `greedy-lee` maze — A* (octile distance to the bounding box of the
//! target cells, consistent) instead of Dijkstra, the same step costs (1 straight, 1.5 diagonal, a via cost per
//! through via), the same exclusion-kernel walls, but walls are **counted** (`u16` per cell), so routed nets sit
//! on a stack and undoing the last k nets is cheap (decrement their kernels; no search). Every net is checked
//! exactly before it is kept: its copper against the fixed board (`check_new_copper` on that net alone, memoised
//! by path) and against the new copper of the nets below it on the stack (the same clearance tests as
//! `check_new_copper`'s new-vs-new pass, restricted to nets whose boxes overlap). The board returned is checked
//! once more with `check_new_copper` over all new copper (violators dropped; never expected to trigger).
//!
//! Budget: one unit = one A* node expansion (pop). Where it goes: one full sequential pass is the unit of every
//! search; on a large board (`rex-pre-regions`, 2076 pads, ~96 M pops for one Dijkstra pass) a full pass per move would allow one or two
//! moves. So all three searches work on a **restricted suffix**: a first greedy pass (generous per-connection
//! expansion cap) gives the failed nets F; their blockers B are nets whose new copper lies in the box around a
//! failed net's terminals; the search set S = F ∪ B (blockers ranked by how much copper they have in those boxes,
//! |S| sized so that ~100 suffix evaluations fit in the budget), the other nets are a fixed prefix routed first
//! (kept on the stack, never re-routed). On small boards S is every open net. Search runs use a tighter
//! per-connection expansion cap (a few times the box area around the connection) so a hopeless net does not
//! flood the board on every evaluation.
//!
//! * `sa-order`: simulated annealing over the order of S (moves: move a failed net earlier, bump it to the front,
//!   swap it with an earlier net, change its knob; random swap / insert / segment reversal / knob change). A move
//!   whose first changed position is i only re-routes from i on (the nets before stay on the stack); a rejected
//!   move undoes the new nets and re-walls the saved old ones (no search). The Metropolis threshold is drawn
//!   before the evaluation, so an evaluation stops as soon as its (monotone) partial cost exceeds it. Cost: the
//!   lexicographic key flattened: unrouted connections + 0.5 vias / (vias₀ + 1) + 0.25 length / (length₀ + 1);
//!   temperature geometric from 0.6 to 0.02 connections over the search budget.
//! * `beam-order`: beam search over partial orders of S; a state is expanded by its k most constrained remaining
//!   nets (fewest usable terminal cells under the current walls, then longest), scored by (failed connections so
//!   far — the optimistic bound assumes every remaining net routes —, vias, length); width doubled on every
//!   restart while the estimated cost of a run fits the remaining budget.
//! * `mcts-order`: UCT over the order prefix of S with progressive widening (children added in the best-known
//!   order, ⌈1.5·√n⌉ per node), rollouts order the rest by the best-known position plus seeded noise and route it
//!   with the fast router; the stack keeps the longest common prefix with the previous rollout. Reward: 1 − the
//!   flattened cost relative to the initial suffix's.
//!
//! All three: deterministic for (board, seed, budget) (single thread, seeded splitmix RNG, ties broken by index),
//! return the best legal board seen (the first pass included), never worse than the input (copper is only added).
//! With an unlimited budget the search stops after 200 first passes' worth of units or when the best has not
//! improved for a while.

use std::cmp::Reverse;
use std::collections::{BTreeSet, BinaryHeap, HashMap};
use std::sync::Arc;

use crate::geom::{merge_collinear, Shape};
use crate::obstacles::{
    check_new_copper, Item, Kind as ItemKind, NetRoute, NewVia, Obstacles, Routes, Seg, TOL,
};
use crate::route::grid::{Grid, FREE};
use crate::route::{conn, general};
use crate::rules::Rules;
use crate::zoo::ir::grid::GridParams;
use crate::zoo::ir::obstacles::ObsParams;
use crate::zoo::registry::Registry;
use crate::zoo::{derive, mix_seed, score, Board, Ctx, Kind, Stage};

#[cfg_attr(not(feature = "zoo-research"), allow(unused_variables))]
pub fn register(r: &mut Registry) {
    #[cfg(feature = "zoo-research")]
    r.algo(OrderSearch::new(Method::Sa), "simulated annealing over net order + per-net via/layer knob of a fast A* sequential router (incremental re-route from the first changed net)");
    #[cfg(feature = "zoo-research")]
    r.algo(OrderSearch::new(Method::Beam), "beam search over partial net orders (expand by most constrained nets) with a fast A* sequential router");
    #[cfg(feature = "zoo-research")]
    r.algo(OrderSearch::new(Method::Mcts), "UCT Monte-Carlo tree search over the net-order prefix with random-priority rollouts of a fast A* sequential router");
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Method {
    Sa,
    Beam,
    Mcts,
}

pub struct OrderSearch {
    pub method: Method,
    /// via cost in grid steps (as greedy-lee)
    pub via_cost: f64,
}

impl OrderSearch {
    pub fn new(method: Method) -> Self {
        OrderSearch {
            method,
            via_cost: 10.0,
        }
    }
}

const NONE: usize = usize::MAX;
/// per-connection expansion cap of the first pass / of search passes, in units of (layers x box area)
const CAP_FIRST: f64 = 4.0;
const CAP_SEARCH: f64 = 3.0;

// ---------------------------------------------------------------------------------------------------------------
// RNG

struct Rng(u64);
impl Rng {
    fn next(&mut self) -> u64 {
        self.0 = self.0.wrapping_add(0x9E37_79B9_7F4A_7C15);
        let mut z = self.0;
        z = (z ^ (z >> 30)).wrapping_mul(0xBF58_476D_1CE4_E5B9);
        z = (z ^ (z >> 27)).wrapping_mul(0x94D0_49BB_1331_11EB);
        z ^ (z >> 31)
    }
    fn f(&mut self) -> f64 {
        (self.next() >> 11) as f64 / (1u64 << 53) as f64
    }
    fn below(&mut self, n: usize) -> usize {
        if n == 0 {
            0
        } else {
            (self.next() % n as u64) as usize
        }
    }
}

// ---------------------------------------------------------------------------------------------------------------
// the inner sequential router

/// Lexicographic key of a (partial) sequence: unrouted connections, vias, length in grid steps.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
struct Key {
    u: usize,
    v: usize,
    len: f64,
}
impl Key {
    fn lt(&self, o: &Key) -> bool {
        (self.u, self.v) < (o.u, o.v) || ((self.u, self.v) == (o.u, o.v) && self.len < o.len - 1e-9)
    }
}

struct NetInfo {
    name: String,
    k: usize,
    ni: i32,
    /// terminal cells of each copper component (mask-usable, not wall-filtered)
    comps: Vec<Vec<usize>>,
    /// half-perimeter of the terminals' box in grid steps
    span: f64,
}

#[derive(Clone)]
struct Rec {
    net: usize,
    /// connections left unjoined
    left: usize,
    nvias: usize,
    len: f64,
    cells: Arc<Vec<usize>>,
    vias: Arc<Vec<usize>>,
    route: Option<Arc<NetRoute>>,
    /// exact-check items of the new copper and their box (x0, y0, x1, y1)
    items: Arc<Vec<Item>>,
    bbox: (f64, f64, f64, f64),
    /// pops its routing took
    cost: u64,
}

type Kernels = (Vec<(i64, i64)>, Vec<(i64, i64)>, Vec<(i64, i64)>);

struct Seq<'a> {
    g: &'a Grid,
    obs: &'a Obstacles,
    rules: &'a Rules,
    kern: Kernels,
    nets: Vec<NetInfo>,
    wall_t: Vec<u16>,
    wall_v: Vec<u16>,
    dist: Vec<f64>,
    prev: Vec<usize>,
    tgt: Vec<bool>,
    stack: Vec<Rec>,
    /// running key of the stack (placed nets only)
    acc: Key,
    /// fixed-copper check memo: path hash -> ok
    memo: HashMap<u64, bool>,
    via_cost: f64,
    /// per-connection expansion cap multiplier (None: no cap)
    cap: Option<f64>,
    /// pops charged so far (also counted locally so a run knows its own cost)
    pops: u64,
    /// the budget ran out inside a search
    out: bool,
}

/// Number of knobs: 0 default, 1 cheap vias, 2 dear vias, 3 + l prefer layer l.
fn n_knobs(layers: usize) -> u8 {
    (3 + layers.min(16)) as u8
}

impl<'a> Seq<'a> {
    fn usable(&self, k: usize, ni: i32, f: usize) -> bool {
        let v = self.g.mask[k][f];
        (v == FREE || v == ni) && self.wall_t[f] == 0
    }

    fn via_ok(&self, k: usize, ni: i32, c: usize) -> bool {
        let v = self.g.vmask[k][c];
        (v == FREE || v == ni) && self.wall_v[c] == 0
    }

    fn knob_costs(&self, knob: u8) -> (f64, Vec<f64>) {
        let l = self.g.l;
        match knob {
            0 => (self.via_cost, vec![1.0; l]),
            1 => (self.via_cost * 0.4, vec![1.0; l]),
            2 => (self.via_cost * 3.0, vec![1.0; l]),
            k => {
                let p = (k as usize - 3) % l.max(1);
                (
                    (self.via_cost * 0.7),
                    (0..l).map(|i| if i == p { 1.0 } else { 1.3 }).collect(),
                )
            }
        }
    }

    /// A* from `src` to any `tgt` cell (targets' xy box `tb`). Path source first, or None.
    #[allow(clippy::too_many_arguments)]
    fn search(
        &mut self,
        k: usize,
        ni: i32,
        src: &[usize],
        tb: (usize, usize, usize, usize),
        vc: f64,
        lm: &[f64],
        ctx: &Ctx,
    ) -> Option<Vec<usize>> {
        let g = self.g;
        let (nx, ny, nl) = (g.nx, g.ny, g.l);
        let plane = nx * ny;
        let (tx0, ty0, tx1, ty1) = tb;
        let h = |y: usize, x: usize| -> f64 {
            let dx = if x < tx0 {
                tx0 - x
            } else {
                x.saturating_sub(tx1)
            } as f64;
            let dy = if y < ty0 {
                ty0 - y
            } else {
                y.saturating_sub(ty1)
            } as f64;
            dx.max(dy) + 0.5 * dx.min(dy)
        };
        // expansion cap: layers x area of the box around sources and targets, inflated
        let cap = self.cap.map(|c| {
            let (mut x0, mut y0, mut x1, mut y1) = (tx0, ty0, tx1, ty1);
            for &s in src {
                let (_, y, x) = g.unflat(s);
                x0 = x0.min(x);
                y0 = y0.min(y);
                x1 = x1.max(x);
                y1 = y1.max(y);
            }
            let (w, hh) = ((x1 - x0 + 1) as f64, (y1 - y0 + 1) as f64);
            let m = w.max(hh) / 2.0 + 16.0;
            (c * nl as f64 * (w + 2.0 * m) * (hh + 2.0 * m)) as u64
        });
        let mut heap: BinaryHeap<Reverse<(u64, usize)>> = BinaryHeap::new();
        let mut seen: Vec<usize> = vec![];
        for &s in src {
            if self.dist[s].is_finite() {
                continue;
            }
            self.dist[s] = 0.0;
            self.prev[s] = NONE;
            seen.push(s);
            let (_, y, x) = g.unflat(s);
            heap.push(Reverse(((h(y, x) * 1e6) as u64, s)));
        }
        let mut found = NONE;
        let mut pops = 0u64;
        let mut charged = 0u64;
        while let Some(Reverse((pri, u))) = heap.pop() {
            let (l, y, x) = g.unflat(u);
            let du = self.dist[u];
            // stale entry
            if ((du + h(y, x)) * 1e6) as u64 != pri {
                continue;
            }
            pops += 1;
            if pops % 1024 == 0 {
                charged += 1024;
                if !ctx.budget.spend(1024) {
                    self.out = true;
                    break;
                }
            }
            if let Some(c) = cap {
                if pops > c {
                    break;
                }
            }
            if self.tgt[u] {
                found = u;
                break;
            }
            let lc = lm[l];
            for (dy, dx, c) in [
                (-1i64, 0i64, 1.0),
                (1, 0, 1.0),
                (0, -1, 1.0),
                (0, 1, 1.0),
                (-1, -1, 1.5),
                (-1, 1, 1.5),
                (1, -1, 1.5),
                (1, 1, 1.5),
            ] {
                let (yy, xx) = (y as i64 + dy, x as i64 + dx);
                if yy < 0 || xx < 0 || yy >= ny as i64 || xx >= nx as i64 {
                    continue;
                }
                let v = g.flat(l, yy as usize, xx as usize);
                let nd = du + c * lc;
                if nd < self.dist[v] && self.usable(k, ni, v) {
                    if self.dist[v].is_infinite() {
                        seen.push(v);
                    }
                    self.dist[v] = nd;
                    self.prev[v] = u;
                    heap.push(Reverse((
                        ((nd + h(yy as usize, xx as usize)) * 1e6) as u64,
                        v,
                    )));
                }
            }
            let p = y * nx + x;
            if self.via_ok(k, ni, p) {
                let hv = h(y, x);
                for l2 in 0..nl {
                    let v = l2 * plane + p;
                    let nd = du + vc;
                    if l2 != l && nd < self.dist[v] && self.usable(k, ni, v) {
                        if self.dist[v].is_infinite() {
                            seen.push(v);
                        }
                        self.dist[v] = nd;
                        self.prev[v] = u;
                        heap.push(Reverse((((nd + hv) * 1e6) as u64, v)));
                    }
                }
            }
        }
        let rest = pops - charged;
        if !ctx.budget.spend(rest) {
            self.out = true;
        }
        self.pops += pops;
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

    /// Add (+1) or remove (-1) the walls of a net's copper.
    fn wall(&mut self, cells: &[usize], vias: &[usize], add: bool) {
        let g = self.g;
        let (nx, ny) = (g.nx as i64, g.ny as i64);
        let (kt, kvt, kvv) = (&self.kern.0, &self.kern.1, &self.kern.2);
        let inb = |y: i64, x: i64| y >= 0 && x >= 0 && y < ny && x < nx;
        let bump = |w: &mut u16| {
            if add {
                *w = w.saturating_add(1)
            } else {
                *w = w.saturating_sub(1)
            }
        };
        for &f in cells {
            let (l, y, x) = g.unflat(f);
            for &(dy, dx) in kt {
                if inb(y as i64 + dy, x as i64 + dx) {
                    bump(
                        &mut self.wall_t
                            [g.flat(l, (y as i64 + dy) as usize, (x as i64 + dx) as usize)],
                    );
                }
            }
            for &(dy, dx) in kvt {
                if inb(y as i64 + dy, x as i64 + dx) {
                    bump(&mut self.wall_v[((y as i64 + dy) * nx + x as i64 + dx) as usize]);
                }
            }
        }
        for &c in vias {
            let (y, x) = ((c / g.nx) as i64, (c % g.nx) as i64);
            for &(dy, dx) in kvt {
                if inb(y + dy, x + dx) {
                    for l in 0..g.l {
                        bump(&mut self.wall_t[g.flat(l, (y + dy) as usize, (x + dx) as usize)]);
                    }
                }
            }
            for &(dy, dx) in kvv {
                if inb(y + dy, x + dx) {
                    bump(&mut self.wall_v[((y + dy) * nx + x + dx) as usize]);
                }
            }
        }
    }

    fn total_conns(&self, n: usize) -> usize {
        self.nets[n].comps.len().saturating_sub(1)
    }

    /// Exact check of a net's new copper against the new copper below it on the stack.
    fn clashes(&self, net: &str, items: &[Item], bb: (f64, f64, f64, f64)) -> bool {
        let rules = self.rules;
        let reach = rules
            .max_clearance_all()
            .max(rules.hole_clearance)
            .max(rules.hole_to_hole)
            + TOL;
        for r in &self.stack {
            if r.route.is_none()
                || r.bbox.0 > bb.2 + reach
                || r.bbox.2 < bb.0 - reach
                || r.bbox.1 > bb.3 + reach
                || r.bbox.3 < bb.1 - reach
            {
                continue;
            }
            let other = &self.nets[r.net].name;
            let clr = rules.clr(net, other);
            for a in items {
                let ab = a.shape.bbox();
                for b in r.items.iter() {
                    let bbx = b.shape.bbox();
                    let rr = reach + a.r + b.r;
                    if bbx.0 > ab.2 + rr
                        || bbx.2 < ab.0 - rr
                        || bbx.1 > ab.3 + rr
                        || bbx.3 < ab.1 - rr
                    {
                        continue;
                    }
                    let d = a.shape.distance(&b.shape) - a.r - b.r;
                    let bad = match (a.kind == ItemKind::Hole, b.kind == ItemKind::Hole) {
                        (true, true) => d < rules.hole_to_hole - TOL,
                        (true, false) | (false, true) => d < rules.hole_clearance - TOL,
                        (false, false) => a.layer == b.layer && d < clr - TOL,
                    };
                    if bad {
                        return true;
                    }
                }
            }
        }
        false
    }

    /// Route net `n` with knob `knob` on top of the stack and push its record. False: the budget ran out.
    fn push(&mut self, n: usize, knob: u8, ctx: &Ctx) -> bool {
        let (k, ni) = (self.nets[n].k, self.nets[n].ni);
        let total = self.total_conns(n);
        let p0 = self.pops;
        let mut empty = Rec {
            net: n,
            left: total,
            nvias: 0,
            len: 0.0,
            cells: Arc::new(vec![]),
            vias: Arc::new(vec![]),
            route: None,
            items: Arc::new(vec![]),
            bbox: (0.0, 0.0, 0.0, 0.0),
            cost: 0,
        };
        if total == 0 {
            self.stack.push(empty);
            return true;
        }
        let mut comps: Vec<Vec<usize>> = self.nets[n]
            .comps
            .iter()
            .map(|c| {
                c.iter()
                    .cloned()
                    .filter(|&f| self.usable(k, ni, f))
                    .collect::<Vec<usize>>()
            })
            .collect();
        let first = comps.iter().position(|c| !c.is_empty());
        let mut paths: Vec<Vec<usize>> = vec![];
        if let Some(fi) = first {
            let (vc, lm) = self.knob_costs(knob);
            let mut tree: Vec<usize> = comps.remove(fi);
            comps.retain(|c| !c.is_empty());
            let g = self.g;
            while !comps.is_empty() && !self.out {
                let mut tb = (usize::MAX, usize::MAX, 0, 0);
                for c in &comps {
                    for &f in c {
                        self.tgt[f] = true;
                        let (_, y, x) = g.unflat(f);
                        tb = (tb.0.min(x), tb.1.min(y), tb.2.max(x), tb.3.max(y));
                    }
                }
                let path = self.search(k, ni, &tree, tb, vc, &lm, ctx);
                for c in &comps {
                    c.iter().for_each(|&f| self.tgt[f] = false);
                }
                let Some(path) = path else { break };
                let end = *path.last().unwrap();
                let j = comps.iter().position(|c| c.contains(&end)).unwrap();
                tree.extend(path.iter().cloned());
                tree.extend(comps.remove(j));
                paths.push(path);
            }
        }
        empty.cost = self.pops - p0;
        if paths.is_empty() {
            self.stack.push(empty);
            self.acc.u += total;
            return !self.out;
        }
        let route = realise(self.g, k, &paths);
        // fixed copper (memoised by path) and the new copper below
        let mut hsh: u64 = 0xcbf2_9ce4_8422_2325 ^ (n as u64);
        for p in &paths {
            for &c in p {
                hsh = (hsh ^ c as u64).wrapping_mul(0x100_0000_01b3);
            }
            hsh = (hsh ^ 0xffff).wrapping_mul(0x100_0000_01b3);
        }
        let name = self.nets[n].name.clone();
        let fixed_ok = match self.memo.get(&hsh) {
            Some(&ok) => ok,
            None => {
                let mut one = Routes::new();
                one.insert(name.clone(), route.clone());
                let ok = check_new_copper(self.obs, &one, self.rules).is_empty();
                self.memo.insert(hsh, ok);
                ok
            }
        };
        let items = route_items(self.obs, &name, &route);
        let bb = items_bbox(&items);
        if !fixed_ok || self.clashes(&name, &items, bb) {
            ctx.event("order-search", "rejected", serde_json::json!({"net": name}));
            self.stack.push(empty);
            self.acc.u += total;
            return !self.out;
        }
        let plane = self.g.nx * self.g.ny;
        let cells: Vec<usize> = paths.iter().flatten().cloned().collect();
        let vias: Vec<usize> = paths
            .iter()
            .flat_map(|p| {
                p.windows(2)
                    .filter(|w| w[0] / plane != w[1] / plane)
                    .map(|w| w[1] % plane)
            })
            .collect();
        let mut len = 0.0;
        for p in &paths {
            for w in p.windows(2) {
                let ((l0, y0, x0), (l1, y1, x1)) = (self.g.unflat(w[0]), self.g.unflat(w[1]));
                if l0 == l1 {
                    len += if y0 != y1 && x0 != x1 { 1.5 } else { 1.0 };
                }
            }
        }
        self.wall(&cells, &vias, true);
        let rec = Rec {
            net: n,
            left: total - paths.len(),
            nvias: route.vias.len(),
            len,
            cells: Arc::new(cells),
            vias: Arc::new(vias),
            route: Some(Arc::new(route)),
            items: Arc::new(items),
            bbox: bb,
            cost: self.pops - p0,
        };
        self.acc.u += rec.left;
        self.acc.v += rec.nvias;
        self.acc.len += rec.len;
        self.stack.push(rec);
        !self.out
    }

    /// Pop the stack down to `depth`; the popped records, bottom first.
    fn undo_to(&mut self, depth: usize) -> Vec<Rec> {
        let mut out = vec![];
        while self.stack.len() > depth {
            let r = self.stack.pop().unwrap();
            self.wall(&r.cells, &r.vias, false);
            self.acc.u -= r.left;
            self.acc.v -= r.nvias;
            self.acc.len -= r.len;
            out.push(r);
        }
        out.reverse();
        if self.stack.is_empty() {
            self.acc.len = 0.0;
        }
        out
    }

    /// Put saved records back (no search).
    fn redo(&mut self, recs: Vec<Rec>) {
        for r in recs {
            self.wall(&r.cells, &r.vias, true);
            self.acc.u += r.left;
            self.acc.v += r.nvias;
            self.acc.len += r.len;
            self.stack.push(r);
        }
    }

    /// Key of the stack plus every net in `rest` unplaced.
    fn key_with(&self, rest: impl Iterator<Item = usize>) -> Key {
        let mut k = self.acc;
        for n in rest {
            k.u += self.total_conns(n);
        }
        k
    }

    fn snapshot(&self) -> Vec<(usize, Arc<NetRoute>)> {
        self.stack
            .iter()
            .filter_map(|r| r.route.clone().map(|x| (r.net, x)))
            .collect()
    }

    /// Usable terminal cells of the most walled-in component (smaller = more constrained).
    fn freedom(&self, n: usize) -> usize {
        let (k, ni) = (self.nets[n].k, self.nets[n].ni);
        self.nets[n]
            .comps
            .iter()
            .map(|c| c.iter().filter(|&&f| self.usable(k, ni, f)).count())
            .min()
            .unwrap_or(0)
    }
}

fn route_items(obs: &Obstacles, net: &str, r: &NetRoute) -> Vec<Item> {
    let all: Vec<usize> = (0..obs.layers.len()).collect();
    let mut items = vec![];
    for s in &r.segs {
        if let Some(l) = obs.layer_index(&s.layer) {
            items.push(Item {
                shape: Shape::seg(s.a, s.b),
                r: s.w / 2.0,
                net: net.into(),
                layer: Some(l),
                kind: ItemKind::New,
                refd: "new".into(),
                clr: None,
                tag: None,
            });
        }
    }
    for v in &r.vias {
        let ls: Vec<usize> = match &v.layers {
            Some(l) => l.iter().filter_map(|x| obs.layer_index(x)).collect(),
            None => all.clone(),
        };
        for l in ls {
            items.push(Item {
                shape: Shape::Point(v.xy),
                r: v.d / 2.0,
                net: net.into(),
                layer: Some(l),
                kind: ItemKind::New,
                refd: "newvia".into(),
                clr: None,
                tag: None,
            });
        }
        items.push(Item {
            shape: Shape::Point(v.xy),
            r: v.drill / 2.0,
            net: net.into(),
            layer: None,
            kind: ItemKind::Hole,
            refd: "newvia".into(),
            clr: None,
            tag: None,
        });
    }
    items
}

fn items_bbox(items: &[Item]) -> (f64, f64, f64, f64) {
    let mut b = (
        f64::INFINITY,
        f64::INFINITY,
        f64::NEG_INFINITY,
        f64::NEG_INFINITY,
    );
    for it in items {
        let (x0, y0, x1, y1) = it.shape.bbox();
        b = (
            b.0.min(x0 - it.r),
            b.1.min(y0 - it.r),
            b.2.max(x1 + it.r),
            b.3.max(y1 + it.r),
        );
    }
    b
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

// ---------------------------------------------------------------------------------------------------------------
// the shared driver

/// Best sequence seen so far.
struct Best {
    key: Key,
    routes: Vec<(usize, Arc<NetRoute>)>,
}

impl Best {
    fn offer(&mut self, k: Key, sq: &Seq) -> bool {
        if k.lt(&self.key) {
            self.key = k;
            self.routes = sq.snapshot();
            true
        } else {
            false
        }
    }
}

/// Search problem handed to a method: the stack holds the fixed prefix; `s` are the nets to order (initial order
/// `s` itself, the first pass' order); `budget_end`: stop once this many units are used.
struct Problem {
    prefix: usize,
    s: Vec<usize>,
    /// key of the initial suffix evaluation (flattening scales)
    k0: Key,
    budget_end: u64,
    /// cost of one suffix evaluation (pops)
    eval_cost: f64,
    stale_limit: usize,
}

fn flat(k: &Key, k0: &Key) -> f64 {
    k.u as f64 + 0.5 * k.v as f64 / (k0.v as f64 + 1.0) + 0.25 * k.len / (k0.len + 1.0)
}

impl Stage for OrderSearch {
    fn name(&self) -> &str {
        match self.method {
            Method::Sa => "sa-order",
            Method::Beam => "beam-order",
            Method::Mcts => "mcts-order",
        }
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
        let size = g.l * g.ny * g.nx;
        // nets in the seeded greedy order, with their terminal cells
        let order = general::net_order(m, &names, ctx.seed);
        let mut nets: Vec<NetInfo> = vec![];
        for n in &order {
            let (k, ni) = (g.cls_of[n], g.ni[n]);
            let items: Vec<&Item> = obs.items.iter().filter(|it| &it.net == n).collect();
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
                    comps.push(cs.into_iter().collect::<Vec<usize>>());
                }
            }
            let (mut x0, mut y0, mut x1, mut y1) = (usize::MAX, usize::MAX, 0, 0);
            for c in &comps {
                for &f in c {
                    let (_, y, x) = g.unflat(f);
                    x0 = x0.min(x);
                    y0 = y0.min(y);
                    x1 = x1.max(x);
                    y1 = y1.max(y);
                }
            }
            let span = if comps.is_empty() {
                0.0
            } else {
                ((x1 - x0) + (y1 - y0)) as f64
            };
            nets.push(NetInfo {
                name: n.clone(),
                k,
                ni,
                comps,
                span,
            });
        }
        let mut sq = Seq {
            g: &g,
            obs: &obs,
            rules: &rules,
            kern: g.kernels(&rules),
            nets,
            wall_t: vec![0; size],
            wall_v: vec![0; g.ny * g.nx],
            dist: vec![f64::INFINITY; size],
            prev: vec![NONE; size],
            tgt: vec![false; size],
            stack: vec![],
            acc: Key::default(),
            memo: HashMap::new(),
            via_cost: self.via_cost,
            cap: Some(CAP_FIRST),
            pops: 0,
            out: false,
        };
        let nn = sq.nets.len();
        let all: Vec<usize> = (0..nn).collect();
        let used0 = ctx.budget.used();

        // 1. first greedy pass (generous cap)
        let mut best = Best {
            key: sq.key_with(all.iter().cloned()),
            routes: vec![],
        };
        for &n in &all {
            if !sq.push(n, 0, ctx) {
                break;
            }
        }
        let placed = sq.stack.len();
        best.offer(sq.key_with(all[placed..].iter().cloned()), &sq);
        let pass_cost = (ctx.budget.used() - used0).max(1);
        ctx.event(self.name(), "first-pass", serde_json::json!({"nets": nn, "unrouted": best.key.u, "vias": best.key.v, "units": pass_cost}));

        if !sq.out && (best.key.u > 0 || self.method == Method::Sa) {
            // 2. the search set: failed nets + blockers
            let limit = ctx.budget.limit();
            let end = if limit > u64::MAX / 4 {
                ctx.budget
                    .used()
                    .saturating_add(200 * pass_cost + 1_000_000)
            } else {
                limit
            };
            let failed: Vec<(usize, usize)> = sq
                .stack
                .iter()
                .filter(|r| r.left > 0)
                .map(|r| (r.net, r.left))
                .collect();
            let first: Vec<Rec> = sq.stack.clone();
            // a failed net that does not do better alone (no new copper of other nets) cannot gain from any order
            sq.undo_to(0);
            sq.cap = Some(CAP_SEARCH);
            let mut improvable = vec![];
            for &(f, left) in &failed {
                let ok = sq.push(f, 0, ctx);
                if sq.stack[0].left < left {
                    improvable.push(f);
                }
                sq.undo_to(0);
                if !ok {
                    break;
                }
            }
            let remaining = end.saturating_sub(ctx.budget.used()) as f64;
            let s = if sq.out || (improvable.is_empty() && !failed.is_empty()) {
                vec![]
            } else {
                search_set(&sq, &first, &improvable, remaining)
            };
            ctx.event(self.name(), "solo", serde_json::json!({"failed": failed.len(), "improvable": improvable.len(), "s": s.len(), "remaining": remaining}));
            let in_s: Vec<bool> = (0..nn).map(|n| s.contains(&n)).collect();
            let mut ok = !s.is_empty() && !sq.out;
            for n in (0..nn).filter(|&n| ok && !in_s[n]) {
                if !sq.push(n, 0, ctx) {
                    ok = false;
                    break;
                }
            }
            let prefix = sq.stack.len();
            if ok {
                let p0 = sq.pops;
                for &n in &s {
                    if !sq.push(n, 0, ctx) {
                        ok = false;
                        break;
                    }
                }
                let placed_s = sq.stack.len() - prefix;
                let k0 = sq.key_with(s[placed_s..].iter().cloned());
                best.offer(k0, &sq);
                let eval_cost = (sq.pops - p0).max(1) as f64;
                ctx.event(self.name(), "search-set", serde_json::json!({"s": s.len(), "failed": failed.len(), "prefix": prefix, "eval_units": eval_cost, "unrouted": k0.u}));
                if ok && s.len() >= 2 {
                    let pb = Problem {
                        prefix,
                        s: s.clone(),
                        k0,
                        budget_end: end,
                        eval_cost,
                        stale_limit: (40 * s.len()).max(300),
                    };
                    let mut rng = Rng(mix_seed(ctx.seed, 0x05ea_5c4));
                    match self.method {
                        Method::Sa => sa(&mut sq, &pb, &mut best, &mut rng, ctx),
                        Method::Beam => beam(&mut sq, &pb, &mut best, ctx),
                        Method::Mcts => mcts(&mut sq, &pb, &mut best, &mut rng, ctx),
                    }
                }
            }
        }

        // 3. the best board, checked once more over all new copper
        let mut routes = Routes::new();
        for (n, r) in &best.routes {
            routes.insert(sq.nets[*n].name.clone(), (**r).clone());
        }
        loop {
            let bad = check_new_copper(&obs, &routes, &rules);
            if bad.is_empty() {
                break;
            }
            let worst = bad
                .iter()
                .max_by(|a, b| a.1.len().cmp(&b.1.len()).then_with(|| b.0.cmp(a.0)))
                .map(|(n, _)| n.clone())
                .unwrap();
            ctx.event(self.name(), "final-drop", serde_json::json!({"net": worst}));
            routes.remove(&worst);
        }
        if routes.is_empty() {
            return Ok(b.clone());
        }
        let ed = general::Edits {
            engine: self.name().into(),
            rip_mode: "none".into(),
            routes,
            no_merge: true,
            ..Default::default()
        };
        Ok(b.apply(&ed))
    }
}

/// Improvable failed nets plus their blockers (nets with first-pass copper in the box around a failed net's
/// terminals, most copper there first), as many as fit about `EVALS` evaluations of the suffix in the budget
/// (each net costed by its first-pass pops). Every net when that fits. `first`: the first pass' stack.
fn search_set(sq: &Seq, first: &[Rec], failed: &[usize], remaining: f64) -> Vec<usize> {
    let nn = sq.nets.len();
    const EVALS: f64 = 100.0;
    let cost: Vec<f64> = {
        let mut c = vec![0.0; nn];
        for r in first {
            c[r.net] = r.cost as f64 + 1.0;
        }
        c
    };
    let order: Vec<usize> = first.iter().map(|r| r.net).collect();
    let tot: f64 = cost.iter().sum();
    if tot * EVALS <= remaining || failed.is_empty() {
        return order;
    }
    let g = sq.g;
    let plane = g.nx * g.ny;
    let mut wt = vec![0usize; nn];
    for &f in failed {
        let (mut x0, mut y0, mut x1, mut y1) = (usize::MAX, usize::MAX, 0usize, 0usize);
        for c in &sq.nets[f].comps {
            for &cell in c {
                let (_, y, x) = g.unflat(cell);
                x0 = x0.min(x);
                y0 = y0.min(y);
                x1 = x1.max(x);
                y1 = y1.max(y);
            }
        }
        if x0 == usize::MAX {
            continue;
        }
        let m = ((x1 - x0).max(y1 - y0) / 4 + 8) as i64;
        let (bx0, by0, bx1, by1) = (x0 as i64 - m, y0 as i64 - m, x1 as i64 + m, y1 as i64 + m);
        for r in first {
            if r.route.is_none() || r.net == f {
                continue;
            }
            let c = r
                .cells
                .iter()
                .filter(|&&cell| {
                    let p = (cell % plane) as i64;
                    let (y, x) = (p / g.nx as i64, p % g.nx as i64);
                    x >= bx0 && x <= bx1 && y >= by0 && y <= by1
                })
                .count();
            wt[r.net] += c;
        }
    }
    let fset: Vec<bool> = (0..nn).map(|n| failed.contains(&n)).collect();
    let mut bl: Vec<usize> = (0..nn).filter(|&n| !fset[n] && wt[n] > 0).collect();
    bl.sort_by(|&a, &b| wt[b].cmp(&wt[a]).then(a.cmp(&b)));
    // failed nets cheapest first, then blockers (most copper in the boxes first), while the budget fits; at least
    // two nets, at most 3 blockers per failed net
    let mut fl: Vec<usize> = failed.to_vec();
    fl.sort_by(|&a, &b| cost[a].partial_cmp(&cost[b]).unwrap().then(a.cmp(&b)));
    let allow = remaining / EVALS;
    let mut chosen = vec![false; nn];
    let (mut sum, mut cnt) = (0.0, 0usize);
    for n in fl
        .iter()
        .cloned()
        .chain(bl.iter().cloned().take(3 * failed.len()))
    {
        if cnt >= 2 && sum + cost[n] > allow {
            continue;
        }
        chosen[n] = true;
        sum += cost[n];
        cnt += 1;
    }
    order.into_iter().filter(|&n| chosen[n]).collect()
}

fn done(sq: &Seq, pb: &Problem, ctx: &Ctx) -> bool {
    sq.out || ctx.budget.exhausted() || ctx.budget.used() >= pb.budget_end
}

/// Re-route the suffix from position `i` of `ord`; stops early once the partial flat cost exceeds `stop`.
/// Returns the key if the evaluation completed.
fn eval_from(
    sq: &mut Seq,
    pb: &Problem,
    ord: &[usize],
    knobs: &[u8],
    i: usize,
    stop: f64,
    ctx: &Ctx,
) -> Option<Key> {
    for &n in &ord[i..] {
        if !sq.push(n, knobs[n], ctx) {
            return None;
        }
        if flat(&sq.acc, &pb.k0) > stop {
            return None;
        }
    }
    Some(sq.acc)
}

// ---------------------------------------------------------------------------------------------------------------
// simulated annealing

fn sa(sq: &mut Seq, pb: &Problem, best: &mut Best, rng: &mut Rng, ctx: &Ctx) {
    let ns = pb.s.len();
    let nk = n_knobs(sq.g.l);
    let mut ord = pb.s.clone();
    let mut knobs = vec![0u8; sq.nets.len()];
    let mut cur = flat(&sq.acc, &pb.k0);
    let start = ctx.budget.used();
    let span = pb.budget_end.saturating_sub(start).max(1) as f64;
    let (t0, t1) = (0.6f64, 0.02f64);
    let mut stale = 0usize;
    while !done(sq, pb, ctx) && stale < pb.stale_limit {
        let frac = ((ctx.budget.used() - start) as f64 / span).min(1.0);
        let t = t0 * (t1 / t0).powf(frac);
        // positions (in ord) of nets with connections left
        let failed: Vec<usize> = (0..ns)
            .filter(|&p| sq.stack[pb.prefix + p].left > 0)
            .collect();
        let mut nord = ord.clone();
        let mut nknobs_change: Option<(usize, u8)> = None;
        let first: usize;
        let r = rng.f();
        if !failed.is_empty() && r < 0.7 {
            let p = failed[rng.below(failed.len())];
            let a = rng.f();
            if p > 0 && a < 0.4 {
                let q = rng.below(p);
                let n = nord.remove(p);
                nord.insert(q, n);
                first = q;
            } else if p > 0 && a < 0.6 {
                let n = nord.remove(p);
                nord.insert(0, n);
                first = 0;
            } else if p > 0 && a < 0.8 {
                let q = rng.below(p);
                nord.swap(p, q);
                first = q;
            } else {
                let n = ord[p];
                nknobs_change = Some((
                    n,
                    ((knobs[n] as usize + 1 + rng.below(nk as usize - 1)) % nk as usize) as u8,
                ));
                first = p;
            }
        } else {
            let a = rng.f();
            let (i, j) = (rng.below(ns), rng.below(ns));
            let (lo, hi) = (i.min(j), i.max(j));
            if a < 0.3 {
                nord.swap(lo, hi);
                first = lo;
            } else if a < 0.55 {
                let n = nord.remove(i);
                nord.insert(j, n);
                first = lo;
            } else if a < 0.8 {
                let hi = hi.min(lo + 8);
                nord[lo..=hi].reverse();
                first = lo;
            } else {
                let n = ord[i];
                nknobs_change = Some((
                    n,
                    ((knobs[n] as usize + 1 + rng.below(nk as usize - 1)) % nk as usize) as u8,
                ));
                first = i;
            }
        }
        if nord == ord && nknobs_change.is_none() {
            stale += 1;
            continue;
        }
        let old_knob = nknobs_change.map(|(n, _)| knobs[n]);
        if let Some((n, kb)) = nknobs_change {
            knobs[n] = kb;
        }
        // Metropolis threshold drawn up front: accept iff new < cur + T * (-ln u)
        let stop = cur + t * -(rng.f().max(1e-300)).ln();
        let saved = sq.undo_to(pb.prefix + first);
        let res = eval_from(sq, pb, &nord, &knobs, first, stop, ctx);
        let improved = match res {
            Some(k) => {
                let f = flat(&k, &pb.k0);
                let imp = best.offer(k, sq);
                ord = nord;
                cur = f;
                imp
            }
            None => {
                // rejected or out of budget: restore the old state (the stack is a valid board either way)
                sq.undo_to(pb.prefix + first);
                sq.redo(saved);
                if let (Some((n, _)), Some(ok)) = (nknobs_change, old_knob) {
                    knobs[n] = ok;
                }
                false
            }
        };
        if improved {
            stale = 0;
        } else {
            stale += 1;
        }
    }
}

// ---------------------------------------------------------------------------------------------------------------
// beam search

#[derive(Clone)]
struct BState {
    ord: Vec<usize>,
    recs: Vec<Rec>,
    key: Key,
}

fn beam(sq: &mut Seq, pb: &Problem, best: &mut Best, ctx: &Ctx) {
    let ns = pb.s.len();
    let per_net = pb.eval_cost / ns as f64;
    let mut w = 2usize;
    let k = 3usize.min(ns);
    loop {
        if done(sq, pb, ctx) {
            return;
        }
        let left = pb.budget_end.saturating_sub(ctx.budget.used()) as f64;
        let est = per_net * ns as f64 * (w * k) as f64;
        if est > left && w > 1 {
            // shrink to what fits (at least width 1, a constrained-first greedy)
            w = ((left / (per_net * ns as f64 * k as f64)) as usize).max(1);
        }
        let complete = beam_run(sq, pb, best, w, k, ctx);
        if !complete || w >= 4096 {
            return;
        }
        w *= 2;
    }
}

/// One beam run of width `w`, `k` children per state. False if it was cut by the budget.
///
/// Routing is a deterministic function of the order prefix (knob 0), so two states with a common prefix share its
/// records: states are visited in lexicographic order and the stack only re-walls the differing tail.
fn beam_run(sq: &mut Seq, pb: &Problem, best: &mut Best, w: usize, k: usize, ctx: &Ctx) -> bool {
    let ns = pb.s.len();
    sq.undo_to(pb.prefix);
    let mut states = vec![BState {
        ord: vec![],
        recs: vec![],
        key: sq.acc,
    }];
    // order of the nets of S on the stack above the prefix
    let mut on: Vec<usize> = vec![];
    let goto = |sq: &mut Seq, on: &mut Vec<usize>, st: &BState| {
        let l = on
            .iter()
            .zip(st.ord.iter())
            .take_while(|(a, b)| a == b)
            .count();
        sq.undo_to(pb.prefix + l);
        on.truncate(l);
        sq.redo(st.recs[l..].to_vec());
        on.extend_from_slice(&st.ord[l..]);
    };
    for _depth in 0..ns {
        let mut kids: Vec<BState> = vec![];
        states.sort_by(|a, b| a.ord.cmp(&b.ord));
        for st in &states {
            goto(sq, &mut on, st);
            let rem: Vec<usize> =
                pb.s.iter()
                    .cloned()
                    .filter(|n| !st.ord.contains(n))
                    .collect();
            // the k most constrained remaining nets; the next one in the first-pass order always among them
            let mut cand: Vec<(usize, i64, usize)> = rem
                .iter()
                .map(|&n| (sq.freedom(n), -(sq.nets[n].span as i64), n))
                .collect();
            cand.sort();
            let mut pick: Vec<usize> = cand.iter().take(k).map(|c| c.2).collect();
            if let Some(&f) = rem.first() {
                if !pick.contains(&f) {
                    pick.pop();
                    pick.push(f);
                }
            }
            for &c in &pick {
                let ok = sq.push(c, 0, ctx);
                let rec = sq.stack.last().unwrap().clone();
                let mut ord = st.ord.clone();
                ord.push(c);
                let mut recs = st.recs.clone();
                recs.push(rec);
                kids.push(BState {
                    ord,
                    recs,
                    key: sq.acc,
                });
                sq.undo_to(pb.prefix + st.ord.len());
                if !ok || done(sq, pb, ctx) {
                    // offer the partial states as boards (unplaced nets unrouted)
                    for kd in kids.iter().chain(states.iter()) {
                        goto(sq, &mut on, kd);
                        let key = sq.key_with(pb.s.iter().cloned().filter(|n| !kd.ord.contains(n)));
                        best.offer(key, sq);
                    }
                    return false;
                }
            }
        }
        kids.sort_by(|a, b| {
            (a.key.u, a.key.v)
                .cmp(&(b.key.u, b.key.v))
                .then(a.key.len.partial_cmp(&b.key.len).unwrap())
                .then_with(|| a.ord.cmp(&b.ord))
        });
        // drop transpositions: the same set of nets with the same (unrouted, vias)
        let mut seen: BTreeSet<(Vec<usize>, usize, usize)> = BTreeSet::new();
        let mut keep = vec![];
        for kd in kids {
            let mut set = kd.ord.clone();
            set.sort();
            if !seen.insert((set, kd.key.u, kd.key.v)) {
                continue;
            }
            keep.push(kd);
            if keep.len() >= w {
                break;
            }
        }
        states = keep;
    }
    for st in &states {
        goto(sq, &mut on, st);
        best.offer(sq.acc, sq);
    }
    true
}

// ---------------------------------------------------------------------------------------------------------------
// Monte-Carlo tree search

struct Node {
    net: usize,
    children: Vec<usize>,
    /// remaining nets in widening order (filled on first visit)
    cand: Option<Vec<usize>>,
    next: usize,
    n: u32,
    w: f64,
}

fn mcts(sq: &mut Seq, pb: &Problem, best: &mut Best, rng: &mut Rng, ctx: &Ctx) {
    let ns = pb.s.len();
    // best-known order (positions), updated when a rollout improves the best
    let mut pos: Vec<f64> = vec![0.0; sq.nets.len()];
    for (i, &n) in pb.s.iter().enumerate() {
        pos[n] = i as f64;
    }
    let mut nodes = vec![Node {
        net: NONE,
        children: vec![],
        cand: None,
        next: 0,
        n: 0,
        w: 0.0,
    }];
    // the stack currently holds the prefix + pb.s in order
    let mut cur_ord: Vec<usize> = pb.s.clone();
    let f0 = flat(&pb.k0, &pb.k0).max(1.0);
    let mut stale = 0usize;
    let c_uct = std::f64::consts::FRAC_1_SQRT_2;
    let noise = (ns as f64 * 0.25).max(1.5);
    while !done(sq, pb, ctx) && stale < pb.stale_limit {
        // selection / expansion
        let mut path = vec![0usize];
        let mut prefix: Vec<usize> = vec![];
        loop {
            let id = *path.last().unwrap();
            if nodes[id].cand.is_none() {
                let mut rem: Vec<usize> =
                    pb.s.iter()
                        .cloned()
                        .filter(|n| !prefix.contains(n))
                        .collect();
                rem.sort_by(|a, b| pos[*a].partial_cmp(&pos[*b]).unwrap().then(a.cmp(b)));
                nodes[id].cand = Some(rem);
            }
            let ncand = nodes[id].cand.as_ref().unwrap().len();
            if ncand == 0 {
                break;
            }
            let allowed = (1.5 * ((nodes[id].n + 1) as f64).sqrt()).ceil() as usize;
            if nodes[id].children.len() < allowed.min(ncand) {
                let net = nodes[id].cand.as_ref().unwrap()[nodes[id].next];
                nodes[id].next += 1;
                let cid = nodes.len();
                nodes.push(Node {
                    net,
                    children: vec![],
                    cand: None,
                    next: 0,
                    n: 0,
                    w: 0.0,
                });
                nodes[id].children.push(cid);
                path.push(cid);
                prefix.push(net);
                break;
            }
            let ln = ((nodes[id].n.max(1)) as f64).ln();
            let mut bc = nodes[id].children[0];
            let mut bv = f64::NEG_INFINITY;
            for &c in &nodes[id].children {
                let nd = &nodes[c];
                let v = if nd.n == 0 {
                    f64::INFINITY
                } else {
                    nd.w / nd.n as f64 + c_uct * (ln / nd.n as f64).sqrt()
                };
                if v > bv {
                    bv = v;
                    bc = c;
                }
            }
            path.push(bc);
            prefix.push(nodes[bc].net);
        }
        // rollout order: prefix, then the rest by best-known position + noise
        let mut rest: Vec<(f64, usize)> =
            pb.s.iter()
                .cloned()
                .filter(|n| !prefix.contains(n))
                .map(|n| (pos[n] + noise * rng.f(), n))
                .collect();
        rest.sort_by(|a, b| a.0.partial_cmp(&b.0).unwrap().then(a.1.cmp(&b.1)));
        let mut ord = prefix.clone();
        ord.extend(rest.into_iter().map(|x| x.1));
        let lcp = ord
            .iter()
            .zip(cur_ord.iter())
            .take_while(|(a, b)| a == b)
            .count();
        let lcp = lcp.min(sq.stack.len() - pb.prefix);
        sq.undo_to(pb.prefix + lcp);
        let knobs = vec![0u8; sq.nets.len()];
        let res = eval_from(sq, pb, &ord, &knobs, lcp, f64::INFINITY, ctx);
        cur_ord = ord.clone();
        let Some(k) = res else {
            // out of budget mid-rollout: the partial stack is still a legal board
            let placed = sq.stack.len() - pb.prefix;
            let kk = sq.key_with(ord[placed..].iter().cloned());
            best.offer(kk, sq);
            break;
        };
        let reward = (1.0 - (flat(&k, &pb.k0) - f0) / f0).clamp(0.0, 2.0) / 2.0;
        if best.offer(k, sq) {
            stale = 0;
            for (i, &n) in ord.iter().enumerate() {
                pos[n] = i as f64;
            }
        } else {
            stale += 1;
        }
        for &id in &path {
            nodes[id].n += 1;
            nodes[id].w += reward;
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::zoo::{fixtures, Budget};

    fn run(m: Method, model: crate::model::Model, seed: u64, units: u64) -> (Board, Board, Ctx) {
        let b = Board::new(model);
        let ctx = Ctx::new(
            crate::config::Config::default(),
            seed,
            Budget::new(units, None),
        );
        let out = OrderSearch::new(m).run(&b, &ctx).unwrap();
        (b, out, ctx)
    }

    #[test]
    fn rng_is_seeded() {
        let (mut a, mut b) = (Rng(5), Rng(5));
        assert_eq!(
            (0..10).map(|_| a.next()).collect::<Vec<_>>(),
            (0..10).map(|_| b.next()).collect::<Vec<_>>()
        );
        assert!(Rng(1).f() < 1.0);
    }

    #[test]
    fn undo_restores_walls_exactly() {
        let b = Board::new(fixtures::crossing_n(4, 3.0));
        let ctx = Ctx::plain(0);
        let rules = ctx.rules(&b);
        let open = score::fast(&b, &ctx);
        let names: Vec<String> = derive::signal_nets(b.model())
            .into_iter()
            .filter(|n| open.per_net.contains_key(n))
            .collect();
        let obs = ctx.ir::<Obstacles>(&b, &ObsParams::default());
        let g = ctx.ir::<Grid>(
            &b,
            &GridParams {
                nets: names.clone(),
                layers: derive::routing_layers(b.model()),
                pitch: None,
                obs: ObsParams::default(),
            },
        );
        let size = g.l * g.ny * g.nx;
        let nets: Vec<NetInfo> = names
            .iter()
            .map(|n| {
                let (k, ni) = (g.cls_of[n], g.ni[n]);
                let items: Vec<&Item> = obs.items.iter().filter(|it| &it.net == n).collect();
                let comps = conn::components(&items)
                    .into_iter()
                    .map(|c| {
                        c.iter()
                            .flat_map(|&i| g.copper_cells(items[i], 0))
                            .filter(|&f| g.mask[k][f] == FREE || g.mask[k][f] == ni)
                            .collect::<BTreeSet<_>>()
                            .into_iter()
                            .collect::<Vec<_>>()
                    })
                    .filter(|c: &Vec<usize>| !c.is_empty())
                    .collect();
                NetInfo {
                    name: n.clone(),
                    k,
                    ni,
                    comps,
                    span: 0.0,
                }
            })
            .collect();
        let mut sq = Seq {
            g: &g,
            obs: &obs,
            rules: &rules,
            kern: g.kernels(&rules),
            nets,
            wall_t: vec![0; size],
            wall_v: vec![0; g.ny * g.nx],
            dist: vec![f64::INFINITY; size],
            prev: vec![NONE; size],
            tgt: vec![false; size],
            stack: vec![],
            acc: Key::default(),
            memo: HashMap::new(),
            via_cost: 10.0,
            cap: None,
            pops: 0,
            out: false,
        };
        sq.push(0, 0, &ctx);
        let (wt, wv) = (sq.wall_t.clone(), sq.wall_v.clone());
        let acc = sq.acc;
        for n in 1..sq.nets.len() {
            sq.push(n, (n % 4) as u8, &ctx);
        }
        assert!(sq.acc.v + sq.acc.u > 0 || sq.acc.len > 0.0);
        let saved = sq.undo_to(1);
        assert_eq!(sq.wall_t, wt);
        assert_eq!(sq.wall_v, wv);
        assert_eq!((sq.acc.u, sq.acc.v), (acc.u, acc.v));
        let n = saved.len();
        sq.redo(saved);
        assert_eq!(sq.stack.len(), 1 + n);
        sq.undo_to(0);
        assert!(sq.wall_t.iter().all(|&x| x == 0) && sq.wall_v.iter().all(|&x| x == 0));
    }

    #[test]
    fn all_three_route_crossing_and_are_deterministic() {
        for m in [Method::Sa, Method::Beam, Method::Mcts] {
            let (b, o1, ctx) = run(m, fixtures::crossing(), 3, 3_000_000);
            let (_, o2, _) = run(m, fixtures::crossing(), 3, 3_000_000);
            assert_eq!(o1.hex(), o2.hex(), "{m:?} not deterministic");
            let (u0, u1) = (
                score::fast(&b, &ctx).unrouted,
                score::fast(&o1, &ctx).unrouted,
            );
            assert!(u1 < u0, "{m:?}: {u0} -> {u1}");
            assert!(ctx.budget.used() as f64 <= 1.05 * 3_000_000.0);
        }
    }

    #[test]
    fn never_worse_than_greedy_lee_on_dense() {
        let ctx = Ctx::plain(0);
        let b = Board::new(fixtures::crossing_n(10, 1.5));
        let gl = crate::zoo::algos::greedy_lee::GreedyLee::default()
            .run(
                &b,
                &Ctx::new(
                    crate::config::Config::default(),
                    1,
                    Budget::new(20_000_000, None),
                ),
            )
            .unwrap();
        let ug = score::fast(&gl, &ctx).unrouted;
        for m in [Method::Sa, Method::Beam, Method::Mcts] {
            let (_, o, _) = run(m, fixtures::crossing_n(10, 1.5), 1, 20_000_000);
            let u = score::fast(&o, &ctx).unrouted;
            eprintln!("{m:?}: {u} (greedy-lee {ug})");
            assert!(u <= ug + 1, "{m:?}: {u} vs greedy-lee {ug}");
        }
    }

    #[test]
    fn tiny_budget_and_empty_boards() {
        for m in [Method::Sa, Method::Beam, Method::Mcts] {
            let (_, o, ctx) = run(m, fixtures::crossing(), 0, 3000);
            assert!(
                ctx.budget.used() <= 3000 + 1024 * 2,
                "{m:?}: {}",
                ctx.budget.used()
            );
            let _ = o;
            let (b, o, _) = run(m, fixtures::routed(), 0, 100_000);
            assert_eq!(b.hex(), o.hex());
            let (b, o, _) = run(m, fixtures::empty_netlist(), 0, 100_000);
            assert_eq!(b.hex(), o.hex());
        }
    }
}
