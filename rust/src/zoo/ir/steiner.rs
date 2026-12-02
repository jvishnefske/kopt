//! IR + library: Steiner minimal trees per net, geometric (rectilinear / octilinear) and in a graph.
//!
//! * [`smt`]: a Steiner tree over points. Rectilinear (L1): **exact** for up to [`EXACT_MAX`] distinct terminals
//!   (Hanan's theorem: some optimal tree has its Steiner points on the Hanan grid, so the optimum is the minimum
//!   over Steiner point sets `S` of the Hanan grid with `|S| <= n - 2` of `MST(T + S)`, enumerated); above that,
//!   batched iterated 1-Steiner (Kahng-Robins) on Hanan candidates (all of them for small nets, those of each
//!   terminal's nearest neighbours for large ones), with Steiner points of degree <= 2 dropped after each round.
//!   Octilinear (lengths `max + (sqrt 2 - 1) min`): iterated 1-Steiner on the Hanan grid plus the crossings of the
//!   0/45/90/135 degree lines through the terminals (a heuristic at every size). Never longer than the MST.
//! * [`GraphSteiner`]: Steiner trees in a graph with caller-supplied edge costs (the `GlobalGraph` tile graph, a
//!   2D projection of it, any grid): the shortest-path heuristic (Takahashi-Matsuyama: join the nearest remaining
//!   terminal group to the tree grown so far, repeatedly) or the same guided by a geometric tree (its vertices,
//!   Steiner points included, are joined in breadth-first order, so the graph tree branches where the geometric
//!   one does). Rip-up under congestion is the caller's loop (negotiated costs; see `algos/steiner_layers.rs`).
//! * [`SteinerForest`] (`ctx.ir`): per scored net with >= 2 copper components (the terminals of `GlobalGraph`),
//!   the Steiner tree over the components' representative points and the RMST length for comparison. Bounded
//!   work per net (no budget inside an IR build): nets above [`IR_REFINE_MAX`] terminals keep their RMST.

use std::cmp::Reverse;
use std::collections::{BTreeMap, BinaryHeap};

use crate::geom::P;
use crate::zoo::budget::Budget;
use crate::zoo::ir::global_graph::{GlobalGraph, GlobalParams};
use crate::zoo::{Board, Ctx, Ir};

/// Up to this many distinct terminals the rectilinear tree is exact (Hanan enumeration).
pub const EXACT_MAX: usize = 5;
/// The IR refines nets up to this many terminals (larger nets keep the MST: bounded build time).
pub const IR_REFINE_MAX: usize = 64;
/// Nets above this many terminals take Hanan candidates from nearest neighbours only.
const FULL_HANAN_MAX: usize = 24;
const EPS: f64 = 1e-9;

#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub enum Metric {
    /// L1 (horizontal / vertical wires)
    Rect,
    /// octilinear (0/45/90/135 degree wires)
    Oct,
}

pub fn dist(m: Metric, a: P, b: P) -> f64 {
    let (dx, dy) = ((a.0 - b.0).abs(), (a.1 - b.1).abs());
    match m {
        Metric::Rect => dx + dy,
        Metric::Oct => dx.max(dy) + (std::f64::consts::SQRT_2 - 1.0) * dx.min(dy),
    }
}

/// Work meter: counts units, charges an optional budget in chunks, and stops at an optional cap.
pub struct Meter<'a> {
    pub budget: Option<&'a Budget>,
    pub cap: u64,
    pub used: u64,
    acc: u64,
    pub stopped: bool,
}

impl<'a> Meter<'a> {
    pub fn new(budget: Option<&'a Budget>, cap: u64) -> Meter<'a> {
        Meter { budget, cap, used: 0, acc: 0, stopped: false }
    }
    /// Charge `n` units; false once the cap or the budget is reached (and from then on).
    pub fn tick(&mut self, n: u64) -> bool {
        self.used += n;
        self.acc += n;
        if self.acc >= 4096 {
            if let Some(b) = self.budget {
                if !b.spend(self.acc) {
                    self.stopped = true;
                }
            }
            self.acc = 0;
        }
        if self.used > self.cap {
            self.stopped = true;
        }
        !self.stopped
    }
    /// Charge what is pending.
    pub fn flush(&mut self) {
        if let Some(b) = self.budget {
            if self.acc > 0 && !b.spend(self.acc) {
                self.stopped = true;
            }
        }
        self.acc = 0;
    }
}

impl Drop for Meter<'_> {
    fn drop(&mut self) {
        self.flush();
    }
}

/// A geometric tree: `pts[..n_term]` are the terminals (input order), the rest Steiner points.
#[derive(Clone, Debug, PartialEq)]
pub struct Tree {
    pub pts: Vec<P>,
    pub n_term: usize,
    pub edges: Vec<(usize, usize)>,
    pub len: f64,
    /// the MST length of the terminals alone (same metric)
    pub mst_len: f64,
}

impl Tree {
    /// Vertices in breadth-first order from terminal 0 (each after a neighbour), with the parent of each.
    pub fn bfs(&self) -> Vec<(usize, usize)> {
        let n = self.pts.len();
        let mut adj = vec![vec![]; n];
        for &(a, b) in &self.edges {
            adj[a].push(b);
            adj[b].push(a);
        }
        adj.iter_mut().for_each(|v| v.sort_unstable());
        let mut seen = vec![false; n];
        let mut out = vec![];
        if n == 0 {
            return out;
        }
        seen[0] = true;
        let mut q = std::collections::VecDeque::from([0usize]);
        while let Some(u) = q.pop_front() {
            for &v in &adj[u] {
                if !seen[v] {
                    seen[v] = true;
                    out.push((v, u));
                    q.push_back(v);
                }
            }
        }
        out
    }
}

/// Prim MST of `pts` (ties by index): (edges, length).
pub fn mst(pts: &[P], m: Metric) -> (Vec<(usize, usize)>, f64) {
    let n = pts.len();
    if n < 2 {
        return (vec![], 0.0);
    }
    let mut in_tree = vec![false; n];
    let mut best = vec![f64::INFINITY; n];
    let mut from = vec![0usize; n];
    in_tree[0] = true;
    for j in 1..n {
        best[j] = dist(m, pts[0], pts[j]);
    }
    let mut edges = Vec::with_capacity(n - 1);
    let mut total = 0.0;
    for _ in 1..n {
        let mut j = usize::MAX;
        for k in 0..n {
            if !in_tree[k] && (j == usize::MAX || best[k] < best[j] - EPS) {
                j = k;
            }
        }
        in_tree[j] = true;
        edges.push((from[j], j));
        total += best[j];
        for k in 0..n {
            if !in_tree[k] {
                let d = dist(m, pts[j], pts[k]);
                if d < best[k] {
                    best[k] = d;
                    from[k] = j;
                }
            }
        }
    }
    (edges, total)
}

fn find(p: &mut [usize], mut i: usize) -> usize {
    while p[i] != i {
        p[i] = p[p[i]];
        i = p[i];
    }
    i
}

/// MST length of `pts + [c]` given an MST (`edges`) of `pts`: Kruskal on the old edges plus the edges of `c`.
fn mst_with(pts: &[P], edges: &[(usize, usize)], c: P, m: Metric) -> f64 {
    let n = pts.len();
    let mut es: Vec<(f64, usize, usize)> = edges.iter().map(|&(a, b)| (dist(m, pts[a], pts[b]), a, b)).collect();
    es.extend((0..n).map(|i| (dist(m, pts[i], c), i, n)));
    es.sort_by(|a, b| a.0.partial_cmp(&b.0).unwrap().then(a.1.cmp(&b.1)).then(a.2.cmp(&b.2)));
    let mut par: Vec<usize> = (0..=n).collect();
    let mut tot = 0.0;
    let mut k = 0;
    for (w, a, b) in es {
        let (ra, rb) = (find(&mut par, a), find(&mut par, b));
        if ra != rb {
            par[ra] = rb;
            tot += w;
            k += 1;
            if k == n {
                break;
            }
        }
    }
    tot
}

fn same(a: P, b: P) -> bool {
    (a.0 - b.0).abs() < EPS && (a.1 - b.1).abs() < EPS
}

/// Candidate Steiner points: Hanan grid (rect), plus 45-degree crossings (oct); deduplicated, terminals removed,
/// sorted. Large nets: only the points spanned by each terminal and its `k` nearest neighbours.
fn candidates(t: &[P], m: Metric) -> Vec<P> {
    let n = t.len();
    let mut c: Vec<P> = vec![];
    let pairs: Vec<(usize, usize)> = if n <= FULL_HANAN_MAX {
        (0..n).flat_map(|i| (0..n).map(move |j| (i, j))).collect()
    } else {
        let k = 6;
        let mut v = vec![];
        for i in 0..n {
            let mut d: Vec<(f64, usize)> = (0..n).filter(|&j| j != i).map(|j| (dist(Metric::Rect, t[i], t[j]), j)).collect();
            d.sort_by(|a, b| a.0.partial_cmp(&b.0).unwrap().then(a.1.cmp(&b.1)));
            for &(_, j) in d.iter().take(k) {
                v.push((i, j));
                v.push((j, i));
            }
        }
        v
    };
    for &(i, j) in &pairs {
        if i != j {
            c.push((t[i].0, t[j].1));
        }
    }
    if m == Metric::Oct {
        // lines through terminal i: x = xi, y = yi, y - x = yi - xi, y + x = yi + xi; crossings with j's lines
        for &(i, j) in &pairs {
            if i == j {
                continue;
            }
            let (a, b) = (t[i], t[j]);
            let (d1, s1) = (a.1 - a.0, a.1 + a.0);
            // x = bx with the diagonals of a
            c.push((b.0, b.0 + d1));
            c.push((b.0, s1 - b.0));
            // y = by with the diagonals of a
            c.push((b.1 - d1, b.1));
            c.push((s1 - b.1, b.1));
            // diagonal of a with the anti-diagonal of b
            let s2 = b.1 + b.0;
            c.push(((s2 - d1) / 2.0, (s2 + d1) / 2.0));
        }
    }
    let (x0, x1) = t.iter().fold((f64::INFINITY, f64::NEG_INFINITY), |a, p| (a.0.min(p.0), a.1.max(p.0)));
    let (y0, y1) = t.iter().fold((f64::INFINITY, f64::NEG_INFINITY), |a, p| (a.0.min(p.1), a.1.max(p.1)));
    c.retain(|p| p.0 >= x0 - EPS && p.0 <= x1 + EPS && p.1 >= y0 - EPS && p.1 <= y1 + EPS);
    c.sort_by(|a, b| a.0.partial_cmp(&b.0).unwrap().then(a.1.partial_cmp(&b.1).unwrap()));
    c.dedup_by(|a, b| same(*a, *b));
    c.retain(|p| !t.iter().any(|q| same(*p, *q)));
    c
}

/// Drop Steiner points (index >= nt) of degree <= 2 until none is left; returns the MST of what remains.
fn prune(pts: &mut Vec<P>, nt: usize, m: Metric) -> (Vec<(usize, usize)>, f64) {
    loop {
        let (e, l) = mst(pts, m);
        let mut deg = vec![0usize; pts.len()];
        for &(a, b) in &e {
            deg[a] += 1;
            deg[b] += 1;
        }
        let drop: Vec<usize> = (nt..pts.len()).filter(|&i| deg[i] <= 2).collect();
        if drop.is_empty() {
            return (e, l);
        }
        let mut k = 0;
        pts.retain(|_| {
            let keep = !(k >= nt && drop.contains(&k));
            k += 1;
            keep
        });
    }
}

/// Exact rectilinear SMT for few terminals: the best MST over the Hanan grid subsets of size <= n - 2.
fn exact_rect(t: &[P], meter: &mut Meter) -> Option<Vec<P>> {
    let n = t.len();
    let cand = candidates(t, Metric::Rect);
    let kmax = n.saturating_sub(2).min(cand.len());
    let mut best = (mst(t, Metric::Rect).1, vec![]);
    // subsets by increasing size, lexicographic: deterministic
    let mut pick: Vec<usize> = vec![];
    fn rec(t: &[P], cand: &[P], k: usize, start: usize, pick: &mut Vec<usize>, best: &mut (f64, Vec<usize>), meter: &mut Meter) -> bool {
        if pick.len() == k {
            let mut pts = t.to_vec();
            pts.extend(pick.iter().map(|&i| cand[i]));
            if !meter.tick((pts.len() * pts.len()) as u64) {
                return false;
            }
            let l = mst(&pts, Metric::Rect).1;
            if l < best.0 - EPS {
                *best = (l, pick.clone());
            }
            return true;
        }
        for i in start..cand.len() {
            pick.push(i);
            let ok = rec(t, cand, k, i + 1, pick, best, meter);
            pick.pop();
            if !ok {
                return false;
            }
        }
        true
    }
    for k in 1..=kmax {
        if !rec(t, &cand, k, 0, &mut pick, &mut best, meter) {
            return None;
        }
    }
    Some(best.1.iter().map(|&i| cand[i]).collect())
}

/// Batched iterated 1-Steiner: Steiner points added to `t` (stops early when the meter stops).
fn one_steiner(t: &[P], m: Metric, meter: &mut Meter) -> Vec<P> {
    let nt = t.len();
    let cand = candidates(t, m);
    let mut pts = t.to_vec();
    let (mut edges, mut len) = mst(&pts, m);
    for _round in 0..8 {
        // gains of every candidate against the current tree
        let mut gains: Vec<(f64, usize)> = vec![];
        for (ci, &c) in cand.iter().enumerate() {
            if pts.iter().any(|q| same(*q, c)) {
                continue;
            }
            if !meter.tick((2 * pts.len()) as u64 * 4) {
                return pts[nt..].to_vec();
            }
            let g = len - mst_with(&pts, &edges, c, m);
            if g > EPS {
                gains.push((g, ci));
            }
        }
        if gains.is_empty() {
            break;
        }
        gains.sort_by(|a, b| b.0.partial_cmp(&a.0).unwrap().then(a.1.cmp(&b.1)));
        let mut added = 0;
        for (_, ci) in gains {
            if !meter.tick((2 * pts.len()) as u64 * 4) {
                break;
            }
            let c = cand[ci];
            let l2 = mst_with(&pts, &edges, c, m);
            if l2 < len - EPS {
                pts.push(c);
                let (e, l) = mst(&pts, m);
                edges = e;
                len = l;
                added += 1;
            }
        }
        let (e, l) = prune(&mut pts, nt, m);
        edges = e;
        len = l;
        if added == 0 {
            break;
        }
    }
    pts[nt..].to_vec()
}

/// Steiner tree over `t` (see the module doc). `meter` bounds the work; when it stops, the best tree found so far
/// (at worst the MST) is returned.
pub fn smt(t: &[P], m: Metric, meter: &mut Meter) -> Tree {
    let (me, ml) = mst(t, m);
    let mut out = Tree { pts: t.to_vec(), n_term: t.len(), edges: me, len: ml, mst_len: ml };
    // distinct terminals
    let mut d: Vec<P> = vec![];
    for &p in t {
        if !d.iter().any(|q| same(*q, p)) {
            d.push(p);
        }
    }
    if d.len() < 3 {
        return out;
    }
    let steiner = if m == Metric::Rect && d.len() <= EXACT_MAX {
        match exact_rect(&d, meter) {
            Some(s) => s,
            None => return out,
        }
    } else {
        one_steiner(&d, m, meter)
    };
    if steiner.is_empty() {
        return out;
    }
    let mut pts = t.to_vec();
    pts.extend(steiner);
    let (e, l) = prune(&mut pts, t.len(), m);
    if l < ml - EPS {
        out.pts = pts;
        out.edges = e;
        out.len = l;
    }
    out
}

// ---------------------------------------------------------------- Steiner trees in a graph

const NONE: usize = usize::MAX;

/// Reusable search state for Steiner trees in a graph of `n` nodes.
pub struct GraphSteiner {
    pub n: usize,
    dist: Vec<f64>,
    prev: Vec<usize>,
    tgt: Vec<bool>,
    pub in_tree: Vec<bool>,
    buf: Vec<(usize, f64)>,
}

impl GraphSteiner {
    pub fn new(n: usize) -> GraphSteiner {
        GraphSteiner { n, dist: vec![f64::INFINITY; n], prev: vec![NONE; n], tgt: vec![false; n], in_tree: vec![false; n], buf: vec![] }
    }

    /// Dijkstra from every node in the tree to the nearest node with `tgt`; None when nothing is reachable or
    /// the budget runs out (`out` is set then).
    fn search<F: FnMut(usize, &mut Vec<(usize, f64)>)>(&mut self, src: &[usize], nbrs: &mut F, budget: &Budget, out: &mut bool) -> Option<Vec<usize>> {
        let mut heap: BinaryHeap<Reverse<(u64, usize)>> = BinaryHeap::new();
        let mut seen = vec![];
        for &s in src {
            if self.dist[s] != 0.0 {
                self.dist[s] = 0.0;
                self.prev[s] = NONE;
                seen.push(s);
                heap.push(Reverse((0, s)));
            }
        }
        let mut found = NONE;
        let mut pops = 0u64;
        while let Some(Reverse((pq, u))) = heap.pop() {
            if pq > (self.dist[u] * 1e6) as u64 {
                continue;
            }
            pops += 1;
            if pops % 256 == 0 && !budget.spend(256) {
                *out = true;
                break;
            }
            if self.tgt[u] {
                found = u;
                break;
            }
            let du = self.dist[u];
            let mut buf = std::mem::take(&mut self.buf);
            buf.clear();
            nbrs(u, &mut buf);
            for &(v, c) in &buf {
                let nd = du + c;
                if nd < self.dist[v] {
                    if self.dist[v].is_infinite() {
                        seen.push(v);
                    }
                    self.dist[v] = nd;
                    self.prev[v] = u;
                    heap.push(Reverse(((nd * 1e6) as u64, v)));
                }
            }
            self.buf = buf;
        }
        budget.spend(pops % 256);
        let path = (found != NONE && !*out).then(|| {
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

    /// Steiner tree joining node groups (each group is one terminal: reaching any of its nodes joins all of them).
    /// `order`: the sequence in which groups are joined (`order[0]` is the root); `nearest`: join whichever
    /// remaining group of `order` is nearest each time (shortest-path heuristic) instead of the sequence.
    /// `optional[g]`: group g may be skipped when unreachable (Steiner points). Returns the node paths (each from
    /// a tree node to a group node), or None on budget out / an unreachable required group.
    pub fn route<F: FnMut(usize, &mut Vec<(usize, f64)>)>(&mut self, groups: &[Vec<usize>], order: &[usize], optional: &[bool], nearest: bool, mut nbrs: F, budget: &Budget) -> Option<Vec<Vec<usize>>> {
        let mut tree: Vec<usize> = vec![];
        let mut paths = vec![];
        let res = (|| {
            let Some(&r) = order.first() else { return Some(()) };
            for &n in &groups[r] {
                if !self.in_tree[n] {
                    self.in_tree[n] = true;
                    tree.push(n);
                }
            }
            let mut rest: Vec<usize> = order[1..].to_vec();
            while !rest.is_empty() {
                // groups already touching the tree join for free
                let mut i = 0;
                while i < rest.len() {
                    if groups[rest[i]].iter().any(|&n| self.in_tree[n]) {
                        let g = rest.remove(i);
                        for &n in &groups[g] {
                            if !self.in_tree[n] {
                                self.in_tree[n] = true;
                                tree.push(n);
                            }
                        }
                    } else {
                        i += 1;
                    }
                }
                if rest.is_empty() {
                    break;
                }
                let targets: Vec<usize> = if nearest { rest.clone() } else { vec![rest[0]] };
                for &g in &targets {
                    groups[g].iter().for_each(|&n| self.tgt[n] = true);
                }
                let mut out = false;
                let p = self.search(&tree, &mut nbrs, budget, &mut out);
                for &g in &targets {
                    groups[g].iter().for_each(|&n| self.tgt[n] = false);
                }
                if out {
                    return None;
                }
                let Some(p) = p else {
                    // unreachable: drop an optional group, else fail
                    if !nearest && optional[rest[0]] {
                        rest.remove(0);
                        continue;
                    }
                    if nearest {
                        let before = rest.len();
                        rest.retain(|&g| !optional[g]);
                        if rest.len() < before {
                            continue;
                        }
                    }
                    return None;
                };
                let end = *p.last().unwrap();
                let gi = rest.iter().position(|&g| groups[g].contains(&end)).unwrap();
                let g = rest.remove(gi);
                for &n in p.iter().chain(groups[g].iter()) {
                    if !self.in_tree[n] {
                        self.in_tree[n] = true;
                        tree.push(n);
                    }
                }
                if p.len() > 1 {
                    paths.push(p);
                }
            }
            Some(())
        })();
        for n in tree {
            self.in_tree[n] = false;
        }
        res.map(|_| paths)
    }
}

// ---------------------------------------------------------------- the IR

#[derive(Clone, Debug, PartialEq)]
pub struct SteinerParams {
    /// the tile graph whose terminals (copper components, representative points) are used
    pub global: GlobalParams,
    pub metric: Metric,
}

impl Default for SteinerParams {
    fn default() -> Self {
        SteinerParams { global: GlobalParams::default(), metric: Metric::Rect }
    }
}

/// Steiner tree per net over its copper components (`GlobalGraph::terms`, representative points).
pub struct SteinerForest {
    pub metric: Metric,
    pub trees: BTreeMap<String, Tree>,
}

impl SteinerForest {
    /// Sum of Steiner lengths / sum of MST lengths over the nets (1.0 when there are none).
    pub fn ratio(&self) -> f64 {
        let (s, m) = self.trees.values().fold((0.0, 0.0), |a, t| (a.0 + t.len, a.1 + t.mst_len));
        if m > 0.0 {
            s / m
        } else {
            1.0
        }
    }
}

impl Ir for SteinerForest {
    type Params = SteinerParams;
    fn build(b: &Board, ctx: &Ctx, p: &SteinerParams) -> SteinerForest {
        let gg = ctx.ir::<GlobalGraph>(b, &p.global);
        let mut trees = BTreeMap::new();
        for (net, ts) in &gg.terms {
            if ts.len() < 2 {
                continue;
            }
            let pts: Vec<P> = ts.iter().map(|t| t.xy).collect();
            let cap = if pts.len() > IR_REFINE_MAX { 0 } else { 20_000_000 };
            let mut meter = Meter::new(None, cap);
            trees.insert(net.clone(), smt(&pts, p.metric, &mut meter));
        }
        SteinerForest { metric: p.metric, trees }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn run(t: &[P], m: Metric) -> Tree {
        let mut me = Meter::new(None, u64::MAX);
        smt(t, m, &mut me)
    }

    fn connected(t: &Tree) -> bool {
        let n = t.pts.len();
        let mut par: Vec<usize> = (0..n).collect();
        for &(a, b) in &t.edges {
            let (ra, rb) = (find(&mut par, a), find(&mut par, b));
            par[ra] = rb;
        }
        let r = find(&mut par, 0);
        (0..n).all(|i| find(&mut par, i) == r) && t.edges.len() + 1 == n
    }

    #[test]
    fn three_and_four_terminal_optima() {
        // a "T": the median point is optimal, length = half perimeter of the bbox
        let t = run(&[(0.0, 0.0), (4.0, 0.0), (2.0, 3.0)], Metric::Rect);
        assert!((t.len - 7.0).abs() < 1e-9, "{}", t.len);
        assert!((t.mst_len - 9.0).abs() < 1e-9);
        assert_eq!(t.pts.len(), 4);
        assert!(connected(&t));
        // the four corners of a unit square: RSMT = 3, RMST = 3 (no gain); a cross: RSMT = 4 vs RMST = 6
        let sq = run(&[(0.0, 0.0), (1.0, 0.0), (1.0, 1.0), (0.0, 1.0)], Metric::Rect);
        assert!((sq.len - 3.0).abs() < 1e-9);
        let cross = run(&[(1.0, 0.0), (0.0, 1.0), (2.0, 1.0), (1.0, 2.0)], Metric::Rect);
        assert!((cross.len - 4.0).abs() < 1e-9 && (cross.mst_len - 6.0).abs() < 1e-9);
        assert!(connected(&cross));
    }

    #[test]
    fn exact_matches_brute_force_lower_bounds_and_heuristic_never_worse() {
        // pseudo-random point sets: exact (n <= 5) <= 1-Steiner; both <= MST; >= half perimeter of the bbox
        let mut s = 12345u64;
        let mut rnd = || {
            s = crate::zoo::mix_seed(s, 1);
            (s % 1000) as f64 / 100.0
        };
        for n in 3..=5 {
            for _ in 0..20 {
                let pts: Vec<P> = (0..n).map(|_| (rnd(), rnd())).collect();
                let ex = run(&pts, Metric::Rect);
                let mut me = Meter::new(None, u64::MAX);
                let mut d = pts.clone();
                d.dedup();
                let st = one_steiner(&pts, Metric::Rect, &mut me);
                let mut q = pts.clone();
                q.extend(st);
                let h = prune(&mut q, n, Metric::Rect).1;
                assert!(ex.len <= h + 1e-9, "exact {} heuristic {}", ex.len, h);
                assert!(ex.len <= ex.mst_len + 1e-9 && ex.len >= ex.mst_len / 1.5 - 1e-9);
                let (x0, x1) = pts.iter().fold((f64::INFINITY, f64::NEG_INFINITY), |a, p| (a.0.min(p.0), a.1.max(p.0)));
                let (y0, y1) = pts.iter().fold((f64::INFINITY, f64::NEG_INFINITY), |a, p| (a.0.min(p.1), a.1.max(p.1)));
                assert!(ex.len >= (x1 - x0) + (y1 - y0) - 1e-9);
                assert!(connected(&ex));
            }
        }
        // larger nets: heuristic, connected, never worse than the MST, deterministic
        for n in [8usize, 20, 40] {
            let pts: Vec<P> = (0..n).map(|_| (rnd(), rnd())).collect();
            let a = run(&pts, Metric::Rect);
            let b = run(&pts, Metric::Rect);
            assert_eq!(a, b);
            assert!(a.len <= a.mst_len + 1e-9 && connected(&a));
            assert!(a.len < a.mst_len, "n {n}: some gain expected on random points");
            let o = run(&pts, Metric::Oct);
            assert!(o.len <= o.mst_len + 1e-9 && connected(&o));
        }
    }

    #[test]
    fn octilinear_uses_diagonals() {
        // three points of an equilateral-ish triangle: an octilinear Steiner point beats the octilinear MST
        let t = run(&[(0.0, 0.0), (4.0, 0.0), (2.0, 3.0)], Metric::Oct);
        assert!(t.len < t.mst_len - 1e-6, "{} vs {}", t.len, t.mst_len);
    }

    #[test]
    fn meter_stops_and_mst_is_kept() {
        let pts: Vec<P> = (0..30).map(|i| ((i * 7 % 13) as f64, (i * 5 % 11) as f64)).collect();
        let mut me = Meter::new(None, 10);
        let t = smt(&pts, Metric::Rect, &mut me);
        assert!(t.len <= t.mst_len + 1e-9 && connected(&t));
    }

    #[test]
    fn graph_steiner_on_a_grid() {
        // 7 x 7 grid, unit costs; terminals at three corners-ish: the tree is a Steiner tree (length 12)
        let (w, h) = (7usize, 7usize);
        let nb = |u: usize, out: &mut Vec<(usize, f64)>| {
            let (x, y) = (u % w, u / w);
            if x > 0 {
                out.push((u - 1, 1.0));
            }
            if x + 1 < w {
                out.push((u + 1, 1.0));
            }
            if y > 0 {
                out.push((u - w, 1.0));
            }
            if y + 1 < h {
                out.push((u + w, 1.0));
            }
        };
        let id = |x: usize, y: usize| y * w + x;
        let groups = vec![vec![id(0, 0)], vec![id(6, 0)], vec![id(3, 6)]];
        let mut gs = GraphSteiner::new(w * h);
        for nearest in [true, false] {
            let paths = gs.route(&groups, &[0, 1, 2], &[false; 3], nearest, nb, &Budget::unlimited()).unwrap();
            let edges: usize = paths.iter().map(|p| p.len() - 1).sum();
            assert_eq!(edges, 12, "nearest {nearest}");
            assert!(gs.in_tree.iter().all(|&b| !b), "state is reset");
        }
        // guided by the geometric tree: the Steiner point (3, 0) as an optional group
        let groups2 = vec![vec![id(0, 0)], vec![id(6, 0)], vec![id(3, 6)], vec![id(3, 0)]];
        let p = gs.route(&groups2, &[0, 3, 1, 2], &[false, false, false, true], false, nb, &Budget::unlimited()).unwrap();
        assert_eq!(p.iter().map(|p| p.len() - 1).sum::<usize>(), 12);
        // an unreachable required group fails, an unreachable optional one is skipped
        let wall = |u: usize, out: &mut Vec<(usize, f64)>| {
            let mut v = vec![];
            nb(u, &mut v);
            out.extend(v.into_iter().filter(|&(v, _)| v != id(5, 5)));
        };
        let g3 = vec![vec![id(0, 0)], vec![id(5, 5)]];
        assert!(gs.route(&g3, &[0, 1], &[false, false], false, wall, &Budget::unlimited()).is_none());
        assert_eq!(gs.route(&g3, &[0, 1], &[false, true], false, wall, &Budget::unlimited()), Some(vec![]));
    }

    #[test]
    fn ir_trees_for_the_crossing_board() {
        let b = Board::new(crate::zoo::fixtures::crossing());
        let ctx = Ctx::plain(0);
        let f = ctx.ir::<SteinerForest>(&b, &SteinerParams::default());
        assert!(!f.trees.is_empty());
        assert!(f.ratio() <= 1.0 + 1e-9);
        for t in f.trees.values() {
            assert!(t.len <= t.mst_len + 1e-9);
        }
    }
}
