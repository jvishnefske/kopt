//! Library: 2D projection of the `GlobalGraph` tile graph and layer assignment of 2D global routes over it
//! (the "2D routing + layer assignment" scheme of academic 3D global routers).
//!
//! * [`Plane2`]: the tile graph with its layers collapsed. A 2D edge joins two 4-neighbour tiles; its capacity
//!   is the sum over the routing layers of what the existing copper leaves (`cap - base` of the 3D edges).
//! * [`directions`]: a preferred direction per routing layer. From the board's existing copper when a layer has
//!   enough of it with a clear majority (horizontal vs vertical track length), else alternating (layer 0
//!   horizontal), the undecided layers alternating against their decided neighbours.
//! * [`assign_net`]: exact dynamic programming over one net's 2D tree (a forest of tile edges plus pin
//!   constraints): every unit tile edge gets a layer. With through vias, a tile needs a via exactly when its
//!   incident edges and pins do not share one layer, so the DP state is the layer of the edge to the parent and a
//!   node either keeps that layer for all its children (no via; allowed when every pin in the tile is on it) or
//!   places one via and lets each child take its own best layer. Edge cost = 1 + a penalty against the layer's
//!   preferred direction + negotiated congestion; via cost = `via_cost` x congestion of the tile's via resource.
//! * [`assign_all`]: every net, then negotiated re-assignment (history and present-overflow costs grow; nets on
//!   overflowed 3D edges or via resources are re-assigned) for a few rounds. Usage starts from the existing copper.

use std::collections::{BTreeMap, BTreeSet};

use crate::model::Model;
use crate::zoo::budget::Budget;
use crate::zoo::ir::global_graph::GlobalGraph;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Dir {
    H,
    V,
}

/// The tile graph without layers.
pub struct Plane2 {
    pub ntx: usize,
    pub nty: usize,
    pub nl: usize,
    /// capacity per 2D edge (sum over layers of `cap - base`, at least 0 per layer)
    pub cap: Vec<i32>,
}

impl Plane2 {
    pub fn new(gg: &GlobalGraph) -> Plane2 {
        let (ntx, nty) = (gg.ntx, gg.nty);
        let mut p = Plane2 { ntx, nty, nl: gg.nl, cap: vec![] };
        let ne = p.n_edges();
        let mut cap = vec![0; ne];
        for (e, c) in cap.iter_mut().enumerate() {
            for l in 0..gg.nl {
                let e3 = p.e3(gg, l, e);
                *c += (gg.cap[e3] - gg.base.edge[e3]).max(0);
            }
        }
        p.cap = cap;
        p
    }
    pub fn n_tiles(&self) -> usize {
        self.ntx * self.nty
    }
    pub fn n_h(&self) -> usize {
        self.nty * self.ntx.saturating_sub(1)
    }
    pub fn n_edges(&self) -> usize {
        self.n_h() + self.nty.saturating_sub(1) * self.ntx
    }
    pub fn tile(&self, tx: usize, ty: usize) -> usize {
        ty * self.ntx + tx
    }
    pub fn untile(&self, t: usize) -> (usize, usize) {
        (t % self.ntx, t / self.ntx)
    }
    /// 2D edge between (tx, ty) and (tx+1, ty)
    pub fn h(&self, tx: usize, ty: usize) -> usize {
        ty * (self.ntx - 1) + tx
    }
    /// 2D edge between (tx, ty) and (tx, ty+1)
    pub fn v(&self, tx: usize, ty: usize) -> usize {
        self.n_h() + ty * self.ntx + tx
    }
    pub fn is_h(&self, e: usize) -> bool {
        e < self.n_h()
    }
    /// The two tiles of a 2D edge (lower first).
    pub fn ends(&self, e: usize) -> (usize, usize) {
        if self.is_h(e) {
            let (ty, tx) = (e / (self.ntx - 1), e % (self.ntx - 1));
            (self.tile(tx, ty), self.tile(tx + 1, ty))
        } else {
            let r = e - self.n_h();
            let (ty, tx) = (r / self.ntx, r % self.ntx);
            (self.tile(tx, ty), self.tile(tx, ty + 1))
        }
    }
    /// 2D edge between two adjacent tiles.
    pub fn edge_between(&self, a: usize, b: usize) -> Option<usize> {
        let (a, b) = (a.min(b), a.max(b));
        let ((ax, ay), (bx, by)) = (self.untile(a), self.untile(b));
        if ay == by && bx == ax + 1 {
            Some(self.h(ax, ay))
        } else if ax == bx && by == ay + 1 {
            Some(self.v(ax, ay))
        } else {
            None
        }
    }
    /// The 3D edge of 2D edge `e` on layer `l` (index into `gg.cap`).
    pub fn e3(&self, gg: &GlobalGraph, l: usize, e: usize) -> usize {
        let (a, _) = self.ends(e);
        let (tx, ty) = self.untile(a);
        if self.is_h(e) {
            gg.h_edge(l, tx, ty)
        } else {
            gg.v_edge(l, tx, ty)
        }
    }
    /// Neighbour tiles with the 2D edge (fixed order -x, +x, -y, +y).
    pub fn neighbors(&self, t: usize, out: &mut Vec<(usize, usize)>) {
        let (tx, ty) = self.untile(t);
        if tx > 0 {
            out.push((t - 1, self.h(tx - 1, ty)));
        }
        if tx + 1 < self.ntx {
            out.push((t + 1, self.h(tx, ty)));
        }
        if ty > 0 {
            out.push((t - self.ntx, self.v(tx, ty - 1)));
        }
        if ty + 1 < self.nty {
            out.push((t + self.ntx, self.v(tx, ty)));
        }
    }
}

/// Preferred direction per routing layer of `gg` (see the module doc).
pub fn directions(m: &Model, gg: &GlobalGraph) -> Vec<Dir> {
    let nl = gg.nl;
    let mut hv = vec![(0.0f64, 0.0f64); nl];
    for t in &m.tracks {
        let Some(l) = gg.layers.iter().position(|x| *x == t.layer) else { continue };
        let (dx, dy) = ((t.b.0 - t.a.0).abs(), (t.b.1 - t.a.1).abs());
        if dy < 0.1 * dx {
            hv[l].0 += dx;
        } else if dx < 0.1 * dy {
            hv[l].1 += dy;
        }
    }
    // enough copper: at least 5 tile edges of straight track on the layer and a 60 % majority
    let mut dec: Vec<Option<Dir>> = hv
        .iter()
        .map(|&(h, v)| {
            if h + v < 5.0 * gg.tile {
                None
            } else if h > 1.5 * v {
                Some(Dir::H)
            } else if v > 1.5 * h {
                Some(Dir::V)
            } else {
                None
            }
        })
        .collect();
    let flip = |d: Dir| if d == Dir::H { Dir::V } else { Dir::H };
    // undecided layers: opposite of the previous layer when it is set, else of the next decided one, else H/V by parity
    for l in 0..nl {
        if dec[l].is_some() {
            continue;
        }
        let d = if l > 0 && dec[l - 1].is_some() {
            flip(dec[l - 1].unwrap())
        } else if let Some((k, d)) = (l + 1..nl).find_map(|k| dec[k].map(|d| (k, d))) {
            if (k - l) % 2 == 1 {
                flip(d)
            } else {
                d
            }
        } else if l % 2 == 0 {
            Dir::H
        } else {
            Dir::V
        };
        dec[l] = Some(d);
    }
    dec.into_iter().map(|d| d.unwrap_or(Dir::H)).collect()
}

/// One net's 2D routes: unit tile edges (a forest) and pin constraints.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Tree2 {
    /// 2D edge ids, sorted, unique
    pub edges: Vec<usize>,
    /// (tile, layer mask): a terminal joins the routes in this tile on one of these layers
    pub pins: Vec<(usize, u64)>,
}

/// A layer per 2D edge and the via tiles.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Assign {
    /// (2D edge, layer), sorted by edge
    pub layer: Vec<(usize, usize)>,
    /// tiles with a via, sorted
    pub vias: Vec<usize>,
}

impl Assign {
    /// The 3D edges (indices into `gg.cap`) and via tiles it uses.
    pub fn res(&self, p: &Plane2, gg: &GlobalGraph) -> (Vec<usize>, Vec<usize>) {
        (self.layer.iter().map(|&(e, l)| p.e3(gg, l, e)).collect(), self.vias.clone())
    }
}

#[derive(Clone, Debug)]
pub struct LaParams {
    /// via cost in tile edges
    pub via_cost: f64,
    /// extra cost of a tile edge against its layer's preferred direction
    pub wrong_dir: f64,
    /// negotiation rounds
    pub rounds: usize,
    pub pres0: f64,
    pub pres_growth: f64,
    pub hist_inc: f64,
}

impl Default for LaParams {
    fn default() -> Self {
        LaParams { via_cost: 2.0, wrong_dir: 0.6, rounds: 6, pres0: 0.5, pres_growth: 2.0, hist_inc: 0.5 }
    }
}

/// Negotiation state: usage, history and the present-overflow factor.
pub struct Costs<'a> {
    pub gg: &'a GlobalGraph,
    pub p: &'a Plane2,
    pub dirs: &'a [Dir],
    pub prm: LaParams,
    pub use_e: Vec<i32>,
    pub use_v: Vec<i32>,
    pub hist_e: Vec<f64>,
    pub hist_v: Vec<f64>,
    pub pres: f64,
}

impl<'a> Costs<'a> {
    pub fn new(gg: &'a GlobalGraph, p: &'a Plane2, dirs: &'a [Dir], prm: LaParams) -> Costs<'a> {
        let pres = prm.pres0;
        Costs { gg, p, dirs, prm, use_e: gg.base.edge.clone(), use_v: gg.base.via.clone(), hist_e: vec![0.0; gg.cap.len()], hist_v: vec![0.0; gg.via_cap.len()], pres }
    }
    fn cong(cap: i32, used: i32, hist: f64, pres: f64) -> f64 {
        let over = (used + 1 - cap).max(0) as f64;
        let mut c = (1.0 + hist) * (1.0 + pres * over);
        if cap <= 0 {
            c += 8.0;
        }
        c
    }
    pub fn edge(&self, e: usize, l: usize) -> f64 {
        let e3 = self.p.e3(self.gg, l, e);
        let d = if self.p.is_h(e) { Dir::H } else { Dir::V };
        let wd = if self.dirs[l] == d { 0.0 } else { self.prm.wrong_dir };
        Self::cong(self.gg.cap[e3], self.use_e[e3], self.hist_e[e3], self.pres) + wd
    }
    pub fn via(&self, t: usize) -> f64 {
        self.prm.via_cost * Self::cong(self.gg.via_cap[t], self.use_v[t], self.hist_v[t], self.pres)
    }
    pub fn add(&mut self, a: &Assign, d: i32) {
        for &(e, l) in &a.layer {
            let e3 = self.p.e3(self.gg, l, e);
            self.use_e[e3] += d;
        }
        for &t in &a.vias {
            self.use_v[t] += d;
        }
    }
    pub fn over_e(&self, e3: usize) -> i32 {
        (self.use_e[e3] - self.gg.cap[e3]).max(0)
    }
    pub fn over_v(&self, t: usize) -> i32 {
        (self.use_v[t] - self.gg.via_cap[t]).max(0)
    }
    /// Total overflow of the 3D edges and the via resources.
    pub fn overflow(&self) -> (i64, i64) {
        let e = (0..self.use_e.len()).map(|i| self.over_e(i) as i64).sum();
        let v = (0..self.use_v.len()).map(|i| self.over_v(i) as i64).sum();
        (e, v)
    }
    fn bump_history(&mut self) {
        for i in 0..self.use_e.len() {
            if self.over_e(i) > 0 {
                self.hist_e[i] += self.prm.hist_inc;
            }
        }
        for i in 0..self.use_v.len() {
            if self.over_v(i) > 0 {
                self.hist_v[i] += self.prm.hist_inc;
            }
        }
    }
}

/// Exact layer assignment of one net's tree (see the module doc). Work charged to `budget`: nodes x layers.
pub fn assign_net(c: &Costs, t: &Tree2, budget: &Budget) -> Assign {
    let nl = c.gg.nl;
    if nl == 0 {
        return Assign::default();
    }
    let p = c.p;
    // nodes and adjacency
    let mut adj: BTreeMap<usize, Vec<(usize, usize)>> = BTreeMap::new();
    for &e in &t.edges {
        let (a, b) = p.ends(e);
        adj.entry(a).or_default().push((b, e));
        adj.entry(b).or_default().push((a, e));
    }
    let mut pin_mask: BTreeMap<usize, u64> = BTreeMap::new();
    let all: u64 = if nl >= 64 { u64::MAX } else { (1u64 << nl) - 1 };
    for &(tile, m) in &t.pins {
        *pin_mask.entry(tile).or_insert(all) &= m;
        adj.entry(tile).or_default();
    }
    let has_pin: BTreeSet<usize> = t.pins.iter().map(|x| x.0).collect();
    budget.spend((adj.len() * nl) as u64 + 1);
    let mut out = Assign::default();
    let mut seen: BTreeSet<usize> = BTreeSet::new();
    let ok = |v: usize, l: usize| pin_mask.get(&v).map(|m| m >> l & 1 == 1).unwrap_or(true);
    let nodes: Vec<usize> = adj.keys().cloned().collect();
    for &root in &nodes {
        if seen.contains(&root) {
            continue;
        }
        // DFS order with parents (edge into each node)
        let mut order: Vec<(usize, usize, usize)> = vec![]; // (node, parent, edge into it)
        let mut st = vec![(root, usize::MAX, usize::MAX)];
        seen.insert(root);
        while let Some((v, par, e)) = st.pop() {
            order.push((v, par, e));
            for &(w, ew) in adj[&v].iter().rev() {
                if !seen.contains(&w) {
                    seen.insert(w);
                    st.push((w, v, ew));
                }
            }
        }
        let idx: BTreeMap<usize, usize> = order.iter().enumerate().map(|(i, x)| (x.0, i)).collect();
        let n = order.len();
        let mut children: Vec<Vec<usize>> = vec![vec![]; n];
        for (i, &(_, par, _)) in order.iter().enumerate() {
            if par != usize::MAX {
                children[idx[&par]].push(i);
            }
        }
        // f[i][l]: cost of the subtree of i including its parent edge on layer l
        let mut f = vec![vec![0.0f64; nl]; n];
        // a[i][l]: subtree cost below i when all children take layer l (no via; INF when pins forbid l)
        let mut a = vec![vec![0.0f64; nl]; n];
        let mut bcost = vec![0.0f64; n];
        let inf = f64::INFINITY;
        for i in (0..n).rev() {
            let v = order[i].0;
            let mut b = c.via(v);
            for &ch in &children[i] {
                b += f[ch].iter().cloned().fold(inf, f64::min);
            }
            bcost[i] = b;
            for l in 0..nl {
                a[i][l] = if ok(v, l) { children[i].iter().map(|&ch| f[ch][l]).sum() } else { inf };
            }
            let e = order[i].2;
            if e != usize::MAX {
                for l in 0..nl {
                    f[i][l] = c.edge(e, l) + a[i][l].min(b);
                }
            }
        }
        // reconstruct: root picks the best of (all on l) and (via)
        let mut lay = vec![usize::MAX; n]; // layer of the edge into i
        let mut via_at = vec![false; n];
        let best_l = |row: &[f64]| (0..nl).fold(0, |bi, l| if row[l] < row[bi] - 1e-12 { l } else { bi });
        // root
        {
            let bl = best_l(&a[0]);
            // a root without children and with a pin set that shares a layer needs nothing
            if a[0][bl] <= bcost[0] {
                for &ch in &children[0] {
                    lay[ch] = bl;
                }
            } else {
                via_at[0] = true;
                for &ch in &children[0] {
                    lay[ch] = best_l(&f[ch]);
                }
            }
        }
        for i in 1..n {
            let l = lay[i];
            if a[i][l] <= bcost[i] {
                for &ch in &children[i] {
                    lay[ch] = l;
                }
            } else {
                via_at[i] = true;
                for &ch in &children[i] {
                    lay[ch] = best_l(&f[ch]);
                }
            }
        }
        for i in 0..n {
            if order[i].2 != usize::MAX {
                out.layer.push((order[i].2, lay[i]));
            }
            // a via at a node without edges and with a single pin is pointless (cannot happen: a[0] = 0 there)
            if via_at[i] && (order.len() > 1 || has_pin.contains(&order[i].0)) {
                out.vias.push(order[i].0);
            }
        }
    }
    out.layer.sort_unstable();
    out.vias.sort_unstable();
    out.vias.dedup();
    out
}

/// Statistics of the negotiated assignment.
#[derive(Clone, Debug, Default, serde::Serialize)]
pub struct LaStats {
    /// (edge overflow, via overflow) after the first assignment and after each round
    pub overflow: Vec<(i64, i64)>,
    pub vias: usize,
    pub reassigned: usize,
}

/// Assign every net (map order), then re-assign the nets on overflowed resources for `prm.rounds` rounds.
/// Returns the assignment per net (nets missing: budget out before their first assignment).
pub fn assign_all(gg: &GlobalGraph, p: &Plane2, dirs: &[Dir], prm: LaParams, trees: &BTreeMap<String, Tree2>, order: &[String], budget: &Budget) -> (BTreeMap<String, Assign>, LaStats) {
    let rounds = prm.rounds;
    let growth = prm.pres_growth;
    let mut c = Costs::new(gg, p, dirs, prm);
    let mut out: BTreeMap<String, Assign> = BTreeMap::new();
    let mut st = LaStats::default();
    for n in order {
        let Some(t) = trees.get(n) else { continue };
        if budget.exhausted() {
            break;
        }
        let a = assign_net(&c, t, budget);
        c.add(&a, 1);
        out.insert(n.clone(), a);
    }
    st.overflow.push(c.overflow());
    for _ in 0..rounds {
        if c.overflow() == (0, 0) || budget.exhausted() {
            break;
        }
        c.bump_history();
        c.pres *= growth;
        let mut changed = 0;
        for n in order {
            let Some(a) = out.get(n) else { continue };
            let (es, vs) = a.res(p, gg);
            if !es.iter().any(|&e| c.over_e(e) > 0) && !vs.iter().any(|&v| c.over_v(v) > 0) {
                continue;
            }
            if budget.exhausted() {
                break;
            }
            let a = a.clone();
            c.add(&a, -1);
            let b = assign_net(&c, &trees[n], budget);
            c.add(&b, 1);
            if b != a {
                changed += 1;
            }
            out.insert(n.clone(), b);
        }
        st.reassigned += changed;
        st.overflow.push(c.overflow());
        if changed == 0 {
            break;
        }
    }
    st.vias = out.values().map(|a| a.vias.len()).sum();
    (out, st)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::zoo::ir::global_graph::GlobalParams;
    use crate::zoo::{fixtures, Board, Ctx};

    fn setup() -> (std::sync::Arc<GlobalGraph>, Board) {
        let b = Board::new(fixtures::crossing());
        let ctx = Ctx::plain(0);
        (ctx.ir::<GlobalGraph>(&b, &GlobalParams::default()), b)
    }

    #[test]
    fn plane_indexing_roundtrips() {
        let (gg, _) = setup();
        let p = Plane2::new(&gg);
        for e in 0..p.n_edges() {
            let (a, b) = p.ends(e);
            assert_eq!(p.edge_between(a, b), Some(e));
            assert_eq!(p.edge_between(b, a), Some(e));
            let mut nb = vec![];
            p.neighbors(a, &mut nb);
            assert!(nb.contains(&(b, e)));
        }
        assert!(p.cap.iter().all(|&c| c >= 0));
    }

    #[test]
    fn straight_line_on_one_layer_and_turns_follow_directions() {
        let (gg, b) = setup();
        let p = Plane2::new(&gg);
        let dirs = directions(b.model(), &gg);
        assert_eq!(dirs, vec![Dir::H, Dir::V], "no copper: alternate");
        let c = Costs::new(&gg, &p, &dirs, LaParams::default());
        // a straight horizontal run of 3 edges between two pins on layer 0: no via, all on layer 0
        let es: Vec<usize> = (0..3).map(|x| p.h(x, 1)).collect();
        let t = Tree2 { edges: es.clone(), pins: vec![(p.tile(0, 1), 1), (p.tile(3, 1), 1)] };
        let a = assign_net(&c, &t, &Budget::unlimited());
        assert!(a.vias.is_empty());
        assert!(a.layer.iter().all(|&(_, l)| l == 0));
        // pins on layer 0 at both ends, long vertical run: with cheap vias it goes to the vertical layer
        let es: Vec<usize> = (0..4).map(|y| p.v(1, y)).collect();
        let t = Tree2 { edges: es, pins: vec![(p.tile(1, 0), 1), (p.tile(1, 4), 1)] };
        let mut prm = LaParams::default();
        prm.via_cost = 0.5;
        let c2 = Costs::new(&gg, &p, &dirs, prm.clone());
        let a = assign_net(&c2, &t, &Budget::unlimited());
        assert_eq!(a.vias.len(), 2, "{a:?}");
        assert!(a.layer.iter().all(|&(_, l)| l == 1));
        // expensive vias: stays on the pins' layer
        prm.via_cost = 10.0;
        let c3 = Costs::new(&gg, &p, &dirs, prm);
        let a = assign_net(&c3, &t, &Budget::unlimited());
        assert!(a.vias.is_empty() && a.layer.iter().all(|&(_, l)| l == 0));
        // pins on different layers in one tile and no edges: one via
        let t = Tree2 { edges: vec![], pins: vec![(p.tile(2, 2), 1), (p.tile(2, 2), 2)] };
        assert_eq!(assign_net(&c, &t, &Budget::unlimited()).vias, vec![p.tile(2, 2)]);
    }

    #[test]
    fn dp_is_optimal_against_brute_force() {
        let (gg, b) = setup();
        let p = Plane2::new(&gg);
        let dirs = directions(b.model(), &gg);
        let c = Costs::new(&gg, &p, &dirs, LaParams::default());
        // an L with a branch: (0,1)-(1,1)-(2,1), (1,1)-(1,2)-(1,3); pins at three ends, mixed layers
        let es = vec![p.h(0, 1), p.h(1, 1), p.v(1, 1), p.v(1, 2)];
        let pins = vec![(p.tile(0, 1), 1u64), (p.tile(2, 1), 2), (p.tile(1, 3), 3)];
        let t = Tree2 { edges: es.clone(), pins: pins.clone() };
        let a = assign_net(&c, &t, &Budget::unlimited());
        let cost_of = |lay: &[usize]| -> f64 {
            let mut tot = 0.0;
            let mut inc: BTreeMap<usize, BTreeSet<usize>> = BTreeMap::new();
            for (k, &e) in es.iter().enumerate() {
                tot += c.edge(e, lay[k]);
                let (x, y) = p.ends(e);
                inc.entry(x).or_default().insert(lay[k]);
                inc.entry(y).or_default().insert(lay[k]);
            }
            for (&tile, ls) in &inc {
                let pm: Vec<u64> = pins.iter().filter(|x| x.0 == tile).map(|x| x.1).collect();
                let shared = (0..2).any(|l| ls.iter().all(|&x| x == l) && pm.iter().all(|m| m >> l & 1 == 1));
                if !shared {
                    tot += c.via(tile);
                }
            }
            tot
        };
        let mut best = f64::INFINITY;
        for mask in 0..16usize {
            let lay: Vec<usize> = (0..4).map(|k| mask >> k & 1).collect();
            best = best.min(cost_of(&lay));
        }
        let lay: Vec<usize> = es.iter().map(|e| a.layer.iter().find(|x| x.0 == *e).unwrap().1).collect();
        assert!((cost_of(&lay) - best).abs() < 1e-9, "dp {} brute {}", cost_of(&lay), best);
    }

    #[test]
    fn negotiation_reduces_overflow() {
        let (gg, b) = setup();
        let p = Plane2::new(&gg);
        let dirs = directions(b.model(), &gg);
        // many nets on the same horizontal run, more than one layer holds
        let cap0 = gg.cap[p.e3(&gg, 0, p.h(1, 2))];
        let n = (cap0 + 3) as usize;
        let mut trees = BTreeMap::new();
        let mut order = vec![];
        for i in 0..n {
            let name = format!("N{i}");
            trees.insert(name.clone(), Tree2 { edges: vec![p.h(0, 2), p.h(1, 2), p.h(2, 2)], pins: vec![(p.tile(0, 2), 3), (p.tile(3, 2), 3)] });
            order.push(name);
        }
        let (asg, st) = assign_all(&gg, &p, &dirs, LaParams::default(), &trees, &order, &Budget::unlimited());
        assert_eq!(asg.len(), n);
        assert!(st.overflow.last().unwrap().0 <= st.overflow[0].0);
        assert_eq!(st.overflow.last().unwrap().0, 0, "{st:?}");
    }
}
