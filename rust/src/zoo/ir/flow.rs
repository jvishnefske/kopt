//! A small, deterministic, dependency-free network-flow library (integer capacities and costs).
//!
//! * [`Network::max_flow`]: Dinic (BFS levels, iterative blocking-flow DFS);
//! * [`Network::min_cost_flow`]: successive shortest paths with Johnson potentials (Dijkstra on reduced costs; a
//!   Bellman-Ford pass first when some arc has a negative cost), up to a flow limit: min-cost max-flow;
//! * [`min_cost_matching`]: minimum-cost maximum-cardinality bipartite matching built on it;
//! * [`split_nodes`]: node capacities by node splitting (`in(v) -> out(v)` with the node's capacity / cost);
//! * [`Network::decompose`]: flow decomposition into source-sink paths (cycles of the flow are cancelled away).
//!
//! Everything is deterministic: adjacency lists are in insertion order, the heap breaks ties by node index. Work is
//! metered through a `meter(units) -> bool` callback (one unit per node scan); when it returns `false` the algorithm
//! stops and leaves a valid (feasible, possibly non-maximal) flow in the network.

use std::cmp::Reverse;
use std::collections::{BinaryHeap, VecDeque};

pub const INF: i64 = i64::MAX / 4;

/// A directed arc of the residual network. Arc `e` and `e ^ 1` are a forward / backward pair.
#[derive(Clone, Debug)]
pub struct FArc {
    pub to: usize,
    /// residual capacity
    pub cap: i64,
    pub cost: i64,
    /// the capacity it was created with (0 for a backward arc)
    pub orig: i64,
}

#[derive(Clone, Debug, Default)]
pub struct Network {
    pub adj: Vec<Vec<usize>>,
    pub arcs: Vec<FArc>,
}

#[derive(Clone, Debug, PartialEq, Eq)]
pub struct FlowResult {
    pub flow: i64,
    pub cost: i64,
    /// false when the meter stopped the run (the flow is feasible but maybe not maximal / not min-cost)
    pub complete: bool,
}

/// One path of a flow decomposition: the forward arcs from source to sink and the amount of flow on it.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct FlowPath {
    pub arcs: Vec<usize>,
    pub nodes: Vec<usize>,
    pub amount: i64,
}

impl Network {
    pub fn new(n: usize) -> Network {
        Network { adj: vec![vec![]; n], arcs: vec![] }
    }

    pub fn len(&self) -> usize {
        self.adj.len()
    }

    pub fn is_empty(&self) -> bool {
        self.adj.is_empty()
    }

    pub fn add_node(&mut self) -> usize {
        self.adj.push(vec![]);
        self.adj.len() - 1
    }

    /// Add arc u -> v with capacity `cap` and cost per unit `cost`; returns the forward arc id (even).
    pub fn add_edge(&mut self, u: usize, v: usize, cap: i64, cost: i64) -> usize {
        let e = self.arcs.len();
        self.arcs.push(FArc { to: v, cap, cost, orig: cap });
        self.arcs.push(FArc { to: u, cap: 0, cost: -cost, orig: 0 });
        self.adj[u].push(e);
        self.adj[v].push(e + 1);
        e
    }

    /// Flow on forward arc `e`.
    pub fn flow(&self, e: usize) -> i64 {
        self.arcs[e].orig - self.arcs[e].cap
    }

    pub fn from(&self, e: usize) -> usize {
        self.arcs[e ^ 1].to
    }

    /// Remove all flow.
    pub fn reset(&mut self) {
        for a in self.arcs.iter_mut() {
            a.cap = a.orig;
        }
    }

    /// Total cost of the current flow.
    pub fn cost(&self) -> i64 {
        (0..self.arcs.len()).step_by(2).map(|e| self.flow(e) * self.arcs[e].cost).sum()
    }

    /// Net flow out of `s`.
    pub fn value(&self, s: usize) -> i64 {
        self.adj[s].iter().map(|&e| if e % 2 == 0 { self.flow(e) } else { -self.flow(e ^ 1) }).sum()
    }

    /// Dinic max-flow from `s` to `t` (adds to the flow already present). Returns the flow added.
    pub fn max_flow(&mut self, s: usize, t: usize, meter: &mut dyn FnMut(u64) -> bool) -> FlowResult {
        let n = self.len();
        let mut total = 0;
        if s == t {
            return FlowResult { flow: 0, cost: 0, complete: true };
        }
        loop {
            // BFS levels
            let mut level = vec![-1i64; n];
            level[s] = 0;
            let mut q = VecDeque::from([s]);
            while let Some(u) = q.pop_front() {
                if !meter(1) {
                    return FlowResult { flow: total, cost: self.cost(), complete: false };
                }
                for &e in &self.adj[u] {
                    let a = &self.arcs[e];
                    if a.cap > 0 && level[a.to] < 0 {
                        level[a.to] = level[u] + 1;
                        q.push_back(a.to);
                    }
                }
            }
            if level[t] < 0 {
                return FlowResult { flow: total, cost: self.cost(), complete: true };
            }
            // blocking flow: iterative DFS with current-arc pointers
            let mut it = vec![0usize; n];
            loop {
                let mut path: Vec<usize> = vec![];
                let mut u = s;
                let found = loop {
                    if u == t {
                        break true;
                    }
                    if !meter(1) {
                        return FlowResult { flow: total, cost: self.cost(), complete: false };
                    }
                    let mut advanced = false;
                    while it[u] < self.adj[u].len() {
                        let e = self.adj[u][it[u]];
                        let a = &self.arcs[e];
                        if a.cap > 0 && level[a.to] == level[u] + 1 {
                            path.push(e);
                            u = a.to;
                            advanced = true;
                            break;
                        }
                        it[u] += 1;
                    }
                    if !advanced {
                        // dead end: retreat
                        level[u] = -1;
                        match path.pop() {
                            Some(e) => {
                                u = self.from(e);
                                it[u] += 1;
                            }
                            None => break false,
                        }
                    }
                };
                if !found {
                    break;
                }
                let f = path.iter().map(|&e| self.arcs[e].cap).min().unwrap_or(0);
                for &e in &path {
                    self.arcs[e].cap -= f;
                    self.arcs[e ^ 1].cap += f;
                }
                total += f;
            }
        }
    }

    /// Min-cost flow from `s` to `t` of value at most `limit` (successive shortest paths with potentials). With
    /// `limit = INF` this is min-cost max-flow. Starts from zero flow (call on a fresh / reset network).
    pub fn min_cost_flow(&mut self, s: usize, t: usize, limit: i64, meter: &mut dyn FnMut(u64) -> bool) -> FlowResult {
        let n = self.len();
        let mut flow = 0i64;
        let mut cost = 0i64;
        if s == t || n == 0 {
            return FlowResult { flow, cost, complete: true };
        }
        // potentials: Bellman-Ford when there are negative costs, else 0
        let mut pot = vec![0i64; n];
        if self.arcs.iter().any(|a| a.cap > 0 && a.cost < 0) {
            let mut d = vec![INF; n];
            d[s] = 0;
            for _ in 0..n {
                if !meter(n as u64) {
                    return FlowResult { flow, cost, complete: false };
                }
                let mut changed = false;
                for u in 0..n {
                    if d[u] == INF {
                        continue;
                    }
                    for &e in &self.adj[u] {
                        let a = &self.arcs[e];
                        if a.cap > 0 && d[u] + a.cost < d[a.to] {
                            d[a.to] = d[u] + a.cost;
                            changed = true;
                        }
                    }
                }
                if !changed {
                    break;
                }
            }
            for v in 0..n {
                pot[v] = if d[v] == INF { 0 } else { d[v] };
            }
        }
        let mut dist = vec![INF; n];
        let mut prev = vec![usize::MAX; n];
        while flow < limit {
            dist.iter_mut().for_each(|x| *x = INF);
            prev.iter_mut().for_each(|x| *x = usize::MAX);
            dist[s] = 0;
            let mut h = BinaryHeap::new();
            h.push(Reverse((0i64, s)));
            while let Some(Reverse((d, u))) = h.pop() {
                if d > dist[u] {
                    continue;
                }
                if !meter(1) {
                    return FlowResult { flow, cost, complete: false };
                }
                for &e in &self.adj[u] {
                    let a = &self.arcs[e];
                    if a.cap <= 0 || pot[a.to] == INF {
                        continue;
                    }
                    let nd = d + a.cost + pot[u] - pot[a.to];
                    if nd < dist[a.to] {
                        dist[a.to] = nd;
                        prev[a.to] = e;
                        h.push(Reverse((nd, a.to)));
                    }
                }
            }
            if dist[t] == INF {
                break;
            }
            for v in 0..n {
                if dist[v] < INF {
                    pot[v] += dist[v];
                }
            }
            // bottleneck
            let mut f = limit - flow;
            let mut v = t;
            while v != s {
                let e = prev[v];
                f = f.min(self.arcs[e].cap);
                v = self.from(e);
            }
            let mut v = t;
            while v != s {
                let e = prev[v];
                self.arcs[e].cap -= f;
                self.arcs[e ^ 1].cap += f;
                cost += f * self.arcs[e].cost;
                v = self.from(e);
            }
            flow += f;
        }
        FlowResult { flow, cost, complete: true }
    }

    /// Decompose the current flow into s-t paths (cycles of flow are dropped). Deterministic: arcs are taken in
    /// adjacency order. The network's flow is left unchanged.
    pub fn decompose(&self, s: usize, t: usize) -> Vec<FlowPath> {
        let mut rem: Vec<i64> = (0..self.arcs.len()).map(|e| if e % 2 == 0 { self.flow(e).max(0) } else { 0 }).collect();
        let mut out = vec![];
        let n = self.len();
        let mut ptr = vec![0usize; n];
        loop {
            // walk from s along arcs with remaining flow; cancel cycles met on the way
            let mut nodes = vec![s];
            let mut arcs: Vec<usize> = vec![];
            let mut on: Vec<usize> = vec![usize::MAX; n];
            on[s] = 0;
            let mut u = s;
            let mut stuck = false;
            while u != t {
                while ptr[u] < self.adj[u].len() && rem[self.adj[u][ptr[u]]] <= 0 {
                    ptr[u] += 1;
                }
                if ptr[u] == self.adj[u].len() {
                    stuck = true;
                    break;
                }
                let e = self.adj[u][ptr[u]];
                let v = self.arcs[e].to;
                if on[v] != usize::MAX {
                    // cycle nodes[on[v]..] + e: cancel its bottleneck, then continue from v
                    let k = on[v];
                    let mut cyc: Vec<usize> = arcs[k..].to_vec();
                    cyc.push(e);
                    let f = cyc.iter().map(|&a| rem[a]).min().unwrap_or(0);
                    for &a in &cyc {
                        rem[a] -= f;
                    }
                    for &w in &nodes[k + 1..] {
                        on[w] = usize::MAX;
                    }
                    nodes.truncate(k + 1);
                    arcs.truncate(k);
                    u = v;
                    continue;
                }
                arcs.push(e);
                nodes.push(v);
                on[v] = nodes.len() - 1;
                u = v;
            }
            if stuck || arcs.is_empty() {
                break;
            }
            let f = arcs.iter().map(|&a| rem[a]).min().unwrap_or(0);
            if f <= 0 {
                break;
            }
            for &a in &arcs {
                rem[a] -= f;
            }
            out.push(FlowPath { arcs, nodes, amount: f });
        }
        out
    }
}

/// Node splitting: every original node `v` (0..caps.len()) becomes `inn[v] -> out[v]` with capacity `caps[v]` and
/// cost `costs[v]`. Arcs into v go to `inn[v]`, arcs out of v leave from `out[v]`.
#[derive(Clone, Debug)]
pub struct NodeSplit {
    pub inn: Vec<usize>,
    pub out: Vec<usize>,
    /// the inn -> out arc of each node
    pub arc: Vec<usize>,
}

pub fn split_nodes(g: &mut Network, caps: &[i64], costs: &[i64]) -> NodeSplit {
    let mut s = NodeSplit { inn: vec![], out: vec![], arc: vec![] };
    for (v, &c) in caps.iter().enumerate() {
        let i = g.add_node();
        let o = g.add_node();
        s.arc.push(g.add_edge(i, o, c, costs.get(v).copied().unwrap_or(0)));
        s.inn.push(i);
        s.out.push(o);
    }
    s
}

/// Minimum-cost maximum-cardinality bipartite matching. `edges`: (left, right, cost); returns the matched pairs
/// (in left order) and the total cost. Negative costs are allowed (maximum weight: negate the weights).
pub fn min_cost_matching(nl: usize, nr: usize, edges: &[(usize, usize, i64)], meter: &mut dyn FnMut(u64) -> bool) -> (Vec<(usize, usize)>, i64, bool) {
    let mut g = Network::new(nl + nr + 2);
    let (s, t) = (nl + nr, nl + nr + 1);
    for l in 0..nl {
        g.add_edge(s, l, 1, 0);
    }
    for r in 0..nr {
        g.add_edge(nl + r, t, 1, 0);
    }
    let ids: Vec<usize> = edges.iter().map(|&(l, r, c)| g.add_edge(l, nl + r, 1, c)).collect();
    let res = g.min_cost_flow(s, t, INF, meter);
    let mut pairs: Vec<(usize, usize)> = edges.iter().zip(&ids).filter(|(_, &e)| g.flow(e) > 0).map(|(&(l, r, _), _)| (l, r)).collect();
    pairs.sort();
    (pairs, res.cost, res.complete)
}

#[cfg(test)]
mod tests {
    use super::*;

    struct Rng(u64);
    impl Rng {
        fn next(&mut self) -> u64 {
            self.0 = self.0.wrapping_add(0x9E37_79B9_7F4A_7C15);
            let mut z = self.0;
            z = (z ^ (z >> 30)).wrapping_mul(0xBF58_476D_1CE4_E5B9);
            z = (z ^ (z >> 27)).wrapping_mul(0x94D0_49BB_1331_11EB);
            z ^ (z >> 31)
        }
        fn below(&mut self, n: u64) -> u64 {
            self.next() % n
        }
    }

    fn free(_: u64) -> bool {
        true
    }

    /// random graph: n nodes, m arcs (u != v), caps 1..=cmax, costs in -neg..=9 (no negative cycles when neg = 0)
    fn random(r: &mut Rng, n: usize, m: usize, cmax: u64) -> Vec<(usize, usize, i64, i64)> {
        (0..m)
            .map(|_| {
                let u = r.below(n as u64) as usize;
                let mut v = r.below(n as u64) as usize;
                if v == u {
                    v = (v + 1) % n;
                }
                (u, v, 1 + r.below(cmax) as i64, r.below(10) as i64)
            })
            .collect()
    }

    fn build(n: usize, es: &[(usize, usize, i64, i64)]) -> (Network, Vec<usize>) {
        let mut g = Network::new(n);
        let ids = es.iter().map(|&(u, v, c, w)| g.add_edge(u, v, c, w)).collect();
        (g, ids)
    }

    /// brute force: min cut over all s-t cuts
    fn brute_max_flow(n: usize, es: &[(usize, usize, i64, i64)], s: usize, t: usize) -> i64 {
        let mut best = INF;
        for mask in 0u32..(1 << n) {
            if mask & (1 << s) == 0 || mask & (1 << t) != 0 {
                continue;
            }
            let c: i64 = es.iter().filter(|&&(u, v, _, _)| mask & (1 << u) != 0 && mask & (1 << v) == 0).map(|e| e.2).sum();
            best = best.min(c);
        }
        best
    }

    /// brute force: every integer flow (caps small), the max value and the min cost at that value
    fn brute_min_cost(n: usize, es: &[(usize, usize, i64, i64)], s: usize, t: usize) -> (i64, i64) {
        let mut best = (0i64, 0i64);
        let mut f = vec![0i64; es.len()];
        loop {
            let mut bal = vec![0i64; n];
            for (k, &(u, v, _, _)) in es.iter().enumerate() {
                bal[u] -= f[k];
                bal[v] += f[k];
            }
            if (0..n).all(|x| x == s || x == t || bal[x] == 0) {
                let val = bal[t];
                let cost: i64 = es.iter().zip(&f).map(|(e, &x)| e.3 * x).sum();
                if val > best.0 || (val == best.0 && cost < best.1) {
                    best = (val, cost);
                }
            }
            // next assignment
            let mut k = 0;
            loop {
                if k == es.len() {
                    return best;
                }
                if f[k] < es[k].2 {
                    f[k] += 1;
                    break;
                }
                f[k] = 0;
                k += 1;
            }
        }
    }

    #[test]
    fn dinic_and_ssp_match_brute_force() {
        let mut r = Rng(1);
        for case in 0..300 {
            let n = 2 + r.below(5) as usize;
            let m = 1 + r.below(7) as usize;
            let es = random(&mut r, n, m, 2);
            let (s, t) = (0, n - 1);
            let mf = brute_max_flow(n, &es, s, t);
            let (g0, _) = build(n, &es);
            let mut g = g0.clone();
            let d = g.max_flow(s, t, &mut free);
            assert_eq!(d.flow, mf, "case {case}: dinic {es:?}");
            assert_eq!(g.value(s), mf);
            let mut g = g0.clone();
            let res = g.min_cost_flow(s, t, INF, &mut free);
            let (bv, bc) = brute_min_cost(n, &es, s, t);
            assert_eq!((res.flow, res.cost), (bv, bc), "case {case}: ssp {es:?}");
            assert_eq!(g.cost(), bc);
            // the decomposition carries the whole value, every path is s..t over arcs with flow
            let ps = g.decompose(s, t);
            assert_eq!(ps.iter().map(|p| p.amount).sum::<i64>(), mf, "case {case}: decomposition");
            for p in &ps {
                assert_eq!(p.nodes[0], s);
                assert_eq!(*p.nodes.last().unwrap(), t);
                assert!(p.arcs.iter().all(|&e| g.flow(e) >= p.amount));
            }
        }
    }

    #[test]
    fn negative_costs_without_negative_cycles() {
        // a DAG (u < v) with negative costs: Bellman-Ford potentials
        let mut r = Rng(9);
        for case in 0..200 {
            let n = 2 + r.below(5) as usize;
            let m = 1 + r.below(7) as usize;
            let es: Vec<_> = random(&mut r, n, m, 2).into_iter().map(|(u, v, c, w)| (u.min(v), u.max(v), c, w - 5)).collect();
            let (s, t) = (0, n - 1);
            let (mut g, _) = build(n, &es);
            let res = g.min_cost_flow(s, t, INF, &mut free);
            assert_eq!((res.flow, res.cost), brute_min_cost(n, &es, s, t), "case {case}: {es:?}");
        }
    }

    #[test]
    fn flow_limit_and_meter() {
        // two parallel unit paths of cost 1 and 5: limit 1 takes the cheap one
        let es = vec![(0, 1, 1, 1), (1, 3, 1, 0), (0, 2, 1, 5), (2, 3, 1, 0)];
        let (mut g, ids) = build(4, &es);
        let r = g.min_cost_flow(0, 3, 1, &mut free);
        assert_eq!((r.flow, r.cost, r.complete), (1, 1, true));
        assert_eq!(g.flow(ids[0]), 1);
        g.reset();
        let mut left = 0u64;
        let r = g.min_cost_flow(0, 3, INF, &mut |n| {
            left += n;
            left <= 2
        });
        assert!(!r.complete);
        assert!(r.flow <= 2);
    }

    #[test]
    fn node_split_caps_node_throughput() {
        // s -> a, s -> b -> v (cap 1 node) -> t1, t2 -> t ; two disjoint routes through v only one unit
        let mut g = Network::new(0);
        let sp = split_nodes(&mut g, &[2, 2, 1, 2], &[0, 0, 0, 0]); // s, a, v, t
        g.add_edge(sp.out[0], sp.inn[1], 2, 0);
        g.add_edge(sp.out[1], sp.inn[2], 2, 0);
        g.add_edge(sp.out[2], sp.inn[3], 2, 0);
        let r = g.max_flow(sp.inn[0], sp.out[3], &mut free);
        assert_eq!(r.flow, 1);
        assert_eq!(g.flow(sp.arc[2]), 1);
    }

    fn brute_matching(nl: usize, nr: usize, es: &[(usize, usize, i64)]) -> (usize, i64) {
        // every subset of edges that is a matching: max size, min cost
        let mut best = (0usize, 0i64);
        for mask in 0u32..(1 << es.len()) {
            let mut ul = vec![false; nl];
            let mut ur = vec![false; nr];
            let mut ok = true;
            let mut c = 0;
            let mut k = 0;
            for (i, &(l, r, w)) in es.iter().enumerate() {
                if mask & (1 << i) == 0 {
                    continue;
                }
                if ul[l] || ur[r] {
                    ok = false;
                    break;
                }
                ul[l] = true;
                ur[r] = true;
                c += w;
                k += 1;
            }
            if ok && (k > best.0 || (k == best.0 && c < best.1)) {
                best = (k, c);
            }
        }
        best
    }

    #[test]
    fn matching_matches_brute_force() {
        let mut r = Rng(5);
        for case in 0..200 {
            let (nl, nr) = (1 + r.below(4) as usize, 1 + r.below(4) as usize);
            let m = r.below(9) as usize;
            let mut es: Vec<(usize, usize, i64)> = (0..m).map(|_| (r.below(nl as u64) as usize, r.below(nr as u64) as usize, r.below(13) as i64 - 4)).collect();
            es.sort();
            es.dedup_by(|a, b| a.0 == b.0 && a.1 == b.1);
            let (pairs, cost, done) = min_cost_matching(nl, nr, &es, &mut free);
            assert!(done);
            assert_eq!((pairs.len(), cost), brute_matching(nl, nr, &es), "case {case}: {es:?}");
        }
    }

    #[test]
    fn decomposition_drops_cycles() {
        // flow pushed by hand around a cycle 1 -> 2 -> 1 plus a path s=0 -> 1 -> 3=t
        let mut g = Network::new(4);
        let a = g.add_edge(0, 1, 1, 0);
        let b = g.add_edge(1, 2, 1, 0);
        let c = g.add_edge(2, 1, 1, 0);
        let d = g.add_edge(1, 3, 1, 0);
        for e in [a, b, c, d] {
            g.arcs[e].cap -= 1;
            g.arcs[e ^ 1].cap += 1;
        }
        let ps = g.decompose(0, 3);
        assert_eq!(ps.len(), 1);
        assert_eq!(ps[0].nodes, vec![0, 1, 3]);
    }
}
