//! `global-corridor`: global routing on the tile graph (`zoo/ir/global_graph.rs`), then detailed maze routing of
//! each net inside its corridor.
//!
//! 1. Global: every open net is decomposed into two-pin tile connections (RMST of its copper components, Prim
//!    order); each connection is a Dijkstra search on the (layer, tile) graph from the net's tree so far to the
//!    next component's tiles. Negotiated congestion (PathFinder): the cost of a resource is
//!    `base * (1 + history) * (1 + pres * overflow_if_used)` (+ a fixed penalty on zero-capacity resources);
//!    after each pass, nets that touch an overflowed resource are ripped and rerouted, history grows on every
//!    overflowed resource and `pres` doubles. Usage starts from the existing copper (`GlobalGraph::base`).
//!    Deterministic: integer priorities, node ids break ties, nets in `general::net_order` (seeded).
//! 2. Detailed: nets in the same order, the search of `greedy-lee` (copied here) restricted to the corridor of
//!    the net's tile paths: first the path's tiles on their layers, then +1 tile on every layer, +3 tiles, then
//!    unrestricted. A level is kept when every component is joined and the new copper passes `check_new_copper`
//!    against the board and the nets kept so far; otherwise the next, wider level is tried; when no level joins
//!    all components, the legal attempt joining the most is kept.
//!
//! Departures from the textbook: the global graph is 3D (layers and vias), not a 2D projection; the detailed
//! router does not negotiate (earlier nets are walls, as in `greedy-lee`), the corridor only orders and focuses it.

use std::cmp::Reverse;
use std::collections::{BTreeMap, BTreeSet, BinaryHeap};

use crate::geom::merge_collinear;
use crate::obstacles::{check_new_copper, Kind as ItemKind, NetRoute, NewVia, Obstacles, Routes, Seg};
use crate::route::grid::{Grid, FREE};
use crate::route::{conn, general};
use crate::zoo::budget::Budget;
use crate::zoo::ir::global_graph::{GlobalGraph, GlobalParams, Res, Usage};
use crate::zoo::ir::grid::GridParams;
use crate::zoo::ir::obstacles::ObsParams;
use crate::zoo::registry::Registry;
use crate::zoo::{derive, score, Board, Ctx, Kind, Stage};

pub struct GlobalCorridor {
    /// cost of a via in grid steps (detailed)
    pub via_cost: f64,
    /// tile edge in track pitches
    pub tile_tracks: usize,
    /// PathFinder passes at most
    pub iters: usize,
    /// share of the budget the global phase may use at most
    pub global_share: f64,
}

impl Default for GlobalCorridor {
    fn default() -> Self {
        GlobalCorridor { via_cost: 10.0, tile_tracks: 10, iters: 8, global_share: 0.2 }
    }
}

#[cfg_attr(not(feature = "zoo-research"), allow(unused_variables))]
pub fn register(r: &mut Registry) {
    #[cfg(feature = "zoo-research")]
    r.algo(GlobalCorridor::default(), "PathFinder global routing on a tile graph, then per-net maze routing inside the corridor (widened on failure)");
}

const NONE: usize = usize::MAX;

// ---------------------------------------------------------------- global phase

struct Global<'a> {
    gg: &'a GlobalGraph,
    use_: Usage,
    hist: Usage,
    pres: f64,
    dist: Vec<f64>,
    prev: Vec<usize>,
    tgt: Vec<bool>,
}

impl<'a> Global<'a> {
    fn cost(&self, r: Res) -> f64 {
        let base = match r {
            Res::Edge(_) => 1.0,
            Res::Via(_) => 0.5,
        };
        let cap = self.gg.capacity(r);
        let ov = (self.use_.get(r) + 1 - cap).max(0) as f64;
        let mut c = base * (1.0 + self.hist.get(r) as f64) * (1.0 + self.pres * ov);
        if cap <= 0 {
            c += 4.0;
        }
        c
    }

    /// Dijkstra from `src` to any node with `tgt` set; None when the budget runs out.
    fn search(&mut self, src: &BTreeSet<usize>, budget: &Budget) -> Option<Vec<usize>> {
        let mut heap: BinaryHeap<Reverse<(u64, usize)>> = BinaryHeap::new();
        let mut seen = vec![];
        for &s in src {
            self.dist[s] = 0.0;
            self.prev[s] = NONE;
            seen.push(s);
            heap.push(Reverse((0, s)));
        }
        let mut found = NONE;
        let mut pops = 0u64;
        let mut out_of_budget = false;
        while let Some(Reverse((pq, u))) = heap.pop() {
            if pq > (self.dist[u] * 1e6) as u64 {
                continue;
            }
            pops += 1;
            if pops % 256 == 0 && !budget.spend(256) {
                out_of_budget = true;
                break;
            }
            if self.tgt[u] {
                found = u;
                break;
            }
            let du = self.dist[u];
            for (v, r) in self.gg.neighbors(u) {
                let nd = du + self.cost(r);
                if nd < self.dist[v] {
                    if self.dist[v].is_infinite() {
                        seen.push(v);
                    }
                    self.dist[v] = nd;
                    self.prev[v] = u;
                    heap.push(Reverse(((nd * 1e6) as u64, v)));
                }
            }
        }
        budget.spend(pops % 256);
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
        if out_of_budget {
            None
        } else {
            path
        }
    }

    /// Tile paths of one net (None: budget out).
    fn route_net(&mut self, net: &str, budget: &Budget) -> Option<Vec<Vec<usize>>> {
        let ts = &self.gg.terms[net];
        let conns = self.gg.decompose(net);
        let mut tree: BTreeSet<usize> = BTreeSet::new();
        if let Some(&(i, _)) = conns.first() {
            tree.extend(ts[i].nodes.iter().cloned());
        }
        let mut paths = vec![];
        for (_, j) in conns {
            if ts[j].nodes.iter().any(|n| tree.contains(n)) {
                tree.extend(ts[j].nodes.iter().cloned());
                continue;
            }
            ts[j].nodes.iter().for_each(|&n| self.tgt[n] = true);
            let p = self.search(&tree, budget);
            ts[j].nodes.iter().for_each(|&n| self.tgt[n] = false);
            let p = p?;
            tree.extend(p.iter().cloned());
            tree.extend(ts[j].nodes.iter().cloned());
            paths.push(p);
        }
        Some(paths)
    }
}

/// PathFinder over the open nets: tile paths per net (nets missing from the map got no plan: budget out).
fn global_route(gg: &GlobalGraph, nets: &[String], iters: usize, budget: &Budget) -> BTreeMap<String, Vec<Vec<usize>>> {
    let nn = gg.n_nodes();
    let mut gl = Global { gg, use_: gg.base.clone(), hist: Usage::zero(gg), pres: 1.0, dist: vec![f64::INFINITY; nn], prev: vec![NONE; nn], tgt: vec![false; nn] };
    let mut plan: BTreeMap<String, (Vec<Vec<usize>>, Vec<Res>)> = BTreeMap::new();
    let nets: Vec<&String> = nets.iter().filter(|n| gg.terms.get(*n).map(|t| t.len() >= 2).unwrap_or(false)).collect();
    'outer: for it in 0..iters.max(1) {
        for &n in &nets {
            if let Some((_, res)) = plan.get(n) {
                if it > 0 && res.iter().all(|&r| gl.use_.over(gg, r) == 0) {
                    continue;
                }
                let res = res.clone();
                gl.use_.add_all(&res, -1);
            }
            let Some(paths) = gl.route_net(n, budget) else {
                // budget out: keep the previous plan of this net (its usage is gone, which is harmless now)
                break 'outer;
            };
            let res = gg.path_res(&paths);
            gl.use_.add_all(&res, 1);
            plan.insert(n.clone(), (paths, res));
        }
        if gl.use_.total_overflow(gg) == 0 {
            break;
        }
        for e in 0..gl.use_.edge.len() {
            if gl.use_.over(gg, Res::Edge(e)) > 0 {
                gl.hist.edge[e] += 1;
            }
        }
        for t in 0..gl.use_.via.len() {
            if gl.use_.over(gg, Res::Via(t)) > 0 {
                gl.hist.via[t] += 1;
            }
        }
        gl.pres *= 2.0;
    }
    plan.into_iter().map(|(n, (p, _))| (n, p)).collect()
}

// ---------------------------------------------------------------- detailed phase (search of greedy-lee + corridor)

/// Lee / Dijkstra maze of greedy-lee with an optional corridor restriction (public for reuse; behaviour as used
/// here: `search` from source cells to the `tgt` cells, `wall` after a net is kept).
pub struct Maze<'a> {
    pub g: &'a Grid,
    pub wall_t: Vec<bool>,
    pub wall_v: Vec<bool>,
    pub dist: Vec<f64>,
    pub prev: Vec<usize>,
    pub tgt: Vec<bool>,
    /// corridor cells (used when `restrict`)
    pub corr: Vec<bool>,
    pub restrict: bool,
}

impl<'a> Maze<'a> {
    pub fn usable(&self, k: usize, ni: i32, f: usize) -> bool {
        let v = self.g.mask[k][f];
        (v == FREE || v == ni) && !self.wall_t[f]
    }

    pub fn allowed(&self, k: usize, ni: i32, f: usize) -> bool {
        self.usable(k, ni, f) && (!self.restrict || self.corr[f] || self.tgt[f])
    }

    pub fn via_ok(&self, k: usize, ni: i32, c: usize) -> bool {
        let v = self.g.vmask[k][c];
        (v == FREE || v == ni) && !self.wall_v[c]
    }

    pub fn search(&mut self, k: usize, ni: i32, src: &[usize], via_cost: f64, ctx: &Ctx) -> Option<Vec<usize>> {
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
                if self.allowed(k, ni, v) {
                    relax(v, c, self, &mut heap);
                }
            }
            let p = y * nx + x;
            if self.via_ok(k, ni, p) {
                for l2 in 0..nl {
                    let v = l2 * plane + p;
                    if l2 != l && self.allowed(k, ni, v) {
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

    pub fn wall(&mut self, cells: &[usize], vias: &[usize], kernels: &(Vec<(i64, i64)>, Vec<(i64, i64)>, Vec<(i64, i64)>)) {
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

    /// Join the components (first one is the tree): paths of the joins made, in order.
    pub fn join(&mut self, k: usize, ni: i32, comps: &[BTreeSet<usize>], via_cost: f64, ctx: &Ctx) -> Vec<Vec<usize>> {
        let mut comps: Vec<&BTreeSet<usize>> = comps.iter().collect();
        let mut tree: Vec<usize> = comps.remove(0).iter().cloned().collect();
        let mut paths = vec![];
        while !comps.is_empty() {
            for c in &comps {
                c.iter().for_each(|&f| self.tgt[f] = true);
            }
            let path = self.search(k, ni, &tree, via_cost, ctx);
            for c in &comps {
                c.iter().for_each(|&f| self.tgt[f] = false);
            }
            let Some(path) = path else { break };
            let end = *path.last().unwrap();
            let j = comps.iter().position(|c| c.contains(&end)).unwrap();
            tree.extend(path.iter().cloned());
            tree.extend(comps.remove(j).iter().cloned());
            paths.push(path);
        }
        paths
    }
}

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

impl Stage for GlobalCorridor {
    fn name(&self) -> &str {
        "global-corridor"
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
        if layers.is_empty() {
            return Ok(b.clone());
        }
        let order = general::net_order(m, &nets, ctx.seed);
        let gg = ctx.ir::<GlobalGraph>(b, &GlobalParams { layers: layers.clone(), pitch: None, tile_tracks: self.tile_tracks, fills: false });
        let gb = ctx.budget.sub(((ctx.budget.remaining() as f64) * self.global_share) as u64);
        let plan = global_route(&gg, &order, self.iters, &gb);
        ctx.event(self.name(), "global", serde_json::json!({"planned": plan.len(), "nets": order.len(), "used": gb.used()}));

        let obs = ctx.ir::<Obstacles>(b, &ObsParams::default());
        let g = ctx.ir::<Grid>(b, &GridParams { nets: nets.clone(), layers, pitch: None, obs: ObsParams::default() });
        let kernels = g.kernels(&rules);
        let size = g.l * g.ny * g.nx;
        let mut mz = Maze { g: &g, wall_t: vec![false; size], wall_v: vec![false; g.ny * g.nx], dist: vec![f64::INFINITY; size], prev: vec![NONE; size], tgt: vec![false; size], corr: vec![false; size], restrict: false };
        let mut kept = Routes::new();
        let plane = g.nx * g.ny;
        for n in order {
            if ctx.budget.exhausted() {
                break;
            }
            let (k, ni) = (g.cls_of[&n], g.ni[&n]);
            let items: Vec<&crate::obstacles::Item> = obs.items.iter().filter(|it| it.net == n).collect();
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
                continue;
            }
            // corridor levels: (margin, all layers); None = unrestricted
            let nodes: Vec<usize> = plan.get(&n).map(|ps| ps.iter().flatten().cloned().collect::<BTreeSet<usize>>().into_iter().collect()).unwrap_or_default();
            let mut levels: Vec<Option<(usize, bool)>> = vec![];
            if !nodes.is_empty() {
                levels.extend([Some((0, false)), Some((1, true)), Some((3, true))]);
            }
            levels.push(None);
            let mut best: Option<(usize, NetRoute, Vec<Vec<usize>>)> = None;
            for lv in levels {
                if ctx.budget.exhausted() {
                    break;
                }
                let cells = match lv {
                    Some((mg, all)) => gg.corridor(&g, &nodes, mg, all),
                    None => vec![],
                };
                cells.iter().for_each(|&f| mz.corr[f] = true);
                mz.restrict = lv.is_some();
                let paths = mz.join(k, ni, &comps, self.via_cost, ctx);
                cells.iter().for_each(|&f| mz.corr[f] = false);
                mz.restrict = false;
                if paths.is_empty() || best.as_ref().map(|b| b.0 >= paths.len()).unwrap_or(false) {
                    continue;
                }
                let route = realise(&g, k, &paths);
                let mut trial = kept.clone();
                trial.insert(n.clone(), route.clone());
                if !check_new_copper(&obs, &trial, &rules).is_empty() {
                    ctx.event(self.name(), "rejected", serde_json::json!({"net": n, "level": format!("{lv:?}")}));
                    continue;
                }
                let full = paths.len() + 1 == comps.len();
                best = Some((paths.len(), route, paths));
                if full {
                    break;
                }
            }
            let Some((_, route, paths)) = best else { continue };
            let cells: Vec<usize> = paths.iter().flatten().cloned().collect();
            let vias: Vec<usize> = paths.iter().flat_map(|p| p.windows(2).filter(|w| w[0] / plane != w[1] / plane).map(|w| w[1] % plane)).collect();
            mz.wall(&cells, &vias, &kernels);
            kept.insert(n.clone(), route);
        }
        let ed = general::Edits { engine: "global-corridor".into(), rip_mode: "none".into(), routes: kept, no_merge: true, ..Default::default() };
        Ok(b.apply(&ed))
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::zoo::fixtures;

    #[test]
    fn routes_the_crossing_board_deterministically() {
        let b = Board::new(fixtures::crossing());
        let run = || {
            let ctx = Ctx::new(Default::default(), 3, Budget::new(20_000_000, None));
            GlobalCorridor::default().run(&b, &ctx).unwrap()
        };
        let (o1, o2) = (run(), run());
        assert_eq!(o1.hash(), o2.hash());
        let ctx = Ctx::plain(0);
        assert!(score::fast(&o1, &ctx).unrouted < score::fast(&b, &ctx).unrouted);
    }

    #[test]
    fn global_plan_connects_every_terminal() {
        let b = Board::new(fixtures::crossing());
        let ctx = Ctx::plain(0);
        let gg = ctx.ir::<GlobalGraph>(&b, &GlobalParams::default());
        let nets = derive::signal_nets(b.model());
        let plan = global_route(&gg, &nets, 8, &Budget::unlimited());
        assert_eq!(plan.len(), nets.len());
        for (n, paths) in &plan {
            let ts = &gg.terms[n];
            let first = paths.first().unwrap();
            assert!(ts.iter().any(|t| t.nodes.contains(&first[0])), "{n}: starts at a terminal");
            assert!(ts.iter().any(|t| t.nodes.contains(first.last().unwrap())), "{n}: ends at a terminal");
            for p in paths {
                assert!(p.windows(2).all(|w| gg.res_between(w[0], w[1]).is_some()), "{n}: adjacent steps");
            }
        }
    }
}
