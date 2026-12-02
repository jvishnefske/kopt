//! `greedy-lee`: the reference algorithm and the template to copy.
//!
//! Sequential maze routing: nets in `general::net_order` (short nets first, jittered by the seed); for each net,
//! its copper components (pads + existing tracks/vias) are joined one at a time by a Lee wavefront (Dijkstra with
//! step costs: 1 straight, 1.5 diagonal, `via_cost` per through via) on the `Grid` IR, with the new copper of
//! earlier nets as walls (dilated
//! by the grid's exclusion kernels). Each net is checked exactly (`check_new_copper`) before it is kept. No
//! rip-up, no negotiation: a net that does not fit stays as it was (partially joined components are kept).
//!
//! What it shows: reading the board (`ctx.rules`, `derive`, `score::fast`), IRs through the cache
//! (`ctx.ir::<Grid>`), the budget (`ctx.budget.spend` every 1024 expansions), the seed (net order only), and
//! returning `b.apply(&edits)`.

use std::cmp::Reverse;
use std::collections::{BTreeSet, BinaryHeap};

use crate::geom::merge_collinear;
use crate::obstacles::{check_new_copper, Kind as ItemKind, NetRoute, NewVia, Obstacles, Routes, Seg};
use crate::route::grid::{Grid, FREE};
use crate::route::{conn, general};
use crate::zoo::ir::grid::GridParams;
use crate::zoo::ir::obstacles::ObsParams;
use crate::zoo::registry::Registry;
use crate::zoo::{derive, score, Board, Ctx, Kind, Stage};

pub struct GreedyLee {
    /// cost of a via in grid steps
    pub via_cost: f64,
}

impl Default for GreedyLee {
    fn default() -> Self {
        GreedyLee { via_cost: 10.0 }
    }
}

pub fn register(r: &mut Registry) {
    r.algo(GreedyLee::default(), "sequential A* per net on the router grid, earlier nets are walls; no rip-up (reference / template)");
}

/// Mutable search state of one board (public: reusable Lee / Dijkstra maze on the `Grid` IR; `Maze::new`,
/// `search`, `wall`, and `realise` for the copper of cell paths).
pub struct Maze<'a> {
    pub g: &'a Grid,
    /// cells that new copper of earlier nets makes unusable: tracks (flat cells), vias (plane cells)
    pub wall_t: Vec<bool>,
    pub wall_v: Vec<bool>,
    pub dist: Vec<f64>,
    pub prev: Vec<usize>,
    /// target cells of the next `search`
    pub tgt: Vec<bool>,
}

pub const NONE: usize = usize::MAX;

impl<'a> Maze<'a> {
    /// Empty walls and targets for grid `g`.
    pub fn new(g: &'a Grid) -> Maze<'a> {
        let size = g.l * g.ny * g.nx;
        Maze { g, wall_t: vec![false; size], wall_v: vec![false; g.ny * g.nx], dist: vec![f64::INFINITY; size], prev: vec![NONE; size], tgt: vec![false; size] }
    }

    /// Track cell `f` may be used by net index `ni` of class `k`.
    pub fn usable(&self, k: usize, ni: i32, f: usize) -> bool {
        let v = self.g.mask[k][f];
        (v == FREE || v == ni) && !self.wall_t[f]
    }

    /// A through via at plane cell `c` may be used by net index `ni` of class `k`.
    pub fn via_ok(&self, k: usize, ni: i32, c: usize) -> bool {
        let v = self.g.vmask[k][c];
        (v == FREE || v == ni) && !self.wall_v[c]
    }

    /// Wavefront from `src` to any cell with `tgt` set. Returns the path (source first), or None (no path / budget out).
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
                    // integer priority (micro-steps): ties pop in cell order, so the search is deterministic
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

    /// Mark the copper of a kept net as walls for the nets after it.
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
}

/// Segments and vias of a net's cell paths (region widths / vias where the grid has config regions).
pub fn realise(g: &Grid, k: usize, paths: &[Vec<usize>]) -> NetRoute {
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

impl Stage for GreedyLee {
    fn name(&self) -> &str {
        "greedy-lee"
    }
    fn kind(&self) -> Kind {
        Kind::Route
    }

    fn run(&self, b: &Board, ctx: &Ctx) -> anyhow::Result<Board> {
        let m = b.model();
        let rules = ctx.rules(b);
        // nets with missing connections, in the seeded order
        let open = score::fast(b, ctx);
        let nets: Vec<String> = derive::signal_nets(m).into_iter().filter(|n| open.per_net.contains_key(n)).collect();
        if nets.is_empty() {
            return Ok(b.clone());
        }
        let layers = derive::routing_layers(m);
        let obs = ctx.ir::<Obstacles>(b, &ObsParams::default());
        let g = ctx.ir::<Grid>(b, &GridParams { nets: nets.clone(), layers, pitch: None, obs: ObsParams::default() });
        let kernels = g.kernels(&rules);
        let size = g.l * g.ny * g.nx;
        let mut mz = Maze { g: &g, wall_t: vec![false; size], wall_v: vec![false; g.ny * g.nx], dist: vec![f64::INFINITY; size], prev: vec![NONE; size], tgt: vec![false; size] };
        let mut kept = Routes::new();
        for n in general::net_order(m, &nets, ctx.seed) {
            if ctx.budget.exhausted() {
                break;
            }
            let (k, ni) = (g.cls_of[&n], g.ni[&n]);
            // terminal cells of each copper component of the net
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
            // grow a tree from the first component, joining the nearest other one each time
            let mut tree: Vec<usize> = comps.remove(0).into_iter().collect();
            let mut paths = vec![];
            while !comps.is_empty() {
                for c in &comps {
                    c.iter().for_each(|&f| mz.tgt[f] = true);
                }
                let path = mz.search(k, ni, &tree, self.via_cost, ctx);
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
                continue;
            }
            // exact check against the board and the nets kept so far
            let route = realise(&g, k, &paths);
            let mut trial = kept.clone();
            trial.insert(n.clone(), route.clone());
            if !check_new_copper(&obs, &trial, &rules).is_empty() {
                ctx.event(self.name(), "rejected", serde_json::json!({"net": n}));
                continue;
            }
            let plane = g.nx * g.ny;
            let cells: Vec<usize> = paths.iter().flatten().cloned().collect();
            let vias: Vec<usize> = paths.iter().flat_map(|p| p.windows(2).filter(|w| w[0] / plane != w[1] / plane).map(|w| w[1] % plane)).collect();
            mz.wall(&cells, &vias, &kernels);
            kept = trial;
        }
        let ed = general::Edits { engine: "greedy-lee".into(), rip_mode: "none".into(), routes: kept, no_merge: true, ..Default::default() };
        Ok(b.apply(&ed))
    }
}
