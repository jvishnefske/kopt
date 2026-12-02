//! `steiner-layers`: the classic global -> layer assignment -> track assignment -> detailed flow.
//!
//! 1. **Steiner global routing in 2D** (`zoo/ir/steiner.rs`, `zoo/ir/layer_assign.rs::Plane2`): per open net, a
//!    rectilinear Steiner tree over its copper components (exact up to 5 terminals, iterated 1-Steiner above)
//!    guides a Steiner tree in the layer-collapsed tile graph: the geometric tree's vertices (Steiner points as
//!    optional targets) are joined in breadth-first order, each by a Dijkstra search from the whole tree grown so
//!    far. Negotiated congestion (PathFinder costs, history + present overflow) rips and re-routes the nets on
//!    overflowed 2D edges for a few passes.
//! 2. **Layer assignment** (`zoo/ir/layer_assign.rs`): exact DP per net over its 2D tree (through-via model:
//!    a tile needs a via when its edges and pins do not share a layer), preferred direction per layer from the
//!    board's copper or alternating, negotiated re-assignment of the nets on overflowed 3D edges / via tiles.
//! 3. **Track assignment** (`zoo/ir/track_assign.rs`): per panel (tile row / column on a layer) left-edge
//!    colouring of the nets' straight runs onto the panel's tracks, ties matched to tracks by the Hungarian
//!    method on pin alignment + obstacles on the track (sampled from the detailed grid).
//! 4. **Detailed**: Lee / Dijkstra on the router grid (`greedy_lee::Maze`: walls, masks) with a per-cell cost:
//!    own assigned track 1, free cell `free_cost`, another net's assigned track `other_cost`. Levels per net:
//!    the 3D corridor (assigned layers, via and pin tiles on every layer), then +1 tile on every layer, then
//!    unrestricted; each attempt checked exactly (`check_new_copper` against the board and the nearby kept
//!    nets); the first complete legal level is kept, else the legal one joining the most components.
//!
//! Departures from the textbook: the tile graph's 2D capacity is the sum of the layers' capacities left by the
//! existing copper (no per-layer blockage model in 2D); vias are through vias, so the layer DP has a single via
//! per tile instead of a via stack span; track assignment does not see the detailed obstacles except as a
//! sampled cost; the detailed router does not negotiate (earlier nets are walls), it follows the tracks by cost.

use std::cmp::Reverse;
use std::collections::{BTreeMap, BTreeSet, BinaryHeap};

use crate::geom::P;
use crate::obstacles::{check_new_copper, Kind as ItemKind, NetRoute, Obstacles, Routes};
use crate::route::grid::{Grid, FREE};
use crate::route::{conn, general};
use crate::zoo::algos::greedy_lee::{realise, Maze, NONE};
use crate::zoo::algos::pathfinder_v1;
use crate::zoo::budget::Budget;
use crate::zoo::ir::global_graph::{GlobalGraph, GlobalParams};
use crate::zoo::ir::grid::GridParams;
use crate::zoo::ir::layer_assign::{self, Assign, LaParams, Plane2, Tree2};
use crate::zoo::ir::obstacles::ObsParams;
use crate::zoo::ir::steiner::{self, GraphSteiner, Meter, Metric};
use crate::zoo::ir::track_assign::{self, TrackSeg};
use crate::zoo::registry::Registry;
use crate::zoo::{derive, score, Board, Ctx, Kind, Stage};

#[derive(Clone)]
pub struct SteinerLayers {
    pub name: String,
    /// detailed via cost in grid steps (A/B on 8 train boards x 2 seeds, +w: 15 beat 10 and 20 on total unrouted)
    pub via_cost: f64,
    pub tile_tracks: usize,
    /// 2D negotiation passes
    pub iters2d: usize,
    pub la: LaParams,
    /// share of the budget the global phases may use at most
    pub global_share: f64,
    /// detailed cost factor off the assigned tracks / on another net's track
    pub free_cost: f64,
    pub other_cost: f64,
    /// geometric guide: Steiner tree (true) or plain shortest-path heuristic (false)
    pub guided: bool,
    /// rip-up and reroute rounds at most
    pub rrr_rounds: usize,
    /// hand the nets still open to `pathfinder-v1` (rip blockers rounds) with the rest of the budget; the own
    /// detailed phase then stops at `detail_share` of what is left after the global phases
    pub finish_pf: bool,
    pub detail_share: f64,
}

impl Default for SteinerLayers {
    fn default() -> Self {
        SteinerLayers { name: "steiner-layers".into(), via_cost: 15.0, tile_tracks: 10, iters2d: 6, la: LaParams::default(), global_share: 0.25, free_cost: 1.25, other_cost: 2.5, guided: true, rrr_rounds: 12, finish_pf: false, detail_share: 1.0 }
    }
}

#[cfg_attr(not(feature = "zoo-research"), allow(unused_variables))]
pub fn register(r: &mut Registry) {
    #[cfg(feature = "zoo-research")]
    r.algo(SteinerLayers::default(), "Steiner-tree 2D global routing, DP layer assignment, left-edge track assignment, track-guided Lee detail with rip-up and reroute");
}

/// Per-net plan of the global phases.
#[derive(Default, Clone)]
struct Plan {
    tree: Tree2,
    asg: Assign,
    tracks: Vec<TrackSeg>,
}

/// Terminal data of one net on the 2D plane: per terminal the tiles and the layer mask per tile.
struct Term2 {
    tiles: Vec<usize>,
    masks: BTreeMap<usize, u64>,
    xy: P,
}

fn terms2(gg: &GlobalGraph, p: &Plane2, net: &str) -> Vec<Term2> {
    let Some(ts) = gg.terms.get(net) else { return vec![] };
    ts.iter()
        .map(|t| {
            let mut masks: BTreeMap<usize, u64> = BTreeMap::new();
            for &n in &t.nodes {
                let (l, tx, ty) = gg.unnode(n);
                *masks.entry(p.tile(tx, ty)).or_insert(0) |= 1u64 << l.min(63);
            }
            Term2 { tiles: masks.keys().cloned().collect(), masks, xy: t.xy }
        })
        .collect()
}

/// 2D negotiation state.
struct Route2<'a> {
    p: &'a Plane2,
    use_: Vec<i32>,
    hist: Vec<f64>,
    pres: f64,
}

impl Route2<'_> {
    fn cost(&self, e: usize) -> f64 {
        let cap = self.p.cap[e];
        let over = (self.use_[e] + 1 - cap).max(0) as f64;
        let mut c = (1.0 + self.hist[e]) * (1.0 + self.pres * over);
        if cap <= 0 {
            c += 8.0;
        }
        c
    }
    fn overflow(&self) -> i64 {
        self.use_.iter().zip(&self.p.cap).map(|(u, c)| (u - c).max(0) as i64).sum()
    }
}

/// One net's 2D tree (None: budget out or unreachable).
fn route_net_2d(r2: &Route2, gs: &mut GraphSteiner, ts: &[Term2], geo: &steiner::Tree, guided: bool, gg: &GlobalGraph, budget: &Budget) -> Option<Tree2> {
    let p = r2.p;
    let mut groups: Vec<Vec<usize>> = ts.iter().map(|t| t.tiles.clone()).collect();
    let mut optional = vec![false; groups.len()];
    let order: Vec<usize> = if guided {
        // geometric tree vertices: terminals map to their groups, Steiner points to optional single tiles
        let mut vmap: Vec<usize> = (0..geo.n_term).collect();
        for s in geo.n_term..geo.pts.len() {
            let (tx, ty) = gg.tile_of(geo.pts[s]);
            groups.push(vec![p.tile(tx, ty)]);
            optional.push(true);
            vmap.push(groups.len() - 1);
        }
        let mut o = vec![0];
        o.extend(geo.bfs().into_iter().map(|(v, _)| vmap[v]));
        o
    } else {
        (0..groups.len()).collect()
    };
    let nb = |u: usize, out: &mut Vec<(usize, f64)>| {
        let mut v = Vec::with_capacity(4);
        p.neighbors(u, &mut v);
        out.extend(v.into_iter().map(|(t, e)| (t, r2.cost(e))));
    };
    let paths = gs.route(&groups, &order, &optional, !guided, nb, budget)?;
    let mut edges: BTreeSet<usize> = BTreeSet::new();
    let mut ends: BTreeSet<usize> = BTreeSet::new();
    let mut touched: BTreeSet<usize> = BTreeSet::new();
    for path in &paths {
        ends.insert(path[0]);
        ends.insert(*path.last().unwrap());
        for w in path.windows(2) {
            edges.insert(p.edge_between(w[0], w[1]).expect("adjacent tiles"));
        }
        touched.extend(path.iter().cloned());
    }
    // pins: a terminal attaches at the path ends in its tiles, else at a tile the routes touch, else at a tile
    // it shares with another terminal (joined by copper alone), else at its first tile
    let mut pins = vec![];
    for (i, t) in ts.iter().enumerate() {
        let mut at: Vec<usize> = t.tiles.iter().filter(|x| ends.contains(x)).cloned().collect();
        if at.is_empty() {
            at.extend(t.tiles.iter().filter(|x| touched.contains(x)).take(1));
        }
        if at.is_empty() {
            at.extend(t.tiles.iter().filter(|x| ts.iter().enumerate().any(|(j, o)| j != i && o.masks.contains_key(x))).take(1));
        }
        if at.is_empty() {
            at.extend(t.tiles.iter().take(1));
        }
        for x in at {
            pins.push((x, t.masks[&x]));
        }
    }
    pins.sort_unstable();
    pins.dedup();
    Some(Tree2 { edges: edges.into_iter().collect(), pins })
}

/// Dijkstra on the detailed grid with per-cell cost factors (track ownership) and an optional corridor.
#[allow(clippy::too_many_arguments)]
fn search(mz: &mut Maze, k: usize, ni: i32, src: &[usize], via_cost: f64, corr: Option<&[bool]>, owner: &[i32], f: (f64, f64), soft: Option<f64>, ctx: &Ctx) -> Option<Vec<usize>> {
    let g = mz.g;
    let (nx, ny, nl) = (g.nx, g.ny, g.l);
    let plane = nx * ny;
    let mut heap: BinaryHeap<Reverse<(u64, usize)>> = BinaryHeap::new();
    let mut seen: Vec<usize> = vec![];
    for &s in src {
        mz.dist[s] = 0.0;
        mz.prev[s] = NONE;
        seen.push(s);
        heap.push(Reverse((0, s)));
    }
    // soft: walls of new copper are passable at this extra cost per cell (probe for blockers)
    let mask_ok = |mz: &Maze, v: usize| {
        let m = mz.g.mask[k][v];
        m == FREE || m == ni
    };
    let allowed = |mz: &Maze, v: usize| (if soft.is_some() { mask_ok(mz, v) } else { mz.usable(k, ni, v) }) && corr.map(|c| c[v] || mz.tgt[v]).unwrap_or(true);
    let pen_t = |mz: &Maze, v: usize| if soft.is_some() && mz.wall_t[v] { soft.unwrap() } else { 0.0 };
    let via_allowed = |mz: &Maze, c: usize| {
        if soft.is_some() {
            let m = mz.g.vmask[k][c];
            m == FREE || m == ni
        } else {
            mz.via_ok(k, ni, c)
        }
    };
    let fac = |v: usize| {
        let o = owner[v];
        if o == ni {
            1.0
        } else if o < 0 {
            f.0
        } else {
            f.1
        }
    };
    let mut found = NONE;
    let mut pops = 0u64;
    while let Some(Reverse((pq, u))) = heap.pop() {
        if pq > (mz.dist[u] * 1e6) as u64 {
            continue;
        }
        pops += 1;
        if pops % 1024 == 0 && !ctx.budget.spend(1024) {
            break;
        }
        if mz.tgt[u] {
            found = u;
            break;
        }
        let (l, y, x) = g.unflat(u);
        let du = mz.dist[u];
        let mut relax = |v: usize, c: f64, mz: &mut Maze, heap: &mut BinaryHeap<Reverse<(u64, usize)>>| {
            if du + c < mz.dist[v] {
                if mz.dist[v].is_infinite() {
                    seen.push(v);
                }
                mz.dist[v] = du + c;
                mz.prev[v] = u;
                heap.push(Reverse((((du + c) * 1e6) as u64, v)));
            }
        };
        for (dy, dx, c) in [(-1i64, 0i64, 1.0), (1, 0, 1.0), (0, -1, 1.0), (0, 1, 1.0), (-1, -1, 1.5), (-1, 1, 1.5), (1, -1, 1.5), (1, 1, 1.5)] {
            let (yy, xx) = (y as i64 + dy, x as i64 + dx);
            if yy < 0 || xx < 0 || yy >= ny as i64 || xx >= nx as i64 {
                continue;
            }
            let v = g.flat(l, yy as usize, xx as usize);
            if allowed(mz, v) {
                let c = c * fac(v) + pen_t(mz, v);
                relax(v, c, mz, &mut heap);
            }
        }
        let pc = y * nx + x;
        if via_allowed(mz, pc) {
            let pv = if soft.is_some() && mz.wall_v[pc] { soft.unwrap() * 3.0 } else { 0.0 };
            for l2 in 0..nl {
                let v = l2 * plane + pc;
                if l2 != l && allowed(mz, v) {
                    let c = via_cost + pv + pen_t(mz, v);
                    relax(v, c, mz, &mut heap);
                }
            }
        }
    }
    ctx.budget.spend(pops % 1024);
    let path = (found != NONE).then(|| {
        let mut p = vec![found];
        while mz.prev[*p.last().unwrap()] != NONE {
            p.push(mz.prev[*p.last().unwrap()]);
        }
        p.reverse();
        p
    });
    for v in seen {
        mz.dist[v] = f64::INFINITY;
        mz.prev[v] = NONE;
    }
    path
}

/// Join the components (the first is the tree): the paths of the joins made.
#[allow(clippy::too_many_arguments)]
fn join(mz: &mut Maze, k: usize, ni: i32, comps: &[BTreeSet<usize>], via_cost: f64, corr: Option<&[bool]>, owner: &[i32], f: (f64, f64), soft: Option<f64>, ctx: &Ctx) -> Vec<Vec<usize>> {
    let mut comps: Vec<&BTreeSet<usize>> = comps.iter().collect();
    let mut tree: Vec<usize> = comps.remove(0).iter().cloned().collect();
    let mut paths = vec![];
    while !comps.is_empty() {
        for c in &comps {
            c.iter().for_each(|&x| mz.tgt[x] = true);
        }
        let path = search(mz, k, ni, &tree, via_cost, corr, owner, f, soft, ctx);
        for c in &comps {
            c.iter().for_each(|&x| mz.tgt[x] = false);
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

fn bbox(r: &NetRoute) -> (f64, f64, f64, f64) {
    let mut b = (f64::INFINITY, f64::INFINITY, f64::NEG_INFINITY, f64::NEG_INFINITY);
    let mut add = |p: P, rr: f64| {
        b.0 = b.0.min(p.0 - rr);
        b.1 = b.1.min(p.1 - rr);
        b.2 = b.2.max(p.0 + rr);
        b.3 = b.3.max(p.1 + rr);
    };
    for s in &r.segs {
        add(s.a, s.w);
        add(s.b, s.w);
    }
    for v in &r.vias {
        add(v.xy, v.d);
    }
    b
}

/// Cells of a track wire on the detailed grid (`None` when its layer is not on the grid).
fn track_cells(g: &Grid, gg: &GlobalGraph, t: &TrackSeg) -> Vec<usize> {
    let Some(gl) = g.layers.iter().position(|x| *x == gg.layers[t.layer]) else { return vec![] };
    // a quarter cell off the centre: the tile grid's track coordinates may fall half way between grid lines
    let mut out = vec![];
    if t.horiz {
        let j = ((t.coord - g.y0) / g.p - 0.25).round();
        if j < 0.0 || j >= g.ny as f64 {
            return out;
        }
        let i0 = ((t.a - g.x0) / g.p).round().max(0.0) as usize;
        let i1 = (((t.b - g.x0) / g.p).round() as usize).min(g.nx - 1);
        out.extend((i0..=i1).map(|i| g.flat(gl, j as usize, i)));
    } else {
        let i = ((t.coord - g.x0) / g.p - 0.25).round();
        if i < 0.0 || i >= g.nx as f64 {
            return out;
        }
        let j0 = ((t.a - g.y0) / g.p).round().max(0.0) as usize;
        let j1 = (((t.b - g.y0) / g.p).round() as usize).min(g.ny - 1);
        out.extend((j0..=j1).map(|j| g.flat(gl, j, i as usize)));
    }
    out
}

/// Probe penalties (grid steps per walled cell) of the successive rip-up attempts of one net: different
/// penalties find different blocker sets.
const SOFT: [f64; 6] = [20.0, 6.0, 60.0, 3.0, 40.0, 10.0];

type Kernels = (Vec<(i64, i64)>, Vec<(i64, i64)>, Vec<(i64, i64)>);

/// Result of one routing attempt: (joins made, route, cell paths, level).
type Attempt = (usize, NetRoute, Vec<Vec<usize>>, usize);

/// The detailed phase: walls with counts (so nets can be ripped), the cells each kept net occupies (to find the
/// blockers of a failed net), the kept routes.
struct Detail<'a> {
    g: &'a Grid,
    gg: &'a GlobalGraph,
    p: &'a Plane2,
    obs: &'a Obstacles,
    rules: &'a crate::rules::Rules,
    plans: &'a BTreeMap<String, Plan>,
    cfg: &'a SteinerLayers,
    mz: Maze<'a>,
    owner: Vec<i32>,
    corr: Vec<bool>,
    cnt_t: Vec<u16>,
    cnt_v: Vec<u16>,
    /// net index of the kept path cells / via plane cells
    occ_t: Vec<i32>,
    occ_v: Vec<i32>,
    kernels: Kernels,
    kept: Routes,
    kept_box: BTreeMap<String, (f64, f64, f64, f64)>,
    paths: BTreeMap<String, Vec<Vec<usize>>>,
    /// copper cells of each copper component (grid masks only; walls are applied when used)
    comps: BTreeMap<String, Vec<BTreeSet<usize>>>,
    full: BTreeSet<String>,
    joined: BTreeMap<String, usize>,
    names: BTreeMap<i32, String>,
    lvl: [usize; 3],
    last_level: usize,
    /// rip-up outcomes: probe found no route, too many blockers, no blocker, undone
    why: [usize; 4],
    maxc: f64,
}

impl<'a> Detail<'a> {
    #[allow(clippy::too_many_arguments)]
    fn new(g: &'a Grid, gg: &'a GlobalGraph, p: &'a Plane2, obs: &'a Obstacles, rules: &'a crate::rules::Rules, plans: &'a BTreeMap<String, Plan>, cfg: &'a SteinerLayers, nets: &[String]) -> Detail<'a> {
        let size = g.l * g.ny * g.nx;
        let mut owner: Vec<i32> = vec![-1; size];
        for (n, pl) in plans {
            let Some(&ni) = g.ni.get(n) else { continue };
            for t in &pl.tracks {
                for f in track_cells(g, gg, t) {
                    owner[f] = ni;
                }
            }
        }
        let names = nets.iter().filter_map(|n| g.ni.get(n).map(|&i| (i, n.clone()))).collect();
        Detail {
            g,
            gg,
            p,
            obs,
            rules,
            plans,
            cfg,
            mz: Maze::new(g),
            owner,
            corr: vec![false; size],
            cnt_t: vec![0; size],
            cnt_v: vec![0; g.nx * g.ny],
            occ_t: vec![-1; size],
            occ_v: vec![-1; g.nx * g.ny],
            kernels: g.kernels(rules),
            kept: Routes::new(),
            kept_box: BTreeMap::new(),
            paths: BTreeMap::new(),
            comps: BTreeMap::new(),
            full: BTreeSet::new(),
            joined: BTreeMap::new(),
            names,
            lvl: [0; 3],
            last_level: 0,
            why: [0; 4],
            maxc: rules.max_clearance(nets.iter()),
        }
    }

    fn raw_comps(&mut self, n: &str) -> &Vec<BTreeSet<usize>> {
        if !self.comps.contains_key(n) {
            let g = self.g;
            let (k, ni) = (g.cls_of[n], g.ni[n]);
            let items: Vec<&crate::obstacles::Item> = self.obs.items.iter().filter(|it| it.net == n).collect();
            let mut comps: Vec<BTreeSet<usize>> = vec![];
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
                    comps.push(cs);
                }
            }
            self.comps.insert(n.to_string(), comps);
        }
        &self.comps[n]
    }

    /// Components with the cells usable now; None when a component has no usable cell left.
    fn comps_now(&mut self, n: &str) -> Vec<BTreeSet<usize>> {
        let (k, ni) = (self.g.cls_of[n], self.g.ni[n]);
        let raw = self.raw_comps(n).clone();
        raw.into_iter().map(|c| c.into_iter().filter(|&f| self.mz.usable(k, ni, f)).collect::<BTreeSet<usize>>()).filter(|c: &BTreeSet<usize>| !c.is_empty()).collect()
    }

    /// Corridor levels of a net (see the module doc); the last is unrestricted.
    fn levels(&self, n: &str) -> Vec<Option<Vec<usize>>> {
        let (g, gg, p) = (self.g, self.gg, self.p);
        let mut lv: Vec<Option<Vec<usize>>> = vec![];
        if let Some(pl) = self.plans.get(n) {
            let mut n3: BTreeSet<usize> = BTreeSet::new();
            let mut all: BTreeSet<usize> = BTreeSet::new();
            for &(e, l) in &pl.asg.layer {
                let (a, bb) = p.ends(e);
                for t in [a, bb] {
                    let (tx, ty) = p.untile(t);
                    n3.insert(gg.node(l, tx, ty));
                    all.insert(gg.node(0, tx, ty));
                }
            }
            let mut every: Vec<usize> = vec![];
            for &t in pl.asg.vias.iter().chain(pl.tree.pins.iter().map(|x| &x.0)) {
                let (tx, ty) = p.untile(t);
                every.push(gg.node(0, tx, ty));
                all.insert(gg.node(0, tx, ty));
            }
            let mut c0 = gg.corridor(g, &n3.into_iter().collect::<Vec<_>>(), 0, false);
            c0.extend(gg.corridor(g, &every, 0, true));
            lv.push(Some(c0));
            lv.push(Some(gg.corridor(g, &all.into_iter().collect::<Vec<_>>(), 1, true)));
        }
        lv.push(None);
        lv
    }

    /// Route net `n` against the current walls: the first level that joins every component legally, else the
    /// legal level joining the most. `only_unrestricted`: skip the corridor levels.
    fn try_route(&mut self, n: &str, comps: &[BTreeSet<usize>], only_unrestricted: bool, ctx: &Ctx) -> Option<Attempt> {
        let (k, ni) = (self.g.cls_of[n], self.g.ni[n]);
        let mut lv = self.levels(n);
        if only_unrestricted {
            lv = vec![None];
        }
        let nlv = lv.len();
        let mut best: Option<Attempt> = None;
        for (li, cells) in lv.into_iter().enumerate() {
            if ctx.budget.exhausted() {
                break;
            }
            if let Some(cs) = &cells {
                cs.iter().for_each(|&f| self.corr[f] = true);
            }
            let corr = std::mem::take(&mut self.corr);
            let paths = join(&mut self.mz, k, ni, comps, self.cfg.via_cost * self.cfg.free_cost, cells.as_ref().map(|_| corr.as_slice()), &self.owner, (self.cfg.free_cost, self.cfg.other_cost), None, ctx);
            self.corr = corr;
            if let Some(cs) = &cells {
                cs.iter().for_each(|&f| self.corr[f] = false);
            }
            if paths.is_empty() || best.as_ref().map(|b| b.0 >= paths.len()).unwrap_or(false) {
                continue;
            }
            let route = realise(self.g, k, &paths);
            if !self.legal(n, &route, ctx) {
                ctx.event(&self.cfg.name, "rejected", serde_json::json!({"net": n, "level": li}));
                continue;
            }
            let full = paths.len() + 1 == comps.len();
            // level index: 0 / 1 corridor, 2 unrestricted
            let lvl = if li + 1 == nlv { 2 } else { li };
            best = Some((paths.len(), route, paths, lvl));
            if full {
                break;
            }
        }
        best
    }

    /// Exact check of a net's new copper against the board and the kept nets near it.
    fn legal(&self, n: &str, route: &NetRoute, ctx: &Ctx) -> bool {
        let bx = bbox(route);
        let reach = self.maxc + 1e-3;
        let mut trial: Routes = self
            .kept_box
            .iter()
            .filter(|(m2, o)| m2.as_str() != n && o.0 <= bx.2 + reach && bx.0 <= o.2 + reach && o.1 <= bx.3 + reach && bx.1 <= o.3 + reach)
            .map(|(m2, _)| (m2.clone(), self.kept[m2].clone()))
            .collect();
        trial.insert(n.to_string(), route.clone());
        let items_n: usize = trial.values().map(|r| r.segs.len() + r.vias.len()).sum();
        ctx.budget.spend(items_n as u64 * 8);
        check_new_copper(self.obs, &trial, self.rules).is_empty()
    }

    fn via_cells(&self, paths: &[Vec<usize>]) -> Vec<usize> {
        let plane = self.g.nx * self.g.ny;
        paths.iter().flat_map(|q| q.windows(2).filter(|w| w[0] / plane != w[1] / plane).map(|w| w[1] % plane)).collect()
    }

    /// Add (`d` = 1) or remove (-1) the walls of a net's cell paths.
    fn walls(&mut self, paths: &[Vec<usize>], d: i32) {
        let g = self.g;
        let (nx, ny) = (g.nx as i64, g.ny as i64);
        let inb = |y: i64, x: i64| y >= 0 && x >= 0 && y < ny && x < nx;
        let vias = self.via_cells(paths);
        let (kt, kvt, kvv) = &self.kernels;
        let bump = |c: &mut u16| {
            *c = (*c as i32 + d).max(0) as u16;
            *c > 0
        };
        for f in paths.iter().flatten() {
            let (l, y, x) = g.unflat(*f);
            for &(dy, dx) in kt {
                if inb(y as i64 + dy, x as i64 + dx) {
                    let q = g.flat(l, (y as i64 + dy) as usize, (x as i64 + dx) as usize);
                    self.mz.wall_t[q] = bump(&mut self.cnt_t[q]);
                }
            }
            for &(dy, dx) in kvt {
                if inb(y as i64 + dy, x as i64 + dx) {
                    let q = ((y as i64 + dy) * nx + x as i64 + dx) as usize;
                    self.mz.wall_v[q] = bump(&mut self.cnt_v[q]);
                }
            }
        }
        for &c in &vias {
            let (y, x) = ((c / g.nx) as i64, (c % g.nx) as i64);
            for &(dy, dx) in kvt {
                if inb(y + dy, x + dx) {
                    for l in 0..g.l {
                        let q = g.flat(l, (y + dy) as usize, (x + dx) as usize);
                        self.mz.wall_t[q] = bump(&mut self.cnt_t[q]);
                    }
                }
            }
            for &(dy, dx) in kvv {
                if inb(y + dy, x + dx) {
                    let q = ((y + dy) * nx + x + dx) as usize;
                    self.mz.wall_v[q] = bump(&mut self.cnt_v[q]);
                }
            }
        }
    }

    fn commit(&mut self, n: &str, route: NetRoute, paths: Vec<Vec<usize>>, full: bool) {
        let ni = self.g.ni[n];
        self.walls(&paths, 1);
        for &f in paths.iter().flatten() {
            self.occ_t[f] = ni;
        }
        for c in self.via_cells(&paths) {
            self.occ_v[c] = ni;
        }
        self.kept_box.insert(n.to_string(), bbox(&route));
        self.kept.insert(n.to_string(), route);
        self.joined.insert(n.to_string(), paths.len());
        self.paths.insert(n.to_string(), paths);
        if full {
            self.full.insert(n.to_string());
        } else {
            self.full.remove(n);
        }
    }

    /// Remove a kept net's new copper; returns it.
    fn uncommit(&mut self, n: &str) -> Option<(NetRoute, Vec<Vec<usize>>, bool)> {
        let paths = self.paths.remove(n)?;
        let ni = self.g.ni[n];
        self.walls(&paths, -1);
        for &f in paths.iter().flatten() {
            if self.occ_t[f] == ni {
                self.occ_t[f] = -1;
            }
        }
        for c in self.via_cells(&paths) {
            if self.occ_v[c] == ni {
                self.occ_v[c] = -1;
            }
        }
        self.kept_box.remove(n);
        self.joined.remove(n);
        let full = self.full.remove(n);
        let route = self.kept.remove(n)?;
        Some((route, paths, full))
    }

    /// Route `n` (the first pass, or again after a rip); true when it is complete.
    fn route(&mut self, n: &str, only_unrestricted: bool, ctx: &Ctx) -> bool {
        let raw = self.raw_comps(n).len();
        if raw < 2 {
            return false;
        }
        let comps = self.comps_now(n);
        if comps.len() < 2 {
            return false;
        }
        let Some((np, route, paths, li)) = self.try_route(n, &comps, only_unrestricted, ctx) else { return false };
        let full = np + 1 == comps.len() && comps.len() == raw;
        self.commit(n, route, paths, full);
        self.last_level = li;
        full
    }

    fn first(&mut self, n: &str, ctx: &Ctx) {
        if self.route(n, false, ctx) {
            self.lvl[self.last_level] += 1;
        }
    }

    /// Kept nets whose copper a probe route of `n` (walls passable at a cost) runs into.
    fn blockers(&mut self, n: &str, soft: f64, ctx: &Ctx) -> Option<BTreeSet<String>> {
        let (k, ni) = (self.g.cls_of[n], self.g.ni[n]);
        let raw = self.raw_comps(n).clone();
        if raw.len() < 2 {
            return None;
        }
        let paths = join(&mut self.mz, k, ni, &raw, self.cfg.via_cost, None, &self.owner, (self.cfg.free_cost, self.cfg.other_cost), Some(soft), ctx);
        if paths.len() + 1 < raw.len() {
            return None;
        }
        let g = self.g;
        let (nx, ny) = (g.nx as i64, g.ny as i64);
        let inb = |y: i64, x: i64| y >= 0 && x >= 0 && y < ny && x < nx;
        let (kt, kvt, kvv) = &self.kernels;
        let mut hit: BTreeSet<i32> = BTreeSet::new();
        for f in paths.iter().flatten() {
            let (l, y, x) = g.unflat(*f);
            for &(dy, dx) in kt {
                if inb(y as i64 + dy, x as i64 + dx) {
                    hit.insert(self.occ_t[g.flat(l, (y as i64 + dy) as usize, (x as i64 + dx) as usize)]);
                }
            }
            for &(dy, dx) in kvt {
                if inb(y as i64 + dy, x as i64 + dx) {
                    hit.insert(self.occ_v[((y as i64 + dy) * nx + x as i64 + dx) as usize]);
                }
            }
        }
        for c in self.via_cells(&paths) {
            let (y, x) = ((c / g.nx) as i64, (c % g.nx) as i64);
            for &(dy, dx) in kvt {
                if inb(y + dy, x + dx) {
                    for l in 0..g.l {
                        hit.insert(self.occ_t[g.flat(l, (y + dy) as usize, (x + dx) as usize)]);
                    }
                }
            }
            for &(dy, dx) in kvv {
                if inb(y + dy, x + dx) {
                    hit.insert(self.occ_v[((y + dy) * nx + x + dx) as usize]);
                }
            }
        }
        Some(hit.into_iter().filter(|&i| i >= 0 && i != ni).filter_map(|i| self.names.get(&i).cloned()).collect())
    }

    /// Rip-up and reroute: for each incomplete net, rip the kept nets its probe route runs into, route it, re-route
    /// them; keep the transaction when more nets are complete (or as many, with more joins), else undo it. Each
    /// incomplete net gets up to `SOFT.len()` attempts, one per round.
    /// Returns (tried, accepted).
    fn rip_reroute(&mut self, order: &[String], ctx: &Ctx) -> (usize, usize) {
        let pos: BTreeMap<&str, usize> = order.iter().enumerate().map(|(i, n)| (n.as_str(), i)).collect();
        let mut attempts: BTreeMap<String, usize> = BTreeMap::new();
        let (mut tried, mut accepted) = (0, 0);
        for _round in 0..self.cfg.rrr_rounds {
            let mut any = false;
            let failed: Vec<String> = order.iter().filter(|n| !self.full.contains(*n) && attempts.get(*n).copied().unwrap_or(0) < SOFT.len()).cloned().collect();
            for n in failed {
                if ctx.budget.exhausted() {
                    return (tried, accepted);
                }
                if self.full.contains(&n) || self.raw_comps(&n).len() < 2 {
                    continue;
                }
                let at = attempts.entry(n.clone()).or_insert(0);
                let soft = SOFT[*at];
                *at += 1;
                let Some(bl) = self.blockers(&n, soft, ctx) else {
                    self.why[0] += 1;
                    continue;
                };
                if bl.len() > 8 {
                    self.why[1] += 1;
                    continue;
                }
                if bl.is_empty() {
                    self.why[2] += 1;
                }
                tried += 1;
                any = true;
                let mut group: Vec<String> = bl.into_iter().collect();
                group.sort_by_key(|x| pos.get(x.as_str()).copied().unwrap_or(usize::MAX));
                group.insert(0, n.clone());
                let score = |d: &Detail, grp: &[String]| -> (usize, usize) { (grp.iter().filter(|x| d.full.contains(*x)).count(), grp.iter().map(|x| d.joined.get(x).copied().unwrap_or(0)).sum()) };
                let before = score(self, &group);
                let saved: Vec<(String, Option<(NetRoute, Vec<Vec<usize>>, bool)>)> = group.iter().map(|x| (x.clone(), self.uncommit(x))).collect();
                // the failed net first (unrestricted: its corridor is what failed), then the ripped ones
                for (i, x) in group.iter().enumerate() {
                    self.route(x, i == 0, ctx);
                }
                let after = score(self, &group);
                if after > before {
                    accepted += 1;
                } else {
                    self.why[3] += 1;
                    for x in &group {
                        self.uncommit(x);
                    }
                    for (x, s) in saved {
                        if let Some((r, ps, full)) = s {
                            self.commit(&x, r, ps, full);
                        }
                    }
                }
            }
            // every incomplete net gets its attempts (one per round, each with another probe penalty)
            if !any {
                break;
            }
        }
        (tried, accepted)
    }
}

impl Stage for SteinerLayers {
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
        if nets.is_empty() {
            return Ok(b.clone());
        }
        let layers = derive::routing_layers(m);
        if layers.is_empty() {
            return Ok(b.clone());
        }
        let order = general::net_order(m, &nets, ctx.seed);
        let gg = ctx.ir::<GlobalGraph>(b, &GlobalParams { layers: layers.clone(), pitch: None, tile_tracks: self.tile_tracks, fills: false });
        if gg.nl == 0 || gg.ntx < 2 || gg.nty < 2 {
            return Ok(b.clone());
        }
        let p = Plane2::new(&gg);
        let gb = ctx.budget.sub(((ctx.budget.remaining() as f64) * self.global_share) as u64);

        // ---- 1. Steiner trees and 2D global routing
        let gnets: Vec<String> = order.iter().filter(|n| gg.terms.get(*n).map(|t| t.len() >= 2).unwrap_or(false)).cloned().collect();
        let t2: BTreeMap<String, Vec<Term2>> = gnets.iter().map(|n| (n.clone(), terms2(&gg, &p, n))).collect();
        let mut geo: BTreeMap<String, steiner::Tree> = BTreeMap::new();
        let (mut st_len, mut mst_len) = (0.0, 0.0);
        for n in &gnets {
            let pts: Vec<P> = t2[n].iter().map(|t| t.xy).collect();
            // per-net work cap: a large net may not eat the global budget
            let mut me = Meter::new(Some(&gb), (gb.limit() / 50).max(10_000));
            let t = steiner::smt(&pts, Metric::Rect, &mut me);
            st_len += t.len;
            mst_len += t.mst_len;
            geo.insert(n.clone(), t);
            if gb.exhausted() {
                break;
            }
        }
        let mut r2 = Route2 { p: &p, use_: vec![0; p.n_edges()], hist: vec![0.0; p.n_edges()], pres: 0.5 };
        let mut gs = GraphSteiner::new(p.n_tiles());
        let mut trees: BTreeMap<String, Tree2> = BTreeMap::new();
        let mut of2: Vec<i64> = vec![];
        'outer: for it in 0..self.iters2d.max(1) {
            let mut rerouted = 0;
            for n in &gnets {
                let Some(g) = geo.get(n) else { continue };
                if let Some(t) = trees.get(n) {
                    if t.edges.iter().all(|&e| r2.use_[e] <= p.cap[e]) {
                        continue;
                    }
                    for &e in &t.edges {
                        r2.use_[e] -= 1;
                    }
                }
                let Some(t) = route_net_2d(&r2, &mut gs, &t2[n], g, self.guided, &gg, &gb) else {
                    if gb.exhausted() {
                        // the previous tree (if any) stays, without usage: harmless at this point
                        break 'outer;
                    }
                    trees.remove(n);
                    continue;
                };
                for &e in &t.edges {
                    r2.use_[e] += 1;
                }
                trees.insert(n.clone(), t);
                rerouted += 1;
            }
            of2.push(r2.overflow());
            if r2.overflow() == 0 || (it > 0 && rerouted == 0) {
                break;
            }
            for e in 0..p.n_edges() {
                if r2.use_[e] > p.cap[e] {
                    r2.hist[e] += 0.5;
                }
            }
            r2.pres *= 2.0;
        }
        let wl2: usize = trees.values().map(|t| t.edges.len()).sum();

        // ---- 2. layer assignment
        let dirs = layer_assign::directions(m, &gg);
        let (asg, las) = layer_assign::assign_all(&gg, &p, &dirs, self.la.clone(), &trees, &gnets, &gb);

        // ---- 3. track assignment (obstacles sampled on the detailed grid)
        let obs = ctx.ir::<Obstacles>(b, &ObsParams::default());
        let g = ctx.ir::<Grid>(b, &GridParams { nets: nets.clone(), layers: layers.clone(), pitch: None, obs: ObsParams::default() });
        let mut pins: BTreeMap<String, Vec<(usize, P)>> = BTreeMap::new();
        for (n, t) in &trees {
            let ts = &t2[n];
            let v: Vec<(usize, P)> = t.pins.iter().filter_map(|&(tile, _)| ts.iter().find(|x| x.masks.contains_key(&tile)).map(|x| (tile, x.xy))).collect();
            pins.insert(n.clone(), v);
        }
        let blocked = |n: &str, s: &TrackSeg| -> f64 {
            let (Some(&k), Some(&ni)) = (g.cls_of.get(n), g.ni.get(n)) else { return 0.0 };
            let cs = track_cells(&g, &gg, s);
            if cs.is_empty() {
                return 0.0;
            }
            let bad = cs.iter().filter(|&&f| {
                let v = g.mask[k][f];
                v != FREE && v != ni
            });
            let frac = bad.count() as f64 / cs.len() as f64;
            frac * 4.0 * gg.tile
        };
        let (tracks, tas) = track_assign::assign_tracks(&gg, &p, &asg, &pins, &blocked, &gb);
        ctx.event(
            self.name(),
            "global",
            serde_json::json!({"nets": gnets.len(), "steiner_len": st_len, "rmst_len": mst_len, "steiner_ratio": if mst_len > 0.0 { st_len / mst_len } else { 1.0 },
                "overflow2d": of2, "tile_wl2d": wl2, "la_overflow": las.overflow, "la_vias": las.vias, "la_reassigned": las.reassigned,
                "ta": tas, "dirs": format!("{dirs:?}"), "tiles": [gg.ntx, gg.nty], "used": gb.used()}),
        );
        let mut plans: BTreeMap<String, Plan> = BTreeMap::new();
        for (n, t) in trees {
            let a = asg.get(&n).cloned().unwrap_or_default();
            let tr = tracks.get(&n).cloned().unwrap_or_default();
            plans.insert(n, Plan { tree: t, asg: a, tracks: tr });
        }

        // ---- 4. detailed routing along the tracks, then rip-up and reroute of the failures
        let dctx = if self.finish_pf { ctx.with_budget(ctx.budget.sub(((ctx.budget.remaining() as f64) * self.detail_share) as u64)) } else { ctx.clone() };
        let mut d = Detail::new(&g, &gg, &p, &obs, &rules, &plans, self, &nets);
        for n in &order {
            if dctx.budget.exhausted() {
                break;
            }
            d.first(n, &dctx);
        }
        let first = d.full.len();
        let rrr = d.rip_reroute(&order, &dctx);
        ctx.event(self.name(), "detail", serde_json::json!({"full_at_level": d.lvl, "full_first_pass": first, "full_after_rrr": d.full.len(), "rrr": rrr, "rrr_why": d.why, "kept": d.kept.len(), "used": ctx.budget.used()}));
        let ed = general::Edits { engine: self.name.clone(), rip_mode: "none".into(), routes: d.kept, no_merge: true, ..Default::default() };
        let out = b.apply(&ed);
        if !self.finish_pf || ctx.budget.exhausted() {
            return Ok(out);
        }
        // the nets still open, to the incumbent router (it may rip blocking copper, ours included, and re-route it)
        let left = score::fast(&out, ctx);
        let sel: Vec<String> = derive::signal_nets(out.model()).into_iter().filter(|n| left.per_net.contains_key(n)).collect();
        if sel.is_empty() {
            return Ok(out);
        }
        let name = format!("{}/pathfinder", self.name);
        match pathfinder_v1::route_board(&out, ctx, &pathfinder_v1::incumbent_opts(), Some(&pathfinder_v1::incumbent_blockers()), Some(sel), pathfinder_v1::RANK, &name) {
            Ok(o) => Ok(o),
            Err(_) => Ok(out),
        }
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
            SteinerLayers::default().run(&b, &ctx).unwrap()
        };
        let (o1, o2) = (run(), run());
        assert_eq!(o1.hash(), o2.hash());
        let ctx = Ctx::plain(0);
        assert_eq!(score::fast(&o1, &ctx).unrouted, 0, "the crossing board routes completely");
    }

    #[test]
    fn global_plan_is_a_connected_tree_per_net() {
        let b = Board::new(fixtures::crossing_n(5, 4.0));
        let ctx = Ctx::plain(0);
        let gg = ctx.ir::<GlobalGraph>(&b, &GlobalParams::default());
        let p = Plane2::new(&gg);
        let r2 = Route2 { p: &p, use_: vec![0; p.n_edges()], hist: vec![0.0; p.n_edges()], pres: 0.5 };
        let mut gs = GraphSteiner::new(p.n_tiles());
        for n in derive::signal_nets(b.model()) {
            let ts = terms2(&gg, &p, &n);
            if ts.len() < 2 {
                continue;
            }
            let pts: Vec<P> = ts.iter().map(|t| t.xy).collect();
            let geo = steiner::smt(&pts, Metric::Rect, &mut Meter::new(None, u64::MAX));
            for guided in [true, false] {
                let t = route_net_2d(&r2, &mut gs, &ts, &geo, guided, &gg, &Budget::unlimited()).unwrap();
                // every terminal has a pin; the edges plus the terminals' own tiles connect all pins
                assert!(ts.iter().all(|x| t.pins.iter().any(|(tile, _)| x.tiles.contains(tile))), "{n}");
                let mut par: BTreeMap<usize, usize> = BTreeMap::new();
                fn f(par: &mut BTreeMap<usize, usize>, x: usize) -> usize {
                    let q = *par.entry(x).or_insert(x);
                    if q == x {
                        x
                    } else {
                        let r = f(par, q);
                        par.insert(x, r);
                        r
                    }
                }
                for &e in &t.edges {
                    let (a, bb) = p.ends(e);
                    let (ra, rb) = (f(&mut par, a), f(&mut par, bb));
                    par.insert(ra, rb);
                }
                for x in &ts {
                    for w in x.tiles.windows(2) {
                        let (ra, rb) = (f(&mut par, w[0]), f(&mut par, w[1]));
                        par.insert(ra, rb);
                    }
                }
                let r0 = f(&mut par, t.pins[0].0);
                assert!(t.pins.iter().all(|&(tile, _)| f(&mut par, tile) == r0), "{n}: connected");
            }
        }
    }
}
