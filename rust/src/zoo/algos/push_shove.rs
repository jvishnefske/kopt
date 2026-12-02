//! `push-shove`, `shove-finish`, `incumbent-v2-shove`: instead of ripping the copper in the way, **move it**.
//!
//! For a missing connection of a signal net `N` that has no free path, a *shove transaction* finds the cheapest
//! path through space occupied by other nets' unlocked tracks / vias and pushes those aside:
//!
//! 1. **Candidates** (per round, on the current board): the open signal nets (`window::failed_connections`). The
//!    `Reach` IR says which of them cannot be joined without moving something; for those `zoo::rip::blockers` gives
//!    the cheapest path through foreign unlocked copper and the nets it crosses (no answer: the way is blocked by
//!    pads / locked copper, nothing to shove). Nets that are reachable get a window around their shortest missing
//!    connection and zero blockers. Most promising first: fewest blocker nets, then fewest blocker items, ties in
//!    a seeded order.
//! 2. **Window** (`window` IR): crop the blocker path's box plus a margin (`Joins::Points` joins the two pieces of
//!    `N`, `Through` keeps what the window connects for every other net: a crossing track joins its two ports).
//! 3. **Shove** on the small board's grid (`Grid` IR of the board without the shoveable copper): every unlocked
//!    track / via of another signal net in the window is *occupancy* (rasterised with its clearance halo), not a
//!    wall. `N` is routed with a cost per occupied cell (Dijkstra, 8-neighbour + through vias); every net whose
//!    occupancy the path uses is *pushed*: its window copper is lifted and re-routed between its own anchors
//!    (pads, window ports, locked pieces) inside a narrow **band** next to its old copper (a few track pitches),
//!    around the new copper of `N` and of the nets pushed before it (walls dilated by the exclusion kernels). A
//!    pushed net may itself cross other nets' occupancy, which pushes those (breadth first) up to a depth limit; at
//!    the depth limit occupancy is a wall. A pushed via is re-placed by the same search (any legal site in the band,
//!    with its attached segments) — via shoving is the band re-route of the via's net.
//! 4. **Accept** only if every new piece of copper is legal on the small board (`check_new_copper` against the
//!    unmoved copper), the splice back is legal on the full board (`window::try_splice` runs `guard::legality`), no
//!    net complete before is incomplete after, and the board's lexicographic score improves. Locked copper is never
//!    moved (the window makes it fixed; it is never occupancy).
//!
//! Rejections are counted by reason (`no-path`, `depth-limit`, `disconnected`, `illegal`, `no-gain`, `too-large`)
//! and logged as one `stats` event per run.
//!
//! Departures from the textbook interactive shove (KiCad P&S): this is a grid shove, not a geometric one — a pushed
//! track is re-routed by a maze search confined to a band around its old copper instead of being offset segment by
//! segment, so a "shove" may also hop layers or move a via to any legal neighbouring site; and the pushed net is
//! lifted inside the window as a whole (between its window anchors), not only the hit segment.
//!
//! Registered: `push-shove` (Route: `pathfinder-v1` with 85 % of the budget, same seed, then shove transactions), `shove-finish`
//! (Post stage, after any router) and `incumbent-v2-shove` (`incumbent-v2` with 90 %, same seed, then `shove-finish`: the add-on
//! judged at equal total budget).

use std::collections::{BTreeMap, BTreeSet, BinaryHeap};
use std::cmp::Reverse;
use std::sync::Arc;

use crate::geom::{Shape, P};
use crate::obstacles::{check_new_copper, track_shape, Item, Kind as ItemKind, Obstacles, RipItem, Routes, Seg};
use crate::route::conn;
use crate::route::general::Edits;
use crate::route::grid::Grid;
use crate::zoo::algos::greedy_lee::{realise, Maze, NONE};
#[cfg_attr(not(feature = "zoo-research"), allow(unused_imports))]
use crate::zoo::algos::incumbent_v2::incumbent;
#[cfg_attr(not(feature = "zoo-research"), allow(unused_imports))]
use crate::zoo::algos::pathfinder_v1::PathfinderV1;
use crate::zoo::ir::grid::GridParams;
use crate::zoo::ir::obstacles::ObsParams;
use crate::zoo::ir::reach::Reach;
use crate::zoo::ir::window::{self, CropOpts, Joins, Rect};
use crate::zoo::registry::Registry;
use crate::zoo::score::{self, Score};
use crate::zoo::{derive, mix_seed, rip, Board, Ctx, IrCache, Kind, Stage};

/// work units charged per copper item for one full-board operation (crop, splice + legality, score)
const UNITS_PER_FULL_ITEM: u64 = 20;
/// a window of more grid cells (per layer) than this is not tried (`too-large`)
const MAX_WINDOW_CELLS: f64 = 250_000.0;

#[derive(Clone, Debug)]
pub struct ShoveFinish {
    pub name: String,
    /// rounds over the open connections (a round without an accepted transaction ends the run)
    pub rounds: usize,
    /// push depth: nets pushed by the net that is routed are depth 1, nets pushed by them depth 2, ...
    pub max_depth: usize,
    /// at most this many nets moved in one transaction
    pub max_moved: usize,
    /// cost of one occupied cell, in grid steps
    pub penalty: f64,
    /// via cost, grid steps
    pub via_cost: f64,
    /// band of a pushed net beyond its old copper's clearance halo, in track pitches (width + clearance)
    pub band_pitches: f64,
    /// window margin around the blocker path, grid steps
    pub margin_steps: f64,
    /// at most this many `rip::blockers` probes per round
    pub max_probe: usize,
    /// share of the budget left at the start of a round that the `rip::blockers` probes may spend
    pub probe_share: f64,
    /// a pushed net that does not fit in its band may re-route anywhere in the window
    pub wide_retry: bool,
}

impl Default for ShoveFinish {
    fn default() -> Self {
        ShoveFinish { name: "shove-finish".into(), rounds: 3, max_depth: 3, max_moved: 12, penalty: 20.0, via_cost: 10.0, band_pitches: 3.0, margin_steps: 12.0, max_probe: 96, probe_share: 0.25, wide_retry: false }
    }
}

pub fn register(r: &mut Registry) {
    r.stage(ShoveFinish::default(), "shove transactions: route an open connection through other nets' unlocked copper and push those nets aside (band re-route, recursive, depth-limited); kept only if legal, connected and better");
    #[cfg(feature = "zoo-research")]
    r.algo(ThenShove { name: "push-shove".into(), first: Arc::new(PathfinderV1::default()), share: 0.85, post: ShoveFinish::default() }, "pathfinder-v1 (85 % of the budget), then shove transactions on the remaining connections");
    #[cfg(feature = "zoo-research")]
    r.algo(ThenShove { name: "incumbent-v2-shove".into(), first: Arc::new(incumbent()), share: 0.9, post: ShoveFinish::default() }, "incumbent-v2 (90 % of the budget) followed by shove-finish: the shove add-on at equal total budget");
}

/// `first` with `share` of the budget and the run's own seed (so that a router that finishes early gives exactly
/// its stand-alone result), then `post` with what is left.
pub struct ThenShove {
    pub name: String,
    pub first: Arc<dyn Stage>,
    pub share: f64,
    pub post: ShoveFinish,
}

impl Stage for ThenShove {
    fn name(&self) -> &str {
        &self.name
    }
    fn kind(&self) -> Kind {
        Kind::Route
    }
    fn run(&self, b: &Board, ctx: &Ctx) -> anyhow::Result<Board> {
        let plan = ctx.budget.remaining().min(4_000_000_000);
        let out = self.first.run(b, &ctx.with_budget(ctx.budget.sub((plan as f64 * self.share) as u64)))?;
        self.post.run(&out, &ctx.with_seed(mix_seed(ctx.seed, 1)))
    }
}

/// Why a transaction was not kept.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord)]
pub enum Reject {
    /// the routed net found no path in the window even through movable copper
    NoPath,
    /// a pushed net could only be re-routed by pushing deeper than the limit (or more nets than allowed)
    DepthLimit,
    /// a pushed net found no path at all in its band (it would be left disconnected), or a complete net was lost
    Disconnected,
    /// the new copper failed the exact check (small board) or the splice's legality check (full board)
    Illegal,
    /// legal and connected, but the score did not improve
    NoGain,
    /// window too large
    TooLarge,
}

impl Reject {
    fn key(self) -> &'static str {
        match self {
            Reject::NoPath => "no-path",
            Reject::DepthLimit => "depth-limit",
            Reject::Disconnected => "disconnected",
            Reject::Illegal => "illegal",
            Reject::NoGain => "no-gain",
            Reject::TooLarge => "too-large",
        }
    }
}

#[derive(Clone, Debug, Default)]
pub struct Stats {
    pub tried: usize,
    pub accepted: usize,
    pub rejected: BTreeMap<&'static str, usize>,
    /// candidates skipped before a transaction: blocked by fixed copper (`rip::blockers` had no answer)
    pub blocked: usize,
    /// nets moved in accepted transactions
    pub moved: usize,
}

/// One candidate transaction.
#[derive(Clone, Debug)]
struct Cand {
    net: String,
    rect: Rect,
    a: P,
    b: P,
    nblk: usize,
    hits: usize,
    tie: u64,
}

fn items(b: &Board) -> u64 {
    let m = b.model();
    (m.tracks.len() + m.vias.len() + m.footprints.iter().map(|f| f.pads.len()).sum::<usize>()) as u64 + 1
}

/// `cand` is better than `cur` and loses no complete net
fn better(cand: &Score, cur: &Score) -> bool {
    cand.cmp(cur) == std::cmp::Ordering::Less && lost(cand, cur).is_empty()
}

fn lost(cand: &Score, cur: &Score) -> Vec<String> {
    cand.per_net.keys().filter(|n| !cur.per_net.contains_key(*n)).cloned().collect()
}

fn rect_key(r: Rect) -> i64 {
    r.iter().fold(0i64, |h, v| h.wrapping_mul(1_000_003).wrapping_add((v * 1e3).round() as i64))
}

fn bbox_pts(pts: &[P]) -> Rect {
    let mut r = [f64::INFINITY, f64::INFINITY, f64::NEG_INFINITY, f64::NEG_INFINITY];
    for p in pts {
        r = [r[0].min(p.0), r[1].min(p.1), r[2].max(p.0), r[3].max(p.1)];
    }
    r
}

impl ShoveFinish {
    /// The candidate transactions of board `b` (see the module doc), most promising first.
    fn candidates(&self, b: &Board, ctx: &Ctx, sc: &Score, stats: &mut Stats, tried: &BTreeSet<(String, i64)>) -> Vec<Cand> {
        let m = b.model();
        let fails = window::failed_connections(b, ctx);
        if fails.is_empty() {
            return vec![];
        }
        let rules = ctx.rules(b);
        let step = window::grid_step(b, &rules);
        let bb = m.outline_bbox;
        // the shortest missing connection per open signal net
        let mut first: BTreeMap<String, window::Failed> = BTreeMap::new();
        for f in fails {
            if sc.per_net.contains_key(&f.net) {
                first.entry(f.net.clone()).or_insert(f);
            }
        }
        let mut sig = derive::signal_nets(m);
        sig.sort();
        sig.dedup();
        // same grid parameters as `rip::blockers` (all signal nets): one grid serves both
        let gp = GridParams { nets: sig, layers: derive::routing_layers(m), pitch: None, obs: ObsParams::default() };
        if gp.layers.is_empty() {
            return vec![];
        }
        let reach = ctx.ir::<Reach>(b, &gp);
        let mut order: Vec<(u64, String)> = first.keys().enumerate().map(|(i, n)| (mix_seed(ctx.seed, i as u64 ^ 0x5e0e), n.clone())).collect();
        order.sort();
        let mut out = vec![];
        let mut probes = 0usize;
        let probe_ctx = ctx.with_budget(ctx.budget.sub((ctx.budget.remaining() as f64 * self.probe_share) as u64));
        let margin = self.margin_steps * step;
        for (tie, n) in order {
            if ctx.budget.exhausted() {
                break;
            }
            let f = &first[&n];
            let unreachable = reach.nets.get(&n).map(|r| r.groups() > 1).unwrap_or(false);
            let (rect, a, bp, nblk, hits) = if unreachable {
                // probes spend from their own share of the round: a probe that runs dry gives no answer
                let bl = if probes < self.max_probe && !probe_ctx.budget.exhausted() {
                    probes += 1;
                    rip::blockers(b, &probe_ctx, &n, None, 50.0)
                } else {
                    None
                };
                match bl {
                    Some(bl) if !bl.path.is_empty() => {
                        let g = ctx.ir::<Grid>(b, &gp);
                        let pts: Vec<P> = bl.path.iter().map(|&c| {
                            let (_, y, x) = g.unflat(c);
                            g.xy(y, x)
                        }).collect();
                        let r = window::expand(bbox_pts(&pts), margin);
                        (r, pts[0], *pts.last().unwrap(), bl.nets.len(), bl.nets.values().sum())
                    }
                    // no answer through movable copper alone on the full board (the cheapest path also touches a
                    // pad or locked copper, or the probe ran dry): the window search may still find one; last
                    _ => {
                        stats.blocked += 1;
                        (window::window_around(f, step, self.margin_steps, bb), f.a, f.b, usize::MAX / 2, 0)
                    }
                }
            } else {
                (window::window_around(f, step, self.margin_steps, bb), f.a, f.b, 0, 0)
            };
            let rect = [rect[0].max(bb[0]), rect[1].max(bb[1]), rect[2].min(bb[2]), rect[3].min(bb[3])];
            if tried.contains(&(n.clone(), rect_key(rect))) {
                continue;
            }
            out.push(Cand { net: n, rect, a, b: bp, nblk, hits, tie });
        }
        out.sort_by(|x, y| (x.nblk, x.hits, x.tie).cmp(&(y.nblk, y.hits, y.tie)));
        out
    }

    /// One shove transaction for `c` on `cur`: the spliced full board, or why not.
    fn transaction(&self, cur: &Board, ctx: &Ctx, c: &Cand) -> Result<(Board, usize), Reject> {
        let rules = ctx.rules(cur);
        let step = window::grid_step(cur, &rules);
        let cells = ((c.rect[2] - c.rect[0]) / step).max(1.0) * ((c.rect[3] - c.rect[1]) / step).max(1.0);
        if !(cells.is_finite() && cells <= MAX_WINDOW_CELLS) {
            return Err(Reject::TooLarge);
        }
        let (small, map) = window::crop_with(cur, c.rect, &CropOpts { layers: None, joins: Joins::Points(vec![(c.net.clone(), c.a, c.b)]) }, rules.clone());
        if !ctx.budget.spend(items(cur) * UNITS_PER_FULL_ITEM / 2) {
            return Err(Reject::NoGain);
        }
        let sctx = Ctx { cfg: ctx.cfg.clone(), seed: ctx.seed, budget: ctx.budget.clone(), ir: Arc::new(IrCache::new()), log: ctx.log.clone() };
        let sol = self.shove_small(&small, &sctx, &c.net)?;
        let moved = sol.1;
        let out = window::try_splice(cur, &sol.0, &map).map_err(|_| Reject::Illegal)?;
        ctx.budget.spend(items(cur) * UNITS_PER_FULL_ITEM / 2);
        if out.hash() == cur.hash() {
            return Err(Reject::NoGain);
        }
        Ok((out, moved))
    }

    /// The shove on the small board `s` for net `n`: the solved small board and the number of pushed nets.
    fn shove_small(&self, s: &Board, ctx: &Ctx, n: &str) -> Result<(Board, usize), Reject> {
        let sm = s.model();
        let zone: BTreeSet<String> = sm.zone_nets();
        // nets whose unlocked copper may be pushed: signal nets (real or window-virtual) without odd via types
        let mut odd: BTreeSet<&str> = BTreeSet::new();
        for v in sm.vias.iter().filter(|v| !v.locked) {
            if !(v.kind.is_empty() || v.kind == "through") {
                odd.insert(v.net.as_str());
            }
        }
        let movable = |net: &str| !net.is_empty() && net != n && !zone.contains(net) && !odd.contains(net);
        let mut shove: BTreeSet<String> = BTreeSet::new();
        for t in sm.tracks.iter().filter(|t| !t.locked && t.mid.is_none()) {
            if movable(&t.net) {
                shove.insert(t.net.clone());
            }
        }
        for v in sm.vias.iter().filter(|v| !v.locked) {
            if movable(&v.net) {
                shove.insert(v.net.clone());
            }
        }
        let layers = derive::routing_layers(sm);
        if layers.is_empty() || !sm.nets.contains_key(n) && !sm.footprints.iter().any(|f| f.pads.iter().any(|p| p.net == n)) {
            return Err(Reject::NoPath);
        }
        // the window without the shoveable copper: its grid has the fixed obstacles only
        let s0 = s.with_model(|m| {
            m.tracks.retain(|t| t.locked || t.mid.is_some() || !shove.contains(&t.net));
            m.vias.retain(|v| v.locked || !shove.contains(&v.net));
        });
        let mut nets: Vec<String> = shove.iter().cloned().collect();
        nets.push(n.to_string());
        nets.sort();
        let rules = ctx.rules(s);
        let obs0 = ctx.ir::<Obstacles>(&s0, &ObsParams::default());
        let g = ctx.ir::<Grid>(&s0, &GridParams { nets: nets.clone(), layers: layers.clone(), pitch: None, obs: ObsParams::default() });
        if !g.cls_of.contains_key(n) {
            return Err(Reject::NoPath);
        }
        let mut tx = Tx::new(&g, &rules, self);
        // occupancy of every shoveable net's copper
        for t in sm.tracks.iter().filter(|t| !t.locked && t.mid.is_none() && shove.contains(&t.net)) {
            if let Some(l) = g.layers.iter().position(|x| *x == t.layer) {
                tx.occupy(&t.net, &track_shape(t), t.w / 2.0, Some(l), None, ctx);
            }
        }
        for v in sm.vias.iter().filter(|v| !v.locked && shove.contains(&v.net)) {
            tx.occupy(&v.net, &Shape::Point((v.x, v.y)), v.d / 2.0, None, Some(v.drill / 2.0), ctx);
        }
        tx.finish_occupancy();
        // route the net, then the pushed nets breadth first
        let mut queue: std::collections::VecDeque<(String, usize)> = std::collections::VecDeque::new();
        let mut routes = Routes::new();
        let mut moved: Vec<String> = vec![];
        let mut todo = vec![(n.to_string(), 0usize)];
        while let Some((net, depth)) = todo.pop().or_else(|| queue.pop_front()) {
            if ctx.budget.exhausted() {
                return Err(Reject::NoGain);
            }
            let cross = depth < self.max_depth;
            let band = if net == n { None } else { Some(tx.band(&net)) };
            let mut got = tx.join(&net, &obs0, cross, band.as_deref(), ctx);
            if got.is_none() && band.is_some() && self.wide_retry {
                // the band is too narrow (the push needs a detour): anywhere in the window
                got = tx.join(&net, &obs0, cross, None, ctx);
            }
            let Joined { paths, pushed, stubs } = match got {
                Some(x) => x,
                None => {
                    ctx.event("shove-finish", "fail", serde_json::json!({"target": n, "net": net, "depth": depth, "why": tx.fail, "band": band.as_ref().map(|b| b.iter().filter(|x| **x).count())}));
                    return Err(if net == n { Reject::NoPath } else if !cross { Reject::DepthLimit } else { Reject::Disconnected });
                }
            };
            if net == n && paths.is_empty() {
                return Err(Reject::NoPath);
            }
            for p in pushed {
                tx.rip(&p);
                moved.push(p.clone());
                if moved.len() > self.max_moved {
                    return Err(Reject::DepthLimit);
                }
                queue.push_back((p, depth + 1));
            }
            let k = g.cls_of[&net];
            let mut r = realise(&g, k, &paths);
            r.segs.extend(stubs);
            routes.insert(net.clone(), r);
            let plane = g.nx * g.ny;
            let cells: Vec<usize> = paths.iter().flatten().cloned().collect();
            let vias: Vec<usize> = paths.iter().flat_map(|p| p.windows(2).filter(|w| w[0] / plane != w[1] / plane).map(|w| w[1] % plane)).collect();
            tx.mz.wall(&cells, &vias, &tx.kernels);
        }
        // exact check against everything that stays (the moved nets' window copper lifted)
        let mv: BTreeSet<String> = moved.iter().cloned().collect();
        let lift = |ri: RipItem| match ri {
            RipItem::Track(t) => !t.locked && t.mid.is_none() && mv.contains(&t.net),
            RipItem::Via(v) => !v.locked && mv.contains(&v.net),
        };
        let chk = Obstacles::new(sm, &rules, &lift, true);
        ctx.budget.spend(items(s) * UNITS_PER_FULL_ITEM);
        routes.retain(|_, r| !(r.segs.is_empty() && r.vias.is_empty()));
        if !check_new_copper(&chk, &routes, &rules).is_empty() {
            return Err(Reject::Illegal);
        }
        let sol = s.try_apply(&Edits { engine: "push-shove".into(), rip_nets: moved.clone(), rip_mode: "existing".into(), routes, no_merge: true, ..Default::default() }).map_err(|_| Reject::Illegal)?;
        Ok((sol, moved.len()))
    }
}

/// What `Tx::join` found: cell paths, the nets whose old copper they use, stubs to off-grid anchors.
#[derive(Default)]
struct Joined {
    paths: Vec<Vec<usize>>,
    pushed: Vec<String>,
    stubs: Vec<Seg>,
}

/// Search state of one transaction on the small board's grid.
struct Tx<'a> {
    rules: &'a crate::rules::Rules,
    g: &'a Grid,
    mz: Maze<'a>,
    kernels: (Vec<(i64, i64)>, Vec<(i64, i64)>, Vec<(i64, i64)>),
    /// number of not-lifted shoveable nets whose copper (with its halo) a new track / via at the cell would hit
    occ_t: Vec<u16>,
    occ_v: Vec<u16>,
    /// per shoveable net: its occupied track cells / via plane cells (sorted, unique)
    cells_t: BTreeMap<String, Vec<usize>>,
    cells_v: BTreeMap<String, Vec<usize>>,
    lifted: BTreeSet<String>,
    /// halo reach of a new track / via of the widest class: (track w/2 + clearance + sagitta, via d/2 + clearance)
    reach_t: f64,
    reach_v: f64,
    /// hole terms for old vias: (drill/2 + clearance terms) of a new via
    hole_v: f64,
    band_cells: i64,
    /// why the last `join` failed (logs only)
    fail: String,
    penalty: f64,
    via_cost: f64,
}

impl<'a> Tx<'a> {
    fn new(g: &'a Grid, rules: &'a crate::rules::Rules, o: &ShoveFinish) -> Tx<'a> {
        let size = g.l * g.ny * g.nx;
        let clr = rules.max_clearance_all();
        let w = g.classes.iter().map(|c| c.w).fold(0.0, f64::max);
        let vd = g.classes.iter().map(|c| c.via_d).fold(0.0, f64::max);
        let vdr = g.classes.iter().map(|c| c.via_drill).fold(0.0, f64::max);
        let rt = w / 2.0 + clr;
        let sag = (rt * rt + g.p * g.p / 2.0).sqrt() - rt;
        let pitch = g.classes.iter().map(|c| c.w + c.clr).fold(0.0, f64::max).max(g.p);
        Tx {
            g,
            rules,
            mz: Maze::new(g),
            kernels: g.kernels(rules),
            occ_t: vec![0; size],
            occ_v: vec![0; g.nx * g.ny],
            cells_t: BTreeMap::new(),
            cells_v: BTreeMap::new(),
            lifted: BTreeSet::new(),
            reach_t: rt + sag,
            reach_v: vd / 2.0 + clr + sag,
            hole_v: (vdr / 2.0 + rules.hole_to_hole).max(vd / 2.0 + rules.hole_clearance) + sag,
            fail: String::new(),
            band_cells: ((o.band_pitches * pitch) / g.p).ceil().max(1.0) as i64,
            penalty: o.penalty,
            via_cost: o.via_cost,
        }
    }

    /// Record the occupancy of one copper item of `net`: a track piece on routing layer `l`, or a via (`l` None,
    /// all layers, `drill_r` its hole).
    fn occupy(&mut self, net: &str, s: &Shape, r: f64, l: Option<usize>, drill_r: Option<f64>, ctx: &Ctx) {
        let g = self.g;
        let plane = g.nx * g.ny;
        let ct = self.cells_t.entry(net.to_string()).or_default();
        let near_t = g.cells_near(s, r + self.reach_t);
        ctx.budget.spend(near_t.len() as u64 + 1);
        for &(j, i, _) in &near_t {
            match l {
                Some(l) => ct.push(l * plane + j * g.nx + i),
                None => (0..g.l).for_each(|l| ct.push(l * plane + j * g.nx + i)),
            }
        }
        let rv = (r + self.reach_v).max(drill_r.map(|d| d + self.hole_v).unwrap_or(0.0));
        let cv = self.cells_v.entry(net.to_string()).or_default();
        let near_v = g.cells_near(s, rv);
        ctx.budget.spend(near_v.len() as u64 + 1);
        cv.extend(near_v.iter().map(|&(j, i, _)| j * g.nx + i));
    }

    fn finish_occupancy(&mut self) {
        for v in self.cells_t.values_mut() {
            v.sort_unstable();
            v.dedup();
            for &f in v.iter() {
                self.occ_t[f] = self.occ_t[f].saturating_add(1);
            }
        }
        for v in self.cells_v.values_mut() {
            v.sort_unstable();
            v.dedup();
            for &c in v.iter() {
                self.occ_v[c] = self.occ_v[c].saturating_add(1);
            }
        }
    }

    /// Lift `net`'s old copper: its occupancy goes.
    fn rip(&mut self, net: &str) {
        if !self.lifted.insert(net.to_string()) {
            return;
        }
        if let Some(v) = self.cells_t.get(net) {
            for &f in v {
                self.occ_t[f] = self.occ_t[f].saturating_sub(1);
            }
        }
        if let Some(v) = self.cells_v.get(net) {
            for &c in v {
                self.occ_v[c] = self.occ_v[c].saturating_sub(1);
            }
        }
    }

    /// Plane cells within the band of `net`'s old copper.
    fn band(&self, net: &str) -> Vec<bool> {
        let g = self.g;
        let plane = g.nx * g.ny;
        let mut base = vec![false; plane];
        for &f in self.cells_t.get(net).map(|v| v.as_slice()).unwrap_or(&[]) {
            base[f % plane] = true;
        }
        for &c in self.cells_v.get(net).map(|v| v.as_slice()).unwrap_or(&[]) {
            base[c] = true;
        }
        // square dilation by band_cells: rows, then columns
        let b = self.band_cells;
        let (nx, ny) = (g.nx as i64, g.ny as i64);
        let mut rows = vec![false; plane];
        for y in 0..ny {
            let mut last = i64::MIN / 2;
            for x in 0..nx {
                if base[(y * nx + x) as usize] {
                    last = x;
                }
                if x - last <= b {
                    rows[(y * nx + x) as usize] = true;
                }
            }
            let mut next = i64::MAX / 2;
            for x in (0..nx).rev() {
                if base[(y * nx + x) as usize] {
                    next = x;
                }
                if next - x <= b {
                    rows[(y * nx + x) as usize] = true;
                }
            }
        }
        let mut out = vec![false; plane];
        for x in 0..nx {
            let mut last = i64::MIN / 2;
            for y in 0..ny {
                if rows[(y * nx + x) as usize] {
                    last = y;
                }
                if y - last <= b {
                    out[(y * nx + x) as usize] = true;
                }
            }
            let mut next = i64::MAX / 2;
            for y in (0..ny).rev() {
                if rows[(y * nx + x) as usize] {
                    next = y;
                }
                if next - y <= b {
                    out[(y * nx + x) as usize] = true;
                }
            }
        }
        out
    }

    /// Join every copper component of `net` (window anchors) by a tree of searches. Some((paths, nets whose old
    /// copper the paths use)); None when a component cannot be reached.
    fn join(&mut self, net: &str, obs: &Obstacles, cross: bool, band: Option<&[bool]>, ctx: &Ctx) -> Option<Joined> {
        let g = self.g;
        let (k, ni) = (g.cls_of[net], g.ni[net]);
        let its: Vec<&Item> = obs.items.iter().filter(|it| it.net == net).collect();
        let mut comps: Vec<BTreeSet<usize>> = vec![];
        // terminal cells off the item's copper (small off-grid anchors: window ports, narrow pads) -> the anchor a
        // stub must reach
        let mut anchor: BTreeMap<usize, P> = BTreeMap::new();
        let plane = g.nx * g.ny;
        for comp in conn::components(&its) {
            let mut cs = BTreeSet::new();
            for &i in &comp {
                let it = its[i];
                if it.kind == ItemKind::Hole {
                    continue;
                }
                if let Some(li) = it.layer.and_then(|ol| g.lmap.iter().position(|&x| x == ol)) {
                    let own: Vec<usize> = g.copper_cells(it, li).into_iter().filter(|&f| self.mz.usable(k, ni, f)).collect();
                    if own.is_empty() {
                        // no usable cell on the item (pin between neighbours' halos, off-grid port): usable cells
                        // a little way out whose straight stub to the item's centre is legal against fixed copper
                        let c = it.shape.centroid();
                        let w = g.classes[k].w;
                        for steps in [1.0, 2.0, 4.0, 6.0] {
                            let mut near = g.cells_near(&it.shape, it.r + steps * g.p);
                            near.sort_by(|a, b| a.2.total_cmp(&b.2).then((a.0, a.1).cmp(&(b.0, b.1))));
                            let mut got = 0;
                            for (j, x, _) in near {
                                let f = li * plane + j * g.nx + x;
                                if got >= 8 || !self.mz.usable(k, ni, f) {
                                    continue;
                                }
                                ctx.budget.spend(16);
                                if obs.check_track(g.xy(j, x), c, w, net, &g.layers[li], self.rules).0 {
                                    cs.insert(f);
                                    anchor.entry(f).or_insert(c);
                                    got += 1;
                                }
                            }
                            if got > 0 {
                                break;
                            }
                        }
                    }
                    cs.extend(own);
                }
            }
            comps.push(cs);
        }
        if comps.len() < 2 {
            return Some(Joined::default());
        }
        if comps.iter().any(|c| c.is_empty()) {
            self.fail = format!("empty terminal: {} of {} comps", comps.iter().filter(|c| c.is_empty()).count(), comps.len());
            return None;
        }
        let mut tree: Vec<usize> = comps.remove(0).into_iter().collect();
        let mut paths = vec![];
        while !comps.is_empty() {
            for c in &comps {
                c.iter().for_each(|&f| self.mz.tgt[f] = true);
            }
            let path = self.search(k, ni, &tree, cross, band, ctx);
            for c in &comps {
                c.iter().for_each(|&f| self.mz.tgt[f] = false);
            }
            let Some(path) = path else {
                self.fail = format!("no path: {} comps left of {}", comps.len(), comps.len() + paths.len() + 1);
                return None;
            };
            let end = *path.last().unwrap();
            let j = comps.iter().position(|c| c.contains(&end))?;
            tree.extend(path.iter().cloned());
            tree.extend(comps.remove(j));
            paths.push(path);
        }
        // owners of the occupancy the paths use
        let plane = g.nx * g.ny;
        let mut pushed: BTreeSet<String> = BTreeSet::new();
        let mut probe = 0u64;
        for p in &paths {
            for (i, &f) in p.iter().enumerate() {
                let via = i > 0 && p[i - 1] / plane != f / plane;
                if self.occ_t[f] == 0 && !(via && self.occ_v[f % plane] > 0) {
                    continue;
                }
                for (h, cs) in &self.cells_t {
                    probe += 1;
                    if self.lifted.contains(h) || h == net {
                        continue;
                    }
                    if cs.binary_search(&f).is_ok() || (via && self.cells_v[h].binary_search(&(f % plane)).is_ok()) {
                        pushed.insert(h.clone());
                    }
                }
            }
        }
        ctx.budget.spend(probe);
        let w = g.classes[k].w;
        let mut stubs = vec![];
        for p in &paths {
            for f in [p[0], *p.last().unwrap()] {
                if let Some(&c) = anchor.get(&f) {
                    let (l, y, x) = g.unflat(f);
                    let xy = g.xy(y, x);
                    if crate::geom::dist(xy, c) > 1e-6 {
                        stubs.push(Seg { layer: g.layers[l].clone(), a: xy, b: c, w });
                    }
                }
            }
        }
        Some(Joined { paths, pushed: pushed.into_iter().collect(), stubs })
    }

    /// Dijkstra from `src` to any target cell; occupied cells cost `penalty` each (impassable unless `cross`);
    /// `band`: plane cells the path may use.
    fn search(&mut self, k: usize, ni: i32, src: &[usize], cross: bool, band: Option<&[bool]>, ctx: &Ctx) -> Option<Vec<usize>> {
        let g = self.g;
        let (nx, ny, nl) = (g.nx, g.ny, g.l);
        let plane = nx * ny;
        let mut heap: BinaryHeap<Reverse<(u64, usize)>> = BinaryHeap::new();
        let mut seen: Vec<usize> = vec![];
        for &s in src {
            if self.mz.dist[s].is_infinite() {
                seen.push(s);
            }
            self.mz.dist[s] = 0.0;
            self.mz.prev[s] = NONE;
            heap.push(Reverse((0, s)));
        }
        let pen = self.penalty;
        let mut found = NONE;
        let mut pops = 0u64;
        while let Some(Reverse((pr, u))) = heap.pop() {
            if (pr as f64) > self.mz.dist[u] * 1e6 + 0.5 {
                continue;
            }
            pops += 1;
            if pops % 1024 == 0 && !ctx.budget.spend(1024) {
                break;
            }
            if self.mz.tgt[u] {
                found = u;
                break;
            }
            let (l, y, x) = g.unflat(u);
            let du = self.mz.dist[u];
            let mut nb: [(usize, f64); 8 + 16] = [(NONE, 0.0); 24];
            let mut cnt = 0;
            for (dy, dx, c) in [(-1i64, 0i64, 1.0), (1, 0, 1.0), (0, -1, 1.0), (0, 1, 1.0), (-1, -1, 1.5), (-1, 1, 1.5), (1, -1, 1.5), (1, 1, 1.5)] {
                let (yy, xx) = (y as i64 + dy, x as i64 + dx);
                if yy < 0 || xx < 0 || yy >= ny as i64 || xx >= nx as i64 {
                    continue;
                }
                let v = g.flat(l, yy as usize, xx as usize);
                if band.map(|b| !b[v % plane]).unwrap_or(false) || !self.mz.usable(k, ni, v) {
                    continue;
                }
                let o = self.occ_t[v];
                if o > 0 && !cross {
                    continue;
                }
                nb[cnt] = (v, c + pen * o as f64);
                cnt += 1;
            }
            let p = y * nx + x;
            let o = self.occ_v[p];
            if self.mz.via_ok(k, ni, p) && (o == 0 || cross) && band.map(|b| b[p]).unwrap_or(true) {
                for l2 in 0..nl {
                    let v = l2 * plane + p;
                    if l2 != l && self.mz.usable(k, ni, v) && (self.occ_t[v] == 0 || cross) && cnt < nb.len() {
                        nb[cnt] = (v, self.via_cost + pen * (o + self.occ_t[v]) as f64);
                        cnt += 1;
                    }
                }
            }
            for &(v, c) in &nb[..cnt] {
                let nd = du + c;
                if nd < self.mz.dist[v] {
                    if self.mz.dist[v].is_infinite() {
                        seen.push(v);
                    }
                    self.mz.dist[v] = nd;
                    self.mz.prev[v] = u;
                    heap.push(Reverse(((nd * 1e6) as u64, v)));
                }
            }
        }
        ctx.budget.spend(pops % 1024);
        let path = (found != NONE).then(|| {
            let mut p = vec![found];
            while self.mz.prev[*p.last().unwrap()] != NONE {
                p.push(self.mz.prev[*p.last().unwrap()]);
            }
            p.reverse();
            p
        });
        for v in seen {
            self.mz.dist[v] = f64::INFINITY;
            self.mz.prev[v] = NONE;
        }
        path
    }
}

impl Stage for ShoveFinish {
    fn name(&self) -> &str {
        &self.name
    }
    fn kind(&self) -> Kind {
        Kind::Post
    }
    fn run(&self, b: &Board, ctx: &Ctx) -> anyhow::Result<Board> {
        let rules = ctx.rules(b);
        if !ctx.budget.spend(items(b) * UNITS_PER_FULL_ITEM) {
            return Ok(b.clone());
        }
        let mut sc = score::score(b, &rules);
        if sc.signal_unrouted == 0 {
            return Ok(b.clone());
        }
        let mut cur = b.clone();
        let mut stats = Stats::default();
        let mut tried: BTreeSet<(String, i64)> = BTreeSet::new();
        for round in 0..self.rounds {
            if ctx.budget.exhausted() {
                break;
            }
            let cands = self.candidates(&cur, &ctx.with_seed(mix_seed(ctx.seed, round as u64)), &sc, &mut stats, &tried);
            if cands.is_empty() {
                break;
            }
            let mut progress = false;
            for c in cands {
                if ctx.budget.exhausted() {
                    break;
                }
                // fixed by an earlier transaction of this round
                if !sc.per_net.contains_key(&c.net) {
                    continue;
                }
                tried.insert((c.net.clone(), rect_key(c.rect)));
                stats.tried += 1;
                let res = self.transaction(&cur, ctx, &c).and_then(|(out, moved)| {
                    if !ctx.budget.spend(items(&out) * UNITS_PER_FULL_ITEM) {
                        return Err(Reject::NoGain);
                    }
                    let s2 = score::score(&out, &rules);
                    if !lost(&s2, &sc).is_empty() {
                        Err(Reject::Disconnected)
                    } else if !better(&s2, &sc) {
                        Err(Reject::NoGain)
                    } else {
                        Ok((out, s2, moved))
                    }
                });
                match res {
                    Ok((out, s2, moved)) => {
                        ctx.event(&self.name, "accepted", serde_json::json!({"net": c.net, "blockers": c.nblk, "moved": moved, "unrouted": s2.unrouted}));
                        stats.accepted += 1;
                        stats.moved += moved;
                        cur = out;
                        sc = s2;
                        progress = true;
                    }
                    Err(r) => *stats.rejected.entry(r.key()).or_default() += 1,
                }
            }
            if !progress {
                break;
            }
        }
        ctx.event(&self.name, "stats", serde_json::json!({"tried": stats.tried, "accepted": stats.accepted, "moved": stats.moved, "blocked": stats.blocked, "rejected": stats.rejected}));
        Ok(cur)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use serde_json::json;

    fn pad1(r: &str, net: &str, x: f64, y: f64) -> serde_json::Value {
        let (w, h) = (0.8, 0.8);
        json!({"ref": r, "x": x, "y": y, "side": "F", "bbox": [x - 0.6, y - 0.6, x + 0.6, y + 0.6],
               "pads": [{"num": "1", "net": net, "x": x, "y": y, "w": w, "h": h, "layers": ["F.Cu"], "type": "smd",
                         "poly": [[x - w / 2.0, y - h / 2.0], [x + w / 2.0, y - h / 2.0], [x + w / 2.0, y + h / 2.0], [x - w / 2.0, y + h / 2.0]]}]})
    }

    /// One layer, a locked wall at x = 15 with a door that fits two tracks; net A runs through the middle of the door
    /// (unlocked), so net N (both pads on the same side of A) cannot pass until A is pushed to one side.
    pub fn door() -> crate::model::Model {
        let nets: serde_json::Map<String, serde_json::Value> = ["A", "N", "W"].iter().map(|n| (n.to_string(), json!({"class": "Default"}))).collect();
        serde_json::from_value(json!({
            "layers": [{"id": 0, "name": "F.Cu"}],
            "rules": {"copper_edge": 0.3, "hole_clearance": 0.25, "hole_to_hole": 0.25, "min_clearance": 0.0, "min_track": 0.1, "min_via_d": 0.4, "min_drill": 0.2},
            "netclasses": {"Default": {"clearance": 0.2, "track": 0.2, "via_d": 0.6, "via_drill": 0.3}},
            "nets": nets,
            "outline": [{"outer": [[0, 0], [30, 0], [30, 30], [0, 30]], "holes": []}],
            "outline_bbox": [0, 0, 30, 30],
            "footprints": [pad1("P1", "A", 4.0, 15.0), pad1("P2", "A", 26.0, 15.0), pad1("P3", "N", 8.0, 12.0), pad1("P4", "N", 22.0, 12.0)],
            "tracks": [
                {"net": "A", "layer": "F.Cu", "a": [4.0, 15.0], "b": [26.0, 15.0], "w": 0.2, "uuid": "a1"},
                {"net": "W", "layer": "F.Cu", "a": [15.0, 0.5], "b": [15.0, 14.2], "w": 0.2, "uuid": "w1", "locked": true},
                {"net": "W", "layer": "F.Cu", "a": [15.0, 15.8], "b": [15.0, 29.5], "w": 0.2, "uuid": "w2", "locked": true}
            ],
            "vias": [], "zones": []
        }))
        .unwrap()
    }

    #[test]
    fn shoves_a_track_aside_in_a_door() {
        let b = Board::new(door());
        let ctx = Ctx::plain(0);
        let s0 = score::fast(&b, &ctx);
        assert_eq!(s0.unrouted, 1, "{:?}", s0.per_net);
        // nothing that keeps A routes N
        let gl = crate::zoo::registry::registry().get("greedy-lee").unwrap().stage.clone();
        assert_eq!(score::fast(&gl.run(&b, &ctx).unwrap(), &ctx).unrouted, 1);
        let sink = Arc::new(crate::zoo::MemSink::default());
        let lctx = Ctx { log: sink.clone(), ..Ctx::plain(0) };
        let out = ShoveFinish::default().run(&b, &lctx).unwrap();
        let s1 = score::fast(&out, &ctx);
        assert_eq!(s1.unrouted, 0, "{:?}", s1.per_net);
        // A was moved, not ripped: still complete, and its old straight track is gone
        assert!(!out.model().tracks.iter().any(|t| t.uuid.as_deref() == Some("a1")));
        assert!(out.model().tracks.iter().any(|t| t.net == "A"));
        // legal on the full board, locked wall untouched
        let (_, ev) = crate::zoo::guard::legality(&b, &out, &ctx.rules(&b));
        assert!(ev.is_empty(), "{ev:?}");
        assert_eq!(out.model().tracks.iter().filter(|t| t.locked).count(), 2);
        // deterministic
        assert_eq!(ShoveFinish::default().run(&b, &Ctx::plain(0)).unwrap().hex(), out.hex());
    }

    #[test]
    fn locked_copper_is_not_shoved() {
        let mut m = door();
        m.tracks[0].locked = true;
        let b = Board::new(m);
        let ctx = Ctx::plain(0);
        let out = ShoveFinish::default().run(&b, &ctx).unwrap();
        assert_eq!(out.hex(), b.hex());
    }

    #[test]
    fn depth_zero_cannot_push() {
        let b = Board::new(door());
        let ctx = Ctx::plain(0);
        let st = ShoveFinish { max_depth: 0, ..Default::default() };
        assert_eq!(score::fast(&st.run(&b, &ctx).unwrap(), &ctx).unrouted, 1);
    }
}
