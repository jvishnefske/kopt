//! `pathfinder-v1`: today's best `kopt-rs route` configuration as a zoo Route stage (the incumbent router).
//!
//! Equivalent CLI (the flags of the staged pipeline that made the 53 board, DESIGN-AUTOROUTER E21-E26), with the
//! routing layers derived from the board (`derive::routing_layers`) instead of `--layers`:
//!
//! ```text
//! kopt-rs route --via-cost 5 --iterations 35 --pres-fac 0.303 --pres-growth 3 --hist-fac 0.4066 --bend-cost 0.3
//!   --legalizer mis --rip blockers --partial --complete --blocker-first-iters 14 --blocker-round-iters 10
//!   --blocker-keep state --blocker-skip-dead --rank unrouted,via_violations,drc,vias,skew,bends,length,area
//! ```
//!
//! The router core runs unchanged on a detached `Runner` (no files) whose `meter` is the stage's budget: every
//! search node expansion is one work unit, and the run stops ("budget") when the budget is spent. The wall
//! deadline of the budget becomes the runner's time limit. With the same seed and a budget that is not reached,
//! the output is the CLI's (`kopt-rs route ... --work-budget U` on the same canonical model).

use std::collections::HashSet;
use std::sync::Arc;

use crate::obstacles::{Obstacles, Routes};
use crate::rank::Metrics;
use crate::route::general::{self, BlockerCfg, Edits, RouteOpts};
use crate::runner::Runner;
use crate::zoo::registry::Registry;
use crate::zoo::{derive, Board, Ctx, Kind, Stage};

pub const RANK: &str = "unrouted,via_violations,drc,vias,skew,bends,length,area";

pub struct PathfinderV1 {
    pub name: String,
    pub opts: RouteOpts,
    pub blockers: Option<BlockerCfg>,
    pub rank: String,
}

/// The route options of the incumbent (seed and layers are set per run).
pub fn incumbent_opts() -> RouteOpts {
    RouteOpts {
        via_cost: 5.0,
        iterations: 35,
        pres_fac: 0.303,
        pres_growth: 3.0,
        hist_fac: 0.4066,
        bend_cost: 0.3,
        legalizer: "mis".into(),
        rip: "blockers".into(),
        partial: true,
        complete: true,
        ..Default::default()
    }
}

pub fn incumbent_blockers() -> BlockerCfg {
    BlockerCfg { first_round_iters: 14, round_iters: 10, keep: "state".into(), skip_dead: true, ..Default::default() }
}

impl Default for PathfinderV1 {
    fn default() -> Self {
        PathfinderV1 { name: "pathfinder-v1".into(), opts: incumbent_opts(), blockers: Some(incumbent_blockers()), rank: RANK.into() }
    }
}

pub fn register(r: &mut Registry) {
    r.algo(PathfinderV1::default(), "the incumbent: negotiated-congestion router, rip blockers rounds, partial + completion pass (kopt-rs route, E26 flags)");
}

/// Route `sel` (None: every signal net, `general::select_nets`) on board `b` with the router core and apply the
/// result. `blockers`: `--rip blockers` rounds, else one `route()` call with `o.rip`.
pub fn route_board(b: &Board, ctx: &Ctx, o: &RouteOpts, blockers: Option<&BlockerCfg>, sel: Option<Vec<String>>, rank: &str, engine: &str) -> anyhow::Result<Board> {
    let m = b.model();
    let rules = ctx.rules(b);
    let layers = derive::routing_layers(m);
    let o = RouteOpts { seed: ctx.seed, layers: Some(layers.join(",")), ..o.clone() };
    let sel = sel.unwrap_or_else(|| general::select_nets(m, &o));
    if sel.is_empty() {
        return Ok(b.clone());
    }
    let mut run = Runner::detached(Some(rank), ctx.budget.wall_left().unwrap_or(1e9), ctx.seed);
    run.meter = Some(ctx.budget.clone());
    let blk = blockers.is_some() || o.rip == "blockers";
    let rip_nets = if o.rip == "none" || blk { vec![] } else { sel.clone() };
    let mode = if blk { "none".to_string() } else { o.rip.clone() };
    let make3 = |routes: &Routes, mt: &Metrics, uu: &[String]| Edits { engine: engine.into(), rip_nets: rip_nets.clone(), rip_mode: mode.clone(), rip_uuids: uu.to_vec(), routes: routes.clone(), metrics: mt.clone(), no_merge: true, ..Default::default() };
    let pruned: HashSet<String> = HashSet::new();
    let (res, rip_uuids) = match blockers {
        Some(bc) => {
            let (res, uu, _) = general::route_blockers(m, &rules, &sel, &layers, &o, &mut run, &pruned, false, m.outline_bbox, bc, &make3);
            (res, uu)
        }
        None => {
            let rip = general::rip_with_uuids(general::rip_predicate(&o.rip, &sel), Arc::new(HashSet::new()));
            let obs = Obstacles::with_fills(m, &rules, &*rip, true, false);
            let mk = |r: &Routes, mt: &Metrics| make3(r, mt, &[]);
            (general::route(m, &rules, &obs, &sel, &layers, &o, &mut run, &*rip, m.outline_bbox, &mk), vec![])
        }
    };
    ctx.event(engine, "route", serde_json::json!({"reason": res.reason, "routed_legal": res.routes.len(), "rip_uuids": rip_uuids.len(), "used": ctx.budget.used()}));
    let ed = make3(&res.routes, &Metrics::new(), &rip_uuids);
    b.try_apply(&ed)
}

impl Stage for PathfinderV1 {
    fn name(&self) -> &str {
        &self.name
    }
    fn kind(&self) -> Kind {
        Kind::Route
    }
    fn run(&self, b: &Board, ctx: &Ctx) -> anyhow::Result<Board> {
        route_board(b, ctx, &self.opts, self.blockers.as_ref(), None, &self.rank, &self.name)
    }
}
