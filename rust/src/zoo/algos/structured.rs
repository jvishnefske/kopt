//! `structured`: the structure-aware Pre stages (`pair-route`, `bus-route`, `fly-by`; `zoo/stages/structured.rs`),
//! then the standard wrapper flow with `pathfinder-v1` as its router — the same list as `--wrap std` builds
//! (`arena::STD_WRAP`: escape-flow, ?zone-connect-vias, pathfinder-v1:3, ?zone-connect, ?complete:1, prune-stubs,
//! ?zone-connect, tidy).
//!
//! The wrapper runs with the caller's own seed and budget (what is left after the pre stages), exactly as
//! `pathfinder-v1+w` does: a `Pipeline` seeds its steps by index, so prepending steps would change the router's
//! seed and mix seed noise into the comparison. `structured` vs `pathfinder-v1+w` therefore differs only by the
//! copper of the three stages.

use std::sync::Arc;

use crate::zoo::algos::pathfinder_v1::PathfinderV1;
use crate::zoo::registry::Registry;
use crate::zoo::stages::complete::Complete;
use crate::zoo::stages::escape_flow::{EscapeFlow, PruneStubs};
#[cfg_attr(not(feature = "zoo-research"), allow(unused_imports))]
use crate::zoo::stages::structured::{BusRoute, FlyBy, PairRoute};
use crate::zoo::stages::tidy::Tidy;
use crate::zoo::stages::zone_connect::ZoneConnect;
use crate::zoo::{mix_seed, Board, Ctx, Kind, Pipeline, Stage};

fn zc() -> Arc<dyn Stage> {
    Arc::new(ZoneConnect::default())
}

/// The standard wrapper (`arena::STD_WRAP`) around `pathfinder-v1`.
pub fn std_wrap(name: &str) -> Pipeline {
    Pipeline::new(name, Kind::Route)
        .then(EscapeFlow::default(), 0)
        .judged(vec![Arc::new(ZoneConnect { name: "zone-connect-vias".into(), tracks: false, ..Default::default() })], 0)
        .then(PathfinderV1::default(), 3)
        .judged(vec![zc()], 0)
        .judged(vec![Arc::new(Complete::default())], 1)
        .then(PruneStubs, 0)
        .judged(vec![zc()], 0)
        .then(Tidy, 0)
}

/// Pre stages, then the standard wrapper with the caller's seed.
pub struct Structured {
    pub name: String,
    pub pre: Vec<Arc<dyn Stage>>,
    pub wrap: Pipeline,
}

impl Stage for Structured {
    fn name(&self) -> &str {
        &self.name
    }
    fn kind(&self) -> Kind {
        Kind::Route
    }
    fn run(&self, b: &Board, ctx: &Ctx) -> anyhow::Result<Board> {
        let mut cur = b.clone();
        for (i, s) in self.pre.iter().enumerate() {
            cur = s.run(&cur, &ctx.with_seed(mix_seed(ctx.seed, 1000 + i as u64)))?;
            ctx.event(&self.name, "step", serde_json::json!({"i": i, "stage": s.name(), "used": ctx.budget.used()}));
        }
        self.wrap.run(&cur, ctx)
    }
}

pub fn structured(name: &str, pre: Vec<Arc<dyn Stage>>) -> Structured {
    Structured { name: name.into(), pre, wrap: std_wrap(name) }
}

#[cfg_attr(not(feature = "zoo-research"), allow(unused_variables))]
pub fn register(r: &mut Registry) {
    #[cfg(feature = "zoo-research")]
    r.algo(
        structured("structured", vec![Arc::new(PairRoute), Arc::new(BusRoute), Arc::new(FlyBy)]),
        "pair-route, bus-route, fly-by, then the standard wrapper (escape-flow, zone-connect, pathfinder-v1, complete, prune-stubs, tidy)",
    );
}
