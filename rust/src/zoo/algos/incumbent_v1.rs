//! `incumbent-v1`: the staged flow of `scripts/pipeline.py` that made the 53 board (DESIGN-AUTOROUTER E21-E26,
//! lineage B), as far as it is expressible without KiCad between the stages:
//!
//! ```text
//! fan-out stage A (via in pad in regions)  [kept if the count drops]
//! route (pathfinder-v1)                    [kept if the count drops]
//! fan-out v2                               [kept if the count drops]
//! fan-out with rip + route                 [judged as one group]
//! fan-out v2                               [kept if the count drops]
//! 3 x { route, fan-out v2 }                [each kept if the count drops]
//! tidy
//! ```
//!
//! The budget is split evenly over the five route steps (the fan-out and tidy steps are cheap); each step has its
//! own seed (`mix_seed`). What is lost against `pipeline.py`:
//! * no zone refill between stages: the fan-out stages and the judge see the last-known fills, so a via that a
//!   refill would isolate (or a fill island a refill would join) is judged wrongly; `pipeline.py` refills with
//!   KiCad after every stage;
//! * the judge is the fast scorer's unrouted count, not KiCad's (`zoo::score`: same anchor rule; zone groups from
//!   the stale fills);
//! * the stage list is fixed (the lineages of E21-E26 were steered by hand, 11 - 17 stages, seeds per stage).

use std::sync::Arc;

use crate::zoo::algos::pathfinder_v1::PathfinderV1;
use crate::zoo::registry::Registry;
use crate::zoo::stages::fanout_v2::FanoutV2;
use crate::zoo::stages::tidy::Tidy;
use crate::zoo::{Kind, Pipeline, Stage};

pub fn incumbent() -> Pipeline {
    let route = || Arc::new(PathfinderV1::default()) as Arc<dyn Stage>;
    let fan = || Arc::new(FanoutV2::plain()) as Arc<dyn Stage>;
    let mut p = Pipeline::new("incumbent-v1", Kind::Route)
        .judged(vec![Arc::new(FanoutV2::vip())], 0)
        .judged(vec![route()], 1)
        .judged(vec![fan()], 0)
        .judged(vec![Arc::new(FanoutV2::rip()), route()], 1)
        .judged(vec![fan()], 0);
    for _ in 0..3 {
        p = p.judged(vec![route()], 1).judged(vec![fan()], 0);
    }
    p.then(Tidy, 0)
}

#[cfg_attr(not(feature = "zoo-research"), allow(unused_variables))]
pub fn register(r: &mut Registry) {
    #[cfg(feature = "zoo-research")]
    r.algo(incumbent(), "the staged flow of scripts/pipeline.py: fan-out A, route, fan-out, fan-out with rip + route, then route / fan-out rounds, tidy");
}
