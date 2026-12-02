//! `incumbent-v2`: the best config-free flow (reference pipeline for algorithm authors), with the generic
//! zone-net stage `zone-connect` in place of the plane fan-out of `incumbent-v1`:
//!
//! ```text
//! zone-connect, vias only      [kept if the count drops]
//! route (pathfinder-v1)        [kept if the count drops]
//! zone-connect                 [kept if the count drops]
//! complete                     [kept if the count drops]
//! zone-connect                 [kept if the count drops]
//! tidy
//! ```
//!
//! The budget goes to the two routing steps (`pathfinder-v1` 2 : `complete` 1); the zone-connect and tidy steps are
//! cheap and spend from what is left. Chosen by an A/B run on 10 train boards (budget 2e8, `archive/zoo-baseline/ab/`): this order 0.27 mean normalised
//! rank, total unrouted 483; routing first, then zone vias 0.43 / 515; two route / zone-connect rounds 0.33 / 489;
//! pathfinder-v1 alone 0.97 / 1728.

use std::sync::Arc;

use crate::zoo::algos::pathfinder_v1::PathfinderV1;
use crate::zoo::registry::Registry;
use crate::zoo::stages::complete::Complete;
use crate::zoo::stages::tidy::Tidy;
use crate::zoo::stages::zone_connect::ZoneConnect;
use crate::zoo::{Kind, Pipeline, Stage};

fn zc() -> Arc<dyn Stage> {
    Arc::new(ZoneConnect::default())
}

fn zc_vias() -> Arc<dyn Stage> {
    Arc::new(ZoneConnect { name: "zone-connect-vias".into(), tracks: false, ..Default::default() })
}

pub fn incumbent() -> Pipeline {
    Pipeline::new("incumbent-v2", Kind::Route)
        .judged(vec![zc_vias()], 0)
        .judged(vec![Arc::new(PathfinderV1::default())], 2)
        .judged(vec![zc()], 0)
        .judged(vec![Arc::new(Complete::default())], 1)
        .judged(vec![zc()], 0)
        .then(Tidy, 0)
}

pub fn register(r: &mut Registry) {
    r.algo(incumbent(), "best config-free flow: zone-connect vias, route, zone-connect, completion, zone-connect, tidy");
}
