//! Plane fan-out v2 (`kopt-rs place --assign ...`, DESIGN-AUTOROUTER section 15) as Pre / Post stages: vias that
//! join zone-net pads to their plane, sites chosen by a min-cost assignment, maze stubs, region vias.
//!
//! Registered variants (the flags of the staged pipeline, E21-E26):
//! * `fanout-v2`:        `--assign --maze-cap 5 --fanout-reach 2 --no-shove --vip-refs ^C[0-9]+$ --fanout-vias 0.6,0.3;0.4,0.2`
//! * `fanout-v2-vip`:    the same + `--region-vip-only` (inside a config region only a via in the pad: stage A)
//! * `fanout-v2-rip`:    the same + `--rip-fanout 1 --rip-max-pads 4` (a group may rip one small signal net)
//!
//! `^C[0-9]+$` is the generic reference prefix of capacitors (via in pad allowed on them), not a board name.
//! The placer is not metered inside; the stage charges one unit per pad of the board before it runs and skips
//! (returns the input) when the budget cannot pay that. Zone fills are not refilled (last-known fills).

use crate::place::{self, PlaceOpts};
use crate::zoo::registry::Registry;
use crate::zoo::{Board, Ctx, Kind, Stage};

pub struct FanoutV2 {
    pub name: String,
    pub kind: Kind,
    pub opts: PlaceOpts,
}

pub fn opts_v2() -> PlaceOpts {
    PlaceOpts {
        assign: true,
        maze_cap: 5.0,
        fanout_reach: 2.0,
        shove: false,
        vip_refs: Some("^C[0-9]+$".into()),
        fanout_vias: vec![(0.6, 0.3), (0.4, 0.2)],
        ..Default::default()
    }
}

impl FanoutV2 {
    pub fn plain() -> FanoutV2 {
        FanoutV2 { name: "fanout-v2".into(), kind: Kind::Post, opts: opts_v2() }
    }
    pub fn vip() -> FanoutV2 {
        FanoutV2 { name: "fanout-v2-vip".into(), kind: Kind::Pre, opts: PlaceOpts { region_vip_only: true, ..opts_v2() } }
    }
    pub fn rip() -> FanoutV2 {
        FanoutV2 { name: "fanout-v2-rip".into(), kind: Kind::Pre, opts: PlaceOpts { rip_fanout: 1, rip_max_pads: 4, ..opts_v2() } }
    }
}

pub fn register(r: &mut Registry) {
    r.stage(FanoutV2::plain(), "plane fan-out v2: vias from zone-net pads to their plane (min-cost site assignment, maze stubs)");
    r.stage(FanoutV2::vip(), "plane fan-out v2, via in pad only inside config regions (pipeline stage A)");
    r.stage(FanoutV2::rip(), "plane fan-out v2 that may rip one small signal net per blocked group");
}

impl Stage for FanoutV2 {
    fn name(&self) -> &str {
        &self.name
    }
    fn kind(&self) -> Kind {
        self.kind
    }
    fn run(&self, b: &Board, ctx: &Ctx) -> anyhow::Result<Board> {
        let m = b.model();
        let pads: u64 = m.footprints.iter().map(|f| f.pads.len() as u64).sum();
        if m.zone_nets().is_empty() || !ctx.budget.spend(pads.max(1)) {
            return Ok(b.clone());
        }
        let rules = ctx.rules(b);
        let (ed, rep, _) = place::run_with(m, &rules, self.opts.clone(), None)?;
        ctx.event(&self.name, "fanout", serde_json::json!({"zone_unrouted_before": rep["zone_unrouted_before"], "zone_unrouted_after": rep["zone_unrouted_after"], "edits": rep["edits"]}));
        b.try_apply(&ed)
    }
}
