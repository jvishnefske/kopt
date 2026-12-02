//! `tidy` (Post): split existing tracks where a short track of their net (shorter than half its width) ends on
//! them mid-segment (`general::tidy`, DESIGN-AUTOROUTER E26: KiCad's dangling-track test). The canonical form
//! already splits every straight track at junctions, so on a `Board` this is mostly a no-op; it is kept as the
//! stage of the staged flow. Charges one unit per track.

use crate::route::general;
use crate::zoo::registry::Registry;
use crate::zoo::{Board, Ctx, Kind, Stage};

pub struct Tidy;

pub fn register(r: &mut Registry) {
    r.stage(Tidy, "split tracks at T junctions of short branches (kopt-rs tidy)");
}

impl Stage for Tidy {
    fn name(&self) -> &str {
        "tidy"
    }
    fn kind(&self) -> Kind {
        Kind::Post
    }
    fn run(&self, b: &Board, ctx: &Ctx) -> anyhow::Result<Board> {
        if !ctx.budget.spend(b.model().tracks.len() as u64) {
            return Ok(b.clone());
        }
        let (ed, n) = general::tidy(b.model());
        if n == 0 {
            return Ok(b.clone());
        }
        b.try_apply(&ed)
    }
}
