//! `noop`: returns the input board. The baseline every algorithm must beat on at least one board.

use crate::zoo::registry::Registry;
use crate::zoo::{Board, Ctx, Kind, Stage};

pub struct Noop;

pub fn register(r: &mut Registry) {
    r.algo(Noop, "returns the input board unchanged (baseline)");
}

impl Stage for Noop {
    fn name(&self) -> &str {
        "noop"
    }
    fn kind(&self) -> Kind {
        Kind::Route
    }
    fn run(&self, b: &Board, _: &Ctx) -> anyhow::Result<Board> {
        Ok(b.clone())
    }
}
