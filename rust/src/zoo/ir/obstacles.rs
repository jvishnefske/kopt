//! IR: the exact obstacle model (`obstacles::Obstacles`) of a board with all its copper kept.
//!
//! This file is the pattern for IR authors: a parameter type with `Debug` (every field that changes the result
//! must show in it, it is part of the cache key) and `impl Ir for T` whose `build` is a pure function of the
//! board, the context's configuration and the parameters. Users write `ctx.ir::<Obstacles>(&b, &ObsParams::default())`.

use crate::obstacles::Obstacles;
use crate::zoo::{Board, Ctx, Ir};

#[derive(Clone, Debug, Default, PartialEq)]
pub struct ObsParams {
    /// also treat the model's zone fills as copper of their net (`Obstacles::with_fills`)
    pub fills: bool,
}

impl Ir for Obstacles {
    type Params = ObsParams;
    fn build(b: &Board, ctx: &Ctx, p: &ObsParams) -> Obstacles {
        let rules = ctx.rules(b);
        Obstacles::with_fills(b.model(), &rules, &|_| false, true, p.fills)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn cached_once_per_board_and_params() {
        let ctx = Ctx::plain(0);
        let b = Board::new(crate::zoo::fixtures::two_nets());
        let a1 = ctx.ir::<Obstacles>(&b, &ObsParams::default());
        let a2 = ctx.ir::<Obstacles>(&b, &ObsParams::default());
        assert!(std::sync::Arc::ptr_eq(&a1, &a2));
        let a3 = ctx.ir::<Obstacles>(&b, &ObsParams { fills: true });
        assert!(!std::sync::Arc::ptr_eq(&a1, &a3));
        assert_eq!(a1.items.len(), 4);
    }
}
