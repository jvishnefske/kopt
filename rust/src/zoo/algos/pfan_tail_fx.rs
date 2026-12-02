//! `pfan-tail-fx`: the Round 2 leader `portfolio-merge-esc4-pfan-tail` followed by `fine-escape` on the signal
//! connections it leaves (Round 2 ticket T3, `archive/zoo-round2/ab/fine-escape-tx.md`).
//!
//! * `pfan-tail-fx`: pfan-tail with the whole budget (its output is pfan-tail's bit for bit), then fine-escape on
//!   what pfan-tail left unspent (its finishing `complete` stops early on most large boards: 5-20 M units).
//! * `pfan-tail-fx-r5`: the same with 5 % of the budget reserved for fine-escape (pfan-tail runs on 95 %).
//! * `pfan-tail-fx-r5p`: `pfan-tail-fx-r5` whose fine-escape leaves three full-board charges unspent for a final
//!   `prune-stubs2` (KiCad `track_dangling` of the victims' leftover stubs, acceptance criterion (b)).
//! * `pfan-tail-fx-z3` (feature `smt`): as `pfan-tail-fx` with `fine-escape-z3` (Z3 corner plan).

use std::sync::Arc;

use crate::zoo::algos::portfolio::resolve;
use crate::zoo::registry::Registry;
use crate::zoo::stages::fine_escape::{FineEscape, FxParams};
use crate::zoo::stages::prune_stubs2::PruneStubs2;
use crate::zoo::{Board, Ctx, Kind, Pipeline, Stage};

pub const BASE: &str = "portfolio-merge-esc4-pfan-tail";

/// The base flow, resolved lazily (the registry is being built while `register` runs).
struct Lazy(&'static str, std::sync::OnceLock<Result<Arc<dyn Stage>, String>>);

impl Stage for Lazy {
    fn name(&self) -> &str {
        self.0
    }
    fn kind(&self) -> Kind {
        Kind::Route
    }
    fn run(&self, b: &Board, ctx: &Ctx) -> anyhow::Result<Board> {
        let s = self.1.get_or_init(|| resolve(self.0).map_err(|e| format!("{e:#}"))).clone().map_err(|e| anyhow::anyhow!(e))?;
        s.run(b, ctx)
    }
}

fn base() -> Arc<dyn Stage> {
    Arc::new(Lazy(BASE, std::sync::OnceLock::new()))
}

fn fx(name: &str, p: FxParams) -> FineEscape {
    FineEscape { name: name.into(), p }
}

pub fn register(r: &mut Registry) {
    #[cfg(feature = "zoo-research")]
    r.algo(
        Pipeline::new("pfan-tail-fx", Kind::Route).then_same_seed(base(), 1).then(fx("fine-escape", FxParams::default()), 0),
        "portfolio-merge-esc4-pfan-tail, then fine-escape (fine-grid transactional rip-up) on what it left of the budget",
    );
    #[cfg(feature = "zoo-research")]
    r.algo(
        Pipeline::new("pfan-tail-fx-r5", Kind::Route).then_same_seed(base(), 19).then(fx("fine-escape", FxParams::default()), 1),
        "portfolio-merge-esc4-pfan-tail on 95 % of the budget, then fine-escape on the rest",
    );
    r.algo(
        Pipeline::new("pfan-tail-fx-r5p", Kind::Route)
            .then_same_seed(base(), 19)
            .then(fx("fine-escape", FxParams { reserve: 3.0, ..FxParams::default() }), 1)
            .then(PruneStubs2, 0),
        "pfan-tail-fx-r5 leaving three full-board charges for a final prune-stubs2 (the victims' dangling stubs)",
    );
    #[cfg(feature = "smt")]
    r.algo(
        Pipeline::new("pfan-tail-fx-z3", Kind::Route).then_same_seed(base(), 1).then(fx("fine-escape-z3", FxParams { z3: true, ..FxParams::default() }), 0),
        "pfan-tail-fx with a bounded Z3 layer / order plan per congested escape corner; needs --features smt",
    );
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::zoo::registry::registry;

    #[test]
    fn registered_and_resolvable() {
        for n in ["pfan-tail-fx-r5p", "fine-escape", "fine-escape-norip"] {
            assert!(registry().get(n).is_some(), "{n}");
        }
        for n in ["pfan-tail-fx", "pfan-tail-fx-r5"] {
            assert_eq!(registry().get(n).is_some(), cfg!(feature = "zoo-research"), "{n}");
        }
        assert!(resolve(BASE).is_ok());
    }
}
