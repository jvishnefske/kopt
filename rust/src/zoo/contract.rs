//! Contract test-suite: every registered stage (algorithms and building blocks), on every fixture board, must be
//! pure, deterministic (also on another rayon thread count), legal, never worse, within 5 % of its budget, and must
//! not panic (nor fail) on an empty netlist or a fully routed board. A new file in `zoo/algos/` or `zoo/stages/` is
//! tested here without any edit.

use std::panic::{catch_unwind, AssertUnwindSafe};
use std::sync::OnceLock;

use crate::config::Config;
use crate::zoo::registry::registry;
use crate::zoo::{fixtures, guard, Board, Budget, Ctx};

/// ample (should not bind on the fixtures) and tight (binds for real searchers)
const AMPLE: u64 = 50_000_000;
/// the tight budget: half of what the stage used with the ample one, at least this
const TIGHT_MIN: u64 = 25_000;
const SEED: u64 = 7;

struct Rec {
    stage: String,
    fixture: &'static str,
    input: Board,
    /// output hash per run: 1 thread, 1 thread again, 3 threads; Err text on failure
    outs: Vec<Result<Board, String>>,
    /// (used, limit) of every run (ample runs, then the tight run)
    budget: Vec<(u64, u64)>,
    /// the input hash recomputed after all runs
    input_after: crate::zoo::BoardHash,
}

fn run(stage: &str, input: &Board, threads: usize, units: u64) -> (Result<Board, String>, (u64, u64)) {
    let e = registry().get(stage).unwrap();
    let pool = rayon::ThreadPoolBuilder::new().num_threads(threads).build().unwrap();
    pool.install(|| {
        let ctx = Ctx::new(Config::default(), SEED, Budget::new(units, None));
        let r = catch_unwind(AssertUnwindSafe(|| e.stage.run(input, &ctx)));
        let out = match r {
            Ok(Ok(b)) => Ok(b),
            Ok(Err(e)) => Err(format!("error: {e:#}")),
            Err(p) => Err(format!("panic: {}", p.downcast_ref::<String>().cloned().or_else(|| p.downcast_ref::<&str>().map(|s| s.to_string())).unwrap_or_default())),
        };
        (out, (ctx.budget.used(), ctx.budget.limit()))
    })
}

fn recs() -> &'static Vec<Rec> {
    static R: OnceLock<Vec<Rec>> = OnceLock::new();
    R.get_or_init(|| {
        let mut v = vec![];
        for e in registry().all() {
            for (fname, m) in fixtures::all() {
                let input = Board::new(m);
                let mut outs = vec![];
                let mut budget = vec![];
                for threads in [1, 1, 3] {
                    let (o, b) = run(&e.name, &input, threads, AMPLE);
                    outs.push(o);
                    budget.push(b);
                }
                let tight = (budget[0].0 / 2).max(TIGHT_MIN);
                budget.push(run(&e.name, &input, 1, tight).1);
                v.push(Rec { stage: e.name.clone(), fixture: fname, input_after: input.rehash(), input, outs, budget });
            }
        }
        v
    })
}

#[test]
fn every_stage_is_pure() {
    for r in recs() {
        assert_eq!(&r.input_after, r.input.hash(), "{} on {}: the input board changed", r.stage, r.fixture);
    }
}

#[test]
fn every_stage_runs_without_panic_or_error() {
    for r in recs() {
        for o in &r.outs {
            if let Err(e) = o {
                panic!("{} on {}: {e}", r.stage, r.fixture);
            }
        }
    }
}

#[test]
fn every_stage_is_deterministic() {
    for r in recs() {
        let hs: Vec<String> = r.outs.iter().map(|o| o.as_ref().map(|b| b.hex()).unwrap_or_else(|e| e.clone())).collect();
        assert!(hs.windows(2).all(|w| w[0] == w[1]), "{} on {}: outputs differ (1, 1, 3 threads): {hs:?}", r.stage, r.fixture);
    }
}

#[test]
fn every_stage_is_legal_and_never_worse() {
    for r in recs() {
        let Ok(out) = &r.outs[0] else { continue };
        let ctx = Ctx::plain(0);
        let (_, ev) = guard::legality(&r.input, out, &ctx.rules(out));
        assert!(ev.is_empty(), "{} on {}: illegal new copper: {ev:?}", r.stage, r.fixture);
        let (_, ev) = guard::never_worse(&r.input, out, &ctx, guard::NeverWorse::Off);
        assert!(ev.is_empty(), "{} on {}: a complete net got worse: {ev:?}", r.stage, r.fixture);
    }
}

#[test]
fn every_stage_keeps_its_budget() {
    let bound = recs().iter().filter(|r| r.budget[3].0 >= r.budget[3].1).map(|r| format!("{}/{}", r.stage, r.fixture)).collect::<Vec<_>>();
    eprintln!("tight budget bound in: {bound:?}");
    for n in ["greedy-lee", "pathfinder-v1"] {
        assert!(bound.iter().any(|b| b.starts_with(&format!("{n}/"))), "{n}: the tight budget never bound on the fixtures");
    }
    for r in recs() {
        for &(used, limit) in &r.budget {
            assert!(used as f64 <= 1.05 * limit as f64, "{} on {}: used {used} of {limit}", r.stage, r.fixture);
        }
    }
}

#[test]
fn the_registry_has_the_reference_algorithms() {
    for n in ["noop", "greedy-lee", "pathfinder-v1", "incumbent-v2"] {
        assert!(registry().get(n).map(|e| e.algo).unwrap_or(false), "{n} missing");
    }
    #[cfg(feature = "zoo-research")]
    assert!(registry().get("incumbent-v1").map(|e| e.algo).unwrap_or(false), "incumbent-v1 missing");
    for n in ["fanout-v2", "tidy", "complete"] {
        assert!(registry().get(n).is_some(), "{n} missing");
    }
}

#[test]
fn greedy_lee_routes_the_simple_fixtures() {
    let ctx = Ctx::plain(0);
    for f in ["two_nets", "crossing"] {
        let r = recs().iter().find(|r| r.stage == "greedy-lee" && r.fixture == f).unwrap();
        let out = r.outs[0].as_ref().unwrap();
        let (a, b) = (crate::zoo::score::fast(&r.input, &ctx).unrouted, crate::zoo::score::fast(out, &ctx).unrouted);
        assert!(b < a, "greedy-lee on {f}: {a} -> {b}");
    }
}
