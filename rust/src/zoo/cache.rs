//! `IrCache`: intermediate representations of a board, built once per (board hash, IR type, parameters) and
//! shared as immutable `Arc`s. Thread-safe; two threads asking for the same key build it once.
//!
//! An IR is a type implementing [`Ir`]; `ctx.ir::<MyIr>(&board, &params)` returns the cached value. The
//! `Debug` text of the parameters is part of the key, so it must show every field that changes the result.
//!
//! Charges (`Budget::charge_once`) of what a build requests itself (an IR inside an IR, the refill inside a
//! score) are recorded with the cached value and replayed onto every context that gets it (`get_ctx`): a run
//! pays the same whether it built the value or another run sharing the cache did. Before 2026-11-26 such nested
//! charges were paid only by the run that built the value, so a job's budget (and, where the budget binds or
//! sets a pipeline step's share, its result) depended on which jobs had run before it on the same board.

use std::any::{Any, TypeId};
use std::collections::HashMap;
use std::sync::{Arc, Mutex, OnceLock};

use crate::zoo::board::{Board, BoardHash};
use crate::zoo::Ctx;

/// An intermediate representation built from a board (and the context's configuration). `build` must be a pure
/// function of (board, ctx.cfg, params): no seed, no budget, no clock.
pub trait Ir: Send + Sync + Sized + 'static {
    type Params: std::fmt::Debug;
    fn build(b: &Board, ctx: &Ctx, p: &Self::Params) -> Self;
}

type Val = Arc<dyn Any + Send + Sync>;
/// a cached value and the charges its build made through its context (replayed on every get: `get_ctx`)
type Slot = Arc<OnceLock<(Val, Arc<Vec<(String, u64)>>)>>;

#[derive(Default)]
pub struct IrCache {
    map: Mutex<HashMap<(BoardHash, TypeId, String), Slot>>,
    /// content-keyed results of pure sub-computations (not tied to one board): `memo`
    memo: Mutex<HashMap<(TypeId, String), Arc<dyn Any + Send + Sync>>>,
}

impl IrCache {
    pub fn new() -> IrCache {
        IrCache::default()
    }

    /// The IR `T` of board `b` with parameters `p`, built on first use. The key also holds the context's rule
    /// configuration (`build` sees `ctx.rules`, e.g. with or without derived regions).
    pub fn get<T: Ir>(&self, b: &Board, ctx: &Ctx, p: &T::Params) -> Arc<T> {
        self.get_ctx(b, &format!("{p:?} {:?}", ctx.cfg.rules), ctx, |c| T::build(b, c, p))
    }

    /// Any `T` under (board, T, key), built by `f` on first use with `ctx` on a recording budget
    /// (`Budget::recorder`); the charges `f` made are then charged to `ctx.budget` (`charge_once`, in the order
    /// made) on every call, built or cached, so the caller's spending does not depend on the cache's history.
    /// `f` must not depend on the budget (builds are pure: no `spend`, no `exhausted`).
    pub fn get_ctx<T: Send + Sync + 'static>(&self, b: &Board, key: &str, ctx: &Ctx, f: impl FnOnce(&Ctx) -> T) -> Arc<T> {
        let (v, charges) = self.slot_value(b, key, || {
            let rec = crate::zoo::Budget::recorder();
            let v = f(&ctx.with_budget(rec.clone()));
            (v, rec.charges())
        });
        for (k, n) in charges.iter() {
            ctx.budget.charge_once(k, *n);
        }
        v
    }

    /// Lower level: any `T` under (board, T, key), built by `f` on first use. `f` must not charge a budget (use
    /// `get_ctx` for builds that request IRs or scores).
    pub fn get_with<T: Send + Sync + 'static>(&self, b: &Board, key: &str, f: impl FnOnce() -> T) -> Arc<T> {
        self.slot_value(b, key, || (f(), vec![])).0
    }

    fn slot_value<T: Send + Sync + 'static>(&self, b: &Board, key: &str, f: impl FnOnce() -> (T, Vec<(String, u64)>)) -> (Arc<T>, Arc<Vec<(String, u64)>>) {
        let mk = || {
            let (v, c) = f();
            (Arc::new(v) as Val, Arc::new(c))
        };
        let slot: Slot = {
            let mut m = self.map.lock().unwrap();
            m.entry((*b.hash(), TypeId::of::<T>(), key.to_string())).or_default().clone()
        };
        let v = if rayon::current_thread_index().is_some() {
            // on a rayon worker: never block on another thread's build. A blocked worker cannot run the builder's
            // parallel loops, and a worker that waits inside a parallel loop steals unrelated tasks, which can be a
            // task that asks for this very slot (re-entrant init: deadlock) or another job's long task (measured:
            // a 5 s job took 266 s). Build a copy instead when the slot is empty; IR builds are pure, so the copy
            // equals whatever another thread stores first.
            match slot.get() {
                Some(v) => v.clone(),
                None => {
                    let mine = mk();
                    let _ = slot.set(mine.clone());
                    slot.get().cloned().unwrap_or(mine)
                }
            }
        } else {
            slot.get_or_init(mk).clone()
        };
        (v.0.downcast::<T>().expect("IrCache: type id collision"), v.1)
    }

    /// A pure sub-computation shared across boards (e.g. the refill of one zone layer, whose inputs repeat between
    /// nearly identical boards): `f()` under (T, `key`); `key` must determine the result. Never blocks: two
    /// threads may both compute it (equal results), the first stored wins. Dropped by `clear`.
    pub fn memo<T: Send + Sync + 'static>(&self, key: &str, f: impl FnOnce() -> T) -> Arc<T> {
        let k = (TypeId::of::<T>(), key.to_string());
        if let Some(v) = self.memo.lock().unwrap().get(&k).cloned() {
            return v.downcast::<T>().expect("IrCache: type id collision");
        }
        let v: Arc<dyn Any + Send + Sync> = Arc::new(f());
        let v = self.memo.lock().unwrap().entry(k).or_insert(v).clone();
        v.downcast::<T>().expect("IrCache: type id collision")
    }

    pub fn len(&self) -> usize {
        self.map.lock().unwrap().len()
    }

    pub fn is_empty(&self) -> bool {
        self.len() == 0
    }

    /// Drop every entry (the arena does this between boards to bound memory).
    pub fn clear(&self) {
        self.map.lock().unwrap().clear();
        self.memo.lock().unwrap().clear();
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::zoo::Budget;

    struct Inner;
    impl Ir for Inner {
        type Params = ();
        fn build(_: &Board, _: &Ctx, _: &()) -> Inner {
            Inner
        }
    }
    struct Outer;
    impl Ir for Outer {
        type Params = ();
        fn build(b: &Board, ctx: &Ctx, _: &()) -> Outer {
            ctx.ir::<Inner>(b, &());
            Outer
        }
    }

    /// A run that gets a cached IR pays what a run that built it paid, nested requests included (regression:
    /// the IR an IR asked for was charged only to the run that built the outer one, so a job's budget depended
    /// on which jobs had used the shared cache before it).
    #[test]
    fn nested_charges_replayed_on_cache_hits() {
        let b = Board::new(crate::zoo::fixtures::two_nets());
        let cache = Arc::new(IrCache::new());
        let run = |n: u64| {
            let ctx = Ctx { budget: Budget::new(n, None), ir: cache.clone(), ..Ctx::plain(0) };
            ctx.ir::<Outer>(&b, &());
            let after_outer = ctx.budget.used();
            ctx.ir::<Inner>(&b, &());
            (after_outer, ctx.budget.used())
        };
        let first = run(1_000_000);
        assert_eq!(first, (2 * crate::zoo::cost_units(&b), 2 * crate::zoo::cost_units(&b)), "outer + inner, inner once");
        assert_eq!(run(1_000_000), first, "cached: the same charges");
        // and the score (its refill is a nested IR)
        let sc = |cache: &Arc<IrCache>| {
            let ctx = Ctx { budget: Budget::new(1_000_000, None), ir: cache.clone(), ..Ctx::plain(0) };
            crate::zoo::score::fast(&b, &ctx);
            ctx.budget.used()
        };
        let fresh = sc(&Arc::new(IrCache::new()));
        assert_eq!(sc(&cache), fresh);
        assert_eq!(sc(&cache), fresh, "score cached by another run");
    }
}
