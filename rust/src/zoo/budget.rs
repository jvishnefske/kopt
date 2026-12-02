//! Work-unit budget with a wall-clock safety deadline.
//!
//! A *work unit* is whatever the algorithm counts as one step of search: one A* node expansion (pop), one
//! iteration of an inner loop, one candidate evaluated. Algorithms call [`Budget::spend`] as they go and stop when
//! it returns `false`. Ranked runs are bounded by work units, so the same seed and the same budget give the same
//! output however loaded the machine is; the wall deadline is only a safety net (hitting it is recorded by the
//! arena, and a run that hits it is not reproducible).
//!
//! Budgets nest: [`Budget::sub`] gives a child whose spending is also charged to the parent, and the child is
//! exhausted when either is. A pipeline hands each stage a child.

use std::sync::atomic::{AtomicBool, AtomicU64, Ordering};
use std::sync::Arc;
use std::time::{Duration, Instant};

#[derive(Debug)]
pub struct Budget {
    limit: u64,
    used: AtomicU64,
    deadline: Option<Instant>,
    cancelled: AtomicBool,
    parent: Option<Arc<Budget>>,
    /// keys already charged by `charge_once` (kept on the root budget of a run)
    once: std::sync::Mutex<std::collections::BTreeSet<String>>,
    /// `detached`: the budget whose cancel this one obeys (no charging, no shared `charge_once` record)
    watch: Option<Arc<Budget>>,
    /// `recorder`: the first-time `charge_once` charges (key, units) in order (kept on the root budget)
    trace: Option<std::sync::Mutex<Vec<(String, u64)>>>,
}

impl Budget {
    /// `units` work units; `wall`: optional safety deadline from now.
    pub fn new(units: u64, wall: Option<Duration>) -> Arc<Budget> {
        Arc::new(Budget { limit: units, used: AtomicU64::new(0), deadline: wall.map(|w| Instant::now() + w), cancelled: AtomicBool::new(false), parent: None, once: Default::default(), watch: None, trace: None })
    }

    /// A root budget of `units` for work run on the side (a portfolio member, a trial): its own `charge_once`
    /// record (it pays its IR builds and scores as a standalone run would, whatever a shared cache holds) and its
    /// spending is *not* charged here (charge `used()` back yourself, in a fixed order, for determinism), but it
    /// inherits this budget's wall deadline and stops when this budget (or a parent) is cancelled.
    pub fn detached(self: &Arc<Self>, units: u64) -> Arc<Budget> {
        Arc::new(Budget { limit: units, used: AtomicU64::new(0), deadline: self.deadline_all(), cancelled: AtomicBool::new(false), parent: None, once: Default::default(), watch: Some(self.clone()), trace: None })
    }

    /// An unlimited root budget that records its first-time `charge_once` charges (`charges`): the context of a
    /// cached build (`IrCache::get_ctx`), whose nested IR / score requests are replayed onto every run that gets
    /// the cached value, so that a run pays the same whether it built the value or another run did.
    pub fn recorder() -> Arc<Budget> {
        Arc::new(Budget { limit: u64::MAX, used: AtomicU64::new(0), deadline: None, cancelled: AtomicBool::new(false), parent: None, once: Default::default(), watch: None, trace: Some(Default::default()) })
    }

    /// The charges a `recorder` saw (empty for other budgets).
    pub fn charges(&self) -> Vec<(String, u64)> {
        self.trace.as_ref().and_then(|t| t.lock().ok().map(|v| v.clone())).unwrap_or_default()
    }

    /// The earliest deadline of this budget and its parents.
    fn deadline_all(&self) -> Option<Instant> {
        let up = self.parent.as_ref().and_then(|p| p.deadline_all());
        match (self.deadline, up) {
            (Some(a), Some(b)) => Some(a.min(b)),
            (a, b) => a.or(b),
        }
    }

    /// No limit (CLI defaults, tests that do not care).
    pub fn unlimited() -> Arc<Budget> {
        Budget::new(u64::MAX, None)
    }

    /// Charge `n` units. Returns `true` while the caller may go on: nothing exhausted (this budget or a parent),
    /// not cancelled, deadline not passed. The units are charged even when it returns `false`, so the overrun of
    /// an algorithm is at most the size of its last charge: charge in small chunks (<= 1 % of a typical budget).
    pub fn spend(&self, n: u64) -> bool {
        let u = self.used.fetch_add(n, Ordering::Relaxed).saturating_add(n);
        let mine = u <= self.limit;
        let up = match &self.parent {
            Some(p) => p.spend(n),
            None => true,
        };
        mine && up && !self.cancelled() && !self.past_deadline()
    }

    /// Nothing left (or cancelled, or past the deadline). Does not charge.
    pub fn exhausted(&self) -> bool {
        self.used() >= self.limit || self.cancelled() || self.past_deadline() || self.parent.as_ref().map(|p| p.exhausted()).unwrap_or(false)
    }

    pub fn used(&self) -> u64 {
        self.used.load(Ordering::Relaxed)
    }

    /// Units used by the root of this budget's `sub` chain (the job, or a detached member): cumulative over every
    /// step and both branches of a fork, unlike `used` of a step's own sub-budget.
    pub fn root_used(&self) -> u64 {
        let mut root = self;
        while let Some(p) = &root.parent {
            root = p;
        }
        root.used()
    }

    pub fn limit(&self) -> u64 {
        self.limit
    }

    /// Units left here and in every parent.
    pub fn remaining(&self) -> u64 {
        let mine = self.limit.saturating_sub(self.used());
        match &self.parent {
            Some(p) => mine.min(p.remaining()),
            None => mine,
        }
    }

    /// A child budget of at most `units` (and at most what is left); spending on it is charged here too.
    pub fn sub(self: &Arc<Self>, units: u64) -> Arc<Budget> {
        Arc::new(Budget { limit: units.min(self.remaining()), used: AtomicU64::new(0), deadline: self.deadline, cancelled: AtomicBool::new(false), parent: Some(self.clone()), once: Default::default(), watch: None, trace: None })
    }

    /// Charge `n` units for work identified by `key` the first time any holder of this run's budget (this one, its
    /// parents and children share the root's record) asks for it: `score::fast` of a board, an IR build. Charged
    /// whether or not a shared cache already had the result, so the spending of a run depends on that run alone.
    /// Returns `spend`'s answer (true when charged before).
    pub fn charge_once(&self, key: &str, n: u64) -> bool {
        let mut root = self;
        while let Some(p) = &root.parent {
            root = p;
        }
        let first = root.once.lock().map(|mut s| s.insert(key.to_string())).unwrap_or(false);
        if first {
            if let Some(t) = &root.trace {
                if let Ok(mut t) = t.lock() {
                    t.push((key.to_string(), n));
                }
            }
            // never more than what is left: a large charge must not overrun the budget (the arena checks 5 %)
            let r = self.remaining();
            if n > r {
                self.spend(r);
                false
            } else {
                self.spend(n)
            }
        } else {
            !self.exhausted()
        }
    }

    /// Stop every holder of this budget (and of its children) at their next `spend`. Used by the arena's timeout.
    pub fn cancel(&self) {
        self.cancelled.store(true, Ordering::Relaxed);
    }

    pub fn cancelled(&self) -> bool {
        self.cancelled.load(Ordering::Relaxed) || self.parent.as_ref().map(|p| p.cancelled()).unwrap_or(false) || self.watch.as_ref().map(|w| w.cancelled()).unwrap_or(false)
    }

    pub fn past_deadline(&self) -> bool {
        self.deadline.map(|d| Instant::now() >= d).unwrap_or(false)
    }

    /// The wall deadline of this budget (the earliest of it and its parents; `None`: none).
    pub fn deadline(&self) -> Option<Instant> {
        self.deadline_all()
    }

    /// Seconds to the wall deadline (`None`: no deadline).
    pub fn wall_left(&self) -> Option<f64> {
        self.deadline.map(|d| d.saturating_duration_since(Instant::now()).as_secs_f64())
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn spend_sub_and_cancel() {
        let b = Budget::new(100, None);
        assert!(b.spend(60));
        let c = b.sub(1000);
        assert_eq!(c.limit(), 40);
        assert!(c.spend(30));
        assert_eq!(b.used(), 90);
        assert!(!c.spend(20), "child over its 40");
        assert!(b.exhausted());
        let d = Budget::new(10, None);
        let e = d.sub(5);
        d.cancel();
        assert!(e.cancelled() && !e.spend(1));
        let r = Budget::new(100, None);
        let c = r.sub(50);
        assert!(c.charge_once("k", 10));
        assert!(r.charge_once("k", 10));
        assert_eq!((r.used(), c.used()), (10, 10), "a key is charged once per run, child or root");
    }

    #[test]
    fn detached_budget() {
        let r = Budget::new(100, Some(Duration::from_secs(3600)));
        assert!(r.charge_once("ir", 10));
        let c = r.sub(50);
        let d = c.detached(1000);
        assert_eq!(d.limit(), 1000);
        assert!(d.charge_once("ir", 10), "own charge_once record");
        assert_eq!((d.used(), r.used()), (10, 10), "not charged to the parent");
        assert!(d.spend(500) && r.used() == 10);
        assert!(d.wall_left().is_some(), "inherits the deadline");
        r.cancel();
        assert!(d.cancelled() && !d.spend(1), "obeys the parent's cancel");
    }
}
