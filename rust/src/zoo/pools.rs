//! Thread budgets of zoo jobs. The budget of a process is the global rayon pool (`RAYON_NUM_THREADS` or
//! `--threads`); a corpus battle with `par` concurrent jobs gives each job `budget / par` threads (at least 1), and
//! no code path builds a pool larger than its caller's budget:
//! - `par == 1`: the job uses the global pool itself (no second pool);
//! - `par > 1`: every job slot gets its own pool (`build`), registered on the slot thread with `with_job_pool`;
//!   the guard runs the stage in it (`job_pool`), the arena scores in it (`in_job_pool`);
//! - portfolio members split their caller's budget (`member_threads`).
//!
//! Results never depend on the thread count (contract), so none of this changes an output.

use std::cell::RefCell;
use std::sync::atomic::{AtomicBool, AtomicUsize, Ordering};
use std::sync::Arc;

thread_local! {
    static JOB_POOL: RefCell<Option<Arc<rayon::ThreadPool>>> = const { RefCell::new(None) };
}

/// A pool of `n` threads (at least 1); None if the OS refuses the threads.
pub fn build(n: usize) -> Option<Arc<rayon::ThreadPool>> {
    rayon::ThreadPoolBuilder::new().num_threads(n.max(1)).build().ok().map(Arc::new)
}

/// Run `f` on this thread with `pool` as its job pool (None: the global pool); the previous one is restored after.
pub fn with_job_pool<R>(pool: Option<Arc<rayon::ThreadPool>>, f: impl FnOnce() -> R) -> R {
    let old = JOB_POOL.with(|p| std::mem::replace(&mut *p.borrow_mut(), pool));
    struct Restore(Option<Arc<rayon::ThreadPool>>);
    impl Drop for Restore {
        fn drop(&mut self) {
            let o = self.0.take();
            JOB_POOL.with(|p| *p.borrow_mut() = o);
        }
    }
    let _r = Restore(old);
    f()
}

/// This thread's job pool (set by `with_job_pool`).
pub fn job_pool() -> Option<Arc<rayon::ThreadPool>> {
    JOB_POOL.with(|p| p.borrow().clone())
}

/// `f` in this thread's job pool, else here (the global pool, or the rayon pool this thread is a worker of).
pub fn in_job_pool<R: Send>(f: impl FnOnce() -> R + Send) -> R {
    match job_pool() {
        Some(p) if rayon::current_thread_index().is_none() => p.install(f),
        _ => f(),
    }
}

/// Threads of each of `k` members that run at once on the caller's budget (`rayon::current_num_threads`).
pub fn member_threads(k: usize) -> usize {
    (rayon::current_num_threads() / k.max(1)).max(1)
}

/// Threads of this process (Linux `/proc/self/status`; None elsewhere).
pub fn process_threads() -> Option<usize> {
    let s = std::fs::read_to_string("/proc/self/status").ok()?;
    s.lines().find_map(|l| l.strip_prefix("Threads:")).and_then(|v| v.trim().parse().ok())
}

/// Samples the process's thread count every `period` on its own thread (not counted) and keeps a maximum per job
/// slot since that slot's last `reset`. With concurrent slots the count is the process's, not one job's.
pub struct ThreadWatch {
    max: Arc<Vec<AtomicUsize>>,
    stop: Arc<AtomicBool>,
    h: Option<std::thread::JoinHandle<()>>,
}

impl ThreadWatch {
    pub fn start(slots: usize, period: std::time::Duration) -> ThreadWatch {
        let max: Arc<Vec<AtomicUsize>> = Arc::new((0..slots.max(1)).map(|_| AtomicUsize::new(0)).collect());
        let stop = Arc::new(AtomicBool::new(false));
        let (m, s) = (max.clone(), stop.clone());
        let h = process_threads().and_then(|_| {
            std::thread::Builder::new()
                .name("zoo-threadwatch".into())
                .spawn(move || {
                    while !s.load(Ordering::Relaxed) {
                        if let Some(n) = process_threads() {
                            // the watcher itself is not counted
                            let n = n.saturating_sub(1);
                            for x in m.iter() {
                                x.fetch_max(n, Ordering::Relaxed);
                            }
                        }
                        std::thread::sleep(period);
                    }
                })
                .ok()
        });
        ThreadWatch { max, stop, h }
    }

    /// Start a slot's window: the current count.
    pub fn reset(&self, slot: usize) {
        let n = process_threads().map(|n| n.saturating_sub(self.h.is_some() as usize)).unwrap_or(0);
        self.max[slot].store(n, Ordering::Relaxed);
    }

    /// Maximum since the slot's last `reset` (None without a watcher).
    pub fn max(&self, slot: usize) -> Option<usize> {
        self.h.as_ref().map(|_| {
            let n = process_threads().map(|n| n.saturating_sub(1)).unwrap_or(0);
            self.max[slot].fetch_max(n, Ordering::Relaxed).max(n)
        })
    }
}

impl Drop for ThreadWatch {
    fn drop(&mut self) {
        self.stop.store(true, Ordering::Relaxed);
        if let Some(h) = self.h.take() {
            let _ = h.join();
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::zoo::{fixtures, guard, Board, Budget, Ctx, Kind, Stage};
    use std::sync::Mutex;

    /// Records the thread budget it ran with.
    struct Probe(Mutex<Vec<usize>>);
    impl Stage for Probe {
        fn name(&self) -> &str {
            "probe"
        }
        fn kind(&self) -> Kind {
            Kind::Route
        }
        fn run(&self, b: &Board, _ctx: &Ctx) -> anyhow::Result<Board> {
            self.0.lock().unwrap().push(rayon::current_num_threads());
            Ok(b.clone())
        }
    }

    fn guarded_threads() -> usize {
        let p = Arc::new(Probe(Mutex::new(vec![])));
        let b = Board::new(fixtures::crossing());
        let ctx = Ctx::new(crate::config::Config::default(), 1, Budget::new(1_000, None));
        guard::run_guarded(p.clone(), &b, &ctx, None, guard::NeverWorse::Off);
        let v = p.0.lock().unwrap().clone();
        v[0]
    }

    #[test]
    fn the_guard_runs_the_stage_in_the_callers_budget() {
        // job pool (the arena's slots), called from its slot thread
        assert_eq!(with_job_pool(build(3), guarded_threads), 3);
        // a worker of some pool (no job pool): a pool of that size
        assert_eq!(build(5).unwrap().install(guarded_threads), 5);
        // neither: the global pool
        assert_eq!(guarded_threads(), rayon::current_num_threads());
    }

    #[test]
    fn portfolio_members_split_the_callers_budget() {
        let b = Board::new(fixtures::crossing());
        for (caller, k, per) in [(8, 4, 2), (2, 4, 1), (3, 2, 1), (1, 3, 1)] {
            let p = Arc::new(Probe(Mutex::new(vec![])));
            let jobs: Vec<(Arc<dyn Stage>, Board, u64, u64)> = (0..k).map(|i| (p.clone() as Arc<dyn Stage>, b.clone(), 1_000, i)).collect();
            build(caller).unwrap().install(|| {
                let ctx = Ctx::new(crate::config::Config::default(), 1, Budget::new(1_000_000, None));
                crate::zoo::algos::portfolio::run_parallel(&jobs, &ctx);
            });
            assert_eq!(*p.0.lock().unwrap(), vec![per; k as usize], "caller {caller} k {k}");
        }
    }

    #[test]
    fn member_threads_split_the_caller_budget() {
        let p = build(6).unwrap();
        p.install(|| {
            assert_eq!(member_threads(1), 6);
            assert_eq!(member_threads(4), 1);
            assert_eq!(member_threads(3), 2);
            assert_eq!(member_threads(10), 1);
        });
    }

    #[test]
    fn job_pool_is_scoped_to_the_thread_and_restored() {
        assert!(job_pool().is_none());
        let p = build(3).unwrap();
        with_job_pool(Some(p), || {
            assert_eq!(job_pool().unwrap().current_num_threads(), 3);
            assert_eq!(in_job_pool(rayon::current_num_threads), 3);
            std::thread::spawn(|| assert!(job_pool().is_none())).join().unwrap();
        });
        assert!(job_pool().is_none());
    }

    #[test]
    fn thread_watch_sees_a_burst() {
        if process_threads().is_none() {
            return;
        }
        let w = ThreadWatch::start(1, std::time::Duration::from_millis(2));
        w.reset(0);
        let base = w.max(0).unwrap();
        let p = build(8).unwrap();
        p.install(|| std::thread::sleep(std::time::Duration::from_millis(50)));
        // other tests start and end threads meanwhile: only the burst itself is certain
        assert!(w.max(0).unwrap() >= 8 + 1, "{base} {:?}", w.max(0));
        drop(p);
    }
}
