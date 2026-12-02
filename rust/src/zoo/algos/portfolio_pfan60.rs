//! `portfolio-merge-esc4-pfan-tail60`: `portfolio-merge-esc4-pfan-tail` with its tail member started as soon as a
//! lower bound of its allowance is known, beside the head members still running (Round 2 ticket T4 `wall-trim`,
//! `archive/zoo-round2/TICKETS.md`; A/B in `archive/zoo-round2/ab/wall-trim.md`). Aimed at the owner's one-minute
//! target, as a separate entry: pfan-tail itself is unchanged.
//!
//! **Why.** pfan-tail runs pfan-before *after* all four esc4 members, alone, on what they left of their allowances,
//! so on every board where the tail runs its wall is added serially (Round 2 records: 22-38 s on coldfire@half,
//! glasgow@half, olimex@half, rex-live). Gating the tail off on large or slow jobs (the ticket's units gate) loses its
//! completion exactly where it gains (−0.7 pts on the acceptance set, A/B note).
//!
//! **What.** (1) The head = esc4's four members, run exactly as in pfan-tail (own root budgets of
//! `MEMBER_SHARE / 4 * MEMBER_SLACK`, salts 0..3, own IR caches, charged back in member order): their boards are
//! pfan-tail's bit for bit. (2) pfan-tail's tail allowance is `t = allow - head_used` (`allow` = the head's summed
//! allowances; the non-member cap never binds first, `MEMBER_SLACK * MEMBER_SHARE < MEMBER_SHARE`). A head member
//! never spends more than its allowance, so once the members of the fixed set `wait` are done,
//! `t_lb = sum over wait of (allowance - used)` is a lower bound of `t` whatever the others still spend. The tail
//! (pfan-before, salt 4) starts then, on its own root budget of `t_lb`, while the other members finish. (3) Kept as a
//! merge member iff it ran (t_lb > 0) and used <= the final `t` (always, by the bound; checked), then charged after
//! the head. Everything depends only on (board, seed, budget): `wait` is fixed by index, never by which member
//! finishes first, and the used units are deterministic. (4) Per-net merge, finishing pass + `prune-stubs2`,
//! self-check: as pfan-tail.
//!
//! `wait` = esc4's two topo-rubberband members: on the Round 2 records they end long before the tile-solve ones, and
//! the tile-solve members spend (nearly) their whole allowance, so `t_lb` is close to `t` (rex-live 37.5 vs 37.9 M).
//! Where the topo members spend theirs too (large boards), `t_lb` = 0 and, as in pfan-tail, the tail mostly would not
//! have run either. Measured and dropped (A/B note): a speculative tail on a fixed `0.16` of the budget from the
//! start, kept iff it fit the final slack (−0.29 pts completion: its budget was below `t` where the tail gains).
//!
//! The helpers `rank_order`, `problems` and the finishing pass are private in `portfolio.rs` /
//! `portfolio_pfan.rs`; the few lines are repeated here (no core change).

use std::collections::BTreeSet;
use std::panic::{catch_unwind, AssertUnwindSafe};
use std::sync::{Arc, OnceLock};

use crate::zoo::algos::portfolio::{merge, resolve, spawn_member, template_pipeline, warm_scores, Member, MEMBER_SHARE, MERGE_ESC4, TX_SHARE};
use crate::zoo::algos::portfolio_pfan::FINISH_P2;
use crate::zoo::registry::Registry;
use crate::zoo::score::{self, Score};
use crate::zoo::{cost_units, derive, guard, mix_seed, Board, Budget, Ctx, Kind, Stage};

/// `portfolio::MEMBER_SLACK` (private there): the part of its units a member's own budget gets.
const MEMBER_SLACK: f64 = 0.95;

/// Head members whose end gives the tail its allowance bound: esc4's topo-rubberband members (module doc).
pub const WAIT_ESC4: [usize; 2] = [2, 3];

/// Head members in parallel, the last member beside them once the `wait` members are done (module doc).
pub struct SpecTail {
    pub name: String,
    /// head members then the tail member
    pub specs: Vec<String>,
    /// finishing pass template (`--wrap` syntax, router = noop)
    pub finish: String,
    /// head members (indices) the tail waits for
    pub wait: Vec<usize>,
    cell: OnceLock<Result<Vec<Arc<dyn Stage>>, String>>,
}

impl SpecTail {
    pub fn new(name: &str, specs: &[&str], finish: &str, wait: &[usize]) -> SpecTail {
        SpecTail { name: name.into(), specs: specs.iter().map(|s| s.to_string()).collect(), finish: finish.into(), wait: wait.to_vec(), cell: OnceLock::new() }
    }

    fn members(&self) -> anyhow::Result<Vec<Arc<dyn Stage>>> {
        self.cell
            .get_or_init(|| self.specs.iter().map(|s| resolve(s)).collect::<anyhow::Result<Vec<_>>>().map_err(|e| format!("{e:#}")))
            .clone()
            .map_err(|e| anyhow::anyhow!(e))
    }
}

/// Index order of `scores`, best first (ties: lower index) — as `portfolio::rank_order`.
fn rank_order(scores: &[Arc<Score>]) -> Vec<usize> {
    let mut idx: Vec<usize> = (0..scores.len()).collect();
    idx.sort_by(|&a, &b| scores[a].cmp(&scores[b]).then(a.cmp(&b)));
    idx
}

/// Guard problems of `out` against `input` — as `portfolio::problems`.
fn problems(input: &Board, out: &Board, ctx: &Ctx) -> BTreeSet<String> {
    let (_, ev) = guard::legality(input, out, &ctx.rules(out));
    let mut p: BTreeSet<String> = ev.iter().filter_map(|e| if let guard::Event::Illegal { net, .. } = e { Some(format!("illegal {net}")) } else { None }).collect();
    p.extend(guard::worse_nets(input, out, ctx).into_iter().map(|n| format!("worse {n}")));
    p
}

fn finish(tmpl: &str, b: &Board, ctx: &Ctx) -> Board {
    let p = (|| -> anyhow::Result<Arc<dyn Stage>> { template_pipeline("finish", tmpl, resolve("noop")?) })();
    match p {
        Ok(p) => p.run(b, ctx).unwrap_or_else(|_| b.clone()),
        Err(_) => b.clone(),
    }
}

/// One member on its own root budget `bud` — `portfolio::run_parallel`'s member exactly (own IR cache, salted seed,
/// a panic or an error returns the input).
fn member(s: &Arc<dyn Stage>, b: &Board, bud: &Arc<Budget>, salt: u64, ctx: &Ctx) -> (Board, u64) {
    let c = Ctx { budget: bud.clone(), seed: mix_seed(ctx.seed, salt), ir: Arc::new(crate::zoo::IrCache::new()), ..ctx.clone() };
    let out = match catch_unwind(AssertUnwindSafe(|| s.run(b, &c))) {
        Ok(Ok(o)) => o,
        _ => b.clone(),
    };
    (out, bud.used())
}

impl Stage for SpecTail {
    fn name(&self) -> &str {
        &self.name
    }
    fn kind(&self) -> Kind {
        Kind::Route
    }
    fn run(&self, b: &Board, ctx: &Ctx) -> anyhow::Result<Board> {
        let ms = self.members()?;
        if derive::scored_nets(b.model()).is_empty() || ms.len() < 2 {
            return Ok(b.clone());
        }
        let total = ctx.budget.remaining();
        let last = ms.len() - 1;
        // pfan-tail's head budgets and tail allowance, the same expressions
        let each = ((total as f64 * MEMBER_SHARE) / last as f64) as u64;
        let own = (each as f64 * MEMBER_SLACK) as u64;
        let allow = last as u64 * own;
        let keep = total - (total as f64 * MEMBER_SHARE) as u64;
        let wait: BTreeSet<usize> = self.wait.iter().copied().filter(|&i| i < last).collect();
        // each member's inner rayon loops run on its own pool: the caller's budget split over all members, head
        // and tail (as `run_parallel`, `pools::member_threads`, at least 1 thread each)
        let per = crate::zoo::pools::member_threads(ms.len());
        // OS threads, not rayon tasks (as `run_parallel`: a worker waiting inside a member's loop may stack another
        // member's long task); detached `portfolio::Member`s, abandoned past the deadline as in `run_parallel`
        let spawn = |i: usize, units: u64| -> Member<(Board, u64)> {
            let bud = ctx.budget.detached(units);
            let (s, b2, c2, bud2) = (ms[i].clone(), b.clone(), ctx.clone(), bud.clone());
            spawn_member(bud, per, move || member(&s, &b2, &bud2, i as u64, &c2))
        };
        let joined = |m: &Member<(Board, u64)>| -> (Board, u64) {
            m.join().unwrap_or_else(|| {
                if m.abandoned() {
                    ctx.event(&self.name, "abandoned", serde_json::json!({"used": m.used()}));
                }
                (b.clone(), m.used())
            })
        };
        let (head, tail) = {
            let mut hs: Vec<Option<Member<(Board, u64)>>> = (0..last).map(|i| Some(spawn(i, own))).collect();
            let mut head: Vec<Option<(Board, u64)>> = vec![None; last];
            for &i in &wait {
                head[i] = hs[i].take().map(|h| joined(&h));
            }
            // a lower bound of pfan-tail's allowance: the other members spend at most `own` each
            let t_lb: u64 = wait.iter().map(|&i| own.saturating_sub(head[i].as_ref().map(|x| x.1).unwrap_or(own))).sum();
            let th = (t_lb > 0).then(|| spawn(last, t_lb));
            for i in 0..last {
                if let Some(h) = hs[i].take() {
                    head[i] = Some(joined(&h));
                }
            }
            let head: Vec<(Board, u64)> = head.into_iter().map(|x| x.unwrap_or_else(|| (b.clone(), 0))).collect();
            let tail = th.map(|h| (h.join(), t_lb));
            (head, tail)
        };
        // charge the head in member order (as `run_parallel`), then pfan-tail's own allowance for the tail
        let mut head_used = 0u64;
        let mut outs = vec![];
        for (o, u) in head {
            ctx.budget.spend(u);
            head_used += u;
            outs.push(o);
        }
        let t = allow.saturating_sub(head_used).min(ctx.budget.remaining().saturating_sub(keep));
        let mut units = vec![each; last];
        let (mut kept, mut tu) = (false, 0);
        if let Some((res, t_lb)) = tail {
            tu = t_lb;
            if let Some((ob, used)) = res {
                if t > 0 && used <= t {
                    ctx.budget.spend(used);
                    outs.push(ob);
                    units.push(t_lb);
                    kept = true;
                }
            }
        }
        ctx.event(&self.name, "tail", serde_json::json!({"units": tu, "slack": t, "kept": kept}));
        warm_scores(&outs, ctx);
        let scores: Vec<Arc<Score>> = outs.iter().map(|o| score::fast(o, ctx)).collect();
        ctx.event(&self.name, "members", serde_json::json!({"unrouted": scores.iter().map(|s| s.unrouted).collect::<Vec<_>>(), "units": units}));
        let tx = (total as f64 * TX_SHARE) as u64;
        let (merged, st) = merge(b, &outs, ctx, tx);
        ctx.event(&self.name, "merge", serde_json::to_value(&st).unwrap_or_default());
        let fin = finish(&self.finish, &merged, ctx);
        let best = outs[rank_order(&scores)[0]].clone();
        ctx.budget.spend((2 * cost_units(&fin)).min(ctx.budget.remaining()));
        let new: Vec<String> = if fin.hash() != best.hash() {
            let pb = problems(b, &best, ctx);
            problems(b, &fin, ctx).into_iter().filter(|x| !pb.contains(x)).collect()
        } else {
            vec![]
        };
        if !new.is_empty() {
            ctx.event(&self.name, "fallback", serde_json::json!({"new_problems": new}));
            return Ok(best);
        }
        Ok(fin)
    }
}

/// esc4's members then pfan-before.
fn esc4_pfan() -> Vec<&'static str> {
    let mut v: Vec<&'static str> = MERGE_ESC4.to_vec();
    v.push("pfan-before");
    v
}

pub fn register(r: &mut Registry) {
    r.algo(
        SpecTail::new("portfolio-merge-esc4-pfan-tail60", &esc4_pfan(), FINISH_P2, &WAIT_ESC4),
        "pfan-tail with pfan-before started once esc4's topo members are done, on the slack they left (a lower bound of pfan-tail's), beside the tile-solve members (wall: no serial tail)",
    );
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::zoo::algos::portfolio_pfan::WeightedMerge;
    use crate::zoo::fixtures;

    fn ctx(seed: u64, units: u64) -> Ctx {
        Ctx::new(crate::config::Config::default(), seed, Budget::new(units, None))
    }

    #[test]
    fn registered_members_resolve() {
        for s in esc4_pfan() {
            assert!(resolve(s).is_ok(), "{s}");
        }
    }

    #[test]
    fn a_tail_that_is_not_run_does_not_matter() {
        // the tail never runs, so which member it is cannot change the board or the spending
        // no member to wait for: no allowance bound, the tail never runs
        let a = SpecTail::new("s", &["greedy-lee", "greedy-lee+w", "greedy-lee"], FINISH_P2, &[]);
        let z = SpecTail::new("s", &["greedy-lee", "greedy-lee+w", "noop"], FINISH_P2, &[]);
        for (name, m) in fixtures::all() {
            let b = Board::new(m);
            let (c1, c2) = (ctx(11, 5_000_000), ctx(11, 5_000_000));
            assert_eq!(a.run(&b, &c1).unwrap().hex(), z.run(&b, &c2).unwrap().hex(), "{name}");
            assert_eq!(c1.budget.used(), c2.budget.used(), "{name}");
            assert!(c1.budget.used() as f64 <= 5_000_000.0 * 1.05, "{name}");
        }
    }

    #[test]
    fn a_kept_tail_that_needs_less_than_its_budget_is_pfan_tails_tail() {
        // noop heads leave all their allowance (t_lb = t); greedy-lee on a small fixture finishes well inside it:
        // same board and same spending as pfan-tail (WeightedMerge, tail mode)
        let specs = ["noop", "noop", "greedy-lee"];
        let st = SpecTail::new("s", &specs, FINISH_P2, &[0, 1]);
        let wm = WeightedMerge::new("w", &[(specs[0], 1), (specs[1], 1), (specs[2], 1)], FINISH_P2).tail();
        for (name, m) in fixtures::all() {
            let b = Board::new(m);
            let (c1, c2) = (ctx(7, 50_000_000), ctx(7, 50_000_000));
            assert_eq!(st.run(&b, &c1).unwrap().hex(), wm.run(&b, &c2).unwrap().hex(), "{name}");
            assert_eq!(c1.budget.used(), c2.budget.used(), "{name}");
        }
    }

    #[test]
    fn a_kept_tail_routes_at_least_as_well_and_stays_in_budget() {
        let b = Board::new(fixtures::crossing());
        let st = SpecTail::new("s", &["noop", "noop", "greedy-lee"], FINISH_P2, &[1]);
        let c = ctx(5, 20_000_000);
        let out = st.run(&b, &c).unwrap();
        let p = Ctx::plain(5);
        // a noop head member leaves all its allowance: greedy-lee gets it, and its board is kept and merged
        assert!(score::fast(&out, &p).unrouted < score::fast(&b, &p).unrouted);
        assert!(problems(&b, &out, &p).is_empty());
        assert!(c.budget.used() as f64 <= 20_000_000.0 * 1.05);
    }

    #[test]
    fn deterministic_across_thread_counts_and_runs() {
        let b = Board::new(fixtures::crossing());
        let st = SpecTail::new("s", &["greedy-lee", "greedy-lee+w", "greedy-lee"], FINISH_P2, &[1]);
        let h = |t: usize| {
            let pool = rayon::ThreadPoolBuilder::new().num_threads(t).build().unwrap();
            pool.install(|| {
                let c = ctx(3, 10_000_000);
                (st.run(&b, &c).unwrap().hex(), c.budget.used())
            })
        };
        let a = h(1);
        assert_eq!(a, h(4));
        assert_eq!(a, h(2));
    }

    #[test]
    fn empty_and_solo() {
        let b = Board::new(fixtures::crossing());
        let solo = SpecTail::new("s", &["greedy-lee"], FINISH_P2, &[0]);
        assert_eq!(solo.run(&b, &Ctx::plain(1)).unwrap().hex(), b.hex());
    }
}
