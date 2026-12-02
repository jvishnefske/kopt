//! `portfolio-merge-esc4-pfan-tail`: the leading portfolio (`portfolio-merge-esc4`) with the pattern fan-out flow
//! `pfan-before` as a fifth member (Round 1 ticket T3, `archive/zoo-round1/TICKETS.md`; A/B in
//! `archive/zoo-round1/ab/portfolio-pfan-member.md`).
//!
//! **Why.** On the Round 1 train records the oracle of the pair (portfolio-merge-esc4, pfan-before) is +0.66
//! completion points over esc4 alone; pfan-before is the only top entry with dogbone / ring fan-out, which the esc4
//! members (tile-solve / topo-rubberband with and without escape-flow) lack on BGA / QFN-heavy boards.
//!
//! **What** (`WeightedMerge`, mode `Tail`): `portfolio::PortfolioMerge` over esc4's four members plus pfan-before,
//! with pfan-before *after* the others on their unspent budget. (1) The four esc4 members run in parallel exactly as
//! in esc4 (`portfolio::run_parallel`: OS threads, own root budgets of `MEMBER_SHARE / 4` of the run's budget, salts
//! 0..3, own IR caches, charged back in member order), so their boards are esc4's bit for bit. (2) pfan-before
//! (salt 4) then runs alone with what they left unspent of their allowances, capped so that the non-member share
//! (`1 - MEMBER_SHARE`: transactions and finishing) stays; when they spent it (every large board), it does not run
//! and is not a merge member. (3) The per-net merge of all members (`portfolio::merge`: ranked by the fast score —
//! unrouted first, i.e. completion first —, per-net transplants and transactions from better donors), then esc4's
//! finishing pass `?complete:1, ?zone-connect, tidy` with `prune-stubs2` around it (`FINISH_P2`; the merge leaves dangling stubs its
//! finishing pass did not prune: KiCad `track_dangling` on kicad-coldfire, TICKETS.md "Fast scorer vs KiCad"). As in
//! PortfolioMerge, a final self-check falls back to the best member when the merged board has guard problems
//! (illegal new copper, a net complete on the input lost) the best member does not have.
//!
//! Why not a 5th parallel member (mode `Parallel`, weights): measured, the budget is zero-sum and binds on every
//! board >= ~800 pads; at 1/5 or 1/3 of the member budget the esc4 members lose there what pfan-before brings on the
//! small boards (A/B note). The tail costs wall time instead (pfan-before runs after the others): median +23 s,
//! up to +275 s (rex-live), on the boards where it runs (load 25-57).
//!
//! The helpers `rank_order`, `problems` and the finishing pass are private in `portfolio.rs`; the few lines are
//! repeated here (no core change; making them `pub` there would remove the copies).

use std::collections::BTreeSet;
use std::sync::{Arc, OnceLock};

use crate::zoo::algos::portfolio::{merge, resolve, run_parallel, template_pipeline, warm_scores, MEMBER_SHARE, MERGE_ESC4, TX_SHARE};
use crate::zoo::registry::Registry;
use crate::zoo::score::{self, Score};
use crate::zoo::{cost_units, derive, guard, Board, Ctx, Kind, Stage};

/// `portfolio::MEMBER_SLACK` (private there): the part of its units a member's own budget gets.
const MEMBER_SLACK: f64 = 0.95;

/// esc4's finishing pass plus `prune-stubs2`. Since Round 3 T1 it is `portfolio::FINISH` (a prune before
/// `complete` as well as after): Round 2's `?complete:1,?zone-connect,tidy,prune-stubs2` starved the prune on the
/// boards where `complete` spends what is left (18 / 183 train jobs).
pub const FINISH_P2: &str = crate::zoo::algos::portfolio::FINISH;

/// How the members' budgets are set.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Mode {
    /// all members in parallel, member i with `MEMBER_SHARE * w_i / sum(w)` of the run's budget
    Parallel,
    /// the members but the last in parallel with exactly `PortfolioMerge`'s shares (`MEMBER_SHARE / k` each, weights
    /// ignored), then the last member alone with what they left unspent of their own allowances: on a board where
    /// the head members spend their budget the tail member does not run and the run is the head portfolio's (plus
    /// the finishing pass); where they stop early it runs on their slack
    Tail,
}

/// A per-net merge portfolio with weighted member budgets (module doc).
pub struct WeightedMerge {
    pub name: String,
    /// (member spec, weight)
    pub specs: Vec<(String, u64)>,
    /// finishing pass template (`--wrap` syntax, router = noop)
    pub finish: String,
    pub mode: Mode,
    cell: OnceLock<Result<Vec<Arc<dyn Stage>>, String>>,
}

impl WeightedMerge {
    pub fn new(name: &str, specs: &[(&str, u64)], finish: &str) -> WeightedMerge {
        WeightedMerge { name: name.into(), specs: specs.iter().map(|(s, w)| (s.to_string(), *w)).collect(), finish: finish.into(), mode: Mode::Parallel, cell: OnceLock::new() }
    }

    pub fn tail(mut self) -> WeightedMerge {
        self.mode = Mode::Tail;
        self
    }

    fn members(&self) -> anyhow::Result<Vec<Arc<dyn Stage>>> {
        self.cell
            .get_or_init(|| self.specs.iter().map(|(s, _)| resolve(s)).collect::<anyhow::Result<Vec<_>>>().map_err(|e| format!("{e:#}")))
            .clone()
            .map_err(|e| anyhow::anyhow!(e))
    }

    /// Units of each member out of `total` (integer arithmetic: no float rounding differences between machines).
    pub fn shares(&self, total: u64) -> Vec<u64> {
        let sum: u64 = self.specs.iter().map(|x| x.1).sum::<u64>().max(1);
        let pool = (total as f64 * MEMBER_SHARE) as u64;
        self.specs.iter().map(|(_, w)| ((pool as u128 * *w as u128) / sum as u128) as u64).collect()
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

impl Stage for WeightedMerge {
    fn name(&self) -> &str {
        &self.name
    }
    fn kind(&self) -> Kind {
        Kind::Route
    }
    fn run(&self, b: &Board, ctx: &Ctx) -> anyhow::Result<Board> {
        let ms = self.members()?;
        if derive::scored_nets(b.model()).is_empty() || ms.is_empty() {
            return Ok(b.clone());
        }
        let total = ctx.budget.remaining();
        let (outs, units) = match self.mode {
            Mode::Parallel => {
                let units = self.shares(total);
                let jobs: Vec<(Arc<dyn Stage>, Board, u64, u64)> = ms.iter().enumerate().map(|(i, s)| (s.clone(), b.clone(), units[i], i as u64)).collect();
                (run_parallel(&jobs, ctx), units)
            }
            Mode::Tail => {
                let last = ms.len() - 1;
                // the head: PortfolioMerge's own expression, so its members get bit-identical budgets
                let each = if last == 0 { 0 } else { ((total as f64 * MEMBER_SHARE) / last as f64) as u64 };
                let jobs: Vec<(Arc<dyn Stage>, Board, u64, u64)> = ms[..last].iter().enumerate().map(|(i, s)| (s.clone(), b.clone(), each, i as u64)).collect();
                let before = ctx.budget.used();
                let mut outs = run_parallel(&jobs, ctx);
                let head_used = ctx.budget.used() - before;
                // the tail: what the head members left of their own allowances (`run_parallel` gives each
                // `MEMBER_SLACK` of its units), never more than leaves the non-member share for transactions and
                // finishing; 0 (not run) when the head spent its budget, so then the run is the head portfolio's
                let allow = last as u64 * (each as f64 * MEMBER_SLACK) as u64;
                let keep = total - (total as f64 * MEMBER_SHARE) as u64;
                let t = allow.saturating_sub(head_used).min(ctx.budget.remaining().saturating_sub(keep));
                let mut units = vec![each; last];
                // not run: not a member of the merge either (an unchanged input as a 5th donor still moves the
                // merge's spending, and so the finishing pass's budget)
                if t > 0 {
                    outs.extend(run_parallel(&[(ms[last].clone(), b.clone(), t, last as u64)], ctx));
                    units.push(t);
                }
                (outs, units)
            }
        };
        if outs.is_empty() {
            return Ok(b.clone());
        }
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

/// esc4's members (weight 2 each) plus pfan-before with weight `w_pfan`.
fn esc4_plus(extra: &[(&'static str, u64)]) -> Vec<(&'static str, u64)> {
    let mut v: Vec<(&'static str, u64)> = MERGE_ESC4.iter().map(|s| (*s, 2)).collect();
    v.extend_from_slice(extra);
    v
}

pub fn register(r: &mut Registry) {
    // measured and not registered (archive/zoo-round1/ab/portfolio-pfan-member.md): pfan-before as a 5th parallel
    // member with 1/5 or 1/3 of the member budget (`WeightedMerge::new(.., &esc4_plus(&[("pfan-before", 2 | 4)]),
    // FINISH_P2)`): the esc4 members lose budget on every board where it binds
    r.algo(
        WeightedMerge::new("portfolio-merge-esc4-pfan-tail", &esc4_plus(&[("pfan-before", 1)]), FINISH_P2).tail(),
        "portfolio-merge-esc4's four members with their own budgets, then pfan-before on what they left unspent, per-net merge of all five, finishing pass + prune-stubs2",
    );
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::zoo::fixtures;

    #[test]
    fn shares_follow_weights_and_stay_in_the_member_pool() {
        let m = WeightedMerge::new("t", &[("noop", 2), ("noop", 2), ("noop", 1)], FINISH_P2);
        let s = m.shares(1_000_000);
        assert_eq!(s, vec![340_000, 340_000, 170_000]);
        assert!(s.iter().sum::<u64>() <= (1_000_000.0 * MEMBER_SHARE) as u64);
        let one = WeightedMerge::new("t", &[("noop", 0)], FINISH_P2);
        assert_eq!(one.shares(100), vec![0]);
        // a tail-only portfolio has no head to leave it budget: the input comes back
        let b = Board::new(fixtures::crossing());
        let solo = WeightedMerge::new("t", &[("greedy-lee", 1)], FINISH_P2).tail();
        assert_eq!(solo.run(&b, &Ctx::plain(1)).unwrap().hex(), b.hex());
    }

    #[test]
    fn registered_members_resolve() {
        for spec in esc4_plus(&[("pfan-before", 2)]) {
            assert!(resolve(spec.0).is_ok(), "{}", spec.0);
        }
        assert!(template_pipeline("f", FINISH_P2, resolve("noop").unwrap()).is_ok());
    }

    #[test]
    fn merge_routes_at_least_as_well_as_its_best_member() {
        // members: noop (nothing) and greedy-lee; the merge must be no worse than greedy-lee alone
        let b = Board::new(fixtures::crossing());
        let wm = WeightedMerge::new("t", &[("noop", 1), ("greedy-lee", 1)], FINISH_P2);
        let ctx = Ctx::new(crate::config::Config::default(), 7, crate::zoo::Budget::new(20_000_000, None));
        let out = wm.run(&b, &ctx).unwrap();
        let c2 = Ctx::new(crate::config::Config::default(), 7, crate::zoo::Budget::new(20_000_000, None));
        let jobs: Vec<(Arc<dyn Stage>, Board, u64, u64)> = vec![(resolve("greedy-lee").unwrap(), b.clone(), wm.shares(20_000_000)[1], 1)];
        let gl = run_parallel(&jobs, &c2).pop().unwrap();
        let c3 = Ctx::plain(7);
        assert!(score::fast(&out, &c3).unrouted <= score::fast(&gl, &c3).unrouted);
        assert!(problems(&b, &out, &c3).is_empty());
        assert!(ctx.budget.used() as f64 <= 20_000_000.0 * 1.05);
    }

    #[test]
    fn tail_member_runs_on_the_slack_of_the_others() {
        let b = Board::new(fixtures::crossing());
        let wm = WeightedMerge::new("t", &[("greedy-lee", 1), ("greedy-lee+w", 1), ("greedy-lee", 1)], FINISH_P2).tail();
        let ctx = Ctx::new(crate::config::Config::default(), 5, crate::zoo::Budget::new(20_000_000, None));
        let out = wm.run(&b, &ctx).unwrap();
        let c = Ctx::plain(5);
        assert!(problems(&b, &out, &c).is_empty());
        assert!(ctx.budget.used() as f64 <= 20_000_000.0 * 1.05);
        let h = |t: usize| {
            let pool = rayon::ThreadPoolBuilder::new().num_threads(t).build().unwrap();
            pool.install(|| {
                let ctx = Ctx::new(crate::config::Config::default(), 5, crate::zoo::Budget::new(20_000_000, None));
                (wm.run(&b, &ctx).unwrap().hex(), ctx.budget.used())
            })
        };
        assert_eq!(h(1), h(3));
    }

    #[test]
    fn a_tail_that_adds_nothing_leaves_the_head_portfolio_unchanged() {
        // head = the members of a PortfolioMerge, tail = noop, esc4's finishing pass: same board as the PortfolioMerge
        let head = ["greedy-lee", "greedy-lee+w"];
        let pm = crate::zoo::algos::portfolio::PortfolioMerge::new("pm", &head);
        let wm = WeightedMerge::new("t", &[("greedy-lee", 1), ("greedy-lee+w", 1), ("noop", 1)], crate::zoo::algos::portfolio::FINISH).tail();
        for (name, m) in fixtures::all() {
            let b = Board::new(m);
            let run = |s: &dyn Stage| {
                let ctx = Ctx::new(crate::config::Config::default(), 11, crate::zoo::Budget::new(5_000_000, None));
                s.run(&b, &ctx).unwrap().hex()
            };
            assert_eq!(run(&pm), run(&wm), "{name}");
        }
    }

    #[test]
    fn deterministic_across_thread_counts() {
        let b = Board::new(fixtures::crossing());
        let wm = WeightedMerge::new("t", &[("greedy-lee", 2), ("noop", 1), ("greedy-lee+w", 1)], FINISH_P2);
        let h = |t: usize| {
            let pool = rayon::ThreadPoolBuilder::new().num_threads(t).build().unwrap();
            pool.install(|| {
                let ctx = Ctx::new(crate::config::Config::default(), 3, crate::zoo::Budget::new(10_000_000, None));
                (wm.run(&b, &ctx).unwrap().hex(), ctx.budget.used())
            })
        };
        assert_eq!(h(1), h(4));
    }
}
