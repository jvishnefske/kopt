//! `Pipeline`: a named list of stages, itself a stage. Each step gets a share of the remaining budget and its
//! own seed; a judged step keeps its result only when the fast score's unrouted count drops (as
//! `scripts/pipeline.py --keep-if-drops`; a judged group is kept or dropped as one).
//!
//! Seeds (`stage_seed`): a stage gets `mix_seed(run seed, fnv1a(stage name) + occurrence)`, where occurrence
//! counts earlier stages of the same name in this pipeline (judged groups included). Inserting or removing an
//! unrelated stage therefore does not change any other stage's seed (before 2026-11-26 the seed came from the
//! step position, and run-to-run noise from that alone was 10-20 unrouted connections). A stage added with
//! `then_same_seed` (the `@` router of an arena `--wrap` template) gets the pipeline's own seed unchanged, so a
//! wrapped router runs with the seed it has when it runs bare.
//!
//! Events (logs only, never hashed): `step` {i, stage, used (the step's own sub-budget), parent_used (this
//! pipeline's budget so far; in a fork branch, that branch's), job_used (the root budget so far: cumulative over
//! every step and both fork branches)}; `judged` and `fork` carry parent_used / job_used too. The arena's
//! `MemSink` adds `t_s` (wall seconds since the job's deadline started) to every event.
//!
//! Funded steps (`then_funded`, template suffix `!`, Round 3 T1 `finish-prune`): a closing stage that must not be
//! starved by the stages before it (`prune-stubs2` after a `complete` that spends everything left). The last
//! weighted step before it, and the share-0 steps after that one, run on what is left minus a reserve of `FUND_ITEMS x cost_units(current board)` per later funded step
//! (a judged step also minus `JUDGE_ITEMS x cost_units`, its after-judgement score); the funded step itself spends
//! from what is left, reserve included. A pipeline without funded steps budgets exactly as before.

use std::sync::Arc;

use crate::zoo::{cost_units, mix_seed, score, Board, Ctx, Kind, Stage};

enum Step {
    /// the stage, and whether it gets the pipeline's own seed (`then_same_seed`)
    One(Arc<dyn Stage>, bool),
    /// kept only if the unrouted count after the group is lower than before it
    Judged(Vec<(Arc<dyn Stage>, bool)>),
    /// `forked`: when the gate holds, the rest of the pipeline runs twice, without and with the stage (half of
    /// what is left each), and the better final board (fast score, lexicographic; ties: without) is kept
    Fork(Arc<dyn Stage>, fn(&Board) -> bool),
    /// `then_funded`: as `One` (derived seed), and every earlier step leaves it a reserve of `k x cost_units`
    /// of the board at that step
    Funded(Arc<dyn Stage>, u64),
}

/// Reserve of a funded step, in multiples of `cost_units` of the board. `prune-stubs2` pays one unit per track /
/// via and its graph searches (measured on train: 0.1-0.3 x `cost_units`), then fast scores of the boards it makes
/// (a fast score of a new board charges 2 x `cost_units`: the score and its refill IR; `charge_once` charges at most
/// what is left, so the scores never overrun, but the graph pass must find its units).
pub const FUND_ITEMS: u64 = 3;
/// What a judged step before a funded one also leaves, in `cost_units` of its board: for its after-judgement score
/// (2 `cost_units` on a new board; its before-judgement board is scored already in the finishing passes). With
/// `FUND_ITEMS` 3 the funded step finds >= 2 `cost_units` after a `complete` that spent all it was given: measured on
/// the 8 train keys where `complete` spends the whole budget, 0 stubs left (maintainers' archive: round 2 finish-prune A/B,
/// v4); 1 + 1 leaves the prune starved on 6 / 8 (v8).
pub const JUDGE_ITEMS: u64 = 1;

/// Gate of `forked` steps: the board has a package the escape IR detects (an area array or a ring).
pub fn has_dense_package(b: &Board) -> bool {
    !crate::zoo::ir::escape::detect(b.model()).is_empty()
}

/// 64-bit FNV-1a of a stage name (stable across platforms and builds).
pub fn name_hash(name: &str) -> u64 {
    name.bytes().fold(0xcbf2_9ce4_8422_2325u64, |h, b| (h ^ b as u64).wrapping_mul(0x0100_0000_01b3))
}

/// Seed of the `occurrence`-th stage named `name` (0 = first) in a pipeline run with `seed` (module doc).
pub fn stage_seed(seed: u64, name: &str, occurrence: u64) -> u64 {
    mix_seed(seed, name_hash(name).wrapping_add(occurrence))
}

pub struct Pipeline {
    name: String,
    kind: Kind,
    steps: Vec<(Step, u64)>,
}

impl Pipeline {
    pub fn new(name: &str, kind: Kind) -> Pipeline {
        Pipeline { name: name.into(), kind, steps: vec![] }
    }

    /// Append `s` with budget weight `share`: it gets `share / (sum of the shares of this and later steps)` of what
    /// is left. Share 0: no part of its own, it spends from what is left (for cheap stages).
    pub fn then(mut self, s: impl Stage + 'static, share: u64) -> Pipeline {
        self.steps.push((Step::One(Arc::new(s), false), share));
        self
    }

    pub fn then_arc(mut self, s: Arc<dyn Stage>, share: u64) -> Pipeline {
        self.steps.push((Step::One(s, false), share));
        self
    }

    /// As `then_arc`, but the stage runs with the pipeline's own seed (not a derived one): the wrapped router of
    /// an arena wrapper, so that it gets the seed it has when it runs bare.
    pub fn then_same_seed(mut self, s: Arc<dyn Stage>, share: u64) -> Pipeline {
        self.steps.push((Step::One(s, true), share));
        self
    }

    /// Append a group judged as one: its result is kept only when the unrouted count drops.
    pub fn judged(mut self, group: Vec<Arc<dyn Stage>>, share: u64) -> Pipeline {
        self.steps.push((Step::Judged(group.into_iter().map(|s| (s, false)).collect()), share));
        self
    }

    /// As `judged`, with a flag per member: true = it runs with the pipeline's own seed (`then_same_seed`).
    pub fn judged_seeded(mut self, group: Vec<(Arc<dyn Stage>, bool)>, share: u64) -> Pipeline {
        self.steps.push((Step::Judged(group), share));
        self
    }

    /// Append a forked step (see `Step::Fork`): with `gate(board)` true the rest of the pipeline is run both
    /// without and with `s` on half of the remaining budget each, and the better result is kept; else `s` is
    /// skipped. Share: none of its own (the split is of what is left).
    pub fn forked(mut self, s: Arc<dyn Stage>, gate: fn(&Board) -> bool) -> Pipeline {
        self.steps.push((Step::Fork(s, gate), 0));
        self
    }

    /// Append a funded closing step (module doc): the steps before it leave it `k x cost_units` of their current
    /// board; it spends from what is left (share 0).
    pub fn then_funded(mut self, s: Arc<dyn Stage>, k: u64) -> Pipeline {
        self.steps.push((Step::Funded(s, k), 0));
        self
    }

    /// Units steps after `i` reserve on board `cur` (0 without funded steps after `i`).
    fn reserve_after(&self, i: usize, cur: &Board) -> u64 {
        let k: u64 = self.steps[i + 1..].iter().map(|(s, _)| if let Step::Funded(_, k) = s { *k } else { 0 }).sum();
        if k == 0 {
            0
        } else {
            k.saturating_mul(cost_units(cur))
        }
    }

    /// The seeds of the stages in order (judged group members in place), for a run with `seed`.
    pub fn seeds(&self, seed: u64) -> Vec<u64> {
        let mut occ: std::collections::HashMap<String, u64> = std::collections::HashMap::new();
        let mut out = vec![];
        let mut one = |s: &Arc<dyn Stage>, same: bool, out: &mut Vec<u64>| {
            let o = occ.entry(s.name().to_string()).or_insert(0);
            out.push(if same { seed } else { stage_seed(seed, s.name(), *o) });
            *o += 1;
        };
        for (st, _) in &self.steps {
            match st {
                Step::One(s, same) => one(s, *same, &mut out),
                Step::Judged(g) => g.iter().for_each(|(s, same)| one(s, *same, &mut out)),
                Step::Fork(s, _) | Step::Funded(s, _) => one(s, false, &mut out),
            }
        }
        out
    }

    pub fn len(&self) -> usize {
        self.steps.len()
    }

    pub fn is_empty(&self) -> bool {
        self.steps.is_empty()
    }
}

fn run_group(group: &[(Arc<dyn Stage>, bool)], b: &Board, ctx: &Ctx, seeds: &[u64]) -> anyhow::Result<Board> {
    let mut cur = b.clone();
    for ((s, _), &sd) in group.iter().zip(seeds) {
        cur = s.run(&cur, &ctx.with_seed(sd))?;
    }
    Ok(cur)
}

impl Stage for Pipeline {
    fn name(&self) -> &str {
        &self.name
    }
    fn kind(&self) -> Kind {
        self.kind
    }
    fn run(&self, b: &Board, ctx: &Ctx) -> anyhow::Result<Board> {
        let total: u64 = self.steps.iter().map(|s| s.1).sum();
        let seeds = self.seeds(ctx.seed);
        self.run_from(0, 0, total, b.clone(), ctx, &seeds)
    }
}

impl Pipeline {
    /// Steps `i..` on `cur` (`si`: index of step i's first stage in `seeds`; `left_shares`: shares of steps `i..`).
    fn run_from(&self, i0: usize, si0: usize, left0: u64, cur0: Board, ctx: &Ctx, seeds: &[u64]) -> anyhow::Result<Board> {
        let mut cur = cur0;
        let mut left_shares = left0;
        let mut si = si0;
        for (i, (step, share)) in self.steps.iter().enumerate().skip(i0) {
            // what later funded steps keep (0 without them: the budgeting below is then the original one). Only
            // the last weighted step and the share-0 steps after it reserve: a weighted step with weighted steps
            // after it leaves them their shares anyway, and the reserve comes out of the last one.
            let res = if left_shares > *share { 0 } else { self.reserve_after(i, &cur) };
            // this step's part of what is left (u128: no overflow on an unlimited budget)
            let rem = if res == 0 {
                ctx.budget.remaining()
            } else {
                // a judged step also charges its after-judgement score to this pipeline
                let judge = if matches!(step, Step::Judged(_)) { JUDGE_ITEMS * cost_units(&cur) } else { 0 };
                ctx.budget.remaining().saturating_sub(res.saturating_add(judge))
            };
            let units = if left_shares == 0 { 0 } else { ((rem as u128 * *share as u128) / left_shares as u128) as u64 };
            left_shares -= share;
            // share 0: the step spends from the pipeline's budget directly (cheap stages: fan-out, tidy), capped at
            // what is left above the reserve when a funded step follows
            let sub = if *share == 0 {
                if res == 0 {
                    ctx.clone()
                } else {
                    ctx.with_budget(ctx.budget.sub(rem))
                }
            } else {
                ctx.with_budget(ctx.budget.sub(units))
            };
            match step {
                Step::One(s, _) => {
                    cur = s.run(&cur, &sub.with_seed(seeds[si]))?;
                    si += 1;
                    ctx.event(&self.name, "step", serde_json::json!({"i": i, "stage": s.name(), "used": sub.budget.used(), "parent_used": ctx.budget.used(), "job_used": ctx.budget.root_used()}));
                }
                Step::Funded(s, _) => {
                    // `left`: what it found (the reserve plus whatever the steps before did not spend), `spent`: what it used
                    let (left, u0) = (sub.budget.remaining(), sub.budget.used());
                    cur = s.run(&cur, &sub.with_seed(seeds[si]))?;
                    si += 1;
                    ctx.event(&self.name, "step", serde_json::json!({"i": i, "stage": s.name(), "used": sub.budget.used(), "funded": true, "left": left, "spent": sub.budget.used() - u0, "parent_used": ctx.budget.used(), "job_used": ctx.budget.root_used()}));
                }
                Step::Judged(g) => {
                    let before = score::fast(&cur, ctx).unrouted;
                    let out = run_group(g, &cur, &sub, &seeds[si..si + g.len()])?;
                    si += g.len();
                    let after = score::fast(&out, ctx).unrouted;
                    let keep = after < before;
                    ctx.event(&self.name, "judged", serde_json::json!({"i": i, "stages": g.iter().map(|s| s.0.name().to_string()).collect::<Vec<_>>(), "before": before, "after": after, "kept": keep, "parent_used": ctx.budget.used(), "job_used": ctx.budget.root_used()}));
                    if keep {
                        cur = out;
                    }
                }
                Step::Fork(s, gate) => {
                    let sd = seeds[si];
                    si += 1;
                    if !gate(&cur) {
                        continue;
                    }
                    let half = ctx.budget.remaining() / 2;
                    let ca = ctx.with_budget(ctx.budget.sub(half));
                    let without = self.run_from(i + 1, si, left_shares, cur.clone(), &ca, seeds)?;
                    let cb = ctx.with_budget(ctx.budget.sub(ctx.budget.remaining()));
                    let first = s.run(&cur, &cb.with_seed(sd))?;
                    let with = self.run_from(i + 1, si, left_shares, first, &cb, seeds)?;
                    let (sa, sb) = (score::fast(&without, ctx), score::fast(&with, ctx));
                    let keep_with = sb.cmp(&sa) == std::cmp::Ordering::Less;
                    ctx.event(&self.name, "fork", serde_json::json!({"i": i, "stage": s.name(), "without": sa.unrouted, "with": sb.unrouted, "kept_with": keep_with, "parent_used": ctx.budget.used(), "job_used": ctx.budget.root_used()}));
                    return Ok(if keep_with { with } else { without });
                }
            }
        }
        Ok(cur)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    struct Named(&'static str);
    impl Stage for Named {
        fn name(&self) -> &str {
            self.0
        }
        fn kind(&self) -> Kind {
            Kind::Post
        }
        fn run(&self, b: &Board, _: &Ctx) -> anyhow::Result<Board> {
            Ok(b.clone())
        }
    }
    fn a(n: &'static str) -> Arc<dyn Stage> {
        Arc::new(Named(n))
    }

    /// Inserting an unrelated stage does not change the other stages' seeds; repeats of one name get distinct
    /// seeds; a `then_same_seed` stage gets the run seed (regression: seeds were by step position).
    #[test]
    fn seeds_by_name_not_position() {
        let p1 = Pipeline::new("p", Kind::Route).then_arc(a("x"), 1).then_same_seed(a("r"), 3).judged(vec![a("y")], 1).then_arc(a("x"), 0);
        let p2 = Pipeline::new("p", Kind::Route).then_arc(a("new"), 1).then_arc(a("x"), 1).judged(vec![a("other"), a("z")], 1).then_same_seed(a("r"), 3).judged(vec![a("y")], 1).then_arc(a("x"), 0);
        let (s1, s2) = (p1.seeds(7), p2.seeds(7));
        assert_eq!(s1, vec![s2[1], s2[4], s2[5], s2[6]]);
        assert_eq!(s1[1], 7, "the wrapped router gets the run seed");
        assert_ne!(s1[0], s1[3], "two occurrences of one stage get different seeds");
        assert_eq!(s1[0], stage_seed(7, "x", 0));
    }

    /// Step events carry `t_s` (from the sink) and the cumulative `job_used` of the root budget, which grows
    /// monotonically through both branches of a fork (a step's own `used` restarts per sub-budget).
    #[test]
    fn step_events_carry_time_and_cumulative_units() {
        struct Spend(&'static str, u64);
        impl Stage for Spend {
            fn name(&self) -> &str {
                self.0
            }
            fn kind(&self) -> Kind {
                Kind::Post
            }
            fn run(&self, b: &Board, ctx: &Ctx) -> anyhow::Result<Board> {
                ctx.budget.spend(self.1);
                Ok(b.clone())
            }
        }
        let sink = Arc::new(crate::zoo::MemSink::default());
        let budget = crate::zoo::Budget::new(1_000_000, None);
        let ctx = Ctx { log: sink.clone(), ..Ctx::plain(0).with_budget(budget.clone()) };
        let p = Pipeline::new("p", Kind::Route).then(Spend("a", 100), 1).forked(Arc::new(Spend("f", 7)), |_| true).then(Spend("b", 50), 1);
        let b0 = Board::new(crate::zoo::fixtures::two_nets());
        p.run(&b0, &ctx).unwrap();
        let ev = sink.0.lock().unwrap().clone();
        let steps: Vec<_> = ev.iter().filter(|e| e["event"] == "step").collect();
        assert_eq!(steps.len(), 3, "a, then b in each fork branch: {ev:?}");
        let mut last = (0.0, 0u64);
        for e in &steps {
            let t = e["t_s"].as_f64().expect("t_s");
            let ju = e["kv"]["job_used"].as_u64().expect("job_used");
            assert!(e["kv"]["parent_used"].as_u64().is_some());
            assert!(t >= last.0 && ju > last.1, "monotone: {ev:?}");
            last = (t, ju);
        }
        assert_eq!(steps[0]["kv"]["job_used"], 100);
        assert_eq!(steps[1]["kv"]["used"], 50, "branch without: b's own sub-budget");
        assert_eq!(steps[2]["kv"]["used"], 50, "branch with: b's own sub-budget restarts");
        assert_eq!(steps[2]["kv"]["job_used"], 100 + 50 + 7 + 50, "cumulative over both branches");
        let fork = ev.iter().find(|e| e["event"] == "fork").expect("fork event");
        // the fork scores both branches (`score::fast`, charged once per board) before its event
        let fj = fork["kv"]["job_used"].as_u64().unwrap();
        assert!(fj >= 207 && fork["t_s"].as_f64().is_some());
        assert_eq!(budget.used(), fj);
    }

    /// Spends until its budget says stop (a `complete` that takes everything left), one unit at a time (a stage
    /// overruns by its last charge: that comes out of the reserve).
    struct Hog;
    impl Stage for Hog {
        fn name(&self) -> &str {
            "hog"
        }
        fn kind(&self) -> Kind {
            Kind::Post
        }
        fn run(&self, b: &Board, ctx: &Ctx) -> anyhow::Result<Board> {
            while ctx.budget.spend(1) {}
            Ok(b.clone())
        }
    }
    /// Records what is left when it starts.
    struct Probe(std::sync::Mutex<Option<u64>>);
    impl Stage for Probe {
        fn name(&self) -> &str {
            "probe"
        }
        fn kind(&self) -> Kind {
            Kind::Post
        }
        fn run(&self, b: &Board, ctx: &Ctx) -> anyhow::Result<Board> {
            *self.0.lock().unwrap() = Some(ctx.budget.remaining());
            Ok(b.clone())
        }
    }

    /// Round 3 T1: a funded closing step finds its reserve although the steps before spend everything they are
    /// given (a weighted hog, a judged hog, a share-0 hog); without `!` the same closing step starves.
    #[test]
    fn funded_step_keeps_its_reserve() {
        let b0 = Board::new(crate::zoo::fixtures::two_nets());
        let need = FUND_ITEMS * cost_units(&b0);
        assert!(need > 0);
        let run = |funded: bool| {
            let probe = Arc::new(Probe(Default::default()));
            let mut p = Pipeline::new("p", Kind::Route).then(Hog, 1).judged(vec![Arc::new(Hog)], 1).then(Hog, 0);
            p = if funded { p.then_funded(probe.clone(), FUND_ITEMS) } else { p.then_arc(probe.clone(), 0) };
            let budget = crate::zoo::Budget::new(1_000_000, None);
            let ctx = Ctx::plain(0).with_budget(budget.clone());
            // the board is scored already, as the input of a finishing pass is (its judgements cost nothing then)
            score::fast(&b0, &ctx);
            p.run(&b0, &ctx).unwrap();
            let left = probe.0.lock().unwrap().unwrap();
            (left, budget.used())
        };
        let (left, used) = run(true);
        // each hog overruns its cap by its last unit
        assert!(left + 3 >= need, "funded: {left} < {need}");
        assert!(used <= 1_000_000 + 3, "no overrun: {used}");
        assert_eq!(run(false).0, 0, "unfunded: starved");
    }

    /// Without funded steps the budgeting is the original one: the same units per step (by `used`).
    #[test]
    fn funded_step_changes_nothing_before_it_when_the_budget_does_not_bind() {
        struct Spend(&'static str, u64);
        impl Stage for Spend {
            fn name(&self) -> &str {
                self.0
            }
            fn kind(&self) -> Kind {
                Kind::Post
            }
            fn run(&self, b: &Board, ctx: &Ctx) -> anyhow::Result<Board> {
                ctx.budget.spend(self.1);
                Ok(b.clone())
            }
        }
        let b0 = Board::new(crate::zoo::fixtures::two_nets());
        let run = |funded: bool| {
            let mut p = Pipeline::new("p", Kind::Route).then(Spend("a", 500), 1).judged(vec![Arc::new(Spend("b", 300))], 1).then(Spend("c", 70), 0);
            if funded {
                p = p.then_funded(Arc::new(Spend("d", 9)), FUND_ITEMS);
            }
            let budget = crate::zoo::Budget::new(100_000_000, None);
            let b = p.run(&b0, &Ctx::plain(0).with_budget(budget.clone())).unwrap();
            (b.hex(), budget.used())
        };
        let (h0, u0) = run(false);
        let (h1, u1) = run(true);
        assert_eq!((h0, u0 + 9), (h1, u1));
    }

    /// Only the last weighted step pays the reserve: an earlier weighted step gets exactly its unfunded units.
    #[test]
    fn funded_reserve_comes_out_of_the_last_weighted_step() {
        let b0 = Board::new(crate::zoo::fixtures::two_nets());
        let run = |funded: bool| {
            let sink = Arc::new(crate::zoo::MemSink::default());
            let budget = crate::zoo::Budget::new(1_000_000, None);
            let ctx = Ctx { log: sink.clone(), ..Ctx::plain(0).with_budget(budget.clone()) };
            score::fast(&b0, &ctx);
            let mut p = Pipeline::new("p", Kind::Route).then(Hog, 3).then(Hog, 1);
            p = if funded { p.then_funded(Arc::new(Probe(Default::default())), FUND_ITEMS) } else { p };
            p.run(&b0, &ctx).unwrap();
            let ev = sink.0.lock().unwrap().clone();
            ev.iter().filter(|e| e["event"] == "step").map(|e| e["kv"]["used"].as_u64().unwrap()).collect::<Vec<_>>()
        };
        let (a, b) = (run(false), run(true));
        assert_eq!(a[0], b[0], "the first weighted step: {a:?} {b:?}");
        assert!(b[1] + FUND_ITEMS * cost_units(&b0) <= a[1] + 2, "the last one pays: {a:?} {b:?}");
    }

    #[test]
    fn funded_template_items() {
        use crate::zoo::algos::portfolio::{resolve, template_pipeline};
        let noop = resolve("noop").unwrap();
        assert!(template_pipeline("t", "?complete:1,tidy,prune-stubs2!", noop.clone()).is_ok());
        for bad in ["?prune-stubs2!", "prune-stubs2:1!", "@!", "nosuch!"] {
            assert!(template_pipeline("t", bad, noop.clone()).is_err(), "{bad}");
        }
    }

    /// A forked stage is kept only when the run with it ends better (and skipped when the gate is false).
    #[test]
    fn forked_keeps_the_better_branch() {
        use crate::obstacles::{NetRoute, Seg};
        struct Join;
        impl Stage for Join {
            fn name(&self) -> &str {
                "join"
            }
            fn kind(&self) -> Kind {
                Kind::Pre
            }
            fn run(&self, b: &Board, _: &Ctx) -> anyhow::Result<Board> {
                let mut ed = crate::route::general::Edits { rip_mode: "none".into(), ..Default::default() };
                ed.routes.insert("SIG1".into(), NetRoute { segs: vec![Seg { layer: "F.Cu".into(), a: (10.825, 10.0), b: (19.175, 10.0), w: 0.2 }], vias: vec![] });
                Ok(b.apply(&ed))
            }
        }
        struct Rip;
        impl Stage for Rip {
            fn name(&self) -> &str {
                "rip"
            }
            fn kind(&self) -> Kind {
                Kind::Pre
            }
            fn run(&self, b: &Board, _: &Ctx) -> anyhow::Result<Board> {
                Ok(b.with_model(|m| m.tracks.clear()))
            }
        }
        let b0 = Board::new(crate::zoo::fixtures::two_nets());
        let ctx = Ctx::plain(0);
        let joined = Join.run(&b0, &ctx).unwrap();
        let open0 = score::fast(&b0, &ctx).unrouted;
        assert!(score::fast(&joined, &ctx).unrouted < open0);
        let p = Pipeline::new("p", Kind::Route).forked(Arc::new(Join), |_| true).then_arc(a("tidy-ish"), 0);
        assert_eq!(p.run(&b0, &ctx).unwrap().hash(), joined.hash(), "the better branch (with) is kept");
        let p = Pipeline::new("p", Kind::Route).forked(Arc::new(Rip), |_| true);
        assert_eq!(p.run(&joined, &ctx).unwrap().hash(), joined.hash(), "the worse branch (with) is dropped");
        let p = Pipeline::new("p", Kind::Route).forked(Arc::new(Join), |_| false);
        assert_eq!(p.run(&b0, &ctx).unwrap().hash(), b0.hash(), "gate false: skipped");
    }
}
