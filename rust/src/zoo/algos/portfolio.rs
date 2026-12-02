//! Meta-algorithms over registered pipelines: `portfolio-merge-*` (run k members in parallel, merge per net) and
//! `race-*` (successive halving with continuation). Also the shared building blocks of the other meta files
//! (`auto_pipeline.rs`, `select_features.rs`): lazily resolved member specs and template pipelines.
//!
//! **Member specs** (`resolve`): a registered name (`incumbent-v2`), `<router>+w` (the router inside the arena's
//! standard wrapper `arena::STD_WRAP`, exactly as `zoo battle --wrap std` builds it), or `<template>|<router>`
//! (a template in the `--wrap` syntax: `?` judged, `:n` share, `@` the router). Resolved on first run, since the
//! registry cannot be read while it is being built.
//!
//! **portfolio-merge** (`PortfolioMerge`): the k members run on the same input in parallel (rayon), each with its
//! own root budget of `MEMBER_SHARE / k` of the run's budget and its own seed (`mix_seed`), so a member's result
//! does not depend on the other members, on thread timing nor on which member first built a shared IR (every member
//! pays its own IR / scoring charges, as a standalone run would); their spending is charged to the run's budget
//! afterwards, in member order. Then the members are ranked by the fast score (lexicographic, ties by member
//! order) and the merge starts from the best one:
//! 1. **per-net transplant**, donors in rank order: every net that misses connections on the current board and
//!    fewer on the donor gets the donor's copper for that net (its own copper removed). Only donor pieces that are
//!    not already on the current board (`guard::covered`, vias by position) are checked, exactly, against the rest
//!    of the board (`check_new_copper`); a batch of nets is legalised to a fixpoint (nets hitting fixed copper
//!    leave the batch; conflicts between transplanted nets: greedy max-degree drop) and kept only when the fast
//!    score improves lexicographically and no complete net becomes incomplete (else net by net);
//! 2. **transactions** (`transaction`) for the nets still open and better on the donor: (a) *group*: the donor's
//!    copper of a growing group (the net, then every net whose copper the group's donor copper hits) replaces the
//!    group's copper once the group's donor copper is legal on the rest of the board (at most `TX_MAX_NETS` nets);
//!    (b) else *rip and re-route*: the at most `TX_MAX_HITS` nets the net's donor copper hits go back to their input
//!    copper and are routed again around everything else (the `complete` router on those nets). Nets that end up
//!    incomplete are first re-completed from a third member (a transplant that fits). Kept only when the fast
//!    score improves lexicographically and no complete net is lost;
//! 3. a short **finishing pass** with what is left of the budget: `complete`, `zone-connect` (each kept only if the
//!    unrouted count drops), `tidy`, with `prune-stubs2` before and after (`FINISH`, Round 3 T1: the merge's
//!    dangling donor stubs go before `complete` routes around them, whatever the budget).
//! Every kept step must also not add guard problems (`problems`: nets with illegal new copper against the input,
//! nets complete on the input and not now) to those the current board already has: a rip-and-re-route can bring
//! back input copper that other nets' new copper now overlaps. A final self-check falls back to the best member when
//! the merged board still has problems the best member does not.
//!
//! **race** (`Race`): successive halving. Round 0 runs all m members (parallel, own budgets as above) with an equal
//! part of `1 / rounds` of the budget; the better half (fast score, ties by member order) survives; each later
//! round gives the survivors an equal part of the next `1 / rounds` *continuing from their own boards*: the
//! member's pipeline runs again on its current board (all members are routers inside a wrapper, which take
//! partially routed input and route what is open around it); the continuation is kept only when the fast score
//! improves. The last survivor gets everything that is left; the winner then goes through `prune-stubs2`
//! (`RACE_FINISH`, Round 3 T1).
//!
//! Members (constructor parameter) were chosen for complementarity on the wave-1 baseline records
//! (`archive/zoo-baseline/records-*.jsonl`, train, 61 boards): see `archive/zoo-portfolio/` and the report.

use std::collections::{BTreeMap, BTreeSet};
use std::panic::{catch_unwind, AssertUnwindSafe};
use std::sync::{Arc, OnceLock};


use crate::model::{Model, Track, Via};
use crate::obstacles::{check_new_copper, NetRoute, NewVia, Obstacles, Reason, RipItem, Routes, Seg};
use crate::rules::Rules;
use crate::zoo::registry::{registry, Registry};
use crate::zoo::score::{self, Score};
use crate::zoo::{cost_units, derive, guard, mix_seed, Board, Ctx, Kind, Pipeline, Stage};

// ------------------------------------------------------------------------------------------------- member specs

/// Resolve a member spec (see the module doc) to a stage.
pub fn resolve(spec: &str) -> anyhow::Result<Arc<dyn Stage>> {
    let reg = registry();
    if let Some((tmpl, router)) = spec.split_once('|') {
        let r = resolve(router)?;
        return template_pipeline(spec, tmpl, r);
    }
    if let Some(base) = spec.strip_suffix("+w") {
        let r = reg.get(base).ok_or_else(|| anyhow::anyhow!("member {spec}: {base} not registered"))?.stage.clone();
        return template_pipeline(spec, crate::zoo::arena::STD_WRAP, r);
    }
    Ok(reg.get(spec).ok_or_else(|| anyhow::anyhow!("member {spec} not registered"))?.stage.clone())
}

/// A pipeline named `name` from a `--wrap` template (`?` judged, `:n` share, `@` = `router`, `x!` funded closing
/// step: `Pipeline::then_funded`); other items are
/// registered stage names or member specs without `|` (e.g. `complete`, `topo-rubberband`).
pub fn template_pipeline(name: &str, template: &str, router: Arc<dyn Stage>) -> anyhow::Result<Arc<dyn Stage>> {
    let mut p = Pipeline::new(name, Kind::Route);
    for item in template.split(',').map(|x| x.trim()).filter(|x| !x.is_empty()) {
        let (judged, item) = match item.strip_prefix('?') {
            Some(r) => (true, r),
            None => (false, item),
        };
        // `x!`: a funded closing step (`Pipeline::then_funded`: the steps before leave it a reserve)
        if let Some(nm) = item.strip_suffix('!') {
            if judged || nm.contains(':') || nm == "@" {
                anyhow::bail!("template {template}: a funded step ({item}) is neither judged, nor shared, nor the router");
            }
            p = p.then_funded(resolve(nm)?, crate::zoo::pipeline::FUND_ITEMS);
            continue;
        }
        let (nm, share) = match item.split_once(':') {
            Some((a, b)) => (a, b.parse::<u64>().map_err(|_| anyhow::anyhow!("template {template}: bad share in {item}"))?),
            None => (item, 0),
        };
        let st: Arc<dyn Stage> = if nm == "@" { router.clone() } else { resolve(nm)? };
        p = if judged { p.judged(vec![st], share) } else { p.then_arc(st, share) };
    }
    Ok(Arc::new(p))
}

/// A stage given by a spec, resolved on its first run (registry lookups cannot happen during registration).
pub struct Lazy {
    pub name: String,
    pub spec: String,
    cell: OnceLock<Result<Arc<dyn Stage>, String>>,
}

impl Lazy {
    pub fn new(name: &str, spec: &str) -> Lazy {
        Lazy { name: name.into(), spec: spec.into(), cell: OnceLock::new() }
    }
    pub fn get(&self) -> anyhow::Result<Arc<dyn Stage>> {
        self.cell.get_or_init(|| resolve(&self.spec).map_err(|e| format!("{e:#}"))).clone().map_err(|e| anyhow::anyhow!(e))
    }
}

impl Stage for Lazy {
    fn name(&self) -> &str {
        &self.name
    }
    fn kind(&self) -> Kind {
        Kind::Route
    }
    fn run(&self, b: &Board, ctx: &Ctx) -> anyhow::Result<Board> {
        self.get()?.run(b, ctx)
    }
}

/// Resolved members of a meta stage (once).
struct Members {
    specs: Vec<String>,
    cell: OnceLock<Result<Vec<Arc<dyn Stage>>, String>>,
}

impl Members {
    fn new(specs: &[&str]) -> Members {
        Members { specs: specs.iter().map(|s| s.to_string()).collect(), cell: OnceLock::new() }
    }
    fn get(&self) -> anyhow::Result<Vec<Arc<dyn Stage>>> {
        self.cell
            .get_or_init(|| self.specs.iter().map(|s| resolve(s)).collect::<anyhow::Result<Vec<_>>>().map_err(|e| format!("{e:#}")))
            .clone()
            .map_err(|e| anyhow::anyhow!(e))
    }
}

// ------------------------------------------------------------------------------------------------- parallel runs

/// Run `jobs` (stage, input board, units, seed salt) in parallel, each on its own root budget (same wall deadline as
/// `ctx`), then charge what each used to `ctx.budget` in job order. A member that panics or errs returns its
/// input; so does a member that has not returned `MEMBER_GRACE_S` after the wall deadline and again after its budget
/// was cancelled (abandoned: `Member::join`), so one member that ignores the deadline does not hold the portfolio
/// past its wall cap. The result depends only on the jobs, not on the thread count (and not on the wall unless the
/// deadline binds).
pub fn run_parallel(jobs: &[(Arc<dyn Stage>, Board, u64, u64)], ctx: &Ctx) -> Vec<Board> {
    // one OS thread per member, not rayon tasks: a rayon worker that waits inside a member's own parallel loop may
    // steal another member's (long) top-level task and stack it, serialising the members (measured: a 5 s job took
    // 266 s inside a battle with 6 concurrent jobs). Each member's inner rayon loops run on its own pool, the
    // caller's budget split over the members (`pools::member_threads`, at least 1 thread each).
    let per = crate::zoo::pools::member_threads(jobs.len());
    let members: Vec<Option<Member<Board>>> = jobs
        .iter()
        .map(|(s, b, units, salt)| {
            if *units == 0 {
                return None;
            }
            // own root budget (own charge_once record), the run's deadline and cancel (the arena's timeout)
            let bud = ctx.budget.detached((*units as f64 * MEMBER_SLACK) as u64);
            // own IR cache: the results must not depend on which member built a shared IR first, and no member
            // waits on another member's half-built one
            let c = Ctx { budget: bud.clone(), seed: mix_seed(ctx.seed, *salt), ir: Arc::new(crate::zoo::IrCache::new()), ..ctx.clone() };
            let (s, b) = (s.clone(), b.clone());
            Some(spawn_member(bud, per, move || match catch_unwind(AssertUnwindSafe(|| s.run(&b, &c))) {
                Ok(Ok(o)) => o,
                _ => b,
            }))
        })
        .collect();
    let mut res = vec![];
    for (m, j) in members.iter().zip(jobs) {
        let (b, used) = match m {
            None => (j.1.clone(), 0),
            Some(m) => {
                let out = m.join().unwrap_or_else(|| {
                    if m.abandoned() {
                        ctx.event(j.0.name(), "abandoned", serde_json::json!({"salt": j.3, "used": m.used(), "grace_s": MEMBER_GRACE_S}));
                    }
                    j.1.clone()
                });
                (out, m.used())
            }
        };
        // the parent's own limit bounds the sum: members got at most what was left
        ctx.budget.spend(used);
        res.push(b);
    }
    res
}

/// Seconds a portfolio waits for a member past the run's wall deadline before it cancels the member's budget; at
/// twice this past the deadline it abandons the member (absolute times: several stuck members cost one grace).
/// Members stop at their next `spend` / `exhausted` check once the deadline passes; this is only for one that does
/// not check. Round 3 F5: on a 2 970-pad held-out board the `topo-rubberband` members sat in the unbudgeted
/// `Triangulation` IR build (`via_sites`, one `check_via` per candidate site, on a 1-thread member pool) far past the
/// deadline, so every portfolio with them hit the guard's timeout and scored the unrouted input.
pub const MEMBER_GRACE_S: f64 = 3.0;

/// A portfolio member running on its own OS thread (detached, not scoped: a member that does not return is
/// abandoned, its thread left to finish on its own, instead of holding the portfolio).
pub struct Member<T> {
    rx: std::sync::mpsc::Receiver<T>,
    budget: Arc<crate::zoo::Budget>,
    abandoned: std::sync::atomic::AtomicBool,
}

/// Run `f` on a new OS thread with its own rayon pool of `per` threads (`pools::build`); `budget` is the member's
/// own budget (cancelled when it overstays the deadline).
pub fn spawn_member<T: Send + 'static>(budget: Arc<crate::zoo::Budget>, per: usize, f: impl FnOnce() -> T + Send + 'static) -> Member<T> {
    let (tx, rx) = std::sync::mpsc::channel();
    std::thread::spawn(move || {
        let r = match crate::zoo::pools::build(per) {
            Some(p) => p.install(f),
            None => f(),
        };
        let _ = tx.send(r);
    });
    Member { rx, budget, abandoned: Default::default() }
}

impl<T> Member<T> {
    /// The member's result. Without a wall deadline: waits for it (None: it panicked). With one: waits until
    /// `MEMBER_GRACE_S` after the deadline, then cancels the member's budget and waits until `2 x MEMBER_GRACE_S`
    /// after the deadline; None (`abandoned`) when it still has not returned. A member that returns before the deadline is never affected.
    pub fn join(&self) -> Option<T> {
        use std::sync::mpsc::RecvTimeoutError;
        let Some(d) = self.budget.deadline() else { return self.rx.recv().ok() };
        let grace = std::time::Duration::from_secs_f64(MEMBER_GRACE_S);
        match self.rx.recv_timeout((d + grace).saturating_duration_since(std::time::Instant::now())) {
            Ok(r) => return Some(r),
            Err(RecvTimeoutError::Disconnected) => return None,
            Err(RecvTimeoutError::Timeout) => {}
        }
        self.budget.cancel();
        match self.rx.recv_timeout((d + 2 * grace).saturating_duration_since(std::time::Instant::now())) {
            Ok(r) => Some(r),
            Err(RecvTimeoutError::Disconnected) => None,
            Err(RecvTimeoutError::Timeout) => {
                self.abandoned.store(true, std::sync::atomic::Ordering::Relaxed);
                None
            }
        }
    }
    /// `join` gave up on it
    pub fn abandoned(&self) -> bool {
        self.abandoned.load(std::sync::atomic::Ordering::Relaxed)
    }
    /// units the member has used so far
    pub fn used(&self) -> u64 {
        self.budget.used()
    }
}

/// Build the fast scores of `outs` in parallel on the caller's rayon pool (T4 `wall-trim`), uncharged: on a side
/// budget (`detached`, never charged back). The sequential `score::fast` calls that follow then hit `ctx.ir` and
/// charge exactly what they would have charged building the scores themselves (`IrCache::get_ctx` replays a build's
/// charges onto every caller, cached or not; `charge_once` keys are per board), in the same order, so the output and
/// `used` do not change; only the wall does.
pub fn warm_scores(outs: &[Board], ctx: &Ctx) {
    use rayon::prelude::*;
    let mut seen = std::collections::BTreeSet::new();
    let uniq: Vec<&Board> = outs.iter().filter(|o| seen.insert(*o.hash())).collect();
    if uniq.len() < 2 {
        return;
    }
    let side = ctx.with_budget(ctx.budget.detached(u64::MAX));
    uniq.par_iter().for_each(|o| {
        let _ = score::fast(o, &side);
    });
}

/// Charge `n` units for a full-board pass when they are all left (never overruns): false = not done.
pub fn charge(ctx: &Ctx, n: u64) -> bool {
    if ctx.budget.remaining() < n {
        return false;
    }
    ctx.budget.spend(n)
}

/// A member's own overrun allowance is 5 %: members get this part of their share, so the sum stays in budget.
const MEMBER_SLACK: f64 = 0.95;

/// Fast score with the run's context (charged like any `score::fast`).
fn sc(b: &Board, ctx: &Ctx) -> Arc<Score> {
    score::fast(b, ctx)
}

/// `a` is lexicographically better than `b` and loses none of `b`'s complete nets.
fn better(a: &Score, b: &Score) -> bool {
    a.cmp(b) == std::cmp::Ordering::Less && a.per_net.keys().all(|n| b.per_net.contains_key(n))
}

/// Index order of `scores`, best first (ties: lower index).
fn rank_order(scores: &[Arc<Score>]) -> Vec<usize> {
    let mut idx: Vec<usize> = (0..scores.len()).collect();
    idx.sort_by(|&a, &b| scores[a].cmp(&scores[b]).then(a.cmp(&b)));
    idx
}

// ------------------------------------------------------------------------------------------------- transplant

fn vkey(v: &Via) -> (i64, i64) {
    ((v.x * 1e6).round() as i64, (v.y * 1e6).round() as i64)
}

/// Donor copper of `net` that is not already on `cur` (as routes to check).
fn new_pieces(cur: &Model, donor: &Model, net: &str) -> NetRoute {
    let mine: BTreeMap<&str, Vec<&Track>> = cur.tracks.iter().filter(|t| t.net == net).fold(BTreeMap::new(), |mut m, t| {
        m.entry(t.layer.as_str()).or_insert_with(Vec::new).push(t);
        m
    });
    let my_vias: BTreeSet<(i64, i64)> = cur.vias.iter().filter(|v| v.net == net).map(vkey).collect();
    let cu = donor.layer_names();
    let mut r = NetRoute::default();
    for t in donor.tracks.iter().filter(|t| t.net == net) {
        let covered = mine.get(t.layer.as_str()).map(|rs| guard::covered(t, rs)).unwrap_or(false);
        if !covered {
            r.segs.push(Seg { layer: t.layer.clone(), a: t.a, b: t.b, w: t.w });
        }
    }
    for v in donor.vias.iter().filter(|v| v.net == net) {
        if my_vias.contains(&vkey(v)) {
            continue;
        }
        let (t, bo) = (cu.iter().position(|x| *x == v.top), cu.iter().position(|x| *x == v.bot));
        let layers = match (t, bo) {
            (Some(0), Some(j)) if j + 1 == cu.len() => None,
            (Some(i), Some(j)) => Some(cu[i.min(j)..=i.max(j)].to_vec()),
            _ => None,
        };
        r.vias.push(NewVia { xy: (v.x, v.y), d: v.d, drill: v.drill, layers });
    }
    r
}

/// `cur` with the copper of `nets` taken from `src` (per net: `src`'s tracks and vias of the net replace `cur`'s).
fn with_copper_of(cur: &Board, src: &BTreeMap<String, &Model>) -> Board {
    cur.with_model(|m| {
        m.tracks.retain(|t| !src.contains_key(&t.net));
        m.vias.retain(|v| !src.contains_key(&v.net));
        for (n, s) in src {
            m.tracks.extend(s.tracks.iter().filter(|t| &t.net == n).cloned());
            m.vias.extend(s.vias.iter().filter(|v| &v.net == n).cloned());
        }
    })
}

/// Nets other than `net` whose tracks / vias a violation of `net` hits (`hits` text: `Kind:net:refd`); `None`
/// when a pad, hole or anything else fixed is hit (no transaction can help then).
fn hit_nets(net: &str, rs: &[Reason]) -> Option<BTreeSet<String>> {
    let mut out = BTreeSet::new();
    for r in rs {
        let hits = match r {
            Reason::Fixed { hits, .. } | Reason::FixedVia { hits, .. } => hits,
            Reason::New { other, .. } | Reason::NewHole { other } | Reason::H2H { other } => {
                out.insert(other.clone());
                continue;
            }
            Reason::PadVias { .. } => return None,
        };
        for h in hits {
            let mut it = h.splitn(3, ':');
            let (k, n) = (it.next().unwrap_or(""), it.next().unwrap_or(""));
            if !matches!(k, "Track" | "Via" | "Hole") || n.is_empty() || n == net {
                return None;
            }
            out.insert(n.to_string());
        }
    }
    Some(out)
}

/// Which of `nets` can take `donor`'s copper on `cur` together, legally: a fixpoint (nets with fixed-copper
/// violations leave; conflicts among the batch: greedy max-degree drop). Returns the accepted nets and, for the
/// nets that hit copper of other nets, those nets (`hit_nets`).
fn legal_batch(cur: &Board, donor: &Model, nets: &BTreeSet<String>, rules: &Rules, ctx: &Ctx) -> (BTreeSet<String>, BTreeMap<String, BTreeSet<String>>) {
    let mut acc: BTreeSet<String> = nets.clone();
    let mut hits: BTreeMap<String, BTreeSet<String>> = BTreeMap::new();
    let m = cur.model();
    let pieces: BTreeMap<String, NetRoute> = nets.iter().map(|n| (n.clone(), new_pieces(m, donor, n))).collect();
    for _ in 0..8 {
        if acc.is_empty() || !charge(ctx, cost_units(cur)) {
            if !acc.is_empty() {
                acc.clear();
            }
            break;
        }
        let rip = |it: RipItem| match it {
            RipItem::Track(t) => acc.contains(&t.net),
            RipItem::Via(v) => acc.contains(&v.net),
        };
        let obs = Obstacles::new(m, rules, &rip, true);
        let rt: Routes = acc.iter().map(|n| (n.clone(), pieces[n].clone())).collect();
        let bad = check_new_copper(&obs, &rt, rules);
        if bad.is_empty() {
            break;
        }
        let fixed: Vec<String> = bad.iter().filter(|(_, rs)| rs.iter().any(|r| matches!(r, Reason::Fixed { .. } | Reason::FixedVia { .. } | Reason::PadVias { .. }))).map(|x| x.0.clone()).collect();
        let drop: BTreeSet<String> = if !fixed.is_empty() {
            for n in &fixed {
                if let Some(h) = hit_nets(n, &bad[n]) {
                    // only hits on copper outside the batch: a transaction may clear them
                    let h: BTreeSet<String> = h.into_iter().filter(|x| !acc.contains(x)).collect();
                    if !h.is_empty() {
                        hits.insert(n.clone(), h);
                    }
                }
            }
            fixed.into_iter().collect()
        } else {
            let mut edges = vec![];
            for (n, rs) in &bad {
                for r in rs {
                    if let Reason::New { other, .. } | Reason::NewHole { other } | Reason::H2H { other } = r {
                        edges.push(if n < other { (n.clone(), other.clone()) } else { (other.clone(), n.clone()) });
                    }
                }
            }
            edges.sort();
            edges.dedup();
            let cost = |n: &str| rt.get(n).map(|r| r.segs.len() + r.vias.len()).unwrap_or(0);
            let d = crate::route::general::greedy_drop(&edges, &cost);
            if d.is_empty() {
                bad.keys().cloned().collect()
            } else {
                d
            }
        };
        for n in drop {
            acc.remove(&n);
        }
    }
    (acc, hits)
}

/// Statistics of a merge (logged).
#[derive(Default, Debug, Clone, serde::Serialize)]
pub struct MergeStats {
    pub base: usize,
    /// (net, donor) candidates: the donor misses fewer connections of the net
    pub tried: usize,
    /// nets taken alone (batch or single)
    pub transplanted: usize,
    pub tx_tried: usize,
    pub tx_kept: usize,
    /// nets moved by kept transactions (the net and the nets it had to bring along)
    pub tx_nets: usize,
    /// nets of a kept transaction re-completed from a third member / by `complete`
    pub repaired: usize,
    pub before: usize,
    pub after: usize,
    /// better steps dropped because the guards would object to them (illegal copper / a lost net vs the input)
    pub unclean: usize,
    /// why transactions were not kept
    pub tx_fail: BTreeMap<String, usize>,
}

/// A transaction brings at most this many nets from the donor.
const TX_MAX_NETS: usize = 32;
/// At most this many growth steps (legality checks) per transaction.
const TX_MAX_STEPS: usize = 8;
/// At most this many transactions per merge.
const TX_MAX: usize = 48;
/// At most this many other nets a rip-and-re-route transaction may revert.
const TX_MAX_HITS: usize = 3;
/// At most this many single-net retries when a batch is not kept.
const SINGLE_MAX: usize = 32;

/// Merge per net (module doc, steps 1-2): `outs` the member boards, `input` the run's input; transactions spend
/// from a sub-budget of `tx_units`.
pub fn merge(input: &Board, outs: &[Board], ctx: &Ctx, tx_units: u64) -> (Board, MergeStats) {
    let scores: Vec<Arc<Score>> = outs.iter().map(|b| sc(b, ctx)).collect();
    let order = rank_order(&scores);
    let mut st = MergeStats { base: order[0], before: scores[order[0]].unrouted, ..Default::default() };
    let mut cur = outs[order[0]].clone();
    let mut cs = scores[order[0]].clone();
    let rules = ctx.rules(input);
    let fp_key = |b: &Board| serde_json::to_string(&b.model().footprints).unwrap_or_default();
    let base_fp = fp_key(&cur);
    // donors with the same placement only (copper of a moved footprint does not fit)
    let donors: Vec<usize> = order[1..].iter().cloned().filter(|&i| fp_key(&outs[i]) == base_fp).collect();
    let txc = ctx.with_budget(ctx.budget.sub(tx_units));
    // what the guards would object to on the current board: a kept step must not add to it (`clean`)
    let mut cur_prob = problems(input, &cur, ctx);
    let clean = |cand: &Board, cur_prob: &BTreeSet<String>| -> Option<BTreeSet<String>> {
        if !charge(ctx, cost_units(cand)) {
            return None;
        }
        let p = problems(input, cand, ctx);
        p.is_subset(cur_prob).then_some(p)
    };
    for &d in &donors {
        if ctx.budget.exhausted() {
            break;
        }
        let dm = outs[d].model();
        let ds = &scores[d];
        let gains = |cs: &Score| -> Vec<(usize, String)> {
            let mut v: Vec<(usize, String)> = cs
                .per_net
                .iter()
                .filter_map(|(n, &u)| {
                    let du = ds.per_net.get(n).copied().unwrap_or(0);
                    (du < u).then(|| (u - du, n.clone()))
                })
                .collect();
            v.sort_by(|a, b| b.0.cmp(&a.0).then(a.1.cmp(&b.1)));
            v
        };
        let nets = gains(&cs);
        if nets.is_empty() {
            continue;
        }
        st.tried += nets.len();
        // 1. the nets that fit as they are, as one batch (else one by one)
        let set: BTreeSet<String> = nets.iter().map(|x| x.1.clone()).collect();
        let (acc, _) = legal_batch(&cur, dm, &set, &rules, ctx);
        let mut kept = false;
        if !acc.is_empty() {
            let src: BTreeMap<String, &Model> = acc.iter().map(|n| (n.clone(), dm)).collect();
            let cand = with_copper_of(&cur, &src);
            let s = sc(&cand, ctx);
            if better(&s, &cs) {
                if let Some(p) = clean(&cand, &cur_prob) {
                    st.transplanted += acc.len();
                    cur = cand;
                    cs = s;
                    cur_prob = p;
                    kept = true;
                } else {
                    st.unclean += 1;
                }
            }
        }
        if !kept {
            for (_, n) in nets.iter().filter(|x| acc.contains(&x.1)).take(SINGLE_MAX) {
                if ctx.budget.exhausted() {
                    break;
                }
                let one: BTreeSet<String> = [n.clone()].into_iter().collect();
                let (a1, _) = legal_batch(&cur, dm, &one, &rules, ctx);
                if a1.is_empty() {
                    continue;
                }
                let cand = with_copper_of(&cur, &[(n.clone(), dm)].into_iter().collect());
                let s = sc(&cand, ctx);
                if better(&s, &cs) {
                    if let Some(p) = clean(&cand, &cur_prob) {
                        st.transplanted += 1;
                        cur = cand;
                        cs = s;
                        cur_prob = p;
                    } else {
                        st.unclean += 1;
                    }
                }
            }
        }
        // 2. transactions for what is still open and better on the donor, largest gain first
        for (_, n) in gains(&cs) {
            if st.tx_tried >= TX_MAX || txc.budget.exhausted() {
                break;
            }
            if !cs.per_net.contains_key(&n) {
                continue;
            }
            st.tx_tried += 1;
            match transaction(input.model(), &cur, &cs, outs, &scores, d, &n, &rules, &txc) {
                Ok((b, s, moved, repaired)) => match clean(&b, &cur_prob) {
                    Some(p) => {
                        st.tx_kept += 1;
                        st.tx_nets += moved;
                        st.repaired += repaired;
                        cur = b;
                        cs = s;
                        cur_prob = p;
                    }
                    None => st.unclean += 1,
                },
                Err(why) => *st.tx_fail.entry(why.to_string()).or_default() += 1,
            }
        }
    }
    st.after = cs.unrouted;
    (cur, st)
}

/// Transaction for net `n` from donor `d`, two kinds:
/// 1. **group**: the donor's copper of a growing group of nets (`n`, then every net whose copper the group's donor
///    copper hits on the current board) replaces the group's copper, until the group's donor copper is legal on the
///    rest of the board (at most `TX_MAX_NETS` nets, `TX_MAX_STEPS` checks; a hit on a pad or anything but another
///    net's tracks / vias / via holes ends it). The donor's copper is legal among itself, so this moves a
///    consistent piece of the donor's routing;
/// 2. else **rip and re-route**: when the donor copper of `n` alone hits at most `TX_MAX_HITS` other nets, those
///    go back to their input copper, `n` gets the donor's copper, and the reverted nets are routed again around
///    everything else (the `complete` router on just those nets).
/// Nets that were complete and are not on the result are re-completed from another member (a transplant that
/// fits), else by the `complete` router on those nets. Kept when better than `cs` (lexicographic, no complete net
/// lost). Returns the board, its score, the number of nets moved and the number of repaired nets.
#[allow(clippy::too_many_arguments)]
fn transaction(im: &Model, cur: &Board, cs: &Arc<Score>, outs: &[Board], scores: &[Arc<Score>], d: usize, n: &str, rules: &Rules, ctx: &Ctx) -> Result<(Board, Arc<Score>, usize, usize), &'static str> {
    let dm = outs[d].model();
    let m = cur.model();
    let mut group: BTreeSet<String> = [n.to_string()].into_iter().collect();
    let mut first_hits: Option<BTreeSet<String>> = None;
    let mut why = "steps";
    let mut ok = false;
    for step in 0..TX_MAX_STEPS {
        if !charge(ctx, cost_units(cur)) {
            return Err("budget");
        }
        let rip = |it: RipItem| match it {
            RipItem::Track(t) => group.contains(&t.net),
            RipItem::Via(v) => group.contains(&v.net),
        };
        let obs = Obstacles::new(m, rules, &rip, true);
        let rt: Routes = group.iter().map(|g| (g.clone(), new_pieces(m, dm, g))).collect();
        let bad = check_new_copper(&obs, &rt, rules);
        if bad.is_empty() {
            ok = true;
            break;
        }
        let mut add = BTreeSet::new();
        let mut fixed = false;
        for (g, rs) in &bad {
            match hit_nets(g, rs) {
                Some(h) => add.extend(h.into_iter().filter(|x| !group.contains(x))),
                None => fixed = true,
            }
        }
        if step == 0 && !fixed {
            first_hits = Some(add.clone());
        }
        if fixed {
            why = "fixed hit";
            break;
        }
        if add.is_empty() {
            why = "persistent hit";
            break;
        }
        if group.len() + add.len() > TX_MAX_NETS {
            why = "group too large";
            break;
        }
        group.extend(add);
    }
    let (mut b, moved, watch): (Board, usize, BTreeSet<String>) = if ok {
        (with_copper_of(cur, &group.iter().map(|g| (g.clone(), dm)).collect()), group.len(), group.clone())
    } else {
        // rip and re-route
        let h = match first_hits {
            Some(h) if !h.is_empty() && h.len() <= TX_MAX_HITS => h,
            _ => return Err(why),
        };
        let reverted = with_copper_of(cur, &h.iter().map(|x| (x.clone(), im)).collect());
        let one: BTreeSet<String> = [n.to_string()].into_iter().collect();
        let (a, _) = legal_batch(&reverted, dm, &one, rules, ctx);
        if a.is_empty() {
            return Err("rip: still blocked");
        }
        let b1 = with_copper_of(&reverted, &[(n.to_string(), dm)].into_iter().collect());
        let mut w = h.clone();
        w.insert(n.to_string());
        (b1, h.len() + 1, w)
    };
    let mut s = sc(&b, ctx);
    // nets that were complete and are not now: from a third member, else the `complete` router on them
    let lost = |s: &Score| -> Vec<String> { watch.iter().filter(|g| !cs.per_net.contains_key(*g) && s.per_net.contains_key(*g)).cloned().collect() };
    let mut repaired = 0;
    let l0 = lost(&s);
    if !l0.is_empty() {
        for x in &l0 {
            for (i, o) in outs.iter().enumerate() {
                if i == d || scores[i].per_net.contains_key(x) {
                    continue;
                }
                let one: BTreeSet<String> = [x.clone()].into_iter().collect();
                let (a, _) = legal_batch(&b, o.model(), &one, rules, ctx);
                if !a.is_empty() {
                    b = with_copper_of(&b, &[(x.clone(), o.model())].into_iter().collect());
                    break;
                }
            }
        }
        s = sc(&b, ctx);
        let l1 = lost(&s);
        if !l1.is_empty() {
            let c = crate::zoo::stages::complete::Complete::default();
            if let Ok(o) = crate::zoo::algos::pathfinder_v1::route_board(&b, ctx, &c.opts, None, Some(l1), crate::zoo::algos::pathfinder_v1::RANK, "portfolio-tx") {
                b = o;
                s = sc(&b, ctx);
            }
        }
        repaired = l0.len() - lost(&s).len();
    }
    if !better(&s, cs) {
        ctx.event("merge", "tx_reject", serde_json::json!({"net": n, "ok_group": ok, "moved": moved, "before_net": cs.per_net.get(n), "after_net": s.per_net.get(n), "before": cs.unrouted, "after": s.unrouted, "lost": lost(&s), "donor_net": scores[d].per_net.get(n)}));
        return Err(if !ok { "rip: not better" } else if s.unrouted >= cs.unrouted { "group: not fewer unrouted" } else { "group: lost a net / worse key" });
    }
    Ok((b, s, moved, repaired))
}

/// The finishing pass of `PortfolioMerge` (Round 3 T1 `finish-prune`): `prune-stubs2` first (the merge's donors
/// leave dangling stubs, KiCad `track_dangling` / `via_dangling`; pruned before `complete`, they neither starve
/// for budget nor block its routes), judged `complete`, judged `zone-connect`, `tidy`, and the closing
/// `prune-stubs2` of Round 2's `portfolio-merge-esc4-pfan-tail` for what those leave (measured: nothing, on the
/// boards where `complete` spends the whole budget and the closing prune finds none left).
/// Measured and not used (8 train keys where `complete` spends the whole budget; unrouted sum vs Round 2): a closing
/// funded `prune-stubs2!` alone +10 (reserve 4 + 2 `cost_units`), +7 (3 + 1); prune first plus a funded closing
/// one +3 (rex-1423 seed 1 +5). `complete` is near all-or-nothing there (cut short, its result is judged worse and
/// dropped), so a reserve taken from it costs connections; prune first and an unfunded closing prune: +1
/// (2 keys worse, 2 better), 0 stubs left (`archive/zoo-round2/ab/finish-prune.md`).
pub const FINISH: &str = "prune-stubs2,?complete:1,?zone-connect,tidy,prune-stubs2";

/// Finishing pass with what is left: `FINISH`.
fn finish(b: &Board, ctx: &Ctx) -> Board {
    finish_tmpl(FINISH, b, ctx)
}

/// The merged board is legal against the input and loses no net complete on the input.
#[cfg(test)]
fn sane(input: &Board, out: &Board, ctx: &Ctx) -> bool {
    problems(input, out, ctx).is_empty()
}

/// What the guards would object to on `out`: nets with illegal new copper (`illegal NET`) and nets complete on the
/// input and not on `out` (`worse NET`).
fn problems(input: &Board, out: &Board, ctx: &Ctx) -> BTreeSet<String> {
    let (_, ev) = guard::legality(input, out, &ctx.rules(out));
    let mut p: BTreeSet<String> = ev.iter().filter_map(|e| if let guard::Event::Illegal { net, .. } = e { Some(format!("illegal {net}")) } else { None }).collect();
    p.extend(guard::worse_nets(input, out, ctx).into_iter().map(|n| format!("worse {n}")));
    p
}

// ------------------------------------------------------------------------------------------------- portfolio-merge

/// Share of the budget the members get together (the rest: transactions and the finishing pass, plus whatever
/// the members do not use).
pub const MEMBER_SHARE: f64 = 0.85;
/// Share of the budget for transactions (taken from what the members left).
pub const TX_SHARE: f64 = 0.05;

pub struct PortfolioMerge {
    pub name: String,
    members: Members,
}

impl PortfolioMerge {
    pub fn new(name: &str, members: &[&str]) -> PortfolioMerge {
        PortfolioMerge { name: name.into(), members: Members::new(members) }
    }
}

impl Stage for PortfolioMerge {
    fn name(&self) -> &str {
        &self.name
    }
    fn kind(&self) -> Kind {
        Kind::Route
    }
    fn run(&self, b: &Board, ctx: &Ctx) -> anyhow::Result<Board> {
        let ms = self.members.get()?;
        if derive::scored_nets(b.model()).is_empty() || ms.is_empty() {
            return Ok(b.clone());
        }
        let total = ctx.budget.remaining();
        let each = ((total as f64 * MEMBER_SHARE) / ms.len() as f64) as u64;
        let jobs: Vec<(Arc<dyn Stage>, Board, u64, u64)> = ms.iter().enumerate().map(|(i, s)| (s.clone(), b.clone(), each, i as u64)).collect();
        let outs = run_parallel(&jobs, ctx);
        warm_scores(&outs, ctx);
        let tx = (total as f64 * TX_SHARE) as u64;
        let (merged, st) = merge(b, &outs, ctx, tx);
        ctx.event(&self.name, "merge", serde_json::to_value(&st).unwrap_or_default());
        let fin = finish(&merged, ctx);
        let scores: Vec<Arc<Score>> = outs.iter().map(|o| sc(o, ctx)).collect();
        let best = outs[rank_order(&scores)[0]].clone();
        // self-check (not charged beyond one legality pass: the guard repeats it anyway)
        ctx.budget.spend((2 * cost_units(&fin)).min(ctx.budget.remaining()));
        // the merge must not add problems the best member does not have (members may have their own, the guard
        // handles those)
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

// ------------------------------------------------------------------------------------------------- race

pub struct Race {
    pub name: String,
    members: Members,
}

impl Race {
    pub fn new(name: &str, members: &[&str]) -> Race {
        Race { name: name.into(), members: Members::new(members) }
    }
}

impl Stage for Race {
    fn name(&self) -> &str {
        &self.name
    }
    fn kind(&self) -> Kind {
        Kind::Route
    }
    fn run(&self, b: &Board, ctx: &Ctx) -> anyhow::Result<Board> {
        let ms = self.members.get()?;
        if derive::scored_nets(b.model()).is_empty() || ms.is_empty() {
            return Ok(b.clone());
        }
        let m = ms.len();
        // rounds: m, m/2, ..., 1 survivors
        let mut rounds = 1;
        while (m >> (rounds - 1)) > 1 {
            rounds += 1;
        }
        let total = ctx.budget.remaining();
        let mut alive: Vec<usize> = (0..m).collect();
        let mut boards: Vec<Board> = vec![b.clone(); m];
        let mut scores: Vec<Option<Arc<Score>>> = vec![None; m];
        for r in 0..rounds {
            let last = r + 1 == rounds;
            let units_round = if last { ctx.budget.remaining() } else { total / rounds as u64 };
            let each = units_round / alive.len() as u64;
            let jobs: Vec<(Arc<dyn Stage>, Board, u64, u64)> = alive.iter().map(|&i| (ms[i].clone(), boards[i].clone(), each, (r * 64 + i) as u64)).collect();
            let outs = run_parallel(&jobs, ctx);
            for (k, &i) in alive.iter().enumerate() {
                let s = sc(&outs[k], ctx);
                // round 0 takes the member's board; a continuation is kept only when it improves
                let take = match &scores[i] {
                    None => true,
                    Some(old) => better(&s, old),
                };
                if take {
                    boards[i] = outs[k].clone();
                    scores[i] = Some(s);
                }
            }
            ctx.event(&self.name, "round", serde_json::json!({"round": r, "alive": alive, "unrouted": alive.iter().map(|&i| scores[i].as_ref().map(|s| s.unrouted)).collect::<Vec<_>>()}));
            if last || ctx.budget.exhausted() {
                break;
            }
            alive.sort_by(|&x, &y| scores[x].as_ref().unwrap().cmp(scores[y].as_ref().unwrap()).then(x.cmp(&y)));
            alive.truncate(alive.len().div_ceil(2));
            alive.sort();
        }
        let best = (0..m).filter(|&i| scores[i].is_some()).min_by(|&x, &y| scores[x].as_ref().unwrap().cmp(scores[y].as_ref().unwrap()).then(x.cmp(&y)));
        let best = best.map(|i| boards[i].clone()).unwrap_or_else(|| b.clone());
        Ok(finish_tmpl(RACE_FINISH, &best, ctx))
    }
}

/// Race's closing pass (Round 3 T1): `prune-stubs2` on the winner. No reserve is needed: every round's members run
/// on `MEMBER_SLACK` of their units, so at least 5 % of the last round is left (Round 2 train: race-4 used at most
/// 99.77 % of the budget, kicad-video@half, 4.7e5 units left; the prune's graph pass there is 1.6e5), and the
/// winner's board is already scored. `!` only logs `left` / `spent` (nothing runs before it).
pub const RACE_FINISH: &str = "prune-stubs2!";

/// The pipeline `finish` of template `tmpl` (router noop) on `b`; `b` itself when it fails.
pub fn finish_tmpl(tmpl: &str, b: &Board, ctx: &Ctx) -> Board {
    let p = (|| -> anyhow::Result<Arc<dyn Stage>> { template_pipeline("finish", tmpl, resolve("noop")?) })();
    match p {
        Ok(p) => p.run(b, ctx).unwrap_or_else(|_| b.clone()),
        Err(_) => b.clone(),
    }
}

// ------------------------------------------------------------------------------------------------- registration

/// 3 members: the most complementary triple on the baseline records (merge oracle, see the report).
pub const MERGE3: [&str; 3] = ["tile-solve+w", "topo-rubberband+w", "pathfinder-v1+w"];
/// 5 members.
pub const MERGE5: [&str; 5] = ["tile-solve+w", "topo-rubberband+w", "astar-ripup+w", "lagrangian+w", "incumbent-v2"];
/// race members: wrapped routers that take partially routed input
/// escape on / off as members: the same two routers with and without the package escape pre stage
pub const MERGE_ESC4: [&str; 4] = ["tile-solve+w", "?zone-connect-vias,@:3,?zone-connect,?complete:1,?zone-connect,tidy|tile-solve", "topo-rubberband+w", "?zone-connect-vias,@:3,?zone-connect,?complete:1,?zone-connect,tidy|topo-rubberband"];
pub const RACE4: [&str; 4] = ["tile-solve+w", "topo-rubberband+w", "lagrangian+w", "astar-ripup+w"];

#[cfg_attr(not(feature = "zoo-research"), allow(unused_variables))]
pub fn register(r: &mut Registry) {
    #[cfg(feature = "zoo-research")]
    r.algo(PortfolioMerge::new("portfolio-merge-3", &MERGE3), "tile-solve+w, topo-rubberband+w, pathfinder-v1+w in parallel (1/3 budget each), merged per net from the best, transactions, finishing pass");
    #[cfg(feature = "zoo-research")]
    r.algo(PortfolioMerge::new("portfolio-merge-5", &MERGE5), "five complementary wrapped routers in parallel (1/5 budget each), merged per net from the best, transactions, finishing pass");
    #[cfg(feature = "zoo-research")]
    r.algo(PortfolioMerge::new("portfolio-merge-esc4", &MERGE_ESC4), "tile-solve and topo-rubberband each with and without the escape-flow pre stage (1/4 budget each), merged per net from the best, finishing pass");
    #[cfg(feature = "zoo-research")]
    r.algo(Race::new("race-4", &RACE4), "successive halving over four wrapped routers (4, 2, 1 survivors), survivors continue on their own boards");
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::zoo::fixtures;

    /// Round 3 T1: two_nets with SIG1 joined on F.Cu plus a dangling spur from the joining track's middle.
    fn spur_board() -> (Board, (f64, f64)) {
        let mut m = fixtures::two_nets();
        let p: Vec<(String, (f64, f64))> = m.footprints.iter().flat_map(|f| f.pads.iter().map(|p| (p.net.clone(), (p.x, p.y)))).collect();
        let a = p.iter().find(|x| x.0 == "SIG1").unwrap().1;
        let b = p.iter().find(|x| x.0 == "SIG1" && x.1 != a).unwrap().1;
        let mid = ((a.0 + b.0) / 2.0, (a.1 + b.1) / 2.0);
        let far = (mid.0, mid.1 + 2.0);
        let t = |a, b| Track { net: "SIG1".into(), layer: "F.Cu".into(), a, b, w: 0.15, locked: false, uuid: None, mid: None };
        m.tracks = vec![t(a, b), t(mid, far)];
        (Board::new(m), far)
    }

    /// Round 3 T1: PortfolioMerge's finishing pass and Race end with `prune-stubs2`: a dangling spur on the input
    /// that no member touches is gone from the output, nothing is lost.
    #[test]
    fn portfolio_and_race_end_with_a_prune() {
        let (b, far) = spur_board();
        let c = Ctx::plain(0);
        let u0 = score::fast(&b, &c).unrouted;
        let pm = PortfolioMerge::new("pm", &["noop", "noop"]);
        let race = Race::new("r", &["noop", "noop"]);
        for s in [&pm as &dyn Stage, &race] {
            let ctx = Ctx::new(crate::config::Config::default(), 3, crate::zoo::Budget::new(5_000_000, None));
            let out = s.run(&b, &ctx).unwrap();
            assert!(out.model().tracks.iter().all(|t| crate::geom::dist(t.a, far) > 1e-6 && crate::geom::dist(t.b, far) > 1e-6), "{}: spur kept", s.name());
            assert!(out.model().tracks.iter().any(|t| t.net == "SIG1"), "{}", s.name());
            assert_eq!(score::fast(&out, &c).unrouted, u0, "{}", s.name());
            assert!(sane(&b, &out, &c), "{}", s.name());
            assert!(ctx.budget.used() as f64 <= 5_000_000.0 * 1.05);
        }
    }

    /// The evidence battle of the meta algorithms (`cargo test --release meta_battle -- --ignored --nocapture`):
    /// 12 train boards (6 ripped, 6 half), budget 2e8, wall cap 180 s, against incumbent-v2 and the best single
    /// wrapped router of the baseline. `KOPT_PAR` jobs at a time (default 3), `KOPT_ALGOS` to override the list.
    #[test]
    #[ignore]
    fn meta_battle() {
        use crate::zoo::algos::select_features::offline::{evidence, train};
        use crate::zoo::arena::{self, BattleCfg, BudgetSpec, RunCfg};
        use crate::zoo::registry::Entry;
        // `KOPT_BOARDS` (comma separated board ids of the train split), else the 12 boards of the original evidence run
        let ids: Vec<String> = std::env::var("KOPT_BOARDS").map(|s| s.split(',').filter(|x| !x.is_empty()).map(String::from).collect()).unwrap_or_else(|_| {
            [
                "vesc-bldc4@ripped", "olimex-esp32-poe-revM2@ripped", "antmicro-arty-expansion@ripped", "kicad-coldfire@ripped", "hackrf-operacake@ripped", "bga-p0.8-n12-l6-far-s1@start",
                "glasgow-revC3@half", "ulx3s@half", "smartknob-view-base@half", "nrfmicro@half", "rex-pre-regions@as-is", "lattice-w30-n60-l2-s1-congested@start",
            ]
            .map(String::from)
            .to_vec()
        });
        let mut boards: Vec<_> = train("ripped").into_iter().filter(|b| ids.contains(&b.id)).collect();
        boards.extend(train("half").into_iter().filter(|b| ids.contains(&b.id)));
        assert_eq!(boards.len(), ids.len(), "{:?}", boards.iter().map(|b| &b.id).collect::<Vec<_>>());
        let list = std::env::var("KOPT_ALGOS").unwrap_or_else(|_| "incumbent-v2,tile-solve+w,portfolio-merge-3,portfolio-merge-5,portfolio-merge-esc4,race-4".into());
        let entries: Vec<Entry> = list.split(',').map(|a| Entry { name: a.into(), kind: Kind::Route, algo: true, about: a.into(), source: "meta-battle".into(), stage: resolve(a).unwrap() }).collect();
        let refs: Vec<&Entry> = entries.iter().collect();
        let par = std::env::var("KOPT_PAR").ok().and_then(|s| s.parse().ok()).unwrap_or(3);
        let rc = RunCfg { cfg: Arc::new(crate::config::Config::default()), budget: 200_000_000, wall_s: Some(arena::STD_WALL_CAP_S), never_worse: guard::NeverWorse::Soft };
        let dir = evidence().join("zoo-portfolio");
        let bc = BattleCfg { budget: BudgetSpec::Fixed(200_000_000), par, progress: true, records: Some(dir.join("meta-records.jsonl")) };
        let (recs, lb) = arena::battle_corpus(&boards, &refs, &[0], &rc, &bc).unwrap();
        std::fs::write(dir.join("meta-leaderboard.json"), serde_json::to_string_pretty(&lb).unwrap()).unwrap();
        println!("{}", serde_json::to_string_pretty(&lb["overall"]).unwrap());
        for r in &recs {
            println!("{:40} {:24} unrouted {:5} vias {:5} wall {:7.1} used {:.2e} {:?}", r.board, r.algo, r.score.unrouted, r.score.vias, r.wall_s, r.used as f64, r.events.iter().map(|e| format!("{e:?}").chars().take(30).collect::<String>()).collect::<Vec<_>>());
        }
    }

    #[test]
    fn specs_resolve() {
        for s in ["noop", "greedy-lee+w", "?zone-connect,@:1,tidy|greedy-lee"] {
            assert!(resolve(s).is_ok(), "{s}");
        }
        assert!(resolve("no-such-router").is_err());
    }

    #[test]
    fn transplant_takes_a_better_net_from_a_donor() {
        // base: noop (nothing routed); donor: greedy-lee routes the two-nets fixture
        let ctx = Ctx::plain(1);
        let b = Board::new(fixtures::two_nets());
        let donor = resolve("greedy-lee").unwrap().run(&b, &ctx).unwrap();
        let (m, st) = merge(&b, &[b.clone(), donor.clone()], &ctx, 1_000_000);
        assert_eq!(st.base, 1, "the donor is the better member");
        let (m2, st2) = merge(&b, &[donor.clone(), b.clone()], &ctx, 1_000_000);
        assert_eq!(st2.base, 0);
        assert_eq!(m.hash(), m2.hash());
        assert!(score::fast(&m, &ctx).unrouted <= score::fast(&b, &ctx).unrouted);
    }

    #[test]
    fn transplant_from_a_worse_member_closes_a_net() {
        // member A routes everything but one net, member B only that net: the merge has both
        let ctx = Ctx::plain(3);
        let b = Board::new(fixtures::crossing());
        let full = resolve("greedy-lee").unwrap().run(&b, &ctx).unwrap();
        let fs = score::fast(&full, &ctx);
        let nets: Vec<String> = derive::signal_nets(b.model());
        if nets.len() < 2 || fs.unrouted > 0 {
            return;
        }
        // A: full minus the copper of the first net; B: only the first net's copper
        let n0 = nets[0].clone();
        let a = full.with_model(|m| {
            m.tracks.retain(|t| t.net != n0);
            m.vias.retain(|v| v.net != n0);
        });
        let bb = b.with_model(|m| {
            m.tracks.extend(full.model().tracks.iter().filter(|t| t.net == n0).cloned());
            m.vias.extend(full.model().vias.iter().filter(|v| v.net == n0).cloned());
        });
        let (m, st) = merge(&b, &[a.clone(), bb], &ctx, 1_000_000);
        assert_eq!(st.base, 0);
        assert_eq!(score::fast(&m, &ctx).unrouted, 0, "{st:?}");
        assert!(sane(&b, &m, &ctx));
    }

    #[test]
    fn parallel_runs_do_not_depend_on_threads() {
        let b = Board::new(fixtures::crossing());
        let st = resolve("greedy-lee").unwrap();
        let jobs: Vec<(Arc<dyn Stage>, Board, u64, u64)> = (0..4).map(|i| (st.clone(), b.clone(), 1_000_000 + i * 7, i)).collect();
        let h = |t: usize| {
            let pool = rayon::ThreadPoolBuilder::new().num_threads(t).build().unwrap();
            pool.install(|| {
                let ctx = Ctx::new(crate::config::Config::default(), 5, crate::zoo::Budget::new(10_000_000, None));
                let v: Vec<String> = run_parallel(&jobs, &ctx).iter().map(|b| b.hex()).collect();
                (v, ctx.budget.used())
            })
        };
        assert_eq!(h(1), h(4));
    }

    #[test]
    fn warm_scores_change_neither_scores_nor_spending() {
        // T4: parallel pre-scoring, then the sequential calls: same scores, same `used`, also when the budget
        // runs out during the scoring (charge_once clamps to what is left) and with a duplicate board
        let mut outs: Vec<Board> = fixtures::all().into_iter().map(|(_, m)| Board::new(m)).collect();
        outs.push(outs[0].clone());
        for limit in [u64::MAX / 4, 50_000_000, 1_000, 0] {
            let run = |warm: bool| {
                let ctx = Ctx::new(crate::config::Config::default(), 1, crate::zoo::Budget::new(limit, None));
                ctx.budget.spend(limit / 3);
                if warm {
                    warm_scores(&outs, &ctx);
                }
                let s: Vec<Score> = outs.iter().map(|o| (*sc(o, &ctx)).clone()).collect();
                (s, ctx.budget.used())
            };
            let pool = rayon::ThreadPoolBuilder::new().num_threads(4).build().unwrap();
            assert_eq!(run(false), pool.install(|| run(true)), "limit {limit}");
        }
    }
}
