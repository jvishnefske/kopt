//! Arena: guarded runs, per-run records, battles and the leaderboard.
//!
//! A battle runs every (board, algorithm, seed) serially (one at a time: ranked measurements must not share the
//! machine), each under the guards (`zoo::guard`), scores the guarded output with the fast scorer and ranks:
//! * per board and seed: lexicographic on `Score::key` (unrouted, via_violations, illegal, vias, skew, bends,
//!   length), ties share the mean rank;
//! * per board: the mean rank over seeds; normalised to 0 (best) .. 1 (worst) by `(rank - 1) / (algos - 1)`;
//! * overall: the mean normalised rank over boards (lower is better), plus a win/loss matrix (instances
//!   (board, seed) where the row algorithm is strictly better than the column one).
//! The leaderboard holds no wall times, so two battles with the same inputs give the same file; wall times are in
//! the per-run records.

use serde::{Deserialize, Serialize};
use serde_json::{json, Value};
use std::collections::BTreeMap;
use std::path::Path;
use std::sync::Arc;
use std::time::Duration;

use crate::config::Config;
use crate::zoo::corpus::{self, BoardMeta};
use crate::zoo::guard::{self, Event};
use crate::zoo::registry::Entry;
use crate::zoo::score::{self, Score};
use crate::zoo::{Board, Budget, Ctx, IrCache, MemSink};

#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct RunRecord {
    pub algo: String,
    pub board: String,
    pub board_in: String,
    /// hash of the scored (guarded) board, and of the stage's own output
    pub board_out: String,
    pub raw_out: Option<String>,
    pub seed: u64,
    pub budget: u64,
    pub used: u64,
    pub wall_s: f64,
    pub failed: bool,
    pub events: Vec<Event>,
    /// nets complete on the input and incomplete on the scored board
    pub regressed: usize,
    pub score: Score,
    pub input_score: Score,
    // --- corpus battles (absent in older records) ---
    /// the budget as given (`2e8`, `auto`): with `id`, `algo`, `seed` the key of a resumable job
    #[serde(default)]
    pub budget_spec: String,
    /// the board (paths, split, kind, family, state); None for `zoo run` / flat-directory battles
    #[serde(default)]
    pub meta: Option<BoardMeta>,
    #[serde(default)]
    pub pads: usize,
    #[serde(default)]
    pub layers: usize,
    /// fast score of the board's reference routing (when it has one)
    #[serde(default)]
    pub reference: Option<RefScore>,
    /// 1-minute load average at the start and the end of the job, and whether it was high (> 0.75 x cores)
    #[serde(default)]
    pub load1: Option<(f64, f64)>,
    #[serde(default)]
    pub load_warning: bool,
    /// the stage's own events (`ctx.event`), in order; not part of any ranking
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub log: Vec<Value>,
    /// wrapped entries (`<algo>+w`): the wrapper, `std`, `std2` or the template (`zoo run --wrap` reproduces the
    /// run). Absent in records before 2026-11-26 (then `+w` was `std` unless the battle said otherwise)
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub wrap: Option<String>,
    /// wall s of the arena's own fast scoring of the input and of the output (outside the job's deadline and the
    /// guard's timeout, not in `wall_s`). Absent in records before 2026-11-27
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub score_s: Option<(f64, f64)>,
    /// corpus battles: the job's thread budget (the global pool / `par`) and the most threads the process had
    /// while the job ran (sampled every 5 ms; with `par > 1` the whole process's). Absent before 2026-11-29 (the
    /// Round 2 records' `rayon_threads` is the scheduler's environment value, not what ran)
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub job_threads: Option<usize>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub threads_max: Option<usize>,
}

/// The name of a wrapper template: `std`, `std2`, else the template itself.
pub fn wrap_name(template: &str) -> String {
    match template {
        STD_WRAP => "std".into(),
        STD2_WRAP => "std2".into(),
        t => t.into(),
    }
}

/// The wrapper of an entry made by `wrap_entries` (None for others).
pub fn wrap_of(e: &Entry) -> Option<String> {
    e.source.strip_prefix(WRAP_SOURCE).map(|w| w.to_string())
}

const WRAP_SOURCE: &str = "arena --wrap ";

/// A job's entry name with its wrapper, as `zoo run --algo` takes it: `X+w` (std or unknown), `X+w2` (std2),
/// `X+w[template]`. Battle entries of every wrapper are named `X+w`; this tells them apart (resume, truth runs).
pub fn entry_label(algo: &str, wrap: Option<&str>) -> String {
    match wrap {
        None | Some("std") => algo.into(),
        Some("std2") => format!("{}+w2", algo.strip_suffix("+w").unwrap_or(algo)),
        Some(t) => format!("{algo}[{t}]"),
    }
}

/// Most `ctx.event` entries kept in a run record.
pub const LOG_CAP: usize = 2000;

/// What the gap to a reference routing is measured on.
#[derive(Clone, Debug, Serialize, Deserialize, PartialEq, Default)]
pub struct RefScore {
    pub unrouted: usize,
    pub vias: usize,
    pub length: f64,
}

/// Settings of guarded runs.
#[derive(Clone, Debug)]
pub struct RunCfg {
    pub cfg: Arc<Config>,
    pub budget: u64,
    /// wall deadline of a run, s (None: none). The guard's timeout is 1.5 x this + 10 s.
    pub wall_s: Option<f64>,
    pub never_worse: guard::NeverWorse,
}

/// One guarded run of `e` on `b` (sharing `ir` with other runs on the same board). Returns the record, the
/// scored board and the stage's own output (None when it failed).
pub fn run_one(e: &Entry, board_name: &str, b: &Board, seed: u64, rc: &RunCfg, ir: &Arc<IrCache>) -> (RunRecord, Board, Option<Board>) {
    // the arena's own scoring is not charged to the job: a context with an unlimited budget on the same IR cache.
    // The input is scored before the job's wall deadline starts (it used to eat the deadline: a board whose scoring
    // takes longer than `--wall` left the stage no time at all); both scoring times are in the record.
    let judge = Ctx { cfg: rc.cfg.clone(), seed, budget: Budget::unlimited(), ir: ir.clone(), log: Arc::new(crate::zoo::NullSink) };
    let t_in = std::time::Instant::now();
    let input_score = crate::zoo::pools::in_job_pool(|| (*score::fast(b, &judge)).clone());
    let s_in = t_in.elapsed().as_secs_f64();
    let budget = Budget::new(rc.budget, rc.wall_s.map(Duration::from_secs_f64));
    let sink = Arc::new(MemSink::default());
    let ctx = Ctx { cfg: rc.cfg.clone(), seed, budget, ir: ir.clone(), log: sink.clone() };
    let timeout = rc.wall_s.map(|w| Duration::from_secs_f64(w * 1.5 + 10.0));
    let out = guard::run_guarded(e.stage.clone(), b, &ctx, timeout, rc.never_worse);
    let t_out = std::time::Instant::now();
    let mut sc = crate::zoo::pools::in_job_pool(|| (*score::fast(&out.board, &judge)).clone());
    let s_out = t_out.elapsed().as_secs_f64();
    sc.illegal = out.events.iter().filter(|e| matches!(e, Event::Illegal { .. })).count();
    let raw = out.raw.clone();
    let rec = RunRecord {
        algo: e.name.clone(),
        board: board_name.into(),
        board_in: b.hex(),
        board_out: out.board.hex(),
        raw_out: out.raw.as_ref().map(|r| r.hex()),
        seed,
        budget: rc.budget,
        used: out.used,
        wall_s: (out.wall_s * 1000.0).round() / 1000.0,
        failed: out.failed,
        regressed: out.events.iter().filter(|e| matches!(e, Event::Regressed { .. })).count(),
        events: out.events,
        score: sc,
        input_score,
        budget_spec: rc.budget.to_string(),
        meta: None,
        pads: b.model().footprints.iter().map(|f| f.pads.len()).sum(),
        layers: b.model().layers.len(),
        reference: None,
        load1: None,
        load_warning: false,
        wrap: wrap_of(e),
        score_s: Some(((s_in * 1000.0).round() / 1000.0, (s_out * 1000.0).round() / 1000.0)),
        job_threads: None,
        threads_max: None,
        log: {
            // what the stage logged (`ctx.event`) while the guard waited for it; at most LOG_CAP entries
            let v = sink.0.lock().map(|v| v.clone()).unwrap_or_default();
            let n = v.len();
            let mut v: Vec<Value> = v.into_iter().take(LOG_CAP).collect();
            if n > LOG_CAP {
                v.push(json!({"stage": "arena", "event": "log_truncated", "kv": {"dropped": n - LOG_CAP}}));
            }
            v
        },
    };
    (rec, out.board, raw)
}

/// Model JSONs of a corpus directory (`*.json`, by file name).
pub fn load_corpus(dir: &Path) -> anyhow::Result<Vec<(String, Board)>> {
    let mut v = vec![];
    let mut paths: Vec<_> = std::fs::read_dir(dir)?.flatten().map(|e| e.path()).filter(|p| p.extension().map(|x| x == "json").unwrap_or(false)).collect();
    paths.sort();
    for p in paths {
        let name = p.file_stem().unwrap().to_string_lossy().to_string();
        v.push((name, Board::load(&p).map_err(|e| anyhow::anyhow!("{}: {e}", p.display()))?));
    }
    Ok(v)
}

fn ranks(keys: &[Vec<f64>]) -> Vec<f64> {
    // 1-based, ties share the mean rank
    let n = keys.len();
    let mut idx: Vec<usize> = (0..n).collect();
    idx.sort_by(|&a, &b| crate::rank::cmp_keys(&keys[a], &keys[b]));
    let mut r = vec![0.0; n];
    let mut i = 0;
    while i < n {
        let mut j = i;
        while j + 1 < n && crate::rank::cmp_keys(&keys[idx[j + 1]], &keys[idx[i]]) == std::cmp::Ordering::Equal {
            j += 1;
        }
        let mean = (i + j) as f64 / 2.0 + 1.0;
        for k in i..=j {
            r[idx[k]] = mean;
        }
        i = j + 1;
    }
    r
}

/// Leaderboard of a set of run records (see the module doc).
pub fn leaderboard(recs: &[RunRecord], algos: &[String], boards: &[String], seeds: &[u64], budget: u64) -> Value {
    let get = |b: &str, a: &str, s: u64| recs.iter().find(|r| r.board == b && r.algo == a && r.seed == s);
    let na = algos.len();
    let mut per_board = serde_json::Map::new();
    let mut norm: BTreeMap<&str, Vec<f64>> = BTreeMap::new();
    let mut wins: BTreeMap<&str, BTreeMap<&str, usize>> = algos.iter().map(|a| (a.as_str(), algos.iter().map(|b| (b.as_str(), 0)).collect())).collect();
    for b in boards {
        let mut sum: BTreeMap<&str, f64> = BTreeMap::new();
        let mut rows: BTreeMap<&str, Vec<Value>> = BTreeMap::new();
        for &s in seeds {
            let keys: Vec<Vec<f64>> = algos.iter().map(|a| get(b, a, s).map(|r| r.score.key()).unwrap_or_else(|| vec![f64::INFINITY])).collect();
            let rk = ranks(&keys);
            for (i, a) in algos.iter().enumerate() {
                *sum.entry(a).or_default() += rk[i];
                let r = get(b, a, s);
                rows.entry(a).or_default().push(json!({"seed": s, "rank": rk[i], "key": keys[i], "out": r.map(|r| r.board_out.clone()),
                    "failed": r.map(|r| r.failed), "used": r.map(|r| r.used), "events": r.map(|r| r.events.len())}));
                for (j, o) in algos.iter().enumerate() {
                    if i != j && crate::rank::cmp_keys(&keys[i], &keys[j]) == std::cmp::Ordering::Less {
                        *wins.get_mut(a.as_str()).unwrap().get_mut(o.as_str()).unwrap() += 1;
                    }
                }
            }
        }
        let mut bo = serde_json::Map::new();
        for a in algos {
            let r = sum[a.as_str()] / seeds.len().max(1) as f64;
            let nr = if na > 1 { (r - 1.0) / (na as f64 - 1.0) } else { 0.0 };
            norm.entry(a).or_default().push(nr);
            bo.insert(a.clone(), json!({"rank": r, "norm_rank": nr, "runs": rows[a.as_str()]}));
        }
        per_board.insert(b.clone(), Value::Object(bo));
    }
    let mut overall: Vec<(String, f64)> = algos.iter().map(|a| (a.clone(), norm[a.as_str()].iter().sum::<f64>() / boards.len().max(1) as f64)).collect();
    overall.sort_by(|x, y| x.1.partial_cmp(&y.1).unwrap().then(x.0.cmp(&y.0)));
    json!({
        "algos": algos, "boards": boards, "seeds": seeds, "budget": budget, "key": score::KEY_NAMES,
        "overall": overall.iter().map(|(a, r)| json!({"algo": a, "mean_norm_rank": (r * 1e6).round() / 1e6})).collect::<Vec<_>>(),
        "win_loss": wins,
        "per_board": per_board,
    })
}

/// Battle: every algorithm x board x seed, serially. Returns the records (in run order) and the leaderboard.
pub fn battle(corpus: &[(String, Board)], algos: &[&Entry], seeds: &[u64], rc: &RunCfg, progress: bool) -> (Vec<RunRecord>, Value) {
    let mut recs = vec![];
    for (bn, b) in corpus {
        // IRs are shared by the runs on one board and dropped after it
        let ir = Arc::new(IrCache::new());
        for e in algos {
            for &s in seeds {
                let (r, _, _) = run_one(e, bn, b, s, rc, &ir);
                if progress {
                    eprintln!("[zoo] {bn} {} seed {s}: unrouted {} -> {} ({} events, {} units, {:.1} s)", e.name, r.input_score.unrouted, r.score.unrouted, r.events.len(), r.used, r.wall_s);
                }
                recs.push(r);
            }
        }
    }
    let an: Vec<String> = algos.iter().map(|e| e.name.clone()).collect();
    let bn: Vec<String> = corpus.iter().map(|c| c.0.clone()).collect();
    let lb = leaderboard(&recs, &an, &bn, seeds, rc.budget);
    (recs, lb)
}

/// The standard wrapper of `zoo battle --wrap std`: the best config-free pre / post stages around a router, so that
/// routers are compared inside one identical flow (`?` = judged: kept only if the unrouted count drops; `:n` =
/// budget share; `@` = the router).
pub const STD_WRAP: &str = "escape-flow,?zone-connect-vias,@:3,?zone-connect,?complete:1,prune-stubs,?zone-connect,tidy";

/// The second standard wrapper (`--wrap std2`; `std` stays unchanged for comparability): built by measurement,
/// docs/design/DESIGN-ZOO.md "Standard wrapper v2". `{x}` = forked: on boards with a dense package the rest runs with and
/// without `x` on half the budget each and the better result is kept.
pub const STD2_WRAP: &str = "{escape-flow},fanout-v3,@:3,?zone-connect,?complete:1,prune-stubs2,?zone-connect,tidy,polish";

/// A `--wrap` argument: `std`, `std2` or a template.
pub fn wrap_template(t: &str) -> &str {
    match t {
        "std" => STD_WRAP,
        "std2" => STD2_WRAP,
        _ => t,
    }
}

/// Wrapped variants `<algo>+w` of the Route-kind entries in `algos`: `template` (see `STD_WRAP`) with the
/// algorithm in place of `@`. Stage names are looked up in the registry.
pub fn wrap_entries(algos: &[&Entry], template: &str) -> anyhow::Result<Vec<Entry>> {
    let reg = crate::zoo::registry::registry();
    let mut out = vec![];
    for e in algos.iter().filter(|e| e.kind == crate::zoo::Kind::Route) {
        let name = format!("{}+w", e.name);
        let mut p = crate::zoo::Pipeline::new(&name, crate::zoo::Kind::Route);
        for item in template.split(',').map(|x| x.trim()).filter(|x| !x.is_empty()) {
            // `{stage}`: forked (with and without, the better kept) on boards with a dense package
            if let Some(nm) = item.strip_prefix('{').and_then(|r| r.strip_suffix('}')) {
                let st = reg.get(nm).ok_or_else(|| anyhow::anyhow!("--wrap: unknown stage {nm}"))?.stage.clone();
                p = p.forked(st, crate::zoo::pipeline::has_dense_package);
                continue;
            }
            let (judged, item) = match item.strip_prefix('?') {
                Some(r) => (true, r),
                None => (false, item),
            };
            let (nm, share) = match item.split_once(':') {
                Some((a, b)) => (a, b.parse::<u64>().map_err(|_| anyhow::anyhow!("--wrap {template}: bad share in {item}"))?),
                None => (item, 0),
            };
            let st: Arc<dyn crate::zoo::Stage> = if nm == "@" { e.stage.clone() } else { reg.get(nm).ok_or_else(|| anyhow::anyhow!("--wrap: unknown stage {nm}"))?.stage.clone() };
            // the router keeps the run seed: `<algo>+w` seed s runs the router as `<algo>` seed s does
            let same = nm == "@";
            p = match (judged, same) {
                (true, _) => p.judged_seeded(vec![(st, same)], share),
                (false, true) => p.then_same_seed(st, share),
                (false, false) => p.then_arc(st, share),
            };
        }
        out.push(Entry { name: name.clone(), kind: crate::zoo::Kind::Route, algo: true, about: format!("{} inside the wrapper {template}", e.name), source: format!("{WRAP_SOURCE}{}", wrap_name(template)), stage: Arc::new(p) });
    }
    Ok(out)
}

/// How a corpus battle sets the work budget of a job.
#[derive(Clone, Debug, PartialEq)]
pub enum BudgetSpec {
    Fixed(u64),
    /// `budget_auto(pads)`
    Auto,
    /// `budget_size(pads, copper layers)` (opt-in; records carry `budget_spec` "size")
    Size,
}

impl BudgetSpec {
    pub fn parse(s: &str) -> anyhow::Result<BudgetSpec> {
        match s {
            "auto" => return Ok(BudgetSpec::Auto),
            "size" => return Ok(BudgetSpec::Size),
            _ => {}
        }
        let v: f64 = s.parse().map_err(|_| anyhow::anyhow!("--budget {s}: a number of work units (2e8), auto or size"))?;
        anyhow::ensure!(v >= 0.0, "--budget {s}: negative");
        Ok(BudgetSpec::Fixed(v as u64))
    }
    pub fn label(&self) -> String {
        match self {
            BudgetSpec::Fixed(u) => format!("{u}"),
            BudgetSpec::Auto => "auto".into(),
            BudgetSpec::Size => "size".into(),
        }
    }
    /// The units of a board with `pads` pads on `layers` copper layers.
    pub fn units(&self, pads: usize, layers: usize) -> u64 {
        match self {
            BudgetSpec::Fixed(u) => *u,
            BudgetSpec::Auto => budget_auto(pads),
            BudgetSpec::Size => budget_size(pads, layers),
        }
    }
    /// The units of board `b` (pads: every footprint pad; layers: the copper layers of the model).
    pub fn units_of(&self, b: &Board) -> u64 {
        let m = b.model();
        self.units(m.footprints.iter().map(|f| f.pads.len()).sum(), m.layers.len())
    }
}

/// The standard ranked budget (work units) of a board with `pads` pads (docs/design/DESIGN-ZOO.md, "Budget standard"):
/// `STD_UNITS_PER_PAD` units per pad, clamped to [`STD_MIN`, `STD_MAX`]. A deterministic function of the board.
pub fn budget_auto(pads: usize) -> u64 {
    ((pads as f64 * STD_UNITS_PER_PAD) as u64).clamp(STD_MIN, STD_MAX)
}

/// see `budget_auto`
pub const STD_UNITS_PER_PAD: f64 = 2.0e5;
pub const STD_MIN: u64 = 100_000_000;
pub const STD_MAX: u64 = 250_000_000;

/// The budget by board size (`--budget size`, docs/design/DESIGN-ZOO.md "Budget standard"): `SIZE_UNITS_PER_PAD_LAYER` units
/// per pad and copper layer, clamped to [`SIZE_MIN`, `SIZE_MAX`]. Routing work grows with both the pads to connect
/// and the layers to search, so a 6-layer board gets three times the units of a 2-layer board of the same pads.
pub fn budget_size(pads: usize, layers: usize) -> u64 {
    (((pads * layers.max(1)) as f64 * SIZE_UNITS_PER_PAD_LAYER) as u64).clamp(SIZE_MIN, SIZE_MAX)
}

/// see `budget_size`. Calibrated on the Round 3 records (94 train + validation board-states): the median of pads x
/// copper layers is 1280, and 2e8 / 1280 = 1.5625e5, so the median corpus board gets the standard ranked budget
/// (2e8) and `size` agrees with `--budget 2e8` where most boards are.
pub const SIZE_UNITS_PER_PAD_LAYER: f64 = 1.5625e5;
/// floor: a small board still gets a quarter of the standard budget (they stop on their own long before it)
pub const SIZE_MIN: u64 = 50_000_000;
/// ceiling: 7.5 x the standard budget (about 6 min of the incumbent router at 2-3.5 M units / s)
pub const SIZE_MAX: u64 = 1_500_000_000;
/// the standard hard wall cap of one job, s (a `WallCap` guard event when reached)
pub const STD_WALL_CAP_S: f64 = 180.0;

/// 1-minute load average (Linux; None elsewhere).
pub fn load1() -> Option<f64> {
    std::fs::read_to_string("/proc/loadavg").ok()?.split_whitespace().next()?.parse().ok()
}

/// Settings of a corpus battle.
#[derive(Clone, Debug)]
pub struct BattleCfg {
    pub budget: BudgetSpec,
    /// concurrent jobs (1 = serial)
    pub par: usize,
    pub progress: bool,
    /// JSON-lines file: jobs already in it are skipped (resume), new records are appended as they finish
    pub records: Option<std::path::PathBuf>,
}

struct Slot {
    board: std::sync::OnceLock<Result<(Board, Option<RefScore>), String>>,
    ir: Arc<IrCache>,
    left: std::sync::atomic::AtomicUsize,
}

fn job_key(id: &str, algo: &str, seed: u64, spec: &str) -> String {
    format!("{id}\u{1f}{algo}\u{1f}{seed}\u{1f}{spec}")
}

/// Records of a JSON-lines file (unreadable lines are skipped).
pub fn read_records(p: &Path) -> Vec<RunRecord> {
    std::fs::read_to_string(p).map(|t| t.lines().filter_map(|l| serde_json::from_str(l).ok()).collect()).unwrap_or_default()
}

fn ref_score(path: &str, rc: &RunCfg) -> Option<RefScore> {
    let b = Board::load(Path::new(path)).ok()?;
    let ctx = Ctx { cfg: rc.cfg.clone(), seed: 0, budget: Budget::unlimited(), ir: Arc::new(IrCache::new()), log: Arc::new(crate::zoo::NullSink) };
    let s = score::fast(&b, &ctx);
    Some(RefScore { unrouted: s.unrouted, vias: s.vias, length: (s.length * 1000.0).round() / 1000.0 })
}

/// A guarded job that never panics: a panic outside the guard (loading, scoring) becomes a failed record.
fn job(e: &Entry, meta: &BoardMeta, b: &Board, seed: u64, rc: &RunCfg, ir: &Arc<IrCache>) -> RunRecord {
    let l0 = load1();
    let r = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| run_one(e, &meta.id, b, seed, rc, ir).0));
    let mut rec = match r {
        Ok(rec) => rec,
        Err(p) => {
            let msg = p.downcast_ref::<String>().cloned().or_else(|| p.downcast_ref::<&str>().map(|s| s.to_string())).unwrap_or_else(|| "panic".into());
            let input_score = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| {
                let ctx = Ctx { cfg: rc.cfg.clone(), seed, budget: Budget::unlimited(), ir: ir.clone(), log: Arc::new(crate::zoo::NullSink) };
                (*score::fast(b, &ctx)).clone()
            }))
            .unwrap_or_else(|_| Score { unrouted: usize::MAX, ..Default::default() });
            RunRecord {
                algo: e.name.clone(),
                board: meta.id.clone(),
                board_in: b.hex(),
                board_out: b.hex(),
                raw_out: None,
                seed,
                budget: rc.budget,
                used: 0,
                wall_s: 0.0,
                failed: true,
                events: vec![Event::Panic { msg: format!("outside the guard: {msg}") }],
                regressed: 0,
                score: input_score.clone(),
                input_score,
                budget_spec: String::new(),
                meta: None,
                pads: b.model().footprints.iter().map(|f| f.pads.len()).sum(),
                layers: b.model().layers.len(),
                reference: None,
                load1: None,
                load_warning: false,
                log: vec![],
                wrap: wrap_of(e),
                score_s: None,
                job_threads: None,
                threads_max: None,
            }
        }
    };
    let l1 = load1();
    let cores = std::thread::available_parallelism().map(|n| n.get()).unwrap_or(1) as f64;
    if let (Some(a), Some(z)) = (l0, l1) {
        rec.load1 = Some((a, z));
        rec.load_warning = a.max(z) > 0.75 * cores;
    }
    rec.meta = Some(meta.clone());
    rec
}

/// Corpus battle: every board x algorithm x seed, `bc.par` jobs at a time. Each job's result depends only on
/// (board, algorithm, seed, budget), so the records and the leaderboard are those of a serial battle (wall times
/// and load averages aside). Boards are loaded when their first job starts and dropped after their last; the
/// IR cache is shared by the jobs of one board. Jobs already in `bc.records` are not run again. Returns every
/// record of the battle (resumed ones included) and the leaderboard.
pub fn battle_corpus(boards: &[BoardMeta], algos: &[&Entry], seeds: &[u64], rc: &RunCfg, bc: &BattleCfg) -> anyhow::Result<(Vec<RunRecord>, Value)> {
    use std::sync::atomic::{AtomicUsize, Ordering};
    use std::sync::Mutex;
    let spec = bc.budget.label();
    let old: Vec<RunRecord> = bc.records.as_ref().map(|p| read_records(p)).unwrap_or_default();
    // jobs by entry label (the wrapper included: a records file of a `--wrap std` battle does not resume a std2 one)
    let done: std::collections::HashSet<String> = old.iter().map(|r| job_key(&r.board, &entry_label(&r.algo, r.wrap.as_deref()), r.seed, &r.budget_spec)).collect();
    let mut jobs: Vec<(usize, usize, u64)> = vec![];
    for (bi, b) in boards.iter().enumerate() {
        for (ai, e) in algos.iter().enumerate() {
            for &s in seeds {
                if !done.contains(&job_key(&b.id, &entry_label(&e.name, wrap_of(e).as_deref()), s, &spec)) {
                    jobs.push((bi, ai, s));
                }
            }
        }
    }
    let slots: Vec<Slot> = boards
        .iter()
        .enumerate()
        .map(|(bi, _)| Slot { board: std::sync::OnceLock::new(), ir: Arc::new(IrCache::new()), left: AtomicUsize::new(jobs.iter().filter(|j| j.0 == bi).count()) })
        .collect();
    let next = AtomicUsize::new(0);
    let out: Mutex<Vec<(usize, RunRecord)>> = Mutex::new(vec![]);
    let skipped: Mutex<BTreeMap<String, String>> = Mutex::new(BTreeMap::new());
    let file = match &bc.records {
        Some(p) => {
            if let Some(d) = p.parent() {
                if !d.as_os_str().is_empty() {
                    std::fs::create_dir_all(d)?;
                }
            }
            Some(Mutex::new(std::fs::OpenOptions::new().create(true).append(true).open(p)?))
        }
        None => None,
    };
    let total = jobs.len();
    let par = bc.par.max(1).min(total.max(1));
    let watch = crate::zoo::pools::ThreadWatch::start(par, Duration::from_millis(5));
    // the process's budget (global pool: `RAYON_NUM_THREADS` / `--threads`, else the cores) split over the slots
    let job_threads = (rayon::current_num_threads() / par).max(1);
    let job_loop = |k: usize| loop {
        let i = next.fetch_add(1, Ordering::SeqCst);
        if i >= total {
            break;
        }
        let (bi, ai, seed) = jobs[i];
        let meta = &boards[bi];
        let slot = &slots[bi];
        let loaded = slot.board.get_or_init(|| {
            std::panic::catch_unwind(|| Board::load(Path::new(&meta.path)).map_err(|e| format!("{e:#}")))
                .unwrap_or_else(|_| Err("panic while loading".into()))
                .map(|b| (b, meta.reference.as_deref().and_then(|r| ref_score(r, rc))))
        });
        match loaded {
            Err(e) => {
                skipped.lock().unwrap().insert(meta.id.clone(), e.clone());
            }
            Ok((b, refs)) => {
                let rcj = RunCfg { budget: bc.budget.units_of(b), ..rc.clone() };
                watch.reset(k);
                let mut rec = job(algos[ai], meta, b, seed, &rcj, &slot.ir);
                rec.job_threads = Some(job_threads);
                rec.threads_max = watch.max(k);
                rec.budget_spec = spec.clone();
                rec.reference = refs.clone();
                if bc.progress {
                    eprintln!(
                        "[zoo] {}/{} {} {} seed {seed}: unrouted {} -> {} ({} events, {} / {} units, {:.1} s{})",
                        i + 1,
                        total,
                        meta.id,
                        rec.algo,
                        rec.input_score.unrouted,
                        rec.score.unrouted,
                        rec.events.len(),
                        rec.used,
                        rec.budget,
                        rec.wall_s,
                        if rec.load_warning { ", high load" } else { "" }
                    );
                }
                if let Some(f) = &file {
                    use std::io::Write;
                    let mut f = f.lock().unwrap();
                    let _ = writeln!(f, "{}", serde_json::to_string(&rec).unwrap());
                    let _ = f.flush();
                }
                out.lock().unwrap().push((i, rec));
            }
        }
        if slot.left.fetch_sub(1, Ordering::SeqCst) == 1 {
            // last job of this board: free its IRs (the board itself is small next to them)
            slot.ir.clear();
        }
    };
    // every concurrent job runs in its own rayon pool (`job_threads`): with one shared pool a worker waiting inside
    // one job's parallel loop steals and stacks other jobs' tasks (measured: a 5 s job took 266 s inside a 6-job
    // battle). One job at a time uses the global pool itself. The slot thread is not a pool worker: the guard waits
    // on it while the stage uses the whole pool. Results do not depend on the thread count (contract).
    std::thread::scope(|sc| {
        for k in 0..par {
            let job_loop = &job_loop;
            sc.spawn(move || {
                let pool = if par > 1 { crate::zoo::pools::build(job_threads) } else { None };
                crate::zoo::pools::with_job_pool(pool, || job_loop(k));
            });
        }
    });
    drop(watch);
    let mut new = out.into_inner().unwrap();
    new.sort_by_key(|x| x.0);
    let mut recs: Vec<RunRecord> = old.into_iter().filter(|r| r.budget_spec == spec).collect();
    recs.extend(new.into_iter().map(|x| x.1));
    let an: Vec<String> = algos.iter().map(|e| e.name.clone()).collect();
    let ids: std::collections::HashSet<&str> = boards.iter().map(|b| b.id.as_str()).collect();
    let labels: Vec<String> = algos.iter().map(|e| entry_label(&e.name, wrap_of(e).as_deref())).collect();
    recs.retain(|r| ids.contains(r.board.as_str()) && labels.contains(&entry_label(&r.algo, r.wrap.as_deref())) && seeds.contains(&r.seed));
    let skipped = skipped.into_inner().unwrap();
    let live: Vec<BoardMeta> = boards.iter().filter(|b| !skipped.contains_key(&b.id)).cloned().collect();
    let mut lb = leaderboard_corpus(&recs, &an, &live, seeds, &spec);
    lb["skipped"] = json!(skipped);
    Ok((recs, lb))
}

fn mean(v: &[f64]) -> f64 {
    if v.is_empty() {
        f64::NAN
    } else {
        v.iter().sum::<f64>() / v.len() as f64
    }
}

fn r6(x: f64) -> Value {
    if x.is_finite() {
        json!((x * 1e6).round() / 1e6)
    } else {
        Value::Null
    }
}

/// `leaderboard` plus strata (mean normalised rank per split, kind, state, family, size class), the gap to the
/// reference routing where a board has one, and per-algorithm totals. Deterministic in the records (no wall
/// times, no load averages).
pub fn leaderboard_corpus(recs: &[RunRecord], algos: &[String], boards: &[BoardMeta], seeds: &[u64], budget: &str) -> Value {
    let ids: Vec<String> = boards.iter().map(|b| b.id.clone()).collect();
    let mut lb = leaderboard(recs, algos, &ids, seeds, 0);
    lb["budget"] = json!(budget);
    let norm = |b: &str, a: &str| lb["per_board"][b][a]["norm_rank"].as_f64().unwrap_or(f64::NAN);
    let get = |b: &str, a: &str, s: u64| recs.iter().find(|r| r.board == b && r.algo == a && r.seed == s);
    let pads_of = |b: &str| recs.iter().find(|r| r.board == b).map(|r| r.pads).unwrap_or(0);
    // strata
    let mut strata = serde_json::Map::new();
    let keys: [(&str, Box<dyn Fn(&BoardMeta) -> String>); 5] = [
        ("split", Box::new(|m: &BoardMeta| m.split.clone().unwrap_or_else(|| "-".into()))),
        ("kind", Box::new(|m: &BoardMeta| m.kind.clone())),
        ("state", Box::new(|m: &BoardMeta| m.state.clone().unwrap_or_else(|| "-".into()))),
        ("family", Box::new(|m: &BoardMeta| m.family.clone().unwrap_or_else(|| "-".into()))),
        ("size", Box::new(|m: &BoardMeta| corpus::size_class(pads_of(&m.id)).to_string())),
    ];
    for (k, f) in keys.iter() {
        let mut groups: BTreeMap<String, Vec<&BoardMeta>> = BTreeMap::new();
        for b in boards {
            groups.entry(f(b)).or_default().push(b);
        }
        let mut gm = serde_json::Map::new();
        for (g, bs) in groups {
            let mut rows: Vec<(String, f64)> = algos.iter().map(|a| (a.clone(), mean(&bs.iter().map(|b| norm(&b.id, a)).collect::<Vec<_>>()))).collect();
            rows.sort_by(|x, y| x.1.partial_cmp(&y.1).unwrap_or(std::cmp::Ordering::Equal).then(x.0.cmp(&y.0)));
            gm.insert(g, json!({"boards": bs.len(), "ranking": rows.iter().map(|(a, r)| json!({"algo": a, "mean_norm_rank": r6(*r)})).collect::<Vec<_>>()}));
        }
        strata.insert(k.to_string(), Value::Object(gm));
    }
    lb["strata"] = Value::Object(strata);
    // per algorithm: totals, failures, guard events, gap to the reference
    let mut tot = serde_json::Map::new();
    for a in algos {
        let (mut unr, mut inp, mut vias, mut failed, mut caps, mut illegal, mut regressed, mut n) = (0usize, 0usize, 0usize, 0usize, 0usize, 0usize, 0usize, 0usize);
        let (mut gu, mut gv, mut gl, mut at_ref) = (vec![], vec![], vec![], 0usize);
        for b in boards {
            for &s in seeds {
                let Some(r) = get(&b.id, a, s) else { continue };
                n += 1;
                unr = unr.saturating_add(r.score.unrouted);
                inp = inp.saturating_add(r.input_score.unrouted);
                vias += r.score.vias;
                failed += r.failed as usize;
                caps += r.events.iter().filter(|e| matches!(e, Event::WallCap { .. } | Event::Timeout { .. })).count();
                illegal += r.events.iter().filter(|e| matches!(e, Event::Illegal { .. })).count();
                regressed += r.regressed;
                if let Some(rf) = &r.reference {
                    gu.push(r.score.unrouted as f64 - rf.unrouted as f64);
                    gv.push(r.score.vias as f64 - rf.vias as f64);
                    gl.push(r.score.length - rf.length);
                    at_ref += (r.score.unrouted <= rf.unrouted) as usize;
                }
            }
        }
        tot.insert(a.clone(), json!({"runs": n, "unrouted": unr, "input_unrouted": inp, "vias": vias, "failed": failed, "wall_caps": caps, "illegal_nets": illegal, "regressed_nets": regressed,
            "reference_gap": {"runs": gu.len(), "unrouted": r6(mean(&gu)), "vias": r6(mean(&gv)), "length_mm": r6(mean(&gl)), "at_or_below_reference_unrouted": at_ref}}));
    }
    lb["totals"] = Value::Object(tot);
    lb["board_meta"] = json!(boards.iter().map(|b| (b.id.clone(), json!({"kind": b.kind, "split": b.split, "state": b.state, "family": b.family, "pads": pads_of(&b.id), "size": corpus::size_class(pads_of(&b.id))}))).collect::<serde_json::Map<String, Value>>());
    lb
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn ranks_share_ties() {
        assert_eq!(ranks(&[vec![1.0], vec![0.0], vec![1.0]]), vec![2.5, 1.0, 2.5]);
    }

    /// `auto` stays bit for bit (records carry `budget_spec` "auto"): pads 273, 825, 2076
    #[test]
    fn budget_auto_unchanged() {
        assert_eq!(budget_auto(273), 100_000_000);
        assert_eq!(budget_auto(825), 165_000_000);
        assert_eq!(budget_auto(2076), 250_000_000);
        assert_eq!(BudgetSpec::Auto.units(825, 6), 165_000_000);
    }

    #[test]
    fn budget_size_scales_and_clamps() {
        // the corpus median (pads x layers = 1280) gets the standard ranked budget
        assert_eq!(budget_size(320, 4), 200_000_000);
        assert_eq!(budget_size(640, 2), 200_000_000);
        // monotone in pads and in layers
        let mut last = 0;
        for pads in (0..4000).step_by(50) {
            let u = budget_size(pads, 4);
            assert!(u >= last);
            last = u;
        }
        for pads in [100, 700, 2000] {
            assert!(budget_size(pads, 2) <= budget_size(pads, 4) && budget_size(pads, 4) <= budget_size(pads, 6));
        }
        // clamps
        assert_eq!(budget_size(0, 0), SIZE_MIN);
        assert_eq!(budget_size(150, 2), SIZE_MIN);
        assert_eq!(budget_size(273, 2), 85_312_500);
        assert_eq!(budget_size(5000, 8), SIZE_MAX);
        assert_eq!(budget_size(825, 4), 515_625_000);
    }

    #[test]
    fn budget_spec_parse_and_label_round_trip() {
        for (s, spec) in [("size", BudgetSpec::Size), ("auto", BudgetSpec::Auto), ("2e8", BudgetSpec::Fixed(200_000_000))] {
            let p = BudgetSpec::parse(s).unwrap();
            assert_eq!(p, spec);
            assert_eq!(BudgetSpec::parse(&p.label()).unwrap(), spec);
        }
        assert!(BudgetSpec::parse("-1").is_err());
        assert!(BudgetSpec::parse("big").is_err());
        assert_eq!(BudgetSpec::Fixed(7).units(1000, 6), 7);
        let b = Board::new(crate::zoo::fixtures::all().into_iter().next().unwrap().1);
        let m = b.model();
        let pads: usize = m.footprints.iter().map(|f| f.pads.len()).sum();
        assert_eq!(BudgetSpec::Size.units_of(&b), budget_size(pads, m.layers.len()));
    }
}

#[cfg(test)]
mod order_tests {
    use super::*;

    /// Two different entries on one board sharing one `IrCache` (as the jobs of a battle do), in both orders:
    /// each job's output hash and budget used equal those of a fresh process (own cache). Regression: std2-wrapped
    /// routers came out differently after another std2 entry had run on the board (charges of nested IR builds,
    /// e.g. the refill inside `score::fast` of a fan-out's intermediate board, were paid only by the first job).
    #[test]
    fn jobs_sharing_a_cache_are_order_independent() {
        let reg = crate::zoo::registry::registry();
        let names = ["pathfinder-v1", "greedy-lee"];
        let bare: Vec<&Entry> = names.iter().map(|n| reg.get(n).unwrap()).collect();
        let mut es: Vec<Entry> = wrap_entries(&bare, STD2_WRAP).unwrap();
        es.extend(wrap_entries(&bare, STD_WRAP).unwrap().into_iter().map(|mut e| {
            e.name = format!("{}-std", e.name);
            e
        }));
        for (fname, m) in crate::zoo::fixtures::all() {
            let b = Board::new(m);
            for budget in [40_000u64, 400_000, 4_000_000] {
                let rc = RunCfg { cfg: Arc::new(Config::default()), budget, wall_s: None, never_worse: guard::NeverWorse::Soft };
                let fresh: Vec<(String, u64)> = es.iter().map(|e| {
                    let r = run_one(e, fname, &b, 1, &rc, &Arc::new(IrCache::new())).0;
                    (r.board_out, r.used)
                }).collect();
                for order in [vec![0, 1, 2, 3], vec![3, 2, 1, 0], vec![1, 0, 3, 2]] {
                    let ir = Arc::new(IrCache::new());
                    for &i in &order {
                        let r = run_one(&es[i], fname, &b, 1, &rc, &ir).0;
                        assert_eq!((r.board_out, r.used), fresh[i], "{fname} budget {budget} {} after {order:?}", es[i].name);
                    }
                }
            }
        }
    }
}
