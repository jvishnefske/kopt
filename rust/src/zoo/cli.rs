//! `kopt-rs zoo ...`: list | run | score | battle, plus tools (canon, apply, diff, guard, fixtures).

use clap::Subcommand;
use serde_json::json;
use std::path::{Path, PathBuf};
use std::sync::Arc;

use crate::config::Config;
use crate::model::Model;
use crate::route::general::Edits;
use crate::zoo::arena::{self, RunCfg};
use crate::zoo::registry::registry;
use crate::zoo::guard::NeverWorse;
use crate::zoo::{canon, guard, score, Board, Budget, Ctx, IrCache};

#[derive(Subcommand, Debug)]
pub enum ZooCmd {
    /// registered algorithms and stages
    List,
    /// one guarded run: writes the scored board's model JSON and prints the run record
    Run {
        #[arg(long)]
        algo: String,
        #[arg(long)]
        model: PathBuf,
        /// kopt.toml (optional: without it the board's own rules apply)
        #[arg(long)]
        config: Option<PathBuf>,
        #[arg(long, default_value_t = 0)]
        seed: u64,
        /// work units (search node expansions), e.g. 2e8; or `auto` / `size` (by the board's pads / pads x layers,
        /// `arena::BudgetSpec`)
        #[arg(long, default_value = "1e8")]
        budget: String,
        /// wall-clock safety deadline, s
        #[arg(long)]
        wall: Option<f64>,
        /// model JSON of the scored (guarded) board
        #[arg(long)]
        out: PathBuf,
        #[arg(long, value_enum, default_value = "soft")]
        never_worse: NeverWorse,
        /// model JSON of the stage's own output (before the legality / never-worse repairs)
        #[arg(long)]
        raw_out: Option<PathBuf>,
        /// the run record (JSON)
        #[arg(long)]
        report: Option<PathBuf>,
        /// zone fills for the fast scorer: stale | delta | full (default: the config's `[score] fills`, else delta)
        #[arg(long)]
        fills: Option<String>,
        /// the wrapper of a wrapped entry (as `battle --wrap`): std | std2 | TEMPLATE. `--algo X+w` alone is
        /// std, `X+w2` is std2; with `--wrap` and a bare `X`, X is wrapped
        #[arg(long)]
        wrap: Option<String>,
    },
    /// fast score of a model JSON
    Score {
        #[arg(long)]
        model: PathBuf,
        #[arg(long)]
        config: Option<PathBuf>,
        /// list the incomplete nets
        #[arg(long)]
        nets: bool,
        /// zone fills for the fast scorer: stale | delta | full (default: the config's `[score] fills`, else delta)
        #[arg(long)]
        fills: Option<String>,
        /// also write the refilled board's model JSON
        #[arg(long)]
        refilled: Option<PathBuf>,
        /// stored fills (no refill) with the shape-overlap pad joins of the refill modes (diagnostics)
        #[arg(long)]
        shape_joins: bool,
    },
    /// every algorithm x board x seed (`--par` at a time); leaderboard + per-run records
    Battle {
        /// directory of model JSONs, or the corpus cache (`corpus/cache`: index.json, train/ validation/ heldout/)
        #[arg(long)]
        corpus: PathBuf,
        /// cache layout: train | validation | heldout
        #[arg(long, default_value = "train")]
        split: String,
        /// cache layout: ripped | half | ref | all (project as-is boards and synthetic -partial / -congested starts are `half`)
        #[arg(long, default_value = "ripped")]
        state: String,
        /// regex on board ids (`<name>@<state>`)
        #[arg(long)]
        boards: Option<String>,
        /// board kinds: real,project,synth, or a project directory name such as rex (default all)
        #[arg(long)]
        kinds: Option<String>,
        /// comma separated names, or `all` (every registered algorithm)
        #[arg(long, default_value = "all")]
        algos: String,
        /// seeds 0 .. N-1
        #[arg(long, default_value_t = 1)]
        seeds: u64,
        /// work units per job (2e8), or `auto` (by pads, `arena::budget_auto`) or `size` (by pads x copper layers,
        /// `arena::budget_size`)
        #[arg(long, default_value = "1e8")]
        budget: String,
        /// hard wall cap per job, s (the budget's deadline; reaching it is a `wall_cap` guard event)
        #[arg(long, default_value_t = crate::zoo::arena::STD_WALL_CAP_S)]
        wall: f64,
        /// concurrent jobs (the results do not depend on it)
        #[arg(long, default_value_t = 1)]
        par: usize,
        /// also rank every Route algorithm inside one identical wrapper pipeline, as `<algo>+w`: `std`
        /// (`arena::STD_WRAP`), `std2` (`arena::STD2_WRAP`) or a template like `escape-flow,?zone-connect-vias,@:3,?complete:1,tidy`
        #[arg(long)]
        wrap: Option<String>,
        /// with --wrap: only the wrapped variants (not the bare algorithms)
        #[arg(long)]
        wrapped_only: bool,
        /// with --wrap: algorithms not to wrap (regex; default: flows that already have their own pre / post stages)
        #[arg(long, default_value = "-flow$|-then-|^incumbent-|^pathfinder-complete$")]
        wrap_skip: String,
        #[arg(long)]
        config: Option<PathBuf>,
        /// leaderboard JSON
        #[arg(long)]
        out: PathBuf,
        #[arg(long, value_enum, default_value = "soft")]
        never_worse: NeverWorse,
        /// per-run records (JSON lines; default: OUT with .records.jsonl)
        #[arg(long)]
        records: Option<PathBuf>,
        /// zone fills for the fast scorer: stale | delta | full (default: the config's `[score] fills`, else delta)
        #[arg(long)]
        fills: Option<String>,
    },
    /// canonical form of a model JSON
    Canon {
        #[arg(long)]
        model: PathBuf,
        #[arg(long)]
        out: PathBuf,
    },
    /// Model::apply of an edits JSON (as kopt.rs_bridge apply, without KiCad); --canon also canonicalises
    Apply {
        #[arg(long)]
        model: PathBuf,
        #[arg(long)]
        edits: PathBuf,
        #[arg(long)]
        out: PathBuf,
        #[arg(long)]
        canon: bool,
    },
    /// copper difference of two model JSONs after the canonical form
    Diff {
        #[arg(long)]
        a: PathBuf,
        #[arg(long)]
        b: PathBuf,
    },
    /// the legality and never-worse guards on (input, output) model JSONs: what they would drop and restore
    Guard {
        #[arg(long)]
        input: PathBuf,
        #[arg(long)]
        output: PathBuf,
        #[arg(long)]
        config: Option<PathBuf>,
        /// model JSON of the repaired board
        #[arg(long)]
        out: Option<PathBuf>,
        #[arg(long, value_enum, default_value = "soft")]
        never_worse: NeverWorse,
        #[arg(long)]
        report: Option<PathBuf>,
        /// zone fills for the fast scorer: stale | delta | full (default: the config's `[score] fills`, else delta)
        #[arg(long)]
        fills: Option<String>,
    },
    /// write-back edits (rs_bridge apply format + rip_teardrops) from the raw input model (as extracted from the KiCad
    /// board) to an output board's model; prints the self-check (canonical diff of the applied edits, all 0)
    Writeback {
        /// the raw model of the KiCad board the edits will be applied to
        #[arg(long)]
        raw: PathBuf,
        /// the output board (model JSON, e.g. `zoo run --out`)
        #[arg(long)]
        model: PathBuf,
        #[arg(long)]
        out: PathBuf,
    },
    /// approximate zone refill (zoo/ir/refill.rs) of a model JSON; prints per zone / layer the stored and refilled
    /// area, their symmetric difference and the piece counts
    Refill {
        #[arg(long)]
        model: PathBuf,
        #[arg(long)]
        config: Option<PathBuf>,
        /// delta | full
        #[arg(long, default_value = "full")]
        mode: String,
        /// delta against this board's stored fills (copper removed since it regrows)
        #[arg(long)]
        base: Option<PathBuf>,
        /// compare with these fills instead of the model's own stored ones (e.g. KiCad's refill of the same board)
        #[arg(long)]
        truth: Option<PathBuf>,
        /// model JSON with the refilled zones
        #[arg(long)]
        out: Option<PathBuf>,
        /// repeat the refill N times (timing)
        #[arg(long, default_value_t = 1)]
        repeat: usize,
        /// list the N largest pieces of each symmetric difference (truth only / refill only)
        #[arg(long, default_value_t = 0)]
        pieces: usize,
    },
    /// write the in-code fixture boards as model JSONs into DIR
    Fixtures {
        #[arg(long)]
        out: PathBuf,
    },
}

/// `zoo run --algo A [--wrap W]`: (the algorithm to wrap, the wrapper) or (None, None) for a bare run.
/// `X+w2` = std2, `X+w` = `--wrap` or std, bare `X` with `--wrap` = wrapped.
fn run_wrap<'a>(algo: &'a str, wrap: Option<&'a str>) -> anyhow::Result<(Option<&'a str>, Option<&'a str>)> {
    if let Some(b) = algo.strip_suffix("+w2") {
        anyhow::ensure!(wrap.is_none() || wrap == Some("std2"), "--algo {algo} is std2-wrapped; --wrap {} contradicts it", wrap.unwrap_or_default());
        return Ok((Some(b), Some("std2")));
    }
    if let Some(b) = algo.strip_suffix("+w") {
        return Ok((Some(b), Some(wrap.unwrap_or("std"))));
    }
    Ok(match wrap {
        Some(w) => (Some(algo), Some(w)),
        None => (None, None),
    })
}

fn cfg(p: &Option<PathBuf>) -> anyhow::Result<Config> {
    Config::load(p.as_deref())
}

/// the config with the `--fills` override
fn cfg_f(p: &Option<PathBuf>, fills: &Option<String>) -> anyhow::Result<Config> {
    let mut c = Config::load(p.as_deref())?;
    if let Some(f) = fills {
        c.score.fills = f.parse()?;
    }
    Ok(c)
}

fn write_json(p: &Path, v: &impl serde::Serialize) -> anyhow::Result<()> {
    if let Some(d) = p.parent() {
        if !d.as_os_str().is_empty() {
            std::fs::create_dir_all(d)?;
        }
    }
    std::fs::write(p, serde_json::to_vec(v)?)?;
    Ok(())
}

pub fn main(cmd: ZooCmd) -> i32 {
    match run(cmd) {
        Ok(()) => 0,
        Err(e) => {
            eprintln!("zoo: {e:#}");
            1
        }
    }
}

fn run(cmd: ZooCmd) -> anyhow::Result<()> {
    match cmd {
        ZooCmd::List => {
            for e in registry().all() {
                println!("{:<18} {:<6} {:<5} {:<24} {}", e.name, format!("{:?}", e.kind), if e.algo { "algo" } else { "stage" }, e.source, e.about);
            }
        }
        ZooCmd::Run { algo, model, config, seed, budget, wall, out, never_worse, raw_out, report, fills, wrap } => {
            // `<algo>+w` / `+w2` / `--wrap`: the algorithm inside a wrapper, as `battle --wrap` builds it
            let (base, tpl) = run_wrap(&algo, wrap.as_deref())?;
            let wrapped = match (base, tpl) {
                (Some(base), Some(t)) => {
                    let e = registry().get(base).ok_or_else(|| anyhow::anyhow!("unknown algorithm {base} (zoo list)"))?;
                    let w = arena::wrap_entries(&[e], arena::wrap_template(t))?;
                    anyhow::ensure!(!w.is_empty(), "{base} is not a Route algorithm: it cannot be wrapped");
                    w
                }
                _ => vec![],
            };
            let e = match wrapped.first() {
                Some(w) => w,
                None => registry().get(&algo).ok_or_else(|| anyhow::anyhow!("unknown algorithm {algo} (zoo list)"))?,
            };
            let b = Board::load(&model)?;
            let rc = RunCfg { cfg: Arc::new(cfg_f(&config, &fills)?), budget: arena::BudgetSpec::parse(&budget)?.units_of(&b), wall_s: wall, never_worse };
            let ir = Arc::new(IrCache::new());
            let (rec, board, raw) = arena::run_one(e, &model.file_stem().unwrap_or_default().to_string_lossy(), &b, seed, &rc, &ir);
            write_json(&out, board.model())?;
            if let Some(p) = raw_out {
                let r = raw.ok_or_else(|| anyhow::anyhow!("the run failed: no raw output"))?;
                write_json(&p, r.model())?;
            }
            let mut v = serde_json::to_value(&rec)?;
            v["score"]["per_net"] = json!(rec.score.per_net.len());
            v["input_score"]["per_net"] = json!(rec.input_score.per_net.len());
            if let Some(p) = report {
                write_json(&p, &rec)?;
            }
            println!("{}", serde_json::to_string_pretty(&v)?);
        }
        ZooCmd::Score { model, config, nets, fills, refilled, shape_joins } => {
            let b = Board::load(&model)?;
            let ctx = Ctx::new(cfg_f(&config, &fills)?, 0, Budget::unlimited());
            let t0 = std::time::Instant::now();
            let s = if shape_joins { Arc::new(score::score_opts(&b, &ctx.rules(&b), true)) } else { score::fast(&b, &ctx) };
            let ms = t0.elapsed().as_secs_f64() * 1e3;
            if let Some(p) = refilled {
                let r = ctx.ir::<crate::zoo::ir::refill::Refill>(&b, &crate::zoo::ir::refill::RefillParams { mode: ctx.cfg.score.fills });
                write_json(&p, r.board.model())?;
            }
            let mut v = serde_json::to_value(&*s)?;
            if !nets {
                v["per_net"] = json!(s.per_net.len());
            }
            v["hash"] = json!(b.hex());
            v["fills"] = json!(ctx.cfg.score.fills);
            v["ms"] = json!((ms * 10.0).round() / 10.0);
            println!("{}", serde_json::to_string_pretty(&v)?);
        }
        ZooCmd::Battle { corpus, split, state, boards, kinds, algos, seeds, budget, wall, par, wrap, wrapped_only, wrap_skip, config, out, never_worse, records, fills } => {
            let reg = registry();
            let es: Vec<&crate::zoo::registry::Entry> = if algos == "all" {
                reg.algos().collect()
            } else {
                algos.split(',').filter(|x| !x.is_empty()).map(|a| reg.get(a).ok_or_else(|| anyhow::anyhow!("unknown algorithm {a}"))).collect::<anyhow::Result<_>>()?
            };
            let skip = regex::Regex::new(&wrap_skip)?;
            let to_wrap: Vec<&crate::zoo::registry::Entry> = es.iter().filter(|e| !skip.is_match(&e.name)).cloned().collect();
            let wrapped = match &wrap {
                Some(t) => arena::wrap_entries(&to_wrap, arena::wrap_template(t))?,
                None => vec![],
            };
            let mut es: Vec<&crate::zoo::registry::Entry> = if wrapped_only && !wrapped.is_empty() { vec![] } else { es };
            es.extend(wrapped.iter());
            let sel = crate::zoo::corpus::Select { split: Some(split), state: Some(state), boards, kinds };
            let metas = crate::zoo::corpus::scan(&corpus, &sel)?;
            anyhow::ensure!(!metas.is_empty(), "no boards in {} for this selection", corpus.display());
            let spec = arena::BudgetSpec::parse(&budget)?;
            let rc = RunCfg { cfg: Arc::new(cfg_f(&config, &fills)?), budget: spec.units(0, 0), wall_s: (wall > 0.0).then_some(wall), never_worse };
            let sv: Vec<u64> = (0..seeds).collect();
            let rp = records.unwrap_or_else(|| out.with_extension("records.jsonl"));
            let bc = arena::BattleCfg { budget: spec, par, progress: true, records: Some(rp.clone()) };
            let (_recs, lb) = arena::battle_corpus(&metas, &es, &sv, &rc, &bc)?;
            write_json(&out, &lb)?;
            let size: serde_json::Map<String, serde_json::Value> = lb["strata"].as_object().map(|o| o.iter().map(|(k, v)| (k.clone(), json!(v.as_object().map(|g| g.iter().map(|(gk, gv)| (gk.clone(), gv["ranking"][0]["algo"].clone())).collect::<serde_json::Map<_, _>>())))).collect()).unwrap_or_default();
            println!("{}", serde_json::to_string_pretty(&json!({"boards": metas.len(), "overall": lb["overall"], "best_per_stratum": size, "skipped": lb["skipped"], "records": rp.display().to_string()}))?);
        }
        ZooCmd::Canon { model, out } => {
            let m = Model::load(&model)?;
            write_json(&out, &canon::canon(&m))?;
        }
        ZooCmd::Apply { model, edits, out, canon: c } => {
            let m = Model::load(&model)?;
            let ed: Edits = serde_json::from_slice(&std::fs::read(&edits)?)?;
            let m2 = m.try_apply(&ed)?;
            write_json(&out, &if c { canon::canon(&m2) } else { m2 })?;
        }
        ZooCmd::Diff { a, b } => {
            let (ba, bb) = (Board::load(&a)?, Board::load(&b)?);
            let d = canon::diff(ba.model(), bb.model());
            println!("{}", json!({"a": ba.hex(), "b": bb.hex(), "added_tracks": d.added_tracks.len(), "removed_tracks": d.removed_tracks.len(),
                "added_vias": d.added_vias.len(), "removed_vias": d.removed_vias.len(), "moved": d.moved}));
        }
        ZooCmd::Guard { input, output, config, out, never_worse, report, fills } => {
            let (bi, bo) = (Board::load(&input)?, Board::load(&output)?);
            let ctx = Ctx::new(cfg_f(&config, &fills)?, 0, Budget::unlimited());
            let (s_in, s_out) = (score::fast(&bi, &ctx), score::fast(&bo, &ctx));
            let (b1, ev1) = guard::legality(&bi, &bo, &ctx.rules(&bo));
            let s1 = score::fast(&b1, &ctx);
            let (b2, ev2) = guard::never_worse(&bi, &b1, &ctx, never_worse);
            let s2 = score::fast(&b2, &ctx);
            let worse: Vec<&String> = s_out.per_net.keys().filter(|n| !s_in.per_net.contains_key(*n) && crate::zoo::derive::scored_nets(bi.model()).contains(n)).collect();
            let rep = json!({"input": {"hash": bi.hex(), "unrouted": s_in.unrouted, "signal": s_in.signal_unrouted, "zone": s_in.zone_unrouted},
                "output": {"hash": bo.hex(), "unrouted": s_out.unrouted, "signal": s_out.signal_unrouted, "zone": s_out.zone_unrouted, "nets_worse": worse},
                "after_legality": {"unrouted": s1.unrouted, "events": ev1},
                "after_never_worse": {"unrouted": s2.unrouted, "signal": s2.signal_unrouted, "zone": s2.zone_unrouted, "events": ev2, "hash": b2.hex()}});
            if let Some(p) = out {
                write_json(&p, b2.model())?;
            }
            if let Some(p) = report {
                std::fs::write(&p, serde_json::to_vec_pretty(&rep)?)?;
            }
            println!("{}", serde_json::to_string_pretty(&rep)?);
        }
        ZooCmd::Writeback { raw, model, out } => {
            let r = Model::load(&raw)?;
            let o = Board::load(&model)?;
            let (ed, tds) = crate::zoo::writeback::writeback(&r, o.model());
            let chk = crate::zoo::writeback::check(&r, o.model(), &ed);
            let mut v = serde_json::to_value(&ed)?;
            v["rip_teardrops"] = json!(tds);
            write_json(&out, &v)?;
            let segs: usize = ed.routes.values().map(|x| x.segs.len()).sum();
            let vias: usize = ed.routes.values().map(|x| x.vias.len()).sum();
            println!("{}", json!({"rip_uuids": ed.rip_uuids.len(), "segs": segs, "vias": vias, "moves": ed.moves.len(), "rip_teardrops": tds.len(), "check": chk, "board": o.hex()}));
        }
        ZooCmd::Refill { model, config, mode, base, truth, out, repeat, pieces } => {
            use crate::zoo::ir::refill;
            let b = Board::load(&model)?;
            let c = cfg(&config)?;
            let rules = crate::rules::Rules::new(b.model(), &c);
            let base_m = match &base {
                Some(p) => Some(Board::load(p)?),
                None => None,
            };
            let t0 = std::time::Instant::now();
            let mut f = refill::Fills::default();
            for _ in 0..repeat.max(1) {
                f = match mode.as_str() {
                    "full" => refill::full(b.model(), &rules),
                    "delta" => refill::delta(b.model(), &rules, base_m.as_ref().map(|x| x.model())),
                    _ => anyhow::bail!("--mode delta | full"),
                };
            }
            let ms = t0.elapsed().as_secs_f64() * 1e3 / repeat.max(1) as f64;
            let tm = match &truth {
                Some(p) => Some(Board::load(p)?),
                None => None,
            };
            let mut rows = vec![];
            for (zi, z) in b.model().zones.iter().enumerate() {
                if z.teardrop {
                    continue;
                }
                let tz = match &tm {
                    Some(t) => t.model().zones.iter().find(|x| x.net == z.net && x.layers == z.layers && x.priority == z.priority && x.name == z.name && x.outline == z.outline),
                    None => Some(z),
                };
                for l in &z.layers {
                    let empty = vec![];
                    let st = tz.and_then(|t| t.fills.get(l)).unwrap_or(&empty);
                    let nw = f.zones[zi].get(l).unwrap_or(&empty);
                    let (a0, a1) = (refill::area(st), refill::area(nw));
                    let x = refill::xor_area(st, nw);
                    let mut row = json!({"zone": zi, "net": z.net, "layer": l, "priority": z.priority, "truth_area": a0, "area": a1, "xor": x,
                        "xor_pct": if a0 > 0.0 { 100.0 * x / a0 } else { 0.0 }, "truth_pieces": st.len(), "pieces": nw.len()});
                    if pieces > 0 {
                        let f = |v: Vec<(f64, (f64, f64, f64, f64))>| v.into_iter().take(pieces).map(|(a, b)| json!([(a * 1e3).round() / 1e3, [b.0, b.1, b.2, b.3]])).collect::<Vec<_>>();
                        row["truth_only"] = json!(f(refill::diff_pieces(st, nw)));
                        row["refill_only"] = json!(f(refill::diff_pieces(nw, st)));
                    }
                    rows.push(row);
                }
            }
            if let Some(p) = out {
                let m2 = f.apply(b.model());
                write_json(&p, &m2)?;
            }
            println!("{}", serde_json::to_string_pretty(&json!({"ms": ms, "work": f.work, "zones": rows}))?);
        }
        ZooCmd::Fixtures { out } => {
            std::fs::create_dir_all(&out)?;
            for (n, m) in crate::zoo::fixtures::all() {
                write_json(&out.join(format!("{n}.json")), &m)?;
            }
        }
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn run_wrapper_selection() {
        assert_eq!(run_wrap("pathfinder-v1", None).unwrap(), (None, None));
        assert_eq!(run_wrap("pathfinder-v1+w", None).unwrap(), (Some("pathfinder-v1"), Some("std")));
        assert_eq!(run_wrap("pathfinder-v1+w", Some("std2")).unwrap(), (Some("pathfinder-v1"), Some("std2")));
        assert_eq!(run_wrap("pathfinder-v1+w2", None).unwrap(), (Some("pathfinder-v1"), Some("std2")));
        assert_eq!(run_wrap("pathfinder-v1", Some("tidy,@")).unwrap(), (Some("pathfinder-v1"), Some("tidy,@")));
        assert!(run_wrap("pathfinder-v1+w2", Some("std")).is_err());
        // records name the wrapper; the label round-trips through `zoo run --algo`
        let reg = registry();
        for t in ["std", "std2", "escape-flow,@:3,tidy"] {
            let w = arena::wrap_entries(&[reg.get("greedy-lee").unwrap()], arena::wrap_template(t)).unwrap();
            let wn = arena::wrap_of(&w[0]);
            assert_eq!(wn.as_deref(), Some(t));
            let lab = arena::entry_label(&w[0].name, wn.as_deref());
            if t != "escape-flow,@:3,tidy" {
                let (b, tt) = run_wrap(&lab, None).unwrap();
                assert_eq!((b, tt), (Some("greedy-lee"), Some(t)));
            }
        }
    }
}
