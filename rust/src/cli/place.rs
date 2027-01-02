//! `kopt place BOARD`: placement optimisation alone (the `place-opt` stage), delivered like a route.
//!
//! 1. stage and extract the board as `kopt route` does;
//! 2. run `place-opt` in the arena (guarded: legality, never worse);
//! 3. report what moved, the critical loops before and after, the wirelength and how full the board is;
//! 4. write-back (footprint moves only), apply with pcbnew on a staged copy, KiCad refill, gate against the input
//!    (no new DRC error, unrouted not above the input's), then `--out` / `--in-place`.
//!
//! `--no-apply` stops after the report (a dry run; with `--emit-edits E.json` the moves are written for the
//! plugin). The board outline is never changed.
use clap::Args;
use serde_json::json;
use std::path::PathBuf;
use std::sync::Arc;

use super::common::{kicad, load_config, parse_duration, say, write_json};
use super::route::{deliver, out_target, Deliver};
use super::Global;
use crate::kicad::project::{resolve_board, stage, Work};
use crate::model::Model;
use crate::zoo::arena::{self, BudgetSpec, RunCfg};
use crate::zoo::guard::NeverWorse;
use crate::zoo::registry::registry;
use crate::zoo::{Board, IrCache};

#[derive(Args, Debug, Clone)]
pub struct PlaceArgs {
    /// the board (.kicad_pcb, .kicad_pro or project directory)
    pub board: PathBuf,
    /// largest distance of a part from where it is, mm (default [place] max_move, else [gate] max_move)
    #[arg(long)]
    pub max_move: Option<f64>,
    /// also try the other 90 degree orientations (default [place] rotate)
    #[arg(long)]
    pub rotate: bool,
    /// extra space of the pre-optimisation: the board is virtually enlarged by this factor while the parts sort
    /// themselves, then compacted and legalised; 1 = off (default [place] extra_space, else 1.5)
    #[arg(long)]
    pub extra_space: Option<f64>,
    /// only these footprints may move (anchored regex on the reference; default [place] movable)
    #[arg(long)]
    pub movable: Option<String>,
    /// work units: size (default), auto or a number such as 2e8
    #[arg(long)]
    pub budget: Option<String>,
    /// wall-clock deadline (90, 60s, 2m)
    #[arg(long, value_parser = parse_duration)]
    pub time: Option<f64>,
    #[arg(long)]
    pub seed: Option<u64>,
    /// write the placed board here (never the input)
    #[arg(long, conflicts_with = "in_place")]
    pub out: Option<PathBuf>,
    /// replace the input board (a backup is kept)
    #[arg(long)]
    pub in_place: bool,
    /// write even when KiCad holds a lock on the target, and even when the gate fails
    #[arg(long)]
    pub force: bool,
    /// also write the write-back edits JSON (the footprint moves) here
    #[arg(long)]
    pub emit_edits: Option<PathBuf>,
    /// stop after the report: no board is written (a dry run)
    #[arg(long)]
    pub no_apply: bool,
    /// skip the KiCad gate (DRC / unrouted)
    #[arg(long)]
    pub no_gate: bool,
    /// also write the placement report (moves, loops before / after, perimeter, usage) as JSON here
    #[arg(long)]
    pub report: Option<PathBuf>,
    /// work directory (kept); default a temp dir removed on success
    #[arg(long)]
    pub work: Option<PathBuf>,
    #[arg(long)]
    pub keep_work: bool,
    /// constrained decoupling-capacitor placement instead of the optimisation: the `[decap]` parts move to the
    /// nearest legal spot clear of the reserved BGA escape pockets, short loop to their rail, stubs / plane vias
    /// (the `decap-place` stage)
    #[arg(long)]
    pub decap: bool,
}

/// The config with the command's flags over `[place]`.
pub fn with_flags(mut cfg: crate::config::Config, a: &PlaceArgs) -> anyhow::Result<crate::config::Config> {
    if a.max_move.is_some() {
        cfg.place.max_move = a.max_move;
    }
    if a.rotate {
        cfg.place.rotate = Some(true);
    }
    if a.extra_space.is_some() {
        cfg.place.extra_space = a.extra_space;
    }
    if a.movable.is_some() {
        cfg.place.movable = a.movable.clone();
    }
    cfg.validate()?;
    Ok(cfg)
}

/// One line per class of loops, before -> after, and the totals (stderr progress of `kopt place`).
pub fn summary_line(pr: &serde_json::Value) -> String {
    format!(
        "{} parts moved ({} rotated; {} mm in total, at most {} mm); HPWL {} -> {} mm; critical loops {} -> {} mm, {} -> {} mm2 (cost {} -> {}); board {:.1} % full on the front, {:.1} % on the back",
        pr["moved"],
        pr["rotated"],
        pr["total_mm"],
        pr["max_mm"],
        pr["hpwl_mm"][0],
        pr["hpwl_mm"][1],
        pr["loops"]["before"]["total"]["length_mm"],
        pr["loops"]["after"]["total"]["length_mm"],
        pr["loops"]["before"]["total"]["area_mm2"],
        pr["loops"]["after"]["total"]["area_mm2"],
        pr["loops"]["before"]["total"]["cost"],
        pr["loops"]["after"]["total"]["cost"],
        100.0 * pr["perimeter"]["usage"]["fill_front"].as_f64().unwrap_or(0.0),
        100.0 * pr["perimeter"]["usage"]["fill_back"].as_f64().unwrap_or(0.0)
    )
}

pub fn run(g: &Global, a: PlaceArgs) -> anyhow::Result<i32> {
    let t0 = std::time::Instant::now();
    let board = resolve_board(&a.board)?;
    let cfg = with_flags(load_config(g, Some(&board))?, &a)?;
    let budget_s = a.budget.clone().unwrap_or_else(|| cfg.route.budget.clone());
    let wall = a.time.or(cfg.route.wall);
    let seed = a.seed.unwrap_or(cfg.route.seed);
    let spec = BudgetSpec::parse(&budget_s)?;
    let name = if a.decap { "decap-place" } else { "place-opt" };
    anyhow::ensure!(!a.decap || cfg.decap.is_some(), "--decap needs a [decap] section in kopt.toml");
    let entry = registry().get(name).ok_or_else(|| anyhow::anyhow!("the {name} stage is not registered"))?;
    let target = out_target(&board, a.no_apply, a.in_place, a.out.as_ref(), a.force)?;

    let k = kicad(g, &cfg);
    let work = Work::new(a.work.as_deref(), a.keep_work)?;
    let stem = board.file_stem().map(|s| s.to_string_lossy().to_string()).unwrap_or_else(|| "board".into());
    let staged_in = stage(&board, None, &work.path("in"), &stem, false)?;
    say(g, format!("extract {}", board.display()));
    let raw_p = work.path("raw.json");
    k.helper()?.extract(&staged_in, &raw_p)?;
    let b = Board::load(&raw_p)?;
    let kraw = Model::load(&raw_p)?;
    let units = spec.units_of(&b);

    let p = crate::placement::PlaceParams::new(&cfg)?;
    if a.decap {
        say(g, format!("place: decap-place ([decap] parts {}), budget {budget_s} = {units} units", cfg.decap.as_ref().and_then(|d| d.parts.clone()).unwrap_or_default()));
    } else {
        say(g, format!("place: place-opt, max_move {} mm, extra_space {}, rotate {}, budget {budget_s} = {units} units, seed {seed}", p.max_move, p.extra_space, p.rotate));
    }
    let rc = RunCfg { cfg: Arc::new(cfg.clone()), budget: units, wall_s: wall, never_worse: NeverWorse::Soft };
    let ir = Arc::new(IrCache::new());
    let (rec, out_b, _raw) = arena::run_one(entry, &stem, &b, seed, &rc, &ir);
    anyhow::ensure!(!rec.failed, "the {name} run failed: {:?}", rec.events);

    let pr = crate::placement::report(b.model(), out_b.model(), &cfg)?;
    say(g, format!("place: {} in {:.1} s", summary_line(&pr), rec.wall_s));
    if let Some(rp) = &a.report {
        write_json(rp, &pr)?;
    }
    let text = pr["text"].as_str().unwrap_or("").to_string();
    let stage_events: Vec<&serde_json::Value> = rec.log.iter().filter(|e| e["event"] == json!("place")).collect();
    if a.decap {
        for e in &stage_events {
            for pt in e["kv"]["parts"].as_array().into_iter().flatten() {
                say(g, format!("decap: {pt}"));
            }
        }
    }
    let rep = json!({"status": "ok", "board": board.display().to_string(), "preset": "place", "entry": name, "budget": budget_s, "units": units, "used": rec.used, "seed": seed, "wall": wall,
        "board_in": rec.board_in, "board_out": rec.board_out, "route_s": rec.wall_s, "illegal": rec.score.illegal, "place": pr, "stage": stage_events});
    let d = Deliver { target, in_place: a.in_place, force: a.force, emit_edits: a.emit_edits.clone(), no_apply: a.no_apply, no_gate: a.no_gate, repair: 0, revert_only: true };
    let (code, rep) = deliver(g, &d, &cfg, &k, work, &board, &stem, &staged_in, &b, &kraw, out_b.model(), None, seed, rep, t0)?;
    if !g.json {
        print!("{text}");
    }
    super::route::finish(g, rep, code)
}

#[cfg(test)]
mod tests {
    use super::*;
    use clap::Parser;

    #[derive(Parser)]
    struct W {
        #[command(flatten)]
        a: PlaceArgs,
    }

    #[test]
    fn flags_override_the_place_section() {
        let a = W::try_parse_from("x b.kicad_pcb --max-move 12 --rotate --extra-space 2 --movable C.* --no-apply".split_whitespace()).unwrap().a;
        let c = with_flags(crate::config::Config::parse("[place]\nmax_move = 3\nextra_space = 1.2\n").unwrap(), &a).unwrap();
        let p = crate::placement::PlaceParams::new(&c).unwrap();
        assert_eq!((p.max_move, p.rotate, p.extra_space), (12.0, true, 2.0));
        assert!(p.movable.is_match("C7") && !p.movable.is_match("R7"));
        // without flags the section stands; a bad flag is an error before any work
        let a = W::try_parse_from("x b.kicad_pcb --out o.kicad_pcb".split_whitespace()).unwrap().a;
        let c = with_flags(crate::config::Config::parse("[place]\nmax_move = 3\n").unwrap(), &a).unwrap();
        assert_eq!(crate::placement::PlaceParams::new(&c).unwrap().max_move, 3.0);
        let a = W::try_parse_from("x b.kicad_pcb --extra-space 0.2 --no-apply".split_whitespace()).unwrap().a;
        assert!(with_flags(crate::config::Config::default(), &a).is_err());
        assert!(W::try_parse_from("x b.kicad_pcb --out o.kicad_pcb --in-place".split_whitespace()).is_err());
    }

    #[test]
    fn summary_line_reads_the_report() {
        let m = crate::placement::loops::tests::buck_board(false);
        let pr = crate::placement::report(&m, &m, &crate::config::Config::default()).unwrap();
        let s = summary_line(&pr);
        assert!(s.starts_with("0 parts moved (0 rotated; 0.0 mm in total") && s.contains("critical loops") && s.contains("% full on the front"), "{s}");
    }
}
