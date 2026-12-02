//! The staged board-edit pipeline shared by `kopt route` and `kopt power widen | strips | pour`:
//! where the result goes ([`resolve_target`]: `--out` / `--in-place`, KiCad lock check), writing it
//! ([`write_out`]: backup + atomic replace, or a new file with the input's project files), and for the power edits
//! the whole loop ([`run_edit`]): stage -> op -> `kicad-cli` refill (E56) -> gate against the staged input (KiCad DRC:
//! no new error signature; KiCad unrouted <= the input's; `track_width` length not up) -> `--repair` rounds -> write
//! only on pass (or `--force`).
use serde_json::{json, Value};
use std::path::{Path, PathBuf};

use super::common::{kicad, load_config, say};
use super::Global;
use crate::check::{self, Ctx, Limits, Status, Which};
use crate::config::Config;
use crate::kicad::project::{atomic_copy, backup, check_lock, resolve_board, stage, Work};
use crate::power::edit::{grow_spots, track_width_stats, Freeze};

/// The board the result is written to: the input with `in_place`, else `out` (a `.kicad_pcb` that is not the
/// input). `missing`: the error when neither is given. A KiCad lock on the target fails unless `force` (E43).
pub fn resolve_target(board: &Path, out: Option<&Path>, in_place: bool, force: bool, missing: &str) -> anyhow::Result<PathBuf> {
    let t = if in_place {
        board.to_path_buf()
    } else {
        let o = out.ok_or_else(|| anyhow::anyhow!("{missing}"))?.to_path_buf();
        anyhow::ensure!(o.extension().map(|e| e == "kicad_pcb").unwrap_or(false), "--out must end in .kicad_pcb: {}", o.display());
        let same = o.canonicalize().ok().zip(board.canonicalize().ok()).map(|(x, y)| x == y).unwrap_or(false);
        anyhow::ensure!(!same, "--out is the input board: use --in-place");
        o
    };
    check_lock(&t, force)?;
    Ok(t)
}

/// Write `staged` to `target`: with `in_place` a backup of the input first (returned) and an atomic replace;
/// otherwise a new file, with the input's `.kicad_pro` / `.kicad_dru` copied next to it unless the target directory
/// already has them (E68).
pub fn write_out(board: &Path, staged: &Path, target: &Path, in_place: bool) -> anyhow::Result<Option<PathBuf>> {
    if in_place {
        let bk = backup(board)?;
        atomic_copy(staged, board)?;
        return Ok(Some(bk));
    }
    atomic_copy(staged, target)?;
    let tstem = target.file_stem().map(|s| s.to_string_lossy().to_string()).unwrap_or_default();
    let tdir = target.parent().filter(|d| !d.as_os_str().is_empty()).map(|d| d.to_path_buf()).unwrap_or_else(|| PathBuf::from("."));
    for ext in ["kicad_pro", "kicad_dru"] {
        let src = board.with_extension(ext);
        let dst = tdir.join(format!("{tstem}.{ext}"));
        if src.exists() && !dst.exists() {
            std::fs::copy(&src, &dst)?;
        }
    }
    Ok(None)
}

/// Options of every staged power edit.
#[derive(clap::Args, Debug, Clone, Default)]
pub struct EditArgs {
    /// the board (.kicad_pcb, .kicad_pro or project directory)
    pub board: PathBuf,
    /// write the edited board here (never the input)
    #[arg(long, conflicts_with = "in_place")]
    pub out: Option<PathBuf>,
    /// replace the input board (a backup is kept)
    #[arg(long)]
    pub in_place: bool,
    /// write even when KiCad holds a lock on the target, and even when the gate fails
    #[arg(long)]
    pub force: bool,
    /// skip the KiCad gate (DRC / unrouted against the input)
    #[arg(long)]
    pub no_gate: bool,
    /// work directory (kept); default a temp dir removed on success
    #[arg(long)]
    pub work: Option<PathBuf>,
    #[arg(long)]
    pub keep_work: bool,
}

/// How one edit command runs through [`run_edit`].
pub struct EditSpec<'a> {
    pub command: &'a str,
    /// DRC violation types whose signatures may change (the gate counts them through `track_width` length instead)
    pub allow_types: &'a [&'a str],
    /// skip the kicad-cli refill of the result (the gate's DRC still refills its own copy)
    pub nofill: bool,
    /// repair rounds: the op runs again with the new DRC errors' items as freeze spots
    pub repair: usize,
}

/// What an op sees: the staged input and the output path to write, the gate's context (its base DRC is the staged
/// input's), the round and the freeze spots so far.
pub struct OpIn<'c, 'a> {
    pub staged_in: &'c Path,
    pub out: &'c Path,
    pub ctx: &'c Ctx<'a>,
    pub work: &'c Path,
    pub round: usize,
    pub freeze: &'c [Freeze],
}

/// Stage, run `op` (it writes `OpIn::out`), refill, gate, repair, write. Returns the JSON report and the exit code
/// (0 written / pass, 1 gate failed and not written).
pub fn run_edit(g: &Global, e: &EditArgs, spec: &EditSpec, op: &mut dyn FnMut(&OpIn) -> anyhow::Result<Value>) -> anyhow::Result<(Value, i32)> {
    let t0 = std::time::Instant::now();
    let board = resolve_board(&e.board)?;
    let cfg0 = load_config(g, Some(&board))?;
    let target = resolve_target(&board, e.out.as_deref(), e.in_place, e.force, "give --out OUT.kicad_pcb or --in-place")?;
    let k = kicad(g, &cfg0);
    // the gate tolerates signature churn of the edited types (a split track is a new signature); their length is gated
    let mut cfg: Config = cfg0.clone();
    for t in spec.allow_types {
        if !cfg.gate.allow_drc_types.iter().any(|x| x == t) {
            cfg.gate.allow_drc_types.push(t.to_string());
        }
    }
    let work = Work::new(e.work.as_deref(), e.keep_work)?;
    let stem = board.file_stem().map(|s| s.to_string_lossy().to_string()).unwrap_or_else(|| "board".into());
    let staged_in = stage(&board, None, &work.path("in"), &stem, false)?;
    let gw = work.path("gate");
    std::fs::create_dir_all(&gw)?;
    let mut ctx = Ctx::new(staged_in.clone(), Some(staged_in.clone()), &cfg, &k, gw, Limits { drc_errors_only: true, ..Limits::default() });
    let mut rep = json!({"status": "ok", "command": spec.command, "board": board.display().to_string()});
    let mut freeze: Vec<Freeze> = vec![];
    let mut pass = true;
    let mut staged_out = PathBuf::new();
    let mut rounds = vec![];
    for round in 0..=spec.repair {
        staged_out = stage(&board, None, &work.path(&format!("out{round}")), &stem, false)?;
        // the copy keeps the input's mode: a read-only input must still give a writable staged board
        let mut perm = std::fs::metadata(&staged_out)?.permissions();
        #[allow(clippy::permissions_set_readonly_false)]
        perm.set_readonly(false);
        std::fs::set_permissions(&staged_out, perm)?;
        let res = op(&OpIn { staged_in: &staged_in, out: &staged_out, ctx: &ctx, work: &work.dir, round, freeze: &freeze })?;
        rep["op"] = res;
        if !spec.nofill {
            say(g, "refill (kicad-cli)");
            k.refill(&staged_out, &work.path(&format!("refill{round}.drc.json")))?;
        }
        if e.no_gate {
            break;
        }
        say(g, "gate: KiCad DRC + unrouted against the input");
        ctx.reset_board(staged_out.clone());
        let o = check::run(&ctx, &check::select(&["drc".into(), "unrouted".into()])?, &staged_out, Some(&staged_in));
        pass = o.checks.iter().all(|c| c.status == Status::Pass);
        let mut spots: Vec<(String, f64, f64)> = vec![];
        for c in &o.checks {
            match c.name.as_str() {
                "unrouted" => rep["unrouted"] = json!({"before": c.metrics["base"], "after": c.metrics["unrouted"], "source": c.metrics["source"]}),
                "drc" => rep["drc"] = c.metrics.clone(),
                _ => {}
            }
        }
        if let (Ok(r0), Ok(r1)) = (ctx.drc(Which::Base), ctx.drc(Which::Board)) {
            let (a, b) = (track_width_stats(&r0), track_width_stats(&r1));
            let tw_ok = b.length <= a.length + 1e-6;
            pass &= tw_ok;
            rep["track_width"] = json!({"before": a.count, "after": b.count, "length_before": a.length, "length_after": b.length, "pass": tw_ok, "nets_after": b.nets});
            // repair spots: items of new errors of the gated types; the edited types (track_width) are gated by
            // length as a whole (a split that adds violating length is not a local defect), never spotted
            let mut allow = cfg.check.drc.ignore_types.clone();
            allow.extend(cfg.gate.allow_drc_types.iter().cloned());
            for v in crate::kicad::drc::new_items(&r0, &r1, &allow).iter().filter(|v| v.severity == "error") {
                spots.extend(v.items.iter().filter_map(crate::kicad::drc::item_net_pos));
            }
        }
        rep["gate"] = serde_json::to_value(&o.checks)?;
        rep["gate_pass"] = json!(pass);
        rounds.push(json!({"round": round, "pass": pass, "drc_new": rep["drc"]["new"], "track_width": rep["track_width"]["after"], "freeze": freeze.len()}));
        if pass || round == spec.repair {
            break;
        }
        let grew = grow_spots(&mut freeze, &spots, 0.05);
        if grew == 0 {
            break;
        }
        say(g, format!("repair {}: {grew} new / widened freeze spots at new DRC errors", round + 1));
    }
    rep["rounds"] = json!(rounds);
    rep["freeze"] = json!(freeze);
    if pass || e.force {
        if let Some(bk) = write_out(&board, &staged_out, &target, e.in_place)? {
            rep["backup"] = json!(bk.display().to_string());
        }
        rep["out"] = json!(target.display().to_string());
    } else {
        rep["status"] = json!("gate_fail");
        rep["out"] = Value::Null;
        rep["candidate"] = json!(staged_out.display().to_string());
        let mut w = work;
        w.keep = true;
        rep["work"] = json!(w.dir.display().to_string());
    }
    rep["wall_s"] = json!(t0.elapsed().as_secs_f64());
    Ok((rep, if pass { 0 } else { 1 }))
}

#[cfg(test)]
mod tests {
    use super::*;

    fn tmp(n: &str) -> PathBuf {
        let d = std::env::temp_dir().join(format!("kopt-apply-{n}-{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&d);
        std::fs::create_dir_all(&d).unwrap();
        d
    }

    #[test]
    fn targets_and_locks() {
        let d = tmp("target");
        let b = d.join("r.kicad_pcb");
        std::fs::write(&b, "pcb").unwrap();
        assert_eq!(resolve_target(&b, None, true, false, "m").unwrap(), b);
        assert_eq!(resolve_target(&b, None, false, false, "need out").unwrap_err().to_string(), "need out");
        assert!(resolve_target(&b, Some(&d.join("o.txt")), false, false, "m").is_err(), "not a .kicad_pcb");
        assert!(resolve_target(&b, Some(&b), false, false, "m").is_err(), "the input itself");
        assert_eq!(resolve_target(&b, Some(&d.join("o.kicad_pcb")), false, false, "m").unwrap(), d.join("o.kicad_pcb"));
        std::fs::write(d.join("~r.kicad_pcb.lck"), "").unwrap();
        assert!(resolve_target(&b, None, true, false, "m").is_err(), "locked");
        assert!(resolve_target(&b, None, true, true, "m").is_ok(), "--force");
        std::fs::remove_dir_all(&d).ok();
    }

    #[test]
    fn write_new_file_with_project_or_in_place_with_backup() {
        let d = tmp("write");
        let b = d.join("r.kicad_pcb");
        for (f, t) in [("r.kicad_pcb", "in"), ("r.kicad_pro", "pro"), ("r.kicad_dru", "dru"), ("s.kicad_pcb", "new")] {
            std::fs::write(d.join(f), t).unwrap();
        }
        let o = d.join("out/o.kicad_pcb");
        assert_eq!(write_out(&b, &d.join("s.kicad_pcb"), &o, false).unwrap(), None);
        assert_eq!(std::fs::read_to_string(&o).unwrap(), "new");
        assert_eq!(std::fs::read_to_string(d.join("out/o.kicad_dru")).unwrap(), "dru");
        assert_eq!(std::fs::read_to_string(&b).unwrap(), "in", "input untouched");
        let bk = write_out(&b, &d.join("s.kicad_pcb"), &b, true).unwrap().unwrap();
        assert_eq!(std::fs::read_to_string(&bk).unwrap(), "in");
        assert_eq!(std::fs::read_to_string(&b).unwrap(), "new");
        std::fs::remove_dir_all(&d).ok();
    }
}
