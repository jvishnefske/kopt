//! `kopt power rules | widen | strips | pour` (P4): IPC-2221 width rules into the board's `.kicad_dru`, and the
//! staged power edits (stage -> pcbnew helper op -> kicad-cli refill -> gate against the staged input -> repair ->
//! write; [`super::apply::run_edit`]).
//!
//! ```text
//! kopt power rules  BOARD [--stackup jlc-6l] [--dt 10] [--out X.kicad_dru | --in-place]
//! kopt power widen  BOARD (--out O | --in-place) [--nets RE] [--split] [--repair N]
//! kopt power strips BOARD (--out O | --in-place) [--cap-outer 3.4] [--cap-inner 1.2] [--prio0 40] [--carve RE]
//! kopt power pour   BOARD --spec SPEC.json (--out O | --in-place) [--unfill] [--nofill] [--analyze CL.json]
//! kopt power pour   BOARD --analyze CL.json                  (neck report only; nothing written)
//! ```
use clap::{Args, Subcommand};
use serde_json::{json, Value};
use std::path::PathBuf;

use super::apply::{run_edit, EditArgs, EditSpec};
use super::common::{kicad, load_config, say, write_json};
use super::Global;
use crate::check::Which;
use crate::config::rx;
use crate::kicad::project::{backup, check_lock, resolve_board, stage, Work};
use crate::power::{edit, ipc::Stackup, pour, rules, strips, widen};

#[derive(Args, Debug)]
pub struct PowerArgs {
    #[command(subcommand)]
    pub cmd: PowerCmd,
}

#[derive(Subcommand, Debug)]
pub enum PowerCmd {
    /// write IPC-2221 minimum-width rules per rail into the board's .kicad_dru (a marked generated block)
    Rules(RulesArgs),
    /// split power tracks at courtyards and widen them to the rule width (or the widest legal width)
    Widen(WidenArgs),
    /// turn width-violating power track runs into zone strips
    Strips(StripsArgs),
    /// add power pours / stitching vias / tracks from a spec; neck report (--analyze)
    Pour(PourArgs),
}

#[derive(Args, Debug)]
pub struct RulesArgs {
    /// the board (.kicad_pcb, .kicad_pro or project directory); its .kicad_dru is the input
    pub board: PathBuf,
    /// stackup preset (jlc-6l | 1oz | 2oz-outer); default [stackup]
    #[arg(long)]
    pub stackup: Option<String>,
    /// temperature rise, C, for every rail (default: the rail's dt, else [power] dt)
    #[arg(long)]
    pub dt: Option<f64>,
    /// write the .kicad_dru with the generated block here
    #[arg(long, conflicts_with = "in_place")]
    pub out: Option<PathBuf>,
    /// replace the board's .kicad_dru (a backup is kept)
    #[arg(long)]
    pub in_place: bool,
    /// write even when KiCad holds a lock on the project
    #[arg(long)]
    pub force: bool,
}

#[derive(Args, Debug)]
pub struct WidenArgs {
    #[command(flatten)]
    pub e: EditArgs,
    /// only nets matching (anchored regex, @file)
    #[arg(long)]
    pub nets: Option<String>,
    /// split power tracks at courtyard crossings first (the in-courtyard neck becomes its own segment)
    #[arg(long)]
    pub split: bool,
    /// repair rounds: tracks at new DRC errors keep their width, then the gate runs again
    #[arg(long, default_value_t = 3)]
    pub repair: usize,
    #[arg(long)]
    pub stackup: Option<String>,
    #[arg(long)]
    pub dt: Option<f64>,
}

#[derive(Args, Debug)]
pub struct StripsArgs {
    #[command(flatten)]
    pub e: EditArgs,
    /// strip width cap on outer layers, mm
    #[arg(long, default_value_t = 3.4)]
    pub cap_outer: f64,
    /// strip width cap on inner layers, mm
    #[arg(long, default_value_t = 1.2)]
    pub cap_inner: f64,
    /// priority of the first strip zone (each strip gets its own)
    #[arg(long, default_value_t = 40)]
    pub prio0: i64,
    /// gap to other-net zone outlines, mm
    #[arg(long, default_value_t = 0.2)]
    pub gap: f64,
    /// zones (name regex) the strips overlap instead of avoiding (a lower-priority background plane)
    #[arg(long)]
    pub carve: Option<String>,
    /// repair rounds: strips at new DRC errors are dropped (their tracks stay), then the gate runs again
    #[arg(long, default_value_t = 3)]
    pub repair: usize,
}

#[derive(Args, Debug)]
pub struct PourArgs {
    #[command(flatten)]
    pub e: EditArgs,
    /// the build spec (JSON: del_uuids, del_tracks, tracks, vias, via_fields, zones)
    #[arg(long)]
    pub spec: Option<PathBuf>,
    /// neck report: fill islands and copper cross-sections along centre lines (CL.json), on the result (or, without
    /// --spec, on the board)
    #[arg(long)]
    pub analyze: Option<PathBuf>,
    /// unfill every zone before adding vias (stale fills re-net new free vias on save, E71)
    #[arg(long)]
    pub unfill: bool,
    /// no kicad-cli refill of the result
    #[arg(long)]
    pub nofill: bool,
}

pub fn run(g: &Global, a: PowerArgs) -> anyhow::Result<i32> {
    match a.cmd {
        PowerCmd::Rules(r) => run_rules(g, r),
        PowerCmd::Widen(w) => run_widen(g, w),
        PowerCmd::Strips(s) => run_strips(g, s),
        PowerCmd::Pour(p) => run_pour(g, p),
    }
}

fn print(g: &Global, rep: &Value, lines: &[String]) -> anyhow::Result<()> {
    if g.json {
        println!("{}", serde_json::to_string_pretty(rep)?);
    } else {
        for l in lines {
            println!("{l}");
        }
    }
    Ok(())
}

fn run_rules(g: &Global, a: RulesArgs) -> anyhow::Result<i32> {
    let board = resolve_board(&a.board)?;
    let cfg = load_config(g, Some(&board))?;
    let st = Stackup::of(&cfg.stackup, a.stackup.as_deref())?;
    let name = a.stackup.clone().or_else(|| cfg.stackup.preset.clone()).unwrap_or_else(|| "default (1 oz outer / 0.5 oz inner)".into());
    let gs = rules::groups(&cfg, &st, a.dt)?;
    anyhow::ensure!(!gs.is_empty(), "no [power.rails.*] with a current (and rules != false) in the config");
    let block = rules::block(&cfg, &st, &name, a.dt)?;
    let dru = board.with_extension("kicad_dru");
    let existing = std::fs::read_to_string(&dru).ok();
    let text = rules::splice(existing.as_deref(), &block)?;
    let mut rep = json!({"status": "ok", "board": board.display().to_string(), "stackup": name, "outer_mil": st.outer_mil, "inner_mil": st.inner_mil,
        "groups": gs.iter().map(|g| json!({"current": g.current, "dt": g.dt, "outer": g.outer, "inner": g.inner, "nets": g.nets.iter().map(|n| &n.1).collect::<Vec<_>>()})).collect::<Vec<_>>()});
    let target = if a.in_place { Some(dru.clone()) } else { a.out.clone() };
    match &target {
        Some(t) => {
            if a.in_place {
                check_lock(&board, a.force)?;
                if dru.exists() {
                    rep["backup"] = json!(backup(&dru)?.display().to_string());
                }
            }
            let tmp = t.with_extension("kicad_dru.kopt-tmp");
            std::fs::write(&tmp, &text)?;
            std::fs::rename(&tmp, t)?;
            rep["out"] = json!(t.display().to_string());
            rep["changed"] = json!(existing.as_deref() != Some(text.as_str()));
        }
        None => rep["out"] = Value::Null,
    }
    if g.json {
        println!("{}", serde_json::to_string_pretty(&rep)?);
    } else if target.is_none() {
        print!("{block}");
    } else {
        for x in &gs {
            println!("{:>5.2} A dT {:>4}: outer {:.2} / inner {:.2} mm  {}", x.current, x.dt, x.outer, x.inner, x.nets.iter().map(|n| n.1.as_str()).collect::<Vec<_>>().join(", "));
        }
        println!("-> {}", target.as_ref().map(|t| t.display().to_string()).unwrap_or_default());
    }
    Ok(0)
}

fn gate_line(rep: &Value) -> String {
    format!(
        "{}: track_width {} -> {} ({} -> {} mm), DRC new errors {}, unrouted {} -> {}, {:.0} s{}",
        rep["status"].as_str().unwrap_or("?"),
        rep["track_width"]["before"],
        rep["track_width"]["after"],
        rep["track_width"]["length_before"],
        rep["track_width"]["length_after"],
        rep["drc"]["new"],
        rep["unrouted"]["before"],
        rep["unrouted"]["after"],
        rep["wall_s"].as_f64().unwrap_or(0.0),
        rep["out"].as_str().map(|o| format!(" -> {o}")).or_else(|| rep["candidate"].as_str().map(|c| format!("; not written (candidate {c})"))).unwrap_or_default()
    )
}

fn run_widen(g: &Global, a: WidenArgs) -> anyhow::Result<i32> {
    let board = resolve_board(&a.e.board)?;
    let cfg = load_config(g, Some(&board))?;
    let st = Stackup::of(&cfg.stackup, a.stackup.as_deref())?;
    let re = a.nets.as_deref().map(rx).transpose()?;
    let targets = edit::targets(&cfg, &st, a.dt, re.as_ref())?;
    anyhow::ensure!(!targets.is_empty(), "no ruled rails (with --nets) in the config: nothing to widen");
    let spec = EditSpec { command: "power widen", allow_types: &["track_width"], nofill: false, repair: a.repair };
    let mut op = |i: &super::apply::OpIn| -> anyhow::Result<Value> {
        let job = i.work.join(format!("widen{}.json", i.round));
        write_json(&job, &widen::job(&targets, a.split, widen::Clear::default(), i.freeze))?;
        say(g, format!("widen {} nets{}{}", targets.len(), if a.split { ", split at courtyards" } else { "" }, if i.freeze.is_empty() { String::new() } else { format!(", {} freeze spots", i.freeze.len()) }));
        i.ctx.kicad.helper()?.call("power_widen", &[i.staged_in, &job, i.out])
    };
    let (rep, code) = run_edit(g, &a.e, &spec, &mut op)?;
    let mut lines = widen::summary(&rep["op"]);
    lines.push(format!("split {} segments, widened {}, frozen {}", rep["op"]["split"], rep["op"]["widened"], rep["op"]["frozen"]));
    lines.push(gate_line(&rep));
    print(g, &rep, &lines)?;
    Ok(code)
}

fn run_strips(g: &Global, a: StripsArgs) -> anyhow::Result<i32> {
    let carve = a.carve.as_deref().map(|c| regex::Regex::new(c).map_err(|e| anyhow::anyhow!("--carve {c}: {e}"))).transpose()?;
    let o = strips::Opts { cap_outer: a.cap_outer, cap_inner: a.cap_inner, prio0: a.prio0, gap: a.gap, carve };
    let spec = EditSpec { command: "power strips", allow_types: &["track_width"], nofill: false, repair: a.repair };
    let mut op = |i: &super::apply::OpIn| -> anyhow::Result<Value> {
        // the KiCad DRC of the staged input (the gate's base report) names the violating tracks
        say(g, "DRC of the input (track_width violations)");
        let want = edit::track_width_want(&i.ctx.drc(Which::Base)?);
        say(g, format!("strips: {} track_width tracks", want.len()));
        let job = i.work.join(format!("strips{}.json", i.round));
        write_json(&job, &strips::job(&want, &o, i.freeze, &std::fs::read_to_string(i.staged_in)?))?;
        i.ctx.kicad.helper()?.call("power_strips", &[i.staged_in, &job, i.out])
    };
    let (rep, code) = run_edit(g, &a.e, &spec, &mut op)?;
    let mut lines: Vec<String> = strips::per_net(&rep["op"]).iter().map(|(n, (z, s, l))| format!("{n}: {z} strips, {s} tracks, {l:.2} mm")).collect();
    lines.push(format!("tracks removed {}, zones {}, frozen clusters {}", rep["op"]["removed"], rep["op"]["zones"], rep["op"]["frozen"].as_array().map(|v| v.len()).unwrap_or(0)));
    lines.push(gate_line(&rep));
    print(g, &rep, &lines)?;
    Ok(code)
}

fn run_pour(g: &Global, a: PourArgs) -> anyhow::Result<i32> {
    let Some(spec_p) = a.spec.clone() else {
        // analyze-only: refill a staged copy with kicad-cli (E56), then the neck report
        let cl = a.analyze.clone().ok_or_else(|| anyhow::anyhow!("give --spec SPEC.json and/or --analyze CL.json"))?;
        anyhow::ensure!(a.e.out.is_none() && !a.e.in_place, "--analyze without --spec writes no board: drop --out / --in-place");
        let board = resolve_board(&a.e.board)?;
        let cfg = load_config(g, Some(&board))?;
        let k = kicad(g, &cfg);
        let work = Work::new(a.e.work.as_deref(), a.e.keep_work)?;
        let stem = board.file_stem().map(|s| s.to_string_lossy().to_string()).unwrap_or_else(|| "board".into());
        let s = stage(&board, None, &work.path("in"), &stem, false)?;
        say(g, "refill (kicad-cli)");
        k.refill(&s, &work.path("refill.drc.json"))?;
        let res = k.helper()?.call("power_analyze", &[&s, &cl, &work.path("analyze.json")])?;
        print(g, &json!({"status": "ok", "board": board.display().to_string(), "analyze": res}), &pour::analyze_summary(&res))?;
        return Ok(0);
    };
    let sp = pour::Spec::load(&spec_p)?;
    let counts = sp.counts();
    let spec = EditSpec { command: "power pour", allow_types: &[], nofill: a.nofill, repair: 0 };
    let mut op = |i: &super::apply::OpIn| -> anyhow::Result<Value> {
        let job = i.work.join("pour.json");
        write_json(&job, &sp)?;
        say(g, format!("pour: {counts:?}"));
        let unfill = std::path::Path::new("--unfill");
        let mut args: Vec<&std::path::Path> = vec![i.staged_in, &job, i.out];
        if a.unfill {
            args.push(unfill);
        }
        i.ctx.kicad.helper()?.call("power_pour", &args)
    };
    let (mut rep, code) = run_edit(g, &a.e, &spec, &mut op)?;
    if let Some(cl) = &a.analyze {
        // on the written board when there is one, else on the gate candidate (kicad-cli fills either way)
        let b = rep["out"].as_str().or(rep["candidate"].as_str()).map(PathBuf::from);
        if let Some(b) = b {
            let cfg = load_config(g, Some(&b))?;
            let k = kicad(g, &cfg);
            let work = Work::new(None, false)?;
            let s = stage(&b, None, &work.path("an"), "board", false)?;
            k.refill(&s, &work.path("refill.drc.json"))?;
            rep["analyze"] = k.helper()?.call("power_analyze", &[&s, cl, &work.path("analyze.json")])?;
        }
    }
    let mut lines = vec![format!(
        "deleted {} ({} mm), vias {}, tracks {}, zones {}, legality problems {}",
        rep["op"]["deleted"],
        rep["op"]["deleted_mm"],
        rep["op"]["vias"],
        rep["op"]["tracks"],
        rep["op"]["zones"].as_array().map(|v| v.len()).unwrap_or(0),
        rep["op"]["problems"].as_array().map(|v| v.len()).unwrap_or(0)
    )];
    for f in rep["op"]["via_fields"].as_array().into_iter().flatten() {
        lines.push(format!("via field {} {}: {}/{}", f["name"].as_str().unwrap_or(""), f["net"].as_str().unwrap_or(""), f["placed"], f["n"]));
    }
    lines.extend(pour::analyze_summary(&rep["analyze"]));
    lines.push(gate_line(&rep));
    print(g, &rep, &lines)?;
    Ok(code)
}

#[cfg(test)]
mod tests {
    use super::super::Cli;
    use clap::Parser;

    #[test]
    fn parses_power_commands() {
        let p = |s: &str| Cli::try_parse_from(s.split_whitespace());
        assert!(p("kopt power rules b.kicad_pcb --stackup jlc-6l --dt 10 --out x.kicad_dru").is_ok());
        assert!(p("kopt power rules b.kicad_pcb --in-place --out x.kicad_dru").is_err());
        assert!(p("kopt power widen b.kicad_pcb --out o.kicad_pcb --nets +VIN --split --repair 2 --work w").is_ok());
        assert!(p("kopt power strips b.kicad_pcb --in-place --cap-outer 3.4 --cap-inner 1.2 --prio0 40 --carve PWR_PLANE_L4").is_ok());
        assert!(p("kopt power pour b.kicad_pcb --spec s.json --out o.kicad_pcb --unfill --nofill --analyze cl.json").is_ok());
        assert!(p("kopt power pour b.kicad_pcb --analyze cl.json").is_ok());
    }
}
