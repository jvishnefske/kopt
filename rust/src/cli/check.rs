//! `kopt check` and `kopt gate`.
use clap::Args;
use std::path::{Path, PathBuf};

use super::common::{kicad, load_config, say};
use super::Global;
use crate::check::{self, Ctx, Limits, Outcome};
use crate::kicad::project::{resolve_board, stage, Work};

#[derive(Args, Debug)]
pub struct CheckArgs {
    /// the board (.kicad_pcb, .kicad_pro or project directory); only read, checks run on a copy
    pub board: Option<PathBuf>,
    /// checks to run: names or `all` (drc, parity, unrouted); see --list
    #[arg(default_value = "all")]
    pub checks: Vec<String>,
    /// compare against this board (DRC: no new violation signatures; unrouted: <= the base's)
    #[arg(long)]
    pub base: Option<PathBuf>,
    #[arg(long)]
    pub max_unrouted: Option<usize>,
    /// with --base: only new DRC errors fail (new warnings are reported), as `kopt route` gates
    #[arg(long)]
    pub drc_errors_only: bool,
    /// list the registered checks
    #[arg(long)]
    pub list: bool,
    /// `length`: the rule pack (TOML with `[length]` / `[[length.group]]`, e.g. rules/ddr3-imx6.toml); default
    /// `[check.length] rules`, else the config's `[length]`
    #[arg(long)]
    pub rules: Option<PathBuf>,
    /// keep the staged copies and reports here
    #[arg(long)]
    pub work: Option<PathBuf>,
}

#[derive(Args, Debug)]
pub struct GateArgs {
    /// the final board
    pub board: PathBuf,
    /// the live / base board (alias --live)
    #[arg(long, alias = "live")]
    pub base: PathBuf,
    /// most unrouted connections on the final board (default [gate] max_unrouted, else 0)
    #[arg(long)]
    pub max_unrouted: Option<usize>,
    /// checks (default [gate] checks)
    #[arg(long, value_delimiter = ',')]
    pub checks: Vec<String>,
    #[arg(long)]
    pub work: Option<PathBuf>,
}

/// Stage `board` (and `base`, with the base's own project files) into `work`, run `names`.
pub fn run_checks(g: &Global, board: &Path, base: Option<&Path>, names: &[String], limits: Limits, work: Option<&Path>, rules: Option<&Path>) -> anyhow::Result<(Outcome, i32)> {
    let board = resolve_board(board)?;
    let base = base.map(resolve_board).transpose()?;
    let mut cfg = load_config(g, Some(&board))?;
    if let Some(r) = rules {
        anyhow::ensure!(r.exists(), "--rules {}: no such file", r.display());
        cfg.check.length.rules = Some(std::path::absolute(r)?.display().to_string());
    }
    let k = kicad(g, &cfg);
    let w = Work::new(work, false)?;
    let stem = board.file_stem().map(|s| s.to_string_lossy().to_string()).unwrap_or_else(|| "board".into());
    let sb = stage(&board, None, &w.path("board"), &stem, true)?;
    let sbase = match &base {
        Some(b) => Some(stage(b, None, &w.path("base"), &b.file_stem().map(|s| s.to_string_lossy().to_string()).unwrap_or_else(|| "base".into()), true)?),
        None => None,
    };
    let checks = check::select(names)?;
    say(g, format!("checking {} ({})", board.display(), checks.iter().map(|c| c.name()).collect::<Vec<_>>().join(", ")));
    let ctx = Ctx::new(sb, sbase, &cfg, &k, w.dir.clone(), limits);
    let o = check::run(&ctx, &checks, &board, base.as_deref());
    let code = o.exit_code();
    if g.json {
        println!("{}", serde_json::to_string_pretty(&o)?);
    } else {
        print!("{}", check::render(&o));
    }
    Ok((o, code))
}

pub fn run_check(g: &Global, a: CheckArgs) -> anyhow::Result<i32> {
    if a.list {
        for c in check::registry() {
            println!("{:<9} {}{}", c.name(), if c.in_all() { "[all] " } else { "" }, c.about());
        }
        return Ok(0);
    }
    let board = a.board.ok_or_else(|| anyhow::anyhow!("kopt check BOARD [CHECKS..]"))?;
    Ok(run_checks(g, &board, a.base.as_deref(), &a.checks, Limits { max_unrouted: a.max_unrouted, gate: false, drc_errors_only: a.drc_errors_only }, a.work.as_deref(), a.rules.as_deref())?.1)
}

pub fn run_gate(g: &Global, a: GateArgs) -> anyhow::Result<i32> {
    let names = if a.checks.is_empty() { load_config(g, Some(&a.board))?.gate.checks } else { a.checks };
    Ok(run_checks(g, &a.board, Some(&a.base), &names, Limits { max_unrouted: a.max_unrouted, gate: true, ..Limits::default() }, a.work.as_deref(), None)?.1)
}
