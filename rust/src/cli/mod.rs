//! The `kopt` command line (clap derive).
//!
//! ```text
//! kopt [--config kopt.toml] [--kicad-cli P] [--kicad-python P] [--json] [--quiet] <cmd>
//!   route   BOARD [--preset best|fast|classic] [--budget size|auto|N] [--time 60s] [--nets RE] [--seed N]
//!                 (--out OUT.kicad_pcb | --in-place) [--force] [--emit-edits E.json] [--no-apply] [--no-gate]
//!                 [--spread] [--place] [--rubber-band] [--rubber-band-parts]
//!   place   BOARD [--max-move MM] [--rotate] [--extra-space F] [--movable RE] (--out OUT | --in-place | --no-apply)
//!                 [--report R.json]                          (placement optimisation: `place-opt`)
//!   check   BOARD [drc|parity|unrouted|reload|sides|vias|moves|length|power|bom|loops|perimeter|all ...] [--base BASE] [--list]
//!                 [--rules rules/ddr3-imx6.toml]                     (length: the rule pack)
//!   gate    BOARD --base BASE [--max-unrouted N]     (= the [gate] checks against a base; final_gate.py)
//!   inspect BOARD [--model-out M.json] [--tools]
//!   init    BOARD [--force]                          (writes <board dir>/kopt.toml)
//!   config  [--schema] | show | check [FILE]
//!   tune    BOARD [--group NAME,..|all] [--rules FILE] (--out OUT | --in-place) [--layers L,..] [--no-gate]
//!   power   rules|widen|strips|pour BOARD ...         (P4: IPC-2221 rules, widen, zone strips, pours)
//!   zoo ...                                          (the router zoo engine: list, run, battle, writeback, ...)
//!   legacy ...                                       (the pre-zoo engine commands of `kopt-rs`)
//! ```
//! Exit codes: 0 ok / pass, 1 a gate or check failed, 2 an error (bad input, KiCad failed, not implemented).
//! Invoked as `kopt-rs` (the one-release alias), the legacy top-level tree is parsed instead.
use clap::{Args, Parser, Subcommand};
use std::path::PathBuf;

pub mod apply;
pub mod check;
pub mod common;
pub mod config;
pub mod init;
pub mod inspect;
pub mod legacy;
pub mod place;
pub mod power;
pub mod route;
pub mod tune;

#[derive(Parser)]
#[command(name = "kopt", version, about = "kopt: KiCad PCB autorouter (router zoo presets, KiCad-checked write-back)", propagate_version = true)]
pub struct Cli {
    #[command(flatten)]
    pub global: Global,
    #[command(subcommand)]
    pub cmd: Cmd,
}

/// Options of every command.
#[derive(Args, Debug, Clone, Default)]
pub struct Global {
    /// kopt.toml (default: <board dir>/kopt.toml when it exists)
    #[arg(long, global = true)]
    pub config: Option<PathBuf>,
    /// kicad-cli executable (default: $KICAD_CLI, PATH, KiCad installs, nix)
    #[arg(long, global = true)]
    pub kicad_cli: Option<PathBuf>,
    /// a Python that imports pcbnew (default: $KICAD_PYTHON, the kopt flake env, derived from kicad-cli)
    #[arg(long, global = true)]
    pub kicad_python: Option<PathBuf>,
    /// honour tool locations ([kicad] cli / python / pythonpath) from an auto-discovered project kopt.toml (by
    /// default only --config FILE, the user config ~/.config/kopt/config.toml and the environment may name programs)
    #[arg(long, global = true)]
    pub trust_project_config: bool,
    /// one JSON object on stdout instead of text
    #[arg(long, global = true)]
    pub json: bool,
    /// no progress on stderr
    #[arg(long, short, global = true)]
    pub quiet: bool,
}

#[derive(Subcommand)]
#[allow(clippy::large_enum_variant)]
pub enum Cmd {
    /// route a board end to end: extract, zoo preset, write-back, KiCad refill, DRC / unrouted gate
    Route(route::RouteArgs),
    /// optimise the placement: extra-space pre-optimisation, critical loops (connector protection, bypass
    /// capacitors, converters), exact legality inside the detected board perimeter; KiCad-gated write-back
    Place(place::PlaceArgs),
    /// run named checks on a board (default: all = drc, parity, unrouted)
    Check(check::CheckArgs),
    /// hand-off gate of a final board against its base ([gate] checks; port of scripts/final_gate.py)
    Gate(check::GateArgs),
    /// what kopt sees on a board: layers, nets, rules, derived regions, fast score; tool locations
    Inspect(inspect::InspectArgs),
    /// write a starter kopt.toml for a board
    Init(init::InitArgs),
    /// kopt.toml: JSON schema, effective config, validation
    Config(config::ConfigArgs),
    /// length / skew tuning: accordions / trombones to the [[length.group]] rules, KiCad-gated write-back
    Tune(tune::TuneArgs),
    /// power rails: IPC-2221 width rules, widen, zone strips, pours (`kopt check BOARD power` analyses)
    Power(power::PowerArgs),
    /// the router zoo engine (list, run, score, battle, writeback, ...)
    Zoo {
        #[command(subcommand)]
        cmd: crate::zoo::cli::ZooCmd,
    },
    /// the pre-zoo engine commands (`kopt-rs route|explode|place|sweep|...`)
    Legacy {
        #[command(subcommand)]
        cmd: legacy::LegacyCmd,
    },
}

#[derive(Args, Debug)]
pub struct StubArgs {
    #[arg(trailing_var_arg = true, allow_hyphen_values = true)]
    pub args: Vec<String>,
}

/// `kopt ARGS`; `kopt-rs ARGS` when invoked under the legacy name.
pub fn main() -> i32 {
    let argv0 = std::env::args().next().unwrap_or_default();
    let name = std::path::Path::new(&argv0).file_name().map(|s| s.to_string_lossy().to_string()).unwrap_or_default();
    if name == "kopt-rs" || name == "kopt-rs.exe" {
        return legacy::kopt_rs_main();
    }
    let cli = Cli::parse();
    dispatch(cli)
}

pub fn dispatch(cli: Cli) -> i32 {
    let g = cli.global;
    let r = match cli.cmd {
        Cmd::Route(a) => route::run(&g, a),
        Cmd::Place(a) => place::run(&g, a),
        Cmd::Check(a) => check::run_check(&g, a),
        Cmd::Gate(a) => check::run_gate(&g, a),
        Cmd::Inspect(a) => inspect::run(&g, a),
        Cmd::Init(a) => init::run(&g, a),
        Cmd::Config(a) => config::run(&g, a),
        Cmd::Tune(a) => tune::run(&g, a),
        Cmd::Power(a) => power::run(&g, a),
        Cmd::Zoo { cmd } => return crate::zoo::cli::main(cmd),
        Cmd::Legacy { cmd } => return legacy::dispatch(cmd),
    };
    match r {
        Ok(code) => code,
        Err(e) => {
            if g.json {
                println!("{}", serde_json::json!({"status": "error", "error": format!("{e:#}")}));
            }
            eprintln!("kopt: {e:#}");
            2
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use clap::CommandFactory;

    #[test]
    fn cli_is_consistent() {
        Cli::command().debug_assert();
        legacy::LegacyCli::command().debug_assert();
    }

    #[test]
    fn parses_the_tree() {
        let p = |s: &str| Cli::try_parse_from(s.split_whitespace());
        assert!(matches!(p("kopt route b.kicad_pcb --out o.kicad_pcb").unwrap().cmd, Cmd::Route(_)));
        assert!(p("kopt route b.kicad_pcb --out o.kicad_pcb --in-place").is_err(), "--out and --in-place conflict");
        assert!(matches!(p("kopt route b.kicad_pcb --preset fast --budget 2e8 --time 60s --seed 3 --in-place --json").unwrap().cmd, Cmd::Route(_)));
        assert!(matches!(p("kopt check b.kicad_pcb drc unrouted --base a.kicad_pcb --json").unwrap().cmd, Cmd::Check(_)));
        assert!(matches!(p("kopt gate b.kicad_pcb --base a.kicad_pcb").unwrap().cmd, Cmd::Gate(_)));
        assert!(matches!(p("kopt place b.kicad_pcb --max-move 5 --rotate --extra-space 2 --out o.kicad_pcb --report r.json").unwrap().cmd, Cmd::Place(_)));
        assert!(matches!(p("kopt place b.kicad_pcb --no-apply").unwrap().cmd, Cmd::Place(_)));
        assert!(matches!(p("kopt route b.kicad_pcb --place --rubber-band-parts --out o.kicad_pcb").unwrap().cmd, Cmd::Route(_)));
        assert!(matches!(p("kopt check b.kicad_pcb loops perimeter").unwrap().cmd, Cmd::Check(_)));
        assert!(matches!(p("kopt config --schema").unwrap().cmd, Cmd::Config(_)));
        assert!(matches!(p("kopt tune b.kicad_pcb --group clk,addr --rules r.toml --out o.kicad_pcb").unwrap().cmd, Cmd::Tune(_)));
        assert!(p("kopt tune b.kicad_pcb --out o.kicad_pcb --in-place").is_err(), "--out and --in-place conflict");
        assert!(matches!(p("kopt check b.kicad_pcb length --rules r.toml --json").unwrap().cmd, Cmd::Check(_)));
        assert!(matches!(p("kopt power rules b.kicad_pcb").unwrap().cmd, Cmd::Power(_)));
        assert!(matches!(p("kopt zoo list").unwrap().cmd, Cmd::Zoo { .. }));
        assert!(matches!(p("kopt zoo run --algo best --model m.json --out o.json --budget size").unwrap().cmd, Cmd::Zoo { .. }));
        assert!(matches!(p("kopt legacy route --model m.json").unwrap().cmd, Cmd::Legacy { .. }));
        assert!(matches!(p("kopt legacy tables --step 1 --w 1 --clr 1 --via-d 1 --via-drill 1 --hole-clr 1 --h2h 1").unwrap().cmd, Cmd::Legacy { .. }));
        // the legacy binary's top level is unchanged
        assert!(legacy::LegacyCli::try_parse_from(["kopt-rs", "zoo", "list"]).is_ok());
        assert!(legacy::LegacyCli::try_parse_from(["kopt-rs", "route", "--model", "m.json"]).is_ok());
    }
}
