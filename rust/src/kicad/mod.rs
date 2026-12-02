//! KiCad bridge: everything kopt needs from KiCad, behind one handle ([`Kicad`]).
//!
//! * `kicad-cli` ([`cli`]): DRC (+ zone refill, schematic parity), refill-and-save, position files, version.
//! * the `kopt-kicad.py` helper ([`helper`]), run with KiCad's own Python: board -> model JSON (`extract`),
//!   edits -> board (`apply`), pcbnew connectivity (`unrouted`), board facts (`info`). It is embedded in the binary
//!   (`include_str!`) with the `kopt` package modules it wraps, so there is no user-facing Python.
//! * tool discovery ([`locate`]) and board files on disk ([`project`]: staging, locks, backups).
//!
//! **Native `.kicad_pcb` writeback (no pcbnew) is not implemented** (follow-up, brief B5 stage 2c): the helper path
//! is the one that reproduces the benchmark harness (`scripts/zoo_truth.py`) exactly, and a native writer is only
//! acceptable once a round-trip test proves byte-equivalence with KiCad's own re-save, which `sexpr.rs` (reader only,
//! no spans, no formatter) cannot do yet.
pub mod cli;
pub mod drc;
pub mod helper;
pub mod locate;
pub mod project;

use std::path::{Path, PathBuf};
use std::sync::OnceLock;

/// The located KiCad tools (lazily: a command that needs only kicad-cli never looks for Python).
pub struct Kicad {
    hints: locate::Hints,
    cli: OnceLock<Result<locate::Found, String>>,
    helper: OnceLock<Result<helper::Helper, String>>,
}

impl Kicad {
    pub fn new(hints: locate::Hints) -> Kicad {
        Kicad { hints, cli: OnceLock::new(), helper: OnceLock::new() }
    }

    /// Hints from CLI flags (first) and the config's `[kicad]` section.
    pub fn from_flags(cli: Option<PathBuf>, python: Option<PathBuf>, cfg: &crate::config::KicadCfg) -> Kicad {
        Kicad::new(locate::Hints {
            cli: cli.or_else(|| cfg.cli.as_ref().map(PathBuf::from)),
            python: python.or_else(|| cfg.python.as_ref().map(PathBuf::from)),
            pythonpath: cfg.pythonpath.clone(),
        })
    }

    pub fn cli(&self) -> anyhow::Result<&locate::Found> {
        self.cli.get_or_init(|| locate::kicad_cli(&self.hints, &locate::SysEnv).map_err(|e| format!("{e:#}"))).as_ref().map_err(|e| anyhow::anyhow!("{e}"))
    }

    pub fn helper(&self) -> anyhow::Result<&helper::Helper> {
        self.helper
            .get_or_init(|| {
                let cli = self.cli().ok().map(|c| c.path.clone());
                locate::kicad_python(&self.hints, cli.as_deref(), &locate::SysEnv).and_then(helper::Helper::new).map_err(|e| format!("{e:#}"))
            })
            .as_ref()
            .map_err(|e| anyhow::anyhow!("{e}"))
    }

    /// DRC of `pcb` (a staged copy: kicad-cli may write next to it); the report is written to `out`.
    pub fn drc(&self, pcb: &Path, out: &Path, o: &cli::DrcOpts) -> anyhow::Result<drc::Report> {
        cli::drc(&self.cli()?.path, pcb, out, o)
    }

    /// Refill every zone of `pcb` and save it in place (`kicad-cli pcb drc --refill-zones --save-board`; E56: the
    /// pcbnew-Python fill differs from KiCad's own).
    pub fn refill(&self, pcb: &Path, report: &Path) -> anyhow::Result<drc::Report> {
        cli::drc(&self.cli()?.path, pcb, report, &cli::DrcOpts { refill: true, save_board: true, parity: false })
    }

    pub fn export_pos(&self, pcb: &Path, out: &Path) -> anyhow::Result<Vec<cli::PosRow>> {
        cli::export_pos(&self.cli()?.path, pcb, out)
    }

    pub fn version(&self) -> anyhow::Result<String> {
        cli::version(&self.cli()?.path)
    }
}
