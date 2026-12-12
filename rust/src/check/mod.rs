//! Board checks behind `kopt check` and `kopt gate`: a registry of named checks returning one common
//! [`CheckResult`]. See `README.md` in this directory for how a later phase plugs a check in.
//!
//! A check gets a [`Ctx`]: the staged board (and optional staged base board), the config, the KiCad handle and a
//! memo of the expensive KiCad facts ([`Ctx::drc`], [`Ctx::unrouted`], [`Ctx::info`], [`Ctx::pos`]) that several
//! checks share, so `kopt check all` runs one DRC per board.
use serde::Serialize;
use serde_json::{json, Value};
use std::cell::RefCell;
use std::collections::BTreeMap;
use std::path::{Path, PathBuf};

use crate::config::Config;
use crate::kicad::{cli::DrcOpts, drc, Kicad};

pub mod checks;

/// The verdict of one check.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize)]
#[serde(rename_all = "snake_case")]
pub enum Status {
    Pass,
    Fail,
    /// not applicable here (e.g. parity without a schematic)
    Skip,
    /// the check could not run (tool missing, KiCad failed)
    Error,
    /// registered, not implemented yet (P3 / P4 stubs)
    NotImplemented,
}

/// What every check returns; `kopt check --json` prints `{"board", "base", "pass", "checks": [CheckResult..]}`.
#[derive(Clone, Debug, Serialize)]
pub struct CheckResult {
    pub name: String,
    pub status: Status,
    /// one line for humans
    pub summary: String,
    /// small numbers (counts) for tables and the plugin
    pub metrics: Value,
    /// everything else (lists of violations, per-net counts)
    #[serde(skip_serializing_if = "Value::is_null")]
    pub details: Value,
}

impl CheckResult {
    pub fn new(name: &str, status: Status, summary: impl Into<String>, metrics: Value) -> CheckResult {
        CheckResult { name: name.into(), status, summary: summary.into(), metrics, details: Value::Null }
    }
    pub fn with_details(mut self, d: Value) -> CheckResult {
        self.details = d;
        self
    }
    pub fn error(name: &str, e: &anyhow::Error) -> CheckResult {
        CheckResult::new(name, Status::Error, format!("{e:#}"), json!({}))
    }
    pub fn verdict(name: &str, ok: bool, summary: impl Into<String>, metrics: Value) -> CheckResult {
        CheckResult::new(name, if ok { Status::Pass } else { Status::Fail }, summary, metrics)
    }
}

/// A named check. Implementations live in `checks.rs` (or a phase's own module) and are listed in [`registry`].
pub trait Check: Sync {
    fn name(&self) -> &'static str;
    fn about(&self) -> &'static str;
    /// part of `kopt check BOARD all`
    fn in_all(&self) -> bool {
        false
    }
    fn run(&self, ctx: &Ctx) -> CheckResult;
}

/// Every registered check, in report order. Phases add theirs here (one line each).
pub fn registry() -> Vec<&'static dyn Check> {
    vec![
        &checks::Drc,
        &checks::Parity,
        &checks::Unrouted,
        &checks::Reload,
        &checks::Sides,
        &checks::Vias,
        &checks::Moves,
        &crate::tune::check::Length,
        &crate::power::check::Power,
        &crate::power::bom::Bom,
        &crate::placement::check::Loops,
        &crate::placement::check::PerimeterCheck,
    ]
}

pub fn get(name: &str) -> Option<&'static dyn Check> {
    registry().into_iter().find(|c| c.name() == name)
}

/// The checks of a selection: `all`, or comma separated names.
pub fn select(sel: &[String]) -> anyhow::Result<Vec<&'static dyn Check>> {
    let mut v: Vec<&'static dyn Check> = vec![];
    for s in sel.iter().flat_map(|s| s.split(',')).filter(|s| !s.is_empty()) {
        if s == "all" {
            for c in registry().into_iter().filter(|c| c.in_all()) {
                if !v.iter().any(|x| x.name() == c.name()) {
                    v.push(c);
                }
            }
        } else {
            let c = get(s).ok_or_else(|| anyhow::anyhow!("unknown check {s:?} (kopt check --list)"))?;
            if !v.iter().any(|x| x.name() == c.name()) {
                v.push(c);
            }
        }
    }
    Ok(v)
}

/// Which board of a check run.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord)]
pub enum Which {
    Board,
    Base,
}

/// Limits set on the command line (they win over the config).
#[derive(Clone, Debug, Default)]
pub struct Limits {
    pub max_unrouted: Option<usize>,
    /// gate semantics: unrouted defaults to `[gate] max_unrouted` (else 0) even with a base board
    pub gate: bool,
    /// DRC against a base: only new error-severity signatures fail (new warnings are reported); `kopt route`
    pub drc_errors_only: bool,
}

/// What a check sees. The KiCad facts are computed on first use and shared.
pub struct Ctx<'a> {
    pub board: PathBuf,
    pub base: Option<PathBuf>,
    pub cfg: &'a Config,
    pub kicad: &'a Kicad,
    pub work: PathBuf,
    pub limits: Limits,
    drc: RefCell<BTreeMap<Which, Result<drc::Report, String>>>,
    unrouted: RefCell<BTreeMap<Which, Result<Value, String>>>,
    info: RefCell<BTreeMap<Which, Result<Value, String>>>,
    pos: RefCell<Option<Result<Vec<crate::kicad::cli::PosRow>, String>>>,
}

impl<'a> Ctx<'a> {
    /// `board` / `base` are staged copies (with their project files) that KiCad may write next to.
    pub fn new(board: PathBuf, base: Option<PathBuf>, cfg: &'a Config, kicad: &'a Kicad, work: PathBuf, limits: Limits) -> Ctx<'a> {
        Ctx { board, base, cfg, kicad, work, limits, drc: Default::default(), unrouted: Default::default(), info: Default::default(), pos: Default::default() }
    }

    /// Point the board side at another file (the base's memoised facts stay).
    pub fn reset_board(&mut self, board: PathBuf) {
        self.board = board;
        self.drc.borrow_mut().remove(&Which::Board);
        self.unrouted.borrow_mut().remove(&Which::Board);
        self.info.borrow_mut().remove(&Which::Board);
        *self.pos.borrow_mut() = None;
    }

    pub fn path(&self, w: Which) -> Option<&Path> {
        match w {
            Which::Board => Some(&self.board),
            Which::Base => self.base.as_deref(),
        }
    }

    /// a schematic with the board's stem next to the staged board (parity possible)
    pub fn has_schematic(&self, w: Which) -> bool {
        self.path(w).map(|p| p.with_extension("kicad_sch").exists()).unwrap_or(false)
    }

    fn memo<T: Clone>(m: &RefCell<BTreeMap<Which, Result<T, String>>>, w: Which, f: impl FnOnce() -> anyhow::Result<T>) -> anyhow::Result<T> {
        if let Some(r) = m.borrow().get(&w) {
            return r.clone().map_err(|e| anyhow::anyhow!("{e}"));
        }
        let r = f().map_err(|e| format!("{e:#}"));
        m.borrow_mut().insert(w, r.clone());
        r.map_err(|e| anyhow::anyhow!("{e}"))
    }

    /// kicad-cli DRC (all severities, zones refilled unless `[check.drc] refill = false`, schematic parity when the
    /// schematic is there).
    pub fn drc(&self, w: Which) -> anyhow::Result<drc::Report> {
        Self::memo(&self.drc, w, || {
            let p = self.path(w).ok_or_else(|| anyhow::anyhow!("no base board"))?;
            let out = self.work.join(format!("{w:?}.drc.json").to_lowercase());
            self.kicad.drc(p, &out, &DrcOpts { refill: self.cfg.check.drc.refill, save_board: false, parity: self.has_schematic(w) })
        })
    }

    /// Unrouted connections: `{"total", "nets", "source", "per_net"?}`. `kicad`: pcbnew connectivity with zones
    /// refilled (the helper; `scripts/kicad_unrouted.py`), `drc`: the DRC's unconnected items.
    pub fn unrouted(&self, w: Which) -> anyhow::Result<Value> {
        Self::memo(&self.unrouted, w, || {
            let p = self.path(w).ok_or_else(|| anyhow::anyhow!("no base board"))?;
            if self.cfg.check.unrouted.source == "drc" {
                let r = self.drc(w)?;
                let nets: std::collections::BTreeSet<String> = r.unconnected_items.iter().flat_map(|v| v.items.first()).map(|i| i.description.clone()).collect();
                return Ok(json!({"total": r.unconnected_items.len(), "source": "drc", "items": nets.len()}));
            }
            // the helper refills with pcbnew in memory only; work on a scratch copy anyway
            let mut v = self.kicad.helper()?.unrouted(p)?;
            v["source"] = json!("kicad");
            Ok(v)
        })
    }

    /// Board facts from pcbnew (`kopt-kicad info`): loads (reload check), vias by kind / size, footprints.
    pub fn info(&self, w: Which) -> anyhow::Result<Value> {
        Self::memo(&self.info, w, || {
            let p = self.path(w).ok_or_else(|| anyhow::anyhow!("no base board"))?;
            self.kicad.helper()?.info(p)
        })
    }

    /// The board's position file rows (`kicad-cli pcb export pos`).
    pub fn pos(&self) -> anyhow::Result<Vec<crate::kicad::cli::PosRow>> {
        if let Some(r) = self.pos.borrow().as_ref() {
            return r.clone().map_err(|e| anyhow::anyhow!("{e}"));
        }
        let r = self.kicad.export_pos(&self.board, &self.work.join("board.pos.csv")).map_err(|e| format!("{e:#}"));
        *self.pos.borrow_mut() = Some(r.clone());
        r.map_err(|e| anyhow::anyhow!("{e}"))
    }
}

/// The outcome of a run of checks.
#[derive(Clone, Debug, Serialize)]
pub struct Outcome {
    pub board: String,
    pub base: Option<String>,
    pub pass: bool,
    pub checks: Vec<CheckResult>,
}

impl Outcome {
    /// 0: every check passed or skipped; 1: a check failed; 2: a check errored or is not implemented.
    pub fn exit_code(&self) -> i32 {
        if self.checks.iter().any(|c| matches!(c.status, Status::Error | Status::NotImplemented)) {
            2
        } else if self.checks.iter().any(|c| c.status == Status::Fail) {
            1
        } else {
            0
        }
    }
}

/// Run `checks` in order.
pub fn run(ctx: &Ctx, checks: &[&dyn Check], board: &Path, base: Option<&Path>) -> Outcome {
    let res: Vec<CheckResult> = checks.iter().map(|c| c.run(ctx)).collect();
    let pass = res.iter().all(|r| matches!(r.status, Status::Pass | Status::Skip));
    Outcome { board: board.display().to_string(), base: base.map(|b| b.display().to_string()), pass, checks: res }
}

/// Text table of an outcome.
pub fn render(o: &Outcome) -> String {
    let mut s = format!("board {}{}\n", o.board, o.base.as_ref().map(|b| format!("  (base {b})")).unwrap_or_default());
    for c in &o.checks {
        let st = match c.status {
            Status::Pass => "PASS",
            Status::Fail => "FAIL",
            Status::Skip => "skip",
            Status::Error => "ERROR",
            Status::NotImplemented => "n/i",
        };
        s += &format!("  {st:<5} {:<9} {}\n", c.name, c.summary);
        // a check's own table (`details.text`), indented
        if let Some(t) = c.details.get("text").and_then(|t| t.as_str()) {
            for l in t.lines() {
                s += &format!("      {l}\n");
            }
        }
    }
    s += if o.pass { "pass\n" } else { "FAIL\n" };
    s
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn registry_names_unique_and_select() {
        let r = registry();
        let mut n: Vec<&str> = r.iter().map(|c| c.name()).collect();
        n.sort();
        n.dedup();
        assert_eq!(n.len(), r.len());
        let all: Vec<&str> = select(&["all".into()]).unwrap().iter().map(|c| c.name()).collect();
        assert_eq!(all, ["drc", "parity", "unrouted"]);
        let s: Vec<&str> = select(&["unrouted,drc".into(), "drc".into()]).unwrap().iter().map(|c| c.name()).collect();
        assert_eq!(s, ["unrouted", "drc"]);
        assert!(select(&["nope".into()]).is_err());
        for c in ["length", "power", "bom"] {
            assert!(get(c).is_some(), "{c}");
        }
    }

    #[test]
    fn stubs_report_not_implemented_and_exit_2() {
        let cfg = Config::default();
        let k = Kicad::new(Default::default());
        let ctx = Ctx::new("b.kicad_pcb".into(), None, &cfg, &k, std::env::temp_dir(), Limits::default());
        // every registered check is implemented now (P3a length, P3b power / bom): a Stub still behaves
        let stub = checks::Stub { name: "x", about: "", phase: "P9" };
        let o = run(&ctx, &[&stub], Path::new("b.kicad_pcb"), None);
        assert_eq!(o.checks[0].status, Status::NotImplemented);
        assert_eq!(o.exit_code(), 2);
        assert!(!o.pass);
        let j = serde_json::to_value(&o).unwrap();
        assert_eq!(j["checks"][0]["status"], "not_implemented");
    }

    #[test]
    fn exit_codes() {
        let mk = |s: &[Status]| Outcome { board: "b".into(), base: None, pass: false, checks: s.iter().map(|&x| CheckResult::new("x", x, "", json!({}))).collect() };
        assert_eq!(mk(&[Status::Pass, Status::Skip]).exit_code(), 0);
        assert_eq!(mk(&[Status::Pass, Status::Fail]).exit_code(), 1);
        assert_eq!(mk(&[Status::Fail, Status::Error]).exit_code(), 2);
    }
}
