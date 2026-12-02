//! Board families. Each generator takes string parameters and a seed and returns a `Board` that carries the
//! reference routing (if it built one) in `tracks`/`vias`; `finish` certifies the reference with the checker,
//! splits it from the start state and records feasibility.

use std::collections::BTreeMap;

use crate::board::{Board, Class};
use crate::check;

pub mod bga;
pub mod bus;
pub mod conn;
pub mod lattice;
pub mod power;
pub mod rent;
pub mod ring;
pub mod variants;

pub const FAMILIES: &[&str] = &["bga", "ring", "bus", "rent", "lattice", "conn", "power"];

#[derive(Clone, Debug, Default)]
pub struct Params(pub BTreeMap<String, String>);

impl Params {
    pub fn parse(kv: &[String]) -> anyhow::Result<Params> {
        let mut m = BTreeMap::new();
        for s in kv {
            let (k, v) = s.split_once('=').ok_or_else(|| anyhow::anyhow!("parameter {s}: expected key=value"))?;
            m.insert(k.trim_start_matches("--").to_string(), v.to_string());
        }
        Ok(Params(m))
    }
    pub fn from(pairs: &[(&str, &str)]) -> Params {
        Params(pairs.iter().map(|(k, v)| (k.to_string(), v.to_string())).collect())
    }
    pub fn f(&self, k: &str, d: f64) -> f64 {
        self.0.get(k).and_then(|v| v.parse().ok()).unwrap_or(d)
    }
    pub fn u(&self, k: &str, d: usize) -> usize {
        self.0.get(k).and_then(|v| v.parse().ok()).unwrap_or(d)
    }
    pub fn s<'a>(&'a self, k: &str, d: &'a str) -> &'a str {
        self.0.get(k).map(|v| v.as_str()).unwrap_or(d)
    }
    pub fn b(&self, k: &str, d: bool) -> bool {
        match self.0.get(k).map(|v| v.as_str()) {
            Some("1") | Some("true") | Some("yes") => true,
            Some("0") | Some("false") | Some("no") => false,
            _ => d,
        }
    }
    /// canonical tag of the parameters (for names and groups)
    pub fn tag(&self) -> String {
        self.0.iter().map(|(k, v)| format!("{k}{}", v.replace('.', "p"))).collect::<Vec<_>>().join("_")
    }
}

pub fn class(clearance: f64, track: f64, via_d: f64, via_drill: f64) -> Class {
    Class { clearance, track, via_d, via_drill, dp_width: track, dp_gap: clearance.max(track), patterns: vec![] }
}

/// generated board: start state + optional certified reference
pub struct Gen {
    pub start: Board,
    pub reference: Option<Board>,
    pub check_start: check::Report,
    pub check_ref: Option<check::Report>,
}

pub fn generate(family: &str, p: &Params, seed: u64) -> anyhow::Result<Board> {
    Ok(match family {
        "bga" => bga::gen(p, seed),
        "ring" => ring::gen(p, seed),
        "bus" => bus::gen(p, seed),
        "rent" => rent::gen(p, seed),
        "lattice" => lattice::gen(p, seed).0,
        "conn" => conn::gen(p, seed),
        "power" => power::gen(p, seed),
        _ => anyhow::bail!("unknown family {family} (one of {})", FAMILIES.join(", ")),
    })
}

/// Split the generated board into start state and reference. Copper marked `locked` stays in the start state
/// (pre-routed fixed copper); everything else is the reference routing. The reference is kept only when the
/// checker finds no violation and no missing connection.
pub fn finish(mut b: Board, want_ref: bool) -> Gen {
    b.prune_nets();
    let full = b.model();
    let mut start = b.clone();
    start.tracks.retain(|t| t.locked);
    start.vias.retain(|v| v.locked);
    let check_start = check::check(&start.model());
    let mut reference = None;
    let mut check_ref = None;
    if want_ref && (!b.tracks.is_empty() || !b.vias.is_empty() || check_start.unrouted_total == 0) {
        let r = check::check(&full);
        if r.n_violations == 0 && r.unrouted_total == 0 {
            start.meta.feasible = "known".into();
            b.meta.feasible = "known".into();
            reference = Some(b);
        } else {
            start.meta.feasible = "unknown".into();
            let un: Vec<&String> = r.unrouted.keys().take(5).collect();
            start.meta.notes.push(format!("reference rejected by the checker: {} violations, {} unrouted {:?}; first: {:?}", r.n_violations, r.unrouted_total, un, r.violations.first()));
        }
        check_ref = Some(r);
    } else {
        start.meta.feasible = "unknown".into();
    }
    Gen { start, reference, check_start, check_ref }
}
