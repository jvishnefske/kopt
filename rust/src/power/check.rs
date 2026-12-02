//! `kopt check BOARD power`: per `[power.rails.<name>]`, the narrowest copper cross-section between the rail's
//! source pads and each load cluster (raster min cut through every layer at once, [`neck`]), the IPC-2221 temperature
//! rise of that parallel cross-section at the cluster current, the current it carries at the allowed ΔT, and the
//! via-limited current at the layer changes ([`via_flow`]). Port of `minimal/tests/test_power_copper.py`.
//!
//! The staged board is zone-refilled by `kicad-cli pcb drc --refill-zones --save-board` (KiCad's own fill, E56) and
//! the rails' copper dumped by the pcbnew helper (`power_dump`); `[check.power] dump` analyses a saved dump instead.
//! A rail fails when ΔT at its worst cluster exceeds its `dt` (`[check.power] via_fail`: also when the vias carry
//! less than the cluster current).
use rayon::prelude::*;
use serde::Serialize;
use serde_json::{json, Value};
use std::path::Path;

use super::ipc::Stackup;
use super::neck::{neck, Neck};
use super::raster::{Dump, NetDump, PadDump, Raster};
use super::viaflow::{via_flow, ViaFlow};
use crate::check::{Check, CheckResult, Ctx, Status};
use crate::config::{rx, Config, RailCfg};

pub struct Power;

impl Check for Power {
    fn name(&self) -> &'static str {
        "power"
    }
    fn about(&self) -> &'static str {
        "power rails ([power.rails.*]): copper neck min-cut, IPC-2221 dT, via ampacity"
    }
    fn run(&self, ctx: &Ctx) -> CheckResult {
        match run(ctx) {
            Ok(r) => r,
            Err(e) => CheckResult::error("power", &e),
        }
    }
}

/// One load cluster of a rail.
#[derive(Clone, Debug, Serialize)]
pub struct ClusterRow {
    pub cluster: String,
    /// the cluster's current (rated), A
    pub current: f64,
    /// realistic current (min of the cluster current and the rail's `realistic`), A
    pub realistic: f64,
    pub n_src: usize,
    pub n_dst: usize,
    /// ΔT of the neck at `current`, °C (0: no neck, source and load share the neck-down zone)
    pub dt: f64,
    pub dt_realistic: f64,
    /// current the neck carries at the rail's allowed ΔT, A
    pub achievable: f64,
    pub neck: Neck,
    /// outer layer flag per neck layer
    pub outer: Vec<(String, bool)>,
    pub via: ViaFlow,
}

/// The worst cluster of a rail and all of them.
#[derive(Clone, Debug, Serialize)]
pub struct RailRow {
    pub rail: String,
    pub net: String,
    pub dt_max: f64,
    pub pitch: f64,
    pub pass: bool,
    pub worst: ClusterRow,
    pub clusters: Vec<ClusterRow>,
}

/// raster pitch: 1/12 of the outer rule width at the rail's current, 0.025 .. 0.1 mm (test_power_copper.py)
pub fn default_pitch(st: &Stackup, current: f64, dt: f64) -> f64 {
    let (k, t) = st.kt(true);
    let w = (current / (k * dt.powf(0.44))).powf(1.0 / 0.725) / t * super::ipc::MIL;
    0.1f64.min(0.025f64.max(w / 12.0))
}

/// pads matching specs `REF`, `REF.PAD` or `=VALUE`, minus `exclude` (names `REF.PAD`)
pub fn select<'a>(pads: &'a [PadDump], spec: &[String], exclude: &std::collections::HashSet<String>) -> Vec<&'a PadDump> {
    pads.iter()
        .filter(|p| {
            let nm = p.name();
            !exclude.contains(&nm) && spec.iter().any(|s| *s == p.reference || *s == nm || s.strip_prefix('=').map(|v| v == p.value).unwrap_or(false))
        })
        .collect()
}

/// The clusters of a rail: `loads` as cluster "loads", then `clusters` (config order is alphabetical: BTreeMap).
pub fn clusters(r: &RailCfg) -> Vec<(String, Vec<String>, f64)> {
    let mut v = vec![];
    if !r.loads.is_empty() {
        v.push(("loads".to_string(), r.loads.clone(), r.current));
    }
    for (n, c) in &r.clusters {
        v.push((n.clone(), c.loads.clone(), c.current.unwrap_or(r.current)));
    }
    v
}

/// Analyse one rail on its net's copper.
pub fn analyse_rail(name: &str, rail: &RailCfg, net: &NetDump, layers: &[String], st: &Stackup, dt_default: f64, plating: f64) -> RailRow {
    let dt = rail.dt.unwrap_or(dt_default);
    let pitch = rail.pitch.unwrap_or_else(|| default_pitch(st, rail.current, dt));
    let r = Raster::new(net, layers, pitch, 1.5);
    let none = Default::default();
    let src = select(&net.pads, &rail.source, &none);
    let names: std::collections::HashSet<String> = src.iter().map(|p| p.name()).collect();
    let realistic = rail.realistic.unwrap_or(rail.current);
    let (ex, vex) = (rail.exempt_mm.unwrap_or(1.0), rail.via_exempt_mm.unwrap_or(0.5));
    let nl = layers.len();
    let mut rows = vec![];
    for (cname, spec, cur) in clusters(rail) {
        let dst = select(&net.pads, &spec, &names);
        let nk = neck(&r, st, &src, &dst, &net.vias, &net.pads, ex, vex);
        let outer: Vec<(String, bool)> = nk.widths.iter().map(|(l, _)| (l.clone(), Some(l) == layers.first() || (nl > 0 && *l == layers[nl - 1]))).collect();
        let par: Vec<(f64, bool)> = nk.widths.iter().zip(&outer).map(|((_, w), (_, o))| (*w, *o)).collect();
        let real = cur.min(realistic);
        let (d, dr, ach) = if nk.same { (0.0, 0.0, f64::INFINITY) } else { (st.dt_parallel(cur, &par), st.dt_parallel(real, &par), st.current_parallel(&par, dt)) };
        let via = if !src.is_empty() && !dst.is_empty() { via_flow(&r, &src, &dst, &net.vias, &net.pads, plating, 10.0) } else { ViaFlow { amps: Some(0.0), ..Default::default() } };
        rows.push(ClusterRow { cluster: cname, current: cur, realistic: real, n_src: src.len(), n_dst: dst.len(), dt: d, dt_realistic: dr, achievable: ach, neck: nk, outer, via });
    }
    // worst = the first row of maximal dT (Python max)
    let worst = rows.iter().fold(None::<&ClusterRow>, |b, x| match b {
        Some(b) if b.dt >= x.dt => Some(b),
        _ => Some(x),
    });
    let worst = worst.cloned().unwrap_or_else(|| ClusterRow { cluster: "(no clusters)".into(), current: rail.current, realistic, n_src: src.len(), n_dst: 0, dt: f64::INFINITY, dt_realistic: f64::INFINITY, achievable: 0.0, neck: Neck::default(), outer: vec![], via: ViaFlow::default() });
    let pass = worst.n_src > 0 && worst.n_dst > 0 && worst.dt <= dt;
    RailRow { rail: name.to_string(), net: rail.net.clone(), dt_max: dt, pitch, pass, worst, clusters: rows }
}

/// Analyse every selected rail of `cfg` on a copper dump.
pub fn analyse(cfg: &Config, dump: &Dump, st: &Stackup) -> anyhow::Result<Vec<RailRow>> {
    let sel = cfg.check.power.rails.as_deref().map(rx).transpose()?;
    let rails: Vec<(&String, &RailCfg)> = cfg.power.rails.iter().filter(|(n, _)| sel.as_ref().map(|r| r.is_match(n)).unwrap_or(true)).collect();
    let empty = NetDump { copper: vec![], pads: vec![], vias: vec![] };
    let work = || -> Vec<RailRow> {
        rails.par_iter().map(|(n, r)| analyse_rail(n, r, dump.nets.get(&r.net).unwrap_or(&empty), &dump.layers, st, cfg.power.dt, cfg.power.via_plating)).collect()
    };
    Ok(match cfg.check.power.jobs {
        Some(j) => rayon::ThreadPoolBuilder::new().num_threads(j.max(1)).build()?.install(work),
        None => work(),
    })
}

fn fmt_dt(x: f64) -> String {
    if x.is_infinite() {
        "inf".into()
    } else if x < 1e4 {
        format!("{x:.1}")
    } else {
        format!("{x:.1e}")
    }
}

/// "w layer @(x,y)" of the first pieces (test_power_copper.py `neck_str`)
pub fn neck_str(n: &Neck, k: usize) -> String {
    if n.same {
        return "exempt (source and load within the pad neck-down zone)".into();
    }
    if n.widths.is_empty() {
        return "NO COPPER PATH".into();
    }
    let mut s = n.pieces.iter().take(k).map(|p| format!("{:.2} {} @({:.1},{:.1})", p.width, p.layer, p.x, p.y)).collect::<Vec<_>>().join(" + ");
    if n.pieces.len() > k {
        s += &format!(" + {} more", n.pieces.len() - k);
    }
    s
}

/// The summary table (one line per rail, worst cluster).
pub fn table(rows: &[RailRow]) -> String {
    let mut s = format!("{:<17} {:>5} {:>5} {:>6} {:>9} {:>8} {:>8} {:>10}  {:4} neck (per layer, location)  [cluster]\n", "rail", "rated", "real", "eq mm", "dT rated", "dT real", "I@dT", "via A", "");
    for r in rows {
        let w = &r.worst;
        let eq = if w.neck.same { "inf".to_string() } else { format!("{:.2}", w.neck.eq_outer_mm) };
        let via = match w.via.amps {
            None => "same layer".to_string(),
            Some(a) => format!("{a:.2} A{}", if w.via.same_layer.is_empty() { "" } else { "*" }),
        };
        s += &format!(
            "{:<17} {:>5.1} {:>5.1} {:>6} {:>9} {:>8} {:>8} {:>10}  {:4} {}  [{}]\n",
            r.rail,
            w.current,
            w.realistic,
            eq,
            fmt_dt(w.dt),
            fmt_dt(w.dt_realistic),
            if w.achievable.is_infinite() { "inf".to_string() } else { format!("{:.2}", w.achievable) },
            via,
            if r.pass { "ok" } else { "FAIL" },
            neck_str(&w.neck, 4),
            w.cluster
        );
    }
    s
}

fn finite(x: f64) -> Value {
    if x.is_finite() {
        json!(x)
    } else {
        json!(null)
    }
}

/// The check result of analysed rails.
pub fn result(rows: &[RailRow], via_fail: bool) -> CheckResult {
    let fails: Vec<&RailRow> = rows.iter().filter(|r| !r.pass || (via_fail && r.clusters.iter().any(|c| c.via.amps.map(|a| a < c.current).unwrap_or(false)))).collect();
    let rails: Vec<Value> = rows
        .iter()
        .map(|r| {
            let w = &r.worst;
            let narrow = w.neck.pieces.first();
            json!({
                "rail": r.rail, "net": r.net, "pass": r.pass, "cluster": w.cluster, "current": w.current,
                "dt": finite(w.dt), "dt_max": r.dt_max, "achievable_a": finite(w.achievable),
                "neck_eq_outer_mm": finite(w.neck.eq_outer_mm), "neck_mm": w.neck.widths.iter().map(|(l, x)| json!({"layer": l, "width": x})).collect::<Vec<_>>(),
                "neck_at": narrow.map(|p| json!({"layer": p.layer, "x": p.x, "y": p.y})),
                "via_a": w.via.amps, "via_cut": w.via.cut, "same_layer": w.via.same_layer, "pitch": r.pitch,
                "clusters": r.clusters.iter().map(|c| json!({"cluster": c.cluster, "current": c.current, "dt": finite(c.dt), "dt_realistic": finite(c.dt_realistic), "achievable_a": finite(c.achievable),
                    "n_src": c.n_src, "n_dst": c.n_dst, "same": c.neck.same, "neck_eq_outer_mm": finite(c.neck.eq_outer_mm),
                    "neck_mm": c.neck.widths.iter().map(|(l, x)| json!({"layer": l, "width": x})).collect::<Vec<_>>(),
                    "pieces": c.neck.pieces, "flow": c.neck.flow, "via_a": c.via.amps, "via_cut": c.via.cut, "same_layer": c.via.same_layer})).collect::<Vec<_>>(),
            })
        })
        .collect();
    let summary = if fails.is_empty() {
        format!("{} rails, all within dT", rows.len())
    } else {
        format!("{} of {} rails fail: {}", fails.len(), rows.len(), fails.iter().map(|r| format!("{} (dT {} C, {:.2} A at {} C)", r.rail, fmt_dt(r.worst.dt), r.worst.achievable, r.dt_max)).collect::<Vec<_>>().join(", "))
    };
    CheckResult::new("power", if fails.is_empty() { Status::Pass } else { Status::Fail }, summary, json!({"rails": rows.len(), "fail": fails.len()}))
        .with_details(json!({"rails": rails, "table": table(rows)}))
}

fn run(ctx: &Ctx) -> anyhow::Result<CheckResult> {
    let cfg = ctx.cfg;
    if cfg.power.rails.is_empty() {
        return Ok(CheckResult::new("power", Status::Skip, "no [power.rails.*] in the config", json!({"rails": 0})));
    }
    let st = Stackup::of(&cfg.stackup, None)?;
    let dump_p = match &cfg.check.power.dump {
        Some(p) => Path::new(p).to_path_buf(),
        None => dump_board(ctx)?,
    };
    let dump = Dump::parse(&std::fs::read_to_string(&dump_p).map_err(|e| anyhow::anyhow!("{}: {e}", dump_p.display()))?)?;
    let rows = analyse(cfg, &dump, &st)?;
    Ok(result(&rows, cfg.check.power.via_fail))
}

/// Refill a scratch copy of the staged board with kicad-cli and dump the rails' copper; returns the dump path.
fn dump_board(ctx: &Ctx) -> anyhow::Result<std::path::PathBuf> {
    let d = ctx.work.join("power");
    let stem = ctx.board.file_stem().map(|s| s.to_string_lossy().to_string()).unwrap_or_else(|| "board".into());
    let b = crate::kicad::project::stage(&ctx.board, None, &d, &stem, false)?;
    ctx.kicad.refill(&b, &d.join("refill.drc.json"))?;
    let nets: Vec<&String> = ctx.cfg.power.rails.values().map(|r| &r.net).collect();
    let np = d.join("nets.json");
    std::fs::write(&np, serde_json::to_vec(&nets)?)?;
    let out = d.join("copper.json");
    ctx.kicad.helper()?.power_dump(&b, &np, &out)?;
    Ok(out)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn pitch_follows_the_rule_width() {
        let st = Stackup::jlc6();
        assert_eq!(default_pitch(&st, 5.0, 10.0), 0.1f64.min(st.width_exact(5.0, true, 10.0) / 12.0));
        assert_eq!(default_pitch(&st, 0.3, 10.0), 0.025);
    }

    /// a synthetic rail end to end: J1 -> 1 mm strip -> U1 at 3 A fails at 10 C, passes at 1 A
    #[test]
    fn rail_on_a_synthetic_dump() {
        let rect = |x0: f64, y0: f64, x1: f64, y1: f64| vec![vec![[x0, y0], [x1, y0], [x1, y1], [x0, y1]]];
        let l = "F.Cu".to_string();
        let pad = |r: &str, x0: f64| PadDump { reference: r.into(), num: "1".into(), value: "X".into(), x: x0 + 1.5, y: 2.0, drill: 0.0, courtyard: false, layers: vec![l.clone()], poly: vec![(l.clone(), vec![rect(x0, 0.5, x0 + 3.0, 3.5)])] };
        let net = NetDump { copper: vec![(l.clone(), vec![rect(0.0, 0.0, 4.0, 4.0), rect(4.0, 1.5, 10.0, 2.5), rect(10.0, 0.0, 14.0, 4.0)])], pads: vec![pad("J1", 0.5), pad("U1", 10.5)], vias: vec![] };
        let dump = Dump { layers: vec![l.clone(), "B.Cu".into()], nets: [("+V".to_string(), net)].into_iter().collect() };
        let mut cfg = Config::parse("[power.rails.V]\nnet = '+V'\ncurrent = 3.0\nsource = ['J1']\nloads = ['U1']\npitch = 0.05\n[power.rails.W]\nnet = '+V'\ncurrent = 1.0\nsource = ['J1']\nloads = ['=X']\npitch = 0.05\n").unwrap();
        cfg.validate().unwrap();
        let rows = analyse(&cfg, &dump, &Stackup::jlc6()).unwrap();
        let v = &rows[0];
        assert!(!v.pass && v.worst.dt > 10.0, "3 A on 1 mm: dT {}", v.worst.dt);
        assert!((v.worst.achievable - Stackup::jlc6().current(v.worst.neck.widths[0].1, true, 10.0)).abs() < 1e-9);
        assert!(rows[1].pass, "1 A on 1 mm: dT {}", rows[1].worst.dt);
        assert_eq!(rows[1].worst.n_dst, 1, "=VALUE selects U1 (J1 is the source)");
        let r = result(&rows, false);
        assert_eq!(r.status, Status::Fail);
        assert_eq!(r.metrics["fail"], 1);
        assert!(table(&rows).contains("FAIL"));
    }
}
