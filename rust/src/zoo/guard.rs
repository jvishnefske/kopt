//! Harness guards, applied by the arena around every stage run (never by the stages themselves).
//!
//! 1. **run**: the stage runs on its own thread under `catch_unwind` and a wall timeout. A panic, an `Err` or a
//!    timeout scores as the input board (recorded). On timeout the budget is cancelled (the stage stops at its next
//!    `spend`; its thread is left to finish in the background).
//! 2. **purity**: the input board's hash is recomputed after the run; a change is recorded (`Impure`) and the run
//!    counts as failed.
//! 3. **budget**: `used > 1.05 * limit` is recorded (`Overrun`); the result is kept.
//! 4. **legality**: the output's new copper (by content against the input, `canon::diff`; pieces of input tracks
//!    that the canonical form split or merged do not count as new) must pass `check_new_copper` against the rest
//!    of the output and the board's via types. Nets with violations against fixed copper are dropped first; then
//!    conflicts between new copper of two nets are resolved by dropping the net of highest conflict degree
//!    (`general::greedy_drop`). A dropped net loses all its new copper (`Illegal`), it is not credited.
//! 5. **never worse** (`NeverWorse`): a scored net complete on the input and incomplete on the output gets its input
//!    copper back (all its tracks and vias as on the input, its output copper removed: `Restored`). `strict`: new
//!    copper of other nets that conflicts with the restored copper is dropped (`Dropped`), and so on until no
//!    complete net is lost. `soft` (arena default): a net is restored only where its input copper is legal on the
//!    output as it is; otherwise `Regressed` is recorded and the output kept. Measured on the 2076-pad 6-layer train
//!    board `rex-pre-regions` (419 -> 53 unrouted, the 10 regressed nets of E26): strict restores all 10 but cascades to 44 restored / 95 dropped nets and
//!    365 unrouted; see docs/design/DESIGN-ZOO.md. Footprint moves are not undone: restored copper is not re-checked against
//!    moved pads.

use serde::Serialize;
use std::collections::{BTreeMap, BTreeSet};
use std::panic::{catch_unwind, AssertUnwindSafe};
use std::sync::Arc;
use std::time::{Duration, Instant};

use crate::model::{Model, Track, Via};
use crate::obstacles::{check_new_copper, NetRoute, NewVia, Obstacles, Reason, Routes, Seg};
use crate::rules::Rules;
use crate::zoo::canon::{diff, Diff};
use crate::zoo::{score, Board, Ctx, Stage};

#[derive(Clone, Debug, Serialize, serde::Deserialize, PartialEq)]
#[serde(tag = "event", rename_all = "snake_case")]
pub enum Event {
    Panic { msg: String },
    Error { msg: String },
    Timeout { after_s: f64 },
    Impure,
    Overrun { used: u64, limit: u64 },
    Illegal { net: String, reasons: Vec<String> },
    Restored { net: String },
    Dropped { net: String },
    /// soft mode: the net got worse and its input copper is not legal on the output, so it was left as it is
    Regressed { net: String },
    /// the run reached the wall deadline of its budget (the arena's hard cap per job) before its work units: the
    /// result is kept but not reproducible
    WallCap { after_s: f64, used: u64 },
}

/// What the never-worse guard does with a scored net that was complete on the input and is not on the output.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, serde::Deserialize, clap::ValueEnum)]
#[serde(rename_all = "snake_case")]
pub enum NeverWorse {
    /// restore its input copper; drop new copper of other nets in the way (and repeat for the nets that breaks)
    Strict,
    /// restore its input copper only where that is legal on the output as it is (nothing else is dropped);
    /// otherwise record `Regressed` and keep the output. The arena default (strict measured on the 2076-pad 6-layer train board: 53 -> 365)
    Soft,
    /// record `Regressed` only
    Off,
}

/// What the arena keeps of one guarded run.
pub struct Outcome {
    /// the board that is scored (input on failure; legality and never-worse repairs applied)
    pub board: Board,
    /// the stage's own output (None on failure)
    pub raw: Option<Board>,
    pub events: Vec<Event>,
    pub used: u64,
    pub limit: u64,
    pub wall_s: f64,
    pub failed: bool,
}

/// Run `stage` on `input` under every guard (see the module doc). `timeout`: wall limit of the run itself.
pub fn run_guarded(stage: Arc<dyn Stage>, input: &Board, ctx: &Ctx, timeout: Option<Duration>, nw: NeverWorse) -> Outcome {
    let t0 = Instant::now();
    let mut events = vec![];
    let (tx, rx) = std::sync::mpsc::channel();
    let (b, c, s) = (input.clone(), ctx.clone(), stage.clone());
    // The stage runs in the caller's job pool (`pools::with_job_pool`: the arena's slot pool when jobs run
    // concurrently) and never in a pool larger than the caller's budget. Called from a worker of some other rayon
    // pool (no job pool; tests pin the thread count this way), it gets a fresh pool of that pool's size: a spawned
    // thread would otherwise use the global pool. Otherwise: the global pool (one job per process).
    let job_pool = crate::zoo::pools::job_pool();
    let pool_threads = if job_pool.is_none() { rayon::current_thread_index().map(|_| rayon::current_num_threads()) } else { None };
    let spawn = std::thread::Builder::new().name(format!("zoo-{}", stage.name())).spawn(move || {
        let run = || catch_unwind(AssertUnwindSafe(|| s.run(&b, &c)));
        let r = match job_pool.or_else(|| pool_threads.and_then(crate::zoo::pools::build)) {
            Some(pool) => pool.install(run),
            None => run(),
        };
        let _ = tx.send(r);
    });
    let res = match spawn {
        Err(e) => Some(Ok(Err(anyhow::anyhow!("spawn: {e}")))),
        Ok(_) => match timeout {
            Some(t) => rx.recv_timeout(t).ok(),
            None => rx.recv().ok(),
        },
    };
    let mut raw = None;
    match res {
        None => {
            ctx.budget.cancel();
            events.push(Event::Timeout { after_s: round3(t0.elapsed().as_secs_f64()) });
        }
        Some(Err(p)) => {
            let msg = p.downcast_ref::<String>().cloned().or_else(|| p.downcast_ref::<&str>().map(|s| s.to_string())).unwrap_or_else(|| "panic".into());
            events.push(Event::Panic { msg });
        }
        Some(Ok(Err(e))) => events.push(Event::Error { msg: format!("{e:#}") }),
        Some(Ok(Ok(out))) => raw = Some(out),
    }
    let wall_s = t0.elapsed().as_secs_f64();
    if input.rehash() != *input.hash() {
        events.push(Event::Impure);
        raw = None;
    }
    let (used, limit) = (ctx.budget.used(), ctx.budget.limit());
    if raw.is_some() && ctx.budget.past_deadline() && used < limit {
        events.push(Event::WallCap { after_s: round3(wall_s), used });
    }
    if (used as f64) > 1.05 * (limit as f64) {
        events.push(Event::Overrun { used, limit });
    }
    let failed = raw.is_none();
    let board = match &raw {
        None => input.clone(),
        Some(out) => {
            let (b1, ev1) = legality(input, out, &ctx.rules(out));
            events.extend(ev1);
            // the guard's scoring is not the stage's work: not charged to its budget
            let judge = Ctx { budget: crate::zoo::Budget::unlimited(), ..ctx.clone() };
            let (b2, ev2) = never_worse(input, &b1, &judge, nw);
            events.extend(ev2);
            b2
        }
    };
    Outcome { board, raw, events, used, limit, wall_s, failed }
}

fn round3(x: f64) -> f64 {
    (x * 1000.0).round() / 1000.0
}

/// `t` lies on the union of `rs` (same line): a piece of input copper the canonical form split or merged.
pub(crate) fn covered(t: &Track, rs: &[&Track]) -> bool {
    let len = crate::geom::dist(t.a, t.b);
    if len < 1e-9 || t.mid.is_some() {
        return false;
    }
    let mut iv: Vec<(f64, f64)> = vec![];
    for r in rs {
        if r.mid.is_some() || (r.w - t.w).abs() > 1e-9 {
            continue;
        }
        // both ends of r on t's line (within t or beyond it): project
        let on_line = |p: (f64, f64)| {
            let (dx, dy) = (t.b.0 - t.a.0, t.b.1 - t.a.1);
            ((p.0 - t.a.0) * dy - (p.1 - t.a.1) * dx).abs() / len < 1e-6
        };
        if !on_line(r.a) || !on_line(r.b) {
            continue;
        }
        let pr = |p: (f64, f64)| ((p.0 - t.a.0) * (t.b.0 - t.a.0) + (p.1 - t.a.1) * (t.b.1 - t.a.1)) / len;
        let (u, v) = (pr(r.a), pr(r.b));
        iv.push((u.min(v), u.max(v)));
    }
    iv.sort_by(|a, b| a.partial_cmp(b).unwrap());
    let mut reach = 0.0;
    for (u, v) in iv {
        if u > reach + 1e-6 {
            break;
        }
        reach = f64::max(reach, v);
    }
    reach >= len - 1e-6
}

fn via_layers_of(v: &Via, cu: &[String]) -> Option<Vec<String>> {
    let (t, b) = (cu.iter().position(|x| *x == v.top), cu.iter().position(|x| *x == v.bot));
    match (t, b) {
        (Some(0), Some(j)) if j + 1 == cu.len() => None,
        (Some(i), Some(j)) => Some(cu[i.min(j)..=i.max(j)].to_vec()),
        _ => None,
    }
}

/// New copper of `output` relative to `input` per net, and the indices of those tracks / vias in `output`.
fn new_copper(input: &Model, output: &Model, d: &Diff) -> (Routes, BTreeMap<String, (Vec<usize>, Vec<usize>)>) {
    let cu = output.layer_names();
    let mut removed_by: BTreeMap<(&str, &str), Vec<&Track>> = BTreeMap::new();
    for &i in &d.removed_tracks {
        let t = &input.tracks[i];
        removed_by.entry((t.net.as_str(), t.layer.as_str())).or_default().push(t);
    }
    let mut routes = Routes::new();
    let mut idx: BTreeMap<String, (Vec<usize>, Vec<usize>)> = BTreeMap::new();
    for &i in &d.added_tracks {
        let t = &output.tracks[i];
        if removed_by.get(&(t.net.as_str(), t.layer.as_str())).map(|rs| covered(t, rs)).unwrap_or(false) {
            continue;
        }
        routes.entry(t.net.clone()).or_insert_with(NetRoute::default).segs.push(Seg { layer: t.layer.clone(), a: t.a, b: t.b, w: t.w });
        idx.entry(t.net.clone()).or_default().0.push(i);
    }
    for &i in &d.added_vias {
        let v = &output.vias[i];
        routes.entry(v.net.clone()).or_insert_with(NetRoute::default).vias.push(NewVia { xy: (v.x, v.y), d: v.d, drill: v.drill, layers: via_layers_of(v, &cu) });
        idx.entry(v.net.clone()).or_default().1.push(i);
    }
    (routes, idx)
}

fn without(m: &Model, tracks: &BTreeSet<usize>, vias: &BTreeSet<usize>) -> Model {
    let mut o = m.clone();
    o.tracks = m.tracks.iter().enumerate().filter(|(i, _)| !tracks.contains(i)).map(|x| x.1.clone()).collect();
    o.vias = m.vias.iter().enumerate().filter(|(i, _)| !vias.contains(i)).map(|x| x.1.clone()).collect();
    o
}

fn reason_text(r: &Reason) -> String {
    match r {
        Reason::Fixed { layer, hits, .. } => format!("track on {layer} hits {}", hits.join(" ")),
        Reason::FixedVia { hits, .. } => format!("via hits {}", hits.join(" ")),
        Reason::New { layer, other } => format!("new copper on {layer} too close to new copper of {other}"),
        Reason::NewHole { other } => format!("hole clearance to new copper of {other}"),
        Reason::H2H { other } => format!("hole to hole with {other}"),
        Reason::PadVias { pad, .. } => format!("vias in pad {pad}"),
    }
}

/// Nets whose new copper must go so that the rest is legal: fixed-copper violators, then the greedy
/// conflict-graph drop among new copper (`general::greedy_drop`).
fn illegal_nets(obs: &Obstacles, routes: &Routes, rules: &Rules) -> BTreeMap<String, Vec<String>> {
    let mut out: BTreeMap<String, Vec<String>> = BTreeMap::new();
    let mut rt = routes.clone();
    // via types the board allows
    for (n, r) in &rt {
        for v in &r.vias {
            let kind = if v.layers.is_none() { "through" } else { "blind" };
            if !rules.via_type_ok(kind) {
                out.entry(n.clone()).or_default().push(format!("{kind} via not allowed"));
            }
        }
    }
    rt.retain(|n, _| !out.contains_key(n));
    for _ in 0..64 {
        let bad = check_new_copper(obs, &rt, rules);
        if bad.is_empty() {
            break;
        }
        let fixed: Vec<String> = bad.iter().filter(|(_, rs)| rs.iter().any(|r| matches!(r, Reason::Fixed { .. } | Reason::FixedVia { .. }))).map(|x| x.0.clone()).collect();
        let drop: BTreeSet<String> = if !fixed.is_empty() {
            fixed.into_iter().collect()
        } else {
            let mut edges = vec![];
            for (n, rs) in &bad {
                for r in rs {
                    if let Reason::New { other, .. } | Reason::NewHole { other } | Reason::H2H { other } = r {
                        edges.push(if n < other { (n.clone(), other.clone()) } else { (other.clone(), n.clone()) });
                    }
                }
            }
            edges.sort();
            edges.dedup();
            let cost = |n: &str| rt.get(n).map(|r| r.segs.len() + r.vias.len()).unwrap_or(0);
            let d = crate::route::general::greedy_drop(&edges, &cost);
            if d.is_empty() {
                bad.keys().cloned().collect()
            } else {
                d
            }
        };
        for n in drop {
            let why = bad.get(&n).map(|rs| rs.iter().take(3).map(reason_text).collect()).unwrap_or_default();
            out.entry(n.clone()).or_default().extend::<Vec<String>>(why);
            rt.remove(&n);
        }
    }
    out
}

/// Legality guard (see the module doc): `output` without the new copper of nets that would not be legal.
pub fn legality(input: &Board, output: &Board, rules: &Rules) -> (Board, Vec<Event>) {
    let (mi, mo) = (input.model(), output.model());
    let d = diff(mi, mo);
    let (routes, idx) = new_copper(mi, mo, &d);
    if routes.is_empty() {
        return (output.clone(), vec![]);
    }
    let all_t: BTreeSet<usize> = idx.values().flat_map(|x| x.0.iter().cloned()).collect();
    let all_v: BTreeSet<usize> = idx.values().flat_map(|x| x.1.iter().cloned()).collect();
    let base = without(mo, &all_t, &all_v);
    let mut obs = Obstacles::new(&base, rules, &|_| false, true);
    obs.slack = crate::obstacles::GUARD_SLACK;
    let bad = illegal_nets(&obs, &routes, rules);
    if bad.is_empty() {
        return (output.clone(), vec![]);
    }
    let mut dt = BTreeSet::new();
    let mut dv = BTreeSet::new();
    let mut ev = vec![];
    for (n, why) in bad {
        if let Some((t, v)) = idx.get(&n) {
            dt.extend(t.iter().cloned());
            dv.extend(v.iter().cloned());
        }
        ev.push(Event::Illegal { net: n, reasons: why });
    }
    (Board::new(without(mo, &dt, &dv)), ev)
}

/// Nets complete on `input` and incomplete on `output`.
pub fn worse_nets(input: &Board, output: &Board, ctx: &Ctx) -> Vec<String> {
    let (sin, sout) = (score::fast(input, ctx), score::fast(output, ctx));
    crate::zoo::derive::scored_nets(input.model()).into_iter().filter(|n| !sin.per_net.contains_key(n) && sout.per_net.contains_key(n)).collect()
}

/// Soft never-worse: restore a regressed net's input copper only when it is legal on the output as it is.
fn never_worse_soft(input: &Board, output: &Board, ctx: &Ctx, restore: bool) -> (Board, Vec<Event>) {
    let worse = worse_nets(input, output, ctx);
    let mut ev = vec![];
    if worse.is_empty() {
        return (output.clone(), ev);
    }
    let mi = input.model();
    let mut m = output.model().clone();
    let rules = ctx.rules(output);
    for n in worse {
        if !restore {
            ev.push(Event::Regressed { net: n });
            continue;
        }
        let mut rest = m.clone();
        rest.tracks.retain(|t| t.net != n);
        rest.vias.retain(|v| v.net != n);
        let cu = mi.layer_names();
        let mut r = NetRoute::default();
        r.segs = mi.tracks.iter().filter(|t| t.net == n && t.mid.is_none()).map(|t| Seg { layer: t.layer.clone(), a: t.a, b: t.b, w: t.w }).collect();
        r.vias = mi.vias.iter().filter(|v| v.net == n).map(|v| NewVia { xy: (v.x, v.y), d: v.d, drill: v.drill, layers: via_layers_of(v, &cu) }).collect();
        let mut obs = Obstacles::new(&rest, &rules, &|_| false, true);
        obs.slack = crate::obstacles::GUARD_SLACK;
        let rt: Routes = [(n.clone(), r)].into_iter().collect();
        if check_new_copper(&obs, &rt, &rules).is_empty() {
            rest.tracks.extend(mi.tracks.iter().filter(|t| t.net == n).cloned());
            rest.vias.extend(mi.vias.iter().filter(|v| v.net == n).cloned());
            m = rest;
            ev.push(Event::Restored { net: n });
        } else {
            ev.push(Event::Regressed { net: n });
        }
    }
    (Board::new(m), ev)
}

/// Never-worse guard (see the module doc and `NeverWorse`).
pub fn never_worse(input: &Board, output: &Board, ctx: &Ctx, mode: NeverWorse) -> (Board, Vec<Event>) {
    match mode {
        NeverWorse::Strict => never_worse_strict(input, output, ctx),
        NeverWorse::Soft => never_worse_soft(input, output, ctx, true),
        NeverWorse::Off => never_worse_soft(input, output, ctx, false),
    }
}

fn never_worse_strict(input: &Board, output: &Board, ctx: &Ctx) -> (Board, Vec<Event>) {
    let sin = score::fast(input, ctx);
    let scored: BTreeSet<String> = crate::zoo::derive::scored_nets(input.model()).into_iter().collect();
    let mut cur = output.clone();
    let mut restored: BTreeSet<String> = BTreeSet::new();
    let mut ev = vec![];
    for _ in 0..=scored.len() {
        let sout = score::fast(&cur, ctx);
        let worse: Vec<String> = scored.iter().filter(|n| !sin.per_net.contains_key(*n) && sout.per_net.contains_key(*n) && !restored.contains(*n)).cloned().collect();
        if worse.is_empty() {
            break;
        }
        let mi = input.model();
        let mut m = cur.model().clone();
        let ws: BTreeSet<&str> = worse.iter().map(|s| s.as_str()).collect();
        m.tracks.retain(|t| !ws.contains(t.net.as_str()));
        m.vias.retain(|v| !ws.contains(v.net.as_str()));
        m.tracks.extend(mi.tracks.iter().filter(|t| ws.contains(t.net.as_str())).cloned());
        m.vias.extend(mi.vias.iter().filter(|v| ws.contains(v.net.as_str())).cloned());
        for n in &worse {
            ev.push(Event::Restored { net: n.clone() });
            restored.insert(n.clone());
        }
        // new copper of other nets that conflicts with the restored copper goes
        let d = diff(mi, &m);
        let (routes, idx) = new_copper(mi, &m, &d);
        let all_t: BTreeSet<usize> = idx.values().flat_map(|x| x.0.iter().cloned()).collect();
        let all_v: BTreeSet<usize> = idx.values().flat_map(|x| x.1.iter().cloned()).collect();
        let base = without(&m, &all_t, &all_v);
        let rules = ctx.rules(&cur);
        let mut obs = Obstacles::new(&base, &rules, &|_| false, true);
        obs.slack = crate::obstacles::GUARD_SLACK;
        let bad = illegal_nets(&obs, &routes, &rules);
        let mut dt = BTreeSet::new();
        let mut dv = BTreeSet::new();
        for n in bad.keys() {
            if let Some((t, v)) = idx.get(n) {
                dt.extend(t.iter().cloned());
                dv.extend(v.iter().cloned());
            }
            ev.push(Event::Dropped { net: n.clone() });
        }
        cur = Board::new(without(&m, &dt, &dv));
    }
    (cur, ev)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::obstacles::{NetRoute, Seg};
    use crate::route::general::Edits;

    /// New tracks and vias at exactly the clearance from fixed copper, at coordinates that `apply::iu` truncates
    /// by 1 nm (e.g. 16.002 mm -> 16.001999 mm, as pcbnew's `FromMM` does): KiCad DRC accepts them (its
    /// clearance epsilon is 0.5 um, measured on KiCad 10), so the guard must not drop the net (regression: some
    /// were dropped, depending on float noise).
    #[test]
    fn exact_clearance_survives_nm_truncation() {
        let snap = crate::geom::snap;
        let mut dropped = 0;
        let mut n = 0;
        for k in 0..400 {
            let y = snap(16.002 + 0.003 * k as f64);
            if crate::zoo::apply::iu(y) == y {
                continue;
            }
            n += 1;
            for (dy, via) in [(-0.4, false), (0.4, false), (-0.6, true), (0.6, true)] {
                let mut m = crate::zoo::fixtures::two_nets();
                m.tracks = serde_json::from_value(serde_json::json!([
                    {"net": "GND", "layer": "F.Cu", "a": [5.0, snap(y + dy)], "b": [25.0, snap(y + dy)], "w": 0.2, "uuid": "g"}
                ]))
                .unwrap();
                let input = Board::new(m);
                let mut ed = Edits { rip_mode: "none".into(), ..Default::default() };
                let r = if via {
                    NetRoute { segs: vec![], vias: vec![crate::obstacles::NewVia { xy: (15.0, y), d: 0.6, drill: 0.3, layers: None }] }
                } else {
                    NetRoute { segs: vec![Seg { layer: "F.Cu".into(), a: (5.0, y), b: (25.0, y), w: 0.2 }], vias: vec![] }
                };
                ed.routes.insert("SIG1".into(), r);
                let rules = crate::rules::Rules::new(input.model(), &crate::config::Config::default());
                // the router's own check of its candidate copper passes
                let obs = Obstacles::new(input.model(), &rules, &|_| false, true);
                assert!(check_new_copper(&obs, &ed.routes, &rules).is_empty());
                let (_, ev) = legality(&input, &input.apply(&ed), &rules);
                dropped += ev.len();
            }
        }
        assert!(n > 10);
        // the case seen on hackrf-operacake (greedy-lee, seed 0): rules 0.2794 / 0.1524, a new track at 128.0287 mm
        // written as 128.028699 mm, 0.1524 - 1 nm - 1.6e-14 from a fixed track: dropped before GUARD_SLACK
        {
            let mut m = crate::zoo::fixtures::two_nets();
            m.netclasses.get_mut("Default").unwrap().clearance = Some(0.1524);
            m.netclasses.get_mut("Default").unwrap().track = Some(0.2794);
            m.tracks = serde_json::from_value(serde_json::json!([{"net": "GND", "layer": "F.Cu", "a": [110.7567, 127.5969], "b": [116.586, 127.5969], "w": 0.2794, "uuid": "g"}])).unwrap();
            m.outline = vec![crate::model::PolyH { outer: vec![(100.0, 120.0), (130.0, 120.0), (130.0, 140.0), (100.0, 140.0)], holes: vec![] }];
            m.outline_bbox = [100.0, 120.0, 130.0, 140.0];
            let input = Board::new(m);
            let mut ed = Edits { rip_mode: "none".into(), ..Default::default() };
            ed.routes.insert("SIG1".into(), NetRoute { segs: vec![Seg { layer: "F.Cu".into(), a: (113.5634, 128.0287), b: (115.7224, 128.0287), w: 0.2794 }], vias: vec![] });
            let rules = crate::rules::Rules::new(input.model(), &crate::config::Config::default());
            let obs = Obstacles::new(input.model(), &rules, &|_| false, true);
            assert!(check_new_copper(&obs, &ed.routes, &rules).is_empty(), "the candidate is legal");
            let out = input.apply(&ed);
            assert_eq!(out.model().tracks.iter().find(|t| t.net == "SIG1").unwrap().a.1, 128.028699);
            let (_, ev) = legality(&input, &out, &rules);
            assert!(ev.is_empty(), "{ev:?}");
        }
        assert_eq!(dropped, 0, "{dropped} of {} exact-clearance candidates dropped after nm truncation", 4 * n);
        // a real violation (10 nm) is still dropped
        let mut m = crate::zoo::fixtures::two_nets();
        m.tracks = serde_json::from_value(serde_json::json!([{"net": "GND", "layer": "F.Cu", "a": [5.0, 15.602], "b": [25.0, 15.602], "w": 0.2, "uuid": "g"}])).unwrap();
        let input = Board::new(m);
        let mut ed = Edits { rip_mode: "none".into(), ..Default::default() };
        ed.routes.insert("SIG1".into(), NetRoute { segs: vec![Seg { layer: "F.Cu".into(), a: (5.0, 16.00199), b: (25.0, 16.00199), w: 0.2 }], vias: vec![] });
        let rules = crate::rules::Rules::new(input.model(), &crate::config::Config::default());
        let (_, ev) = legality(&input, &input.apply(&ed), &rules);
        assert_eq!(ev.len(), 1, "{ev:?}");
    }
}
