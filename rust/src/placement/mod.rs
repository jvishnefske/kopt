//! Placement optimisation: what `place-opt` (before routing) and `rubber-band-parts` (after it) share.
//!
//! * [`perimeter`]: the board perimeter detector (outline from the Edge.Cuts shapes, edge connectors, usage).
//! * [`loops`]: critical loops (connector protection, bypass capacitors, converter loops) and their cost.
//! * [`check`]: `kopt check BOARD loops perimeter`.
//! * this file: the parameters (`[place]`), a part's pose (translation and quarter turns), the cost model
//!   (weighted wirelength, loops, routing halo) and the exact legality check of a pose, which is `spread-place`'s
//!   own (`zoo::stages::spread::placement_legal`) plus containment in the detected perimeter.
//!
//! **Who moves** (both stages): what `spread-place` moves (unlocked, surface-mount, unique reference, no rule
//! area or copper graphic of its own, legal where it starts, no via on its pads) and matches `[place] movable`
//! (default `[gate] movable`, else `(C|R|L|FB|D|TP)\d+`), not `[place] freeze`. Before routing a part with a
//! track on a pad stays; after routing a part may carry tracks this run made (see `rubber-band-parts`). Edge
//! connectors (`perimeter::edge_parts`) stay, or slide along their edge with `[place] edge_slide`. Nothing ever
//! changes side. A board whose outline is open has no inside: nothing moves.

pub mod check;
pub mod loops;
pub mod perimeter;

use regex::Regex;
use std::collections::BTreeMap;

use crate::config::{rx, Config};
use crate::geom::{Shape, P};
use crate::model::{Footprint, Model, Track};
use crate::obstacles::{pad_items, Item, Obstacles};
use crate::route::general::Move;
#[cfg(test)]
use crate::route::general::Edits;
use crate::rules::Rules;
use crate::zoo::apply::move_footprint;
use crate::zoo::stages::spread::{bx_gap, bx_union, courtyard_rings, eligible_by, fp_box, has_drill, pitch_of, placement_legal, Bx, TOL};

use loops::{Loop, Node};
use perimeter::{EdgePart, Perimeter};

/// Written coordinates are truncated to whole nanometres (`zoo::apply::iu`), which can add a nanometre or two to a
/// displacement: the stages stay this far inside `max_move`, so the written board never exceeds it.
pub const MOVE_MARGIN: f64 = 3e-6;

/// `max_move` less the truncation margin (never negative).
pub fn reach(max_move: f64) -> f64 {
    (max_move - MOVE_MARGIN).max(0.0)
}

/// `[gate] movable`'s default (as `check::checks`).
pub const MOVABLE: &str = r"(C|R|L|FB|D|TP)\d+";

/// Parameters of the placement stages (`[place]` over the defaults).
#[derive(Clone, Debug)]
pub struct PlaceParams {
    pub movable: Regex,
    pub freeze: Option<Regex>,
    pub max_move: f64,
    pub step: f64,
    pub rotate: bool,
    pub extra_space: f64,
    pub halo: f64,
    pub wl_weight: f64,
    pub rounds: usize,
    pub max_net_pads: usize,
    pub edge_slide: bool,
    pub band_max_move: f64,
    pub band_input_copper: bool,
}

impl PlaceParams {
    pub fn new(cfg: &Config) -> anyhow::Result<PlaceParams> {
        let c = &cfg.place;
        let max_move = c.max_move.unwrap_or(cfg.gate.max_move);
        let p = PlaceParams {
            movable: rx(c.movable.as_deref().or(cfg.gate.movable.as_deref()).unwrap_or(MOVABLE))?,
            freeze: c.freeze.as_deref().map(rx).transpose()?,
            max_move,
            step: c.step.unwrap_or(0.5),
            rotate: c.rotate.unwrap_or(false),
            extra_space: c.extra_space.unwrap_or(1.5),
            halo: c.halo.unwrap_or(0.5),
            wl_weight: c.wirelength_weight.unwrap_or(0.25),
            rounds: c.rounds.unwrap_or(24),
            max_net_pads: c.max_net_pads.unwrap_or(16),
            edge_slide: c.edge_slide.unwrap_or(false),
            band_max_move: c.band_max_move.unwrap_or(max_move.min(1.0)),
            band_input_copper: c.band_input_copper.unwrap_or(false),
        };
        anyhow::ensure!(p.max_move.is_finite() && (0.0..=500.0).contains(&p.max_move), "[place] max_move = {}: 0 to 500 mm", p.max_move);
        anyhow::ensure!(p.step.is_finite() && p.step > 0.0 && p.step <= 10.0, "[place] step = {}: above 0, at most 10 mm", p.step);
        anyhow::ensure!(p.extra_space.is_finite() && (1.0..=10.0).contains(&p.extra_space), "[place] extra_space = {}: 1 to 10", p.extra_space);
        anyhow::ensure!(p.halo.is_finite() && (0.0..=20.0).contains(&p.halo), "[place] halo = {}: 0 to 20", p.halo);
        anyhow::ensure!(p.wl_weight.is_finite() && (0.0..=100.0).contains(&p.wl_weight), "[place] wirelength_weight = {}: 0 to 100", p.wl_weight);
        anyhow::ensure!(p.rounds <= 1000, "[place] rounds = {}: at most 1000", p.rounds);
        anyhow::ensure!(p.max_net_pads >= 2, "[place] max_net_pads = {}: at least 2", p.max_net_pads);
        anyhow::ensure!(p.band_max_move.is_finite() && (0.0..=100.0).contains(&p.band_max_move), "[place] band_max_move = {}: 0 to 100 mm", p.band_max_move);
        Ok(p)
    }
}

// ------------------------------------------------------------------------------------------------ poses

/// Where a part is against its start: translated by `d`, turned by `k` quarter turns (KiCad's positive sense).
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Pose {
    pub d: P,
    pub k: u8,
}

impl Pose {
    pub fn is_start(&self) -> bool {
        self.d == (0.0, 0.0) && self.k.is_multiple_of(4)
    }
    pub fn dist(&self) -> f64 {
        self.d.0.hypot(self.d.1)
    }
}

/// `v` turned by `k` quarter turns as KiCad turns a footprint (y down: +90 degrees takes +x to -y).
pub fn turn(v: P, k: u8) -> P {
    match k % 4 {
        0 => v,
        1 => (v.1, -v.0),
        2 => (-v.0, -v.1),
        _ => (-v.1, v.0),
    }
}

/// A rotation in KiCad's range (-180, 180].
pub fn norm_rot(deg: f64) -> f64 {
    let mut r = deg % 360.0;
    if r > 180.0 {
        r -= 360.0;
    }
    if r <= -180.0 {
        r += 360.0;
    }
    r
}

/// A coordinate the writer keeps as it is. `zoo::apply::iu` (pcbnew's `FromMM`) truncates to whole nanometres and
/// is not idempotent: about one value in a hundred loses another nanometre on a second pass. A placement is applied
/// twice (the stage's board, then the write-back's move to that board's position), so the stages only use positions
/// that are fixed points of `iu`: else the write-back self-check finds the part 1 nm off.
pub fn stable(v: f64) -> f64 {
    let mut x = crate::zoo::apply::iu(v);
    for _ in 0..8 {
        let y = crate::zoo::apply::iu(x);
        if y == x {
            break;
        }
        x = y;
    }
    x
}

/// The move that puts `f0` at `pose` (at coordinates the writer keeps: `stable`).
pub fn move_of(f0: &Footprint, pose: Pose) -> Move {
    Move { reference: f0.reference.clone(), x: stable(f0.x + pose.d.0), y: stable(f0.y + pose.d.1), rot: if pose.k.is_multiple_of(4) { f0.rot } else { norm_rot(f0.rot + 90.0 * f64::from(pose.k % 4)) }, side: f0.side.clone() }
}

/// `f0` at `pose`, moved exactly as `Model::apply` moves it (nanometre truncation included).
pub fn posed(f0: &Footprint, pose: Pose, cu: &[String]) -> Footprint {
    let mut g = f0.clone();
    if pose.is_start() {
        return g;
    }
    // movable footprints own no rule areas (eligibility), so the board's list needs no update
    move_footprint(&mut g, &move_of(f0, pose), cu, &mut []);
    g
}

/// The pad positions of `f0` at `pose`, then its origin (the fast path of the cost; `posed` is the exact one).
pub fn posed_points(f0: &Footprint, pose: Pose) -> Vec<P> {
    let o = (f0.x, f0.y);
    let at = |p: P| {
        let t = turn((p.0 - o.0, p.1 - o.1), pose.k);
        (o.0 + pose.d.0 + t.0, o.1 + pose.d.1 + t.1)
    };
    f0.pads.iter().map(|p| at((p.x, p.y))).chain(std::iter::once(at(o))).collect()
}

/// A box of `f0` (given at the start) at `pose`.
pub fn posed_box(f0: &Footprint, b: Bx, pose: Pose) -> Bx {
    let o = (f0.x, f0.y);
    let mut out = [f64::INFINITY, f64::INFINITY, f64::NEG_INFINITY, f64::NEG_INFINITY];
    for c in [(b[0], b[1]), (b[2], b[1]), (b[2], b[3]), (b[0], b[3])] {
        let t = turn((c.0 - o.0, c.1 - o.1), pose.k);
        let q = (o.0 + pose.d.0 + t.0, o.1 + pose.d.1 + t.1);
        out = bx_union(out, [q.0, q.1, q.0, q.1]);
    }
    out
}

fn points_of(f: &Footprint) -> Vec<P> {
    f.pads.iter().map(|p| (p.x, p.y)).chain(std::iter::once((f.x, f.y))).collect()
}

// ------------------------------------------------------------------------------------------------ cost

/// The placement cost without the halo term: weighted half-perimeter wirelength of the signal nets and the
/// critical loops. Positions are per footprint: its pads, then its origin.
pub struct Cost {
    /// wirelength nets: pads (footprint, pad)
    pub nets: Vec<Vec<(usize, usize)>>,
    pub fp_nets: Vec<Vec<usize>>,
    pub loops: Vec<Loop>,
    pub fp_loops: Vec<Vec<usize>>,
    pub wl_weight: f64,
    pub area_weight: f64,
}

/// Positions with one footprint's replaced.
pub type Over<'a> = Option<(usize, &'a [P])>;

fn at(pts: &[Vec<P>], over: Over, fp: usize, pad: Option<usize>) -> P {
    let v: &[P] = match over {
        Some((k, v)) if k == fp => v,
        _ => &pts[fp],
    };
    v[pad.unwrap_or(v.len() - 1)]
}

impl Cost {
    /// Wirelength nets (2 to `max_net_pads` pads, no zone nets, with a pad on a footprint of `mov`) and the loops
    /// (those that touch a footprint of `mov`).
    pub fn new(m: &Model, mov: &[bool], all_loops: &[Loop], wl_weight: f64, area_weight: f64, max_net_pads: usize) -> Cost {
        let n = m.footprints.len();
        let zone_nets = m.zone_nets();
        let mut pads_of: BTreeMap<&str, Vec<(usize, usize)>> = BTreeMap::new();
        for (fi, f) in m.footprints.iter().enumerate() {
            for (pi, pd) in f.pads.iter().enumerate() {
                if !pd.net.is_empty() && !zone_nets.contains(&pd.net) {
                    pads_of.entry(pd.net.as_str()).or_default().push((fi, pi));
                }
            }
        }
        let nets: Vec<Vec<(usize, usize)>> = pads_of.into_values().filter(|v| v.len() >= 2 && v.len() <= max_net_pads && v.iter().any(|&(fi, _)| mov[fi])).collect();
        let mut fp_nets = vec![vec![]; n];
        for (ni, v) in nets.iter().enumerate() {
            let mut fs: Vec<usize> = v.iter().map(|x| x.0).collect();
            fs.sort_unstable();
            fs.dedup();
            for fi in fs {
                fp_nets[fi].push(ni);
            }
        }
        let loops: Vec<Loop> = all_loops.iter().filter(|l| l.fps().iter().any(|&f| mov[f])).cloned().collect();
        let mut fp_loops = vec![vec![]; n];
        for (li, l) in loops.iter().enumerate() {
            for f in l.fps() {
                fp_loops[f].push(li);
            }
        }
        Cost { nets, fp_nets, loops, fp_loops, wl_weight, area_weight }
    }

    pub fn hpwl(&self, net: usize, pts: &[Vec<P>], over: Over) -> f64 {
        let mut b = [f64::INFINITY, f64::INFINITY, f64::NEG_INFINITY, f64::NEG_INFINITY];
        for &(fi, pi) in &self.nets[net] {
            let q = at(pts, over, fi, Some(pi));
            b = bx_union(b, [q.0, q.1, q.0, q.1]);
        }
        (b[2] - b[0]) + (b[3] - b[1])
    }

    pub fn loop_cost(&self, l: usize, pts: &[Vec<P>], over: Over) -> f64 {
        self.loops[l].measure(&|n: &Node| at(pts, over, n.fp, n.pad), self.area_weight).cost
    }

    /// Cost change when footprint `i` takes the points `cand`.
    pub fn delta(&self, i: usize, pts: &[Vec<P>], cand: &[P]) -> f64 {
        let mut x = 0.0;
        for &n in &self.fp_nets[i] {
            x += self.wl_weight * (self.hpwl(n, pts, Some((i, cand))) - self.hpwl(n, pts, None));
        }
        for &l in &self.fp_loops[i] {
            x += self.loop_cost(l, pts, Some((i, cand))) - self.loop_cost(l, pts, None);
        }
        x
    }

    /// The share of footprint `i` in the cost (its nets and loops).
    pub fn share(&self, i: usize, pts: &[Vec<P>]) -> f64 {
        self.fp_nets[i].iter().map(|&n| self.wl_weight * self.hpwl(n, pts, None)).sum::<f64>() + self.fp_loops[i].iter().map(|&l| self.loop_cost(l, pts, None)).sum::<f64>()
    }

    pub fn wirelength(&self, pts: &[Vec<P>]) -> f64 {
        (0..self.nets.len()).map(|n| self.hpwl(n, pts, None)).sum()
    }

    pub fn loops_cost(&self, pts: &[Vec<P>]) -> f64 {
        (0..self.loops.len()).map(|l| self.loop_cost(l, pts, None)).sum()
    }

    pub fn total(&self, pts: &[Vec<P>]) -> f64 {
        self.wl_weight * self.wirelength(pts) + self.loops_cost(pts)
    }
}

/// The routing-halo penalty of a box `bi` of footprint `i` against every other footprint's box: for two footprints
/// that can see each other (same side, or either drilled), `max(0, halo_i + halo_j - gap)^2` (as `spread-place`).
pub fn halo_pen(i: usize, bi: Bx, bx: &[Bx], side_b: &[bool], drill: &[bool], halo: &[f64]) -> f64 {
    let mut t = 0.0;
    for j in 0..bx.len() {
        if j == i || !bx[j][0].is_finite() || (side_b[i] != side_b[j] && !drill[i] && !drill[j]) {
            continue;
        }
        let e = halo[i] + halo[j] - bx_gap(bi, bx[j]);
        if e > 0.0 {
            t += e * e;
        }
    }
    t
}

// ------------------------------------------------------------------------------------------------ world

/// What a placement stage knows about its board: who may move, the static obstacles, the perimeter, the cost.
pub struct World {
    pub cu: Vec<String>,
    pub per: Perimeter,
    pub edge: BTreeMap<usize, EdgePart>,
    /// may move at all (eligible, not an edge part that stays; the start legality is checked by `start_legal`)
    pub mov: Vec<bool>,
    /// everything that never moves: the other footprints, and every track / via but those of `dynamic_tracks`
    pub obs: Obstacles,
    pub f0: Vec<Footprint>,
    pub box0: Vec<Bx>,
    pub halo: Vec<f64>,
    pub drill: Vec<bool>,
    pub side_b: Vec<bool>,
    pub cost: Cost,
    /// every loop of the board (the cost keeps those that touch a movable footprint)
    pub detected: loops::Detected,
}

/// Where the footprints are during a search: the footprints, their pad items and their boxes, by index.
#[derive(Clone, Copy)]
pub struct Placed<'a> {
    pub cur: &'a [Footprint],
    pub items: &'a [Vec<Item>],
    pub bx: &'a [Bx],
}

impl World {
    /// `tolerate(track)`: tracks that do not hold the footprint whose pad they touch (they are then left out of the
    /// static obstacles when `dynamic(track index)` says so: the stage moves them itself).
    pub fn new(m: &Model, rules: &Rules, cfg: &Config, p: &PlaceParams, tolerate: &dyn Fn(&Track) -> bool, dynamic: &dyn Fn(usize) -> bool) -> anyhow::Result<World> {
        let cu = m.layer_names();
        let ep = perimeter::EdgeParams::new(cfg)?;
        let per = Perimeter::detect(m, ep.gap);
        let lp = loops::LoopParams::new(cfg)?;
        let detected = loops::detect(m, &lp)?;
        let mut mov = eligible_by(m, Some(&p.movable), p.freeze.as_ref(), tolerate);
        if !per.closed() {
            // an open outline has no inside
            mov.iter_mut().for_each(|x| *x = false);
        }
        let mut edge = BTreeMap::new();
        for e in perimeter::edge_parts(m, &per, &ep) {
            if !p.edge_slide {
                mov[e.fp] = false;
            }
            edge.insert(e.fp, e);
        }
        let wm = perimeter::with_outline(m, &per);
        let ms = Model {
            footprints: wm.footprints.iter().zip(&mov).filter(|(_, &mv)| !mv).map(|(f, _)| f.clone()).collect(),
            tracks: wm.tracks.iter().enumerate().filter(|(i, _)| !dynamic(*i)).map(|(_, t)| t.clone()).collect(),
            ..wm.as_ref().clone()
        };
        let obs = Obstacles::new(&ms, rules, &|_| false, true);
        let box0: Vec<Bx> = m.footprints.iter().map(|f| fp_box(f, &cu)).collect();
        let pitch = pitch_of(m, rules);
        let halo = m.footprints.iter().map(|f| p.halo * pitch * (f.pads.len() as f64).sqrt().clamp(1.0, 8.0)).collect();
        let cost = Cost::new(m, &mov, &detected.loops, p.wl_weight, lp.area_weight, p.max_net_pads);
        Ok(World { cu, per, edge, mov, obs, f0: m.footprints.clone(), box0, halo, drill: m.footprints.iter().map(has_drill).collect(), side_b: m.footprints.iter().map(|f| f.side == "B").collect(), cost, detected })
    }

    pub fn items_of(&self, f: &Footprint) -> Vec<Item> {
        f.pads.iter().flat_map(|p| pad_items(f, p, &self.cu)).filter(|it| it.layer.is_some()).collect()
    }

    /// Exact legality of footprint `i` as `f` (pad items `its`) with the other footprints where `at` has them:
    /// `spread-place`'s check against everything, plus the courtyard wholly inside the detected perimeter (no
    /// side across a cutout). Returns the work done (budget units).
    pub fn legal(&self, i: usize, f: &Footprint, its: &[Item], at: &Placed, rules: &Rules) -> (bool, u64) {
        let Placed { cur, items, bx } = *at;
        let rings = courtyard_rings(f);
        let work = std::cell::Cell::new(4 + 2 * its.len() as u64 + (cur.len() / 8) as u64);
        if !rings.iter().all(|r| self.per.contains_ring(r, TOL)) {
            return (false, work.get());
        }
        let bi = fp_box(f, &self.cu);
        let reach = self.obs.max_clr + 2.0 * TOL;
        let others = (0..cur.len()).filter(|&j| j != i && bx[j][0].is_finite() && bx_gap(bi, bx[j]) <= reach).map(|j| (&cur[j], self.mov[j].then(|| items[j].as_slice())));
        let ok = placement_legal(&self.obs, rules, &self.cu, f, its, others, &|n| work.set(work.get() + n));
        (ok, work.get())
    }

    /// The part of displacement `d` an edge part may take (it slides along its edge and stays on that edge
    /// segment), `d` itself for any other part; None when the part may not go there.
    pub fn edge_move(&self, i: usize, pose: Pose) -> Option<Pose> {
        let Some(e) = self.edge.get(&i) else { return Some(pose) };
        if !pose.k.is_multiple_of(4) {
            return None;
        }
        let d = e.slide(pose.d);
        let pts: Vec<P> = courtyard_rings(&self.f0[i]).into_iter().flatten().collect();
        e.on_segment(&pts, d).then_some(Pose { d, k: 0 })
    }
}

/// The points (pads, then origin) of every footprint of a model.
pub fn model_points(m: &Model) -> Vec<Vec<P>> {
    m.footprints.iter().map(points_of).collect()
}

/// The placement cost of a model with the loops and nets of `cost`, and its parts: (total, wirelength mm, loops).
pub fn cost_of(m: &Model, cost: &Cost) -> (f64, f64, f64) {
    let pts = model_points(m);
    (cost.total(&pts), cost.wirelength(&pts), cost.loops_cost(&pts))
}

/// What a placement run did, from the board before and after: the moved parts, the wirelength, the critical loops
/// (detected on `before`, measured on both), the perimeter and how full the board is. `text`: the loop table.
pub fn report(before: &Model, after: &Model, cfg: &Config) -> anyhow::Result<serde_json::Value> {
    use serde_json::json;
    // (+ 0.0: an empty sum is -0.0)
    let r3 = |v: f64| (v * 1000.0).round() / 1000.0 + 0.0;
    let lp = loops::LoopParams::new(cfg)?;
    let p = PlaceParams::new(cfg)?;
    let det = loops::detect(before, &lp)?;
    let (rb, ra) = (loops::report(&det, before, &lp), loops::report(&det, after, &lp));
    let all = vec![true; before.footprints.len()];
    let cost = Cost::new(before, &all, &det.loops, p.wl_weight, lp.area_weight, p.max_net_pads);
    let (wl0, wl1) = (cost.wirelength(&model_points(before)), cost.wirelength(&model_points(after)));
    let mut moves = vec![];
    for (f0, f1) in before.footprints.iter().zip(&after.footprints) {
        let d = (f1.x - f0.x).hypot(f1.y - f0.y);
        if d > 1e-6 || (f1.rot - f0.rot).abs() > 1e-6 {
            moves.push(json!({"ref": f0.reference, "mm": r3(d), "rot": [f0.rot, f1.rot]}));
        }
    }
    let ep = perimeter::EdgeParams::new(cfg)?;
    let per = Perimeter::detect(after, ep.gap);
    let dist_of = |m: &serde_json::Value| m["mm"].as_f64().unwrap_or(0.0);
    Ok(json!({
        "moved": moves.len(), "rotated": moves.iter().filter(|m| m["rot"][0] != m["rot"][1]).count(),
        "total_mm": r3(moves.iter().map(dist_of).sum::<f64>()), "max_mm": r3(moves.iter().map(dist_of).fold(0.0, f64::max)),
        "hpwl_mm": [r3(wl0), r3(wl1)],
        "loops": {"before": {"classes": rb["classes"], "total": rb["total"]}, "after": {"classes": ra["classes"], "total": ra["total"]}, "skipped": rb["skipped"]},
        "loops_before": rb["loops"], "loops_after": ra["loops"],
        "perimeter": check::perimeter_json(after, &per, &ep),
        "moves": moves,
        "text": loops::table(&rb, Some(&ra)),
    }))
}

/// A track as a clearance item (layer index `l`).
pub fn track_item(t: &Track, l: usize) -> Item {
    Item { shape: crate::obstacles::track_shape(t), r: t.w / 2.0, net: t.net.clone(), layer: Some(l), kind: crate::obstacles::Kind::Track, refd: String::new(), tag: None, clr: None }
}

/// Do two copper items of different nets on one layer break their clearance?
pub fn items_clash(a: &Item, b: &Item, rules: &Rules) -> bool {
    crate::zoo::stages::spread::pads_clash(a, b, rules)
}

/// The bounding box of an item, grown by its radius.
pub fn item_box(it: &Item) -> Bx {
    let (x0, y0, x1, y1) = it.shape.bbox();
    [x0 - it.r, y0 - it.r, x1 + it.r, y1 + it.r]
}

/// Is point `p` on the copper of pad item `it`?
pub fn on_pad(it: &Item, p: P) -> bool {
    it.shape.distance(&Shape::Point(p)) <= it.r + TOL
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::placement::loops::tests::{board, two};

    #[test]
    fn params_follow_the_gate_and_validate() {
        let p = PlaceParams::new(&Config::default()).unwrap();
        assert_eq!((p.max_move, p.band_max_move, p.rotate, p.extra_space, p.edge_slide, p.band_input_copper), (1.0, 1.0, false, 1.5, false, false));
        assert!(p.movable.is_match("C12") && p.movable.is_match("FB3") && !p.movable.is_match("U1") && !p.movable.is_match("J2"));
        let c = Config::parse("[gate]\nmovable = 'C.*'\nmax_move = 4.0\n").unwrap();
        let p = PlaceParams::new(&c).unwrap();
        assert_eq!((p.max_move, p.band_max_move), (4.0, 1.0));
        assert!(p.movable.is_match("C1") && !p.movable.is_match("R1"));
        let c = Config::parse("[gate]\nmovable = 'C.*'\n[place]\nmovable = 'R.*'\nfreeze = 'R9'\nmax_move = 0.4\nrotate = true\nband_input_copper = true\n").unwrap();
        let p = PlaceParams::new(&c).unwrap();
        assert!(p.movable.is_match("R1") && !p.movable.is_match("C1") && p.freeze.unwrap().is_match("R9") && p.rotate && p.band_input_copper);
        assert_eq!((p.max_move, p.band_max_move), (0.4, 0.4));
        for bad in ["max_move = -1", "step = 0", "extra_space = 0.5", "halo = 99", "wirelength_weight = -1", "rounds = 5000", "max_net_pads = 1", "band_max_move = 1000", "movable = '('"] {
            let mut c = Config::parse(&format!("[place]\n{bad}\n")).unwrap();
            assert!(c.validate().is_err(), "{bad}");
        }
        assert!(Config::parse("[place]\nbogus = 1\n").is_err());
        assert!(Config::parse("[perimeter]\ngap = 0.1\nedge_margin = 1.0\nconnectors = 'J.*'\n").unwrap().validate().is_ok());
    }

    #[test]
    fn poses_turn_like_kicad() {
        assert_eq!((turn((1.0, 0.0), 1), turn((1.0, 0.0), 2), turn((1.0, 0.0), 3), turn((1.0, 2.0), 4)), ((0.0, -1.0), (-1.0, -0.0), (-0.0, 1.0), (1.0, 2.0)));
        assert_eq!((norm_rot(270.0), norm_rot(-180.0), norm_rot(180.0), norm_rot(450.0), norm_rot(-90.0)), (-90.0, 180.0, 180.0, 90.0, -90.0));
        let m = board(vec![two("C1", "100n", 10.0, 10.0, "A", "B")]);
        let f0 = &m.footprints[0];
        let cu = m.layer_names();
        for k in 0..4u8 {
            let pose = Pose { d: (1.25, -0.5), k };
            let exact = posed(f0, pose, &cu);
            let fast = posed_points(f0, pose);
            // the fast points are the exact footprint's pads and origin
            for (q, pd) in fast.iter().zip(&exact.pads) {
                assert!((q.0 - pd.x).abs() < 1e-6 && (q.1 - pd.y).abs() < 1e-6, "k {k}: {q:?} vs {:?}", (pd.x, pd.y));
            }
            assert!((fast[2].0 - exact.x).abs() < 1e-9 && (fast[2].1 - exact.y).abs() < 1e-9);
            assert_eq!(exact.rot, [0.0, 90.0, 180.0, -90.0][k as usize]);
            // and the fast box is the exact footprint's box
            let (a, b) = (posed_box(f0, fp_box(f0, &cu), pose), fp_box(&exact, &cu));
            assert!((0..4).all(|i| (a[i] - b[i]).abs() < 1e-6), "k {k}: {a:?} vs {b:?}");
        }
        assert!(Pose::default().is_start() && !Pose { d: (0.0, 0.0), k: 1 }.is_start());
        assert_eq!(Pose { d: (3.0, 4.0), k: 0 }.dist(), 5.0);
        assert_eq!(posed(f0, Pose::default(), &cu).pads[0].x, f0.pads[0].x);
    }

    #[test]
    fn cost_is_wirelength_plus_loops_and_deltas_agree() {
        let m = crate::placement::loops::tests::buck_board(false);
        let lp = loops::LoopParams::new(&Config::default()).unwrap();
        let det = loops::detect(&m, &lp).unwrap();
        let mov: Vec<bool> = m.footprints.iter().map(|f| f.reference.starts_with('C')).collect();
        let cost = Cost::new(&m, &mov, &det.loops, 0.25, lp.area_weight, 16);
        // every loop of this board touches a capacitor except the divider and the switch-inductor loop
        assert_eq!(cost.loops.len(), det.loops.len() - 3);
        let pts = model_points(&m);
        let (total, wl, lc) = cost_of(&m, &cost);
        assert!((total - (0.25 * wl + lc)).abs() < 1e-9 && wl > 0.0 && lc > 0.0);
        // moving C11 next to its pin: the delta is the change of the total
        let i = m.footprints.iter().position(|f| f.reference == "C11").unwrap();
        let cand = posed_points(&m.footprints[i], Pose { d: (-7.0, -4.0), k: 0 });
        let d = cost.delta(i, &pts, &cand);
        let mut pts2 = pts.clone();
        pts2[i] = cand;
        assert!((cost.total(&pts2) - total - d).abs() < 1e-9);
        assert!(d < -10.0, "the bypass loop got much shorter: {d}");
        assert!(cost.share(i, &pts) > cost.share(i, &pts2));
        // halo: two boxes 0.3 apart with halos 0.4 each overlap their halos by 0.5
        let bx = [[0.0, 0.0, 1.0, 1.0], [1.3, 0.0, 2.3, 1.0], [f64::NAN; 4]];
        let pen = halo_pen(0, bx[0], &bx, &[false, false, false], &[false, false, false], &[0.4, 0.4, 0.4]);
        assert!((pen - 0.25).abs() < 1e-12);
        assert_eq!(halo_pen(0, bx[0], &bx, &[false, true, false], &[false, false, false], &[0.4, 0.4, 0.4]), 0.0, "other side");
        assert!(halo_pen(0, bx[0], &bx, &[false, true, false], &[false, true, false], &[0.4, 0.4, 0.4]) > 0.0, "a drilled part is on both sides");
    }

    /// Positions are fixed points of the writer's truncation, so a placed board written back and applied again is
    /// the same board (regression: 4 of 366 parts of a real board came out 1 nm off the candidate).
    #[test]
    fn placed_positions_survive_the_write_back() {
        use crate::zoo::apply::iu;
        let mut unstable = 0;
        for k in 0..20_000 {
            let v = 60.0 + 0.00731 * f64::from(k);
            if iu(iu(v)) != iu(v) {
                unstable += 1;
            }
            assert_eq!(iu(stable(v)), stable(v), "{v}");
            assert!((stable(v) - v).abs() < 4e-6, "{v}");
        }
        assert!(unstable > 0, "the truncation is not idempotent: that is why `stable` exists");
        // every part of a board at awkward coordinates, moved and turned: the write-back check is exact
        let fps: Vec<serde_json::Value> = (0..60).map(|i| two(&format!("C{i}"), "100n", 10.0 + 132.95 / 7.0 * f64::from(i % 4), 5.0 + 0.8731 * f64::from(i), "A", "B")).collect();
        let m = board(fps);
        let b = crate::zoo::Board::new(m);
        let cu = b.model().layer_names();
        let pose_of = |f: &Footprint| {
            let i: usize = f.reference[1..].parse().unwrap();
            Pose { d: (0.123457 * i as f64, -0.045679 * i as f64), k: (i % 4) as u8 }
        };
        let mv: Vec<Move> = b.model().footprints.iter().map(|f| move_of(f, pose_of(f))).collect();
        let out = b.try_apply(&Edits { engine: "t".into(), rip_mode: "none".into(), moves: mv, ..Default::default() }).unwrap();
        for (f0, f1) in b.model().footprints.iter().zip(&out.model().footprints) {
            let want = posed(f0, pose_of(f0), &cu);
            assert_eq!((f1.x, f1.y, f1.rot), (want.x, want.y, want.rot), "{}", f0.reference);
        }
        let (ed, _) = crate::zoo::writeback::writeback(b.model(), out.model());
        assert_eq!(ed.moves.len(), 59);
        assert_eq!(crate::zoo::writeback::check(b.model(), out.model(), &ed)["moved"], serde_json::json!(0));
    }

    #[test]
    fn report_compares_before_and_after() {
        let m = crate::placement::loops::tests::buck_board(false);
        let mut after = m.clone();
        let cu = m.layer_names();
        let i = m.footprints.iter().position(|f| f.reference == "C11").unwrap();
        after.footprints[i] = posed(&m.footprints[i], Pose { d: (-7.0, -4.0), k: 1 }, &cu);
        let r = report(&m, &after, &Config::default()).unwrap();
        assert_eq!((r["moved"].as_u64(), r["rotated"].as_u64(), r["moves"][0]["ref"].as_str()), (Some(1), Some(1), Some("C11")));
        assert!((r["max_mm"].as_f64().unwrap() - 65f64.sqrt()).abs() < 1e-3);
        let (b, a) = (&r["loops"]["before"]["classes"]["bypass"], &r["loops"]["after"]["classes"]["bypass"]);
        assert!(a["total_length_mm"].as_f64().unwrap() < b["total_length_mm"].as_f64().unwrap() - 10.0);
        assert_eq!(r["loops"]["before"]["classes"]["converter"], r["loops"]["after"]["classes"]["converter"]);
        assert_eq!(r["loops_before"].as_array().unwrap().len(), 10);
        assert!(r["text"].as_str().unwrap().contains("bypass") && r["perimeter"]["closed"] == serde_json::json!(true));
        assert!(r["hpwl_mm"][0].as_f64().unwrap() > 0.0);
        // nothing moved: nothing to list
        let r = report(&m, &m, &Config::default()).unwrap();
        assert_eq!((r["moved"].as_u64(), r["total_mm"].as_f64()), (Some(0), Some(0.0)));
    }
}
