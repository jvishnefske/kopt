//! `spread-place`: pre-routing placement spreading (a `Pre` stage; `kopt route --spread`, options in `[spread]`).
//!
//! Dense clusters of parts leave the router no channels. This stage moves movable footprints apart by small
//! translations so that each one keeps a routing halo around it, while it holds the wirelength of their nets and
//! every placement rule exactly. It never rotates, flips or swaps parts.
//!
//! **Who moves.** A footprint may move when all of these hold: it is not locked, it has pads and none of them is
//! drilled (through-hole parts, connectors and mounting holes stay), no track or via touches its pads (a part with
//! copper on it stays: moving it would drag or open that copper), it owns no rule area and no copper graphic, its
//! reference is unique on the board (the write-back moves footprints by reference), it matches `[spread] movable`
//! (default: every footprint) and not `[spread] freeze`, and its starting place passes the legality check below
//! (a part that is already in conflict is not ours to vouch for).
//!
//! **Cost.** For two footprints that can see each other (same side, or either has a drilled pad) with boxes
//! (courtyard and pads) `gap` apart, the overlap penalty is `max(0, halo_i + halo_j - gap)^2`, where
//! `halo = halo_factor * pitch * clamp(sqrt(pads), 1, 8)` and `pitch` is the track width plus clearance of the board's median net:
//! a part with more pads asks for more room to escape. The wirelength term is `wirelength_weight` times the
//! half-perimeter wirelength (HPWL) of every signal net with 2 to `max_net_pads` pads (zone nets and rails are left
//! out: they connect through planes). The cost is the sum of both.
//!
//! **Search.** Greedy descent, deterministic: rounds over the movable footprints, the most crowded first (ties by
//! reference). Each one tries the 8 compass moves at `step`, then `step / 2`, then `step / 4`; the candidates that
//! lower the cost are tried best first and the first legal one is kept. A footprint never ends further than
//! `max_move` from where it started. Rounds stop when nothing moves, at `rounds`, or when the budget runs out.
//!
//! **Legality (exact, every accepted move).** The moved footprint (moved exactly as `Model::apply` moves it,
//! nanometre truncation included) must have: a courtyard that touches no other courtyard on its side (a
//! footprint without a courtyard uses its bounding box), lies inside the board outline and outside every
//! `no_footprints` keepout of its side; pads that keep the copper-to-edge distance, stay out of `no_pads` keepouts,
//! and keep the clearance (net class, custom rules, pad overrides) to every pad, track, via, teardrop, copper
//! graphic and thermal spoke of every other footprint and net. Zone fills are not obstacles: KiCad refills them
//! after the move (the route gate runs KiCad's refill and DRC).
//!
//! **Never worse.** The output is scored with the fast scorer; when any net has more missing connections than on
//! the input, the footprints on those nets are frozen and the search runs again from the input (at most 3 times),
//! else the input is returned unchanged.

use std::collections::{BTreeMap, BTreeSet};

use regex::Regex;
use rstar::{primitives::GeomWithData, primitives::Rectangle, RTree, AABB};

use crate::config::{self, SpreadCfg};
use crate::geom::{Shape, P};
use crate::model::{Footprint, Model};
use crate::obstacles::{pad_items, track_shape, via_layers, Item, Obstacles};
use crate::place::courtyards_overlap;
use crate::route::general::{Edits, Move};
use crate::rules::Rules;
use crate::zoo::apply::move_footprint;
use crate::zoo::registry::Registry;
use crate::zoo::{cost_units, score, Board, Ctx, Kind, Stage};

/// Distance tolerance of the clearance checks (as `obstacles::TOL`).
pub(crate) const TOL: f64 = 1e-6;
/// Attempts of the never-worse loop (freeze the footprints of nets that got worse, search again).
const ATTEMPTS: usize = 3;

/// Parameters of the spreading (defaults below; `[spread]` keys override them).
#[derive(Clone, Debug)]
pub struct SpreadParams {
    pub movable: Option<Regex>,
    pub freeze: Option<Regex>,
    /// largest distance from the input position, mm
    pub max_move: f64,
    /// largest trial step, mm (then step / 2, step / 4)
    pub step: f64,
    /// halo factor (in pitches times sqrt(pads))
    pub halo: f64,
    /// weight of HPWL (per mm) against the overlap penalty (per mm^2)
    pub wl_weight: f64,
    pub rounds: usize,
    pub max_net_pads: usize,
}

impl Default for SpreadParams {
    fn default() -> Self {
        SpreadParams { movable: None, freeze: None, max_move: 2.0, step: 0.5, halo: 1.0, wl_weight: 0.25, rounds: 24, max_net_pads: 16 }
    }
}

impl SpreadParams {
    /// These parameters with `[spread]` over them (a key that is set wins); checks the ranges.
    pub fn merged(&self, c: &SpreadCfg) -> anyhow::Result<SpreadParams> {
        let r = |o: &Option<String>| o.as_deref().map(config::rx).transpose();
        let mut p = self.clone();
        if c.movable.is_some() {
            p.movable = r(&c.movable)?;
        }
        if c.freeze.is_some() {
            p.freeze = r(&c.freeze)?;
        }
        p.max_move = c.max_move.unwrap_or(p.max_move);
        p.step = c.step.unwrap_or(p.step);
        p.halo = c.halo.unwrap_or(p.halo);
        p.wl_weight = c.wirelength_weight.unwrap_or(p.wl_weight);
        p.rounds = c.rounds.unwrap_or(p.rounds);
        p.max_net_pads = c.max_net_pads.unwrap_or(p.max_net_pads);
        anyhow::ensure!(p.max_move.is_finite() && p.max_move >= 0.0 && p.max_move <= 100.0, "[spread] max_move = {}: 0 to 100 mm", p.max_move);
        anyhow::ensure!(p.step.is_finite() && p.step > 0.0 && p.step <= 10.0, "[spread] step = {}: above 0, at most 10 mm", p.step);
        anyhow::ensure!(p.halo.is_finite() && (0.0..=20.0).contains(&p.halo), "[spread] halo = {}: 0 to 20", p.halo);
        anyhow::ensure!(p.wl_weight.is_finite() && (0.0..=100.0).contains(&p.wl_weight), "[spread] wirelength_weight = {}: 0 to 100", p.wl_weight);
        anyhow::ensure!(p.rounds <= 1000, "[spread] rounds = {}: at most 1000", p.rounds);
        anyhow::ensure!(p.max_net_pads >= 2, "[spread] max_net_pads = {}: at least 2", p.max_net_pads);
        Ok(p)
    }
}

/// The `spread-place` stage.
pub struct Spread {
    pub name: String,
    pub p: SpreadParams,
}

impl Default for Spread {
    fn default() -> Self {
        Spread { name: "spread-place".into(), p: SpreadParams::default() }
    }
}

pub fn register(r: &mut Registry) {
    r.stage(Spread::default(), "pre: spread movable footprints apart (routing halo by pad count vs HPWL, greedy compass moves, exact courtyard / clearance / edge / keepout checks), never worse");
}

impl Stage for Spread {
    fn name(&self) -> &str {
        &self.name
    }
    fn kind(&self) -> Kind {
        Kind::Pre
    }
    fn run(&self, b: &Board, ctx: &Ctx) -> anyhow::Result<Board> {
        let p = self.p.merged(&ctx.cfg.spread)?;
        spread(b, ctx, &p, &self.name)
    }
}

// ------------------------------------------------------------------------------------------------ geometry

pub(crate) type Bx = [f64; 4];

pub(crate) fn bx_union(a: Bx, b: Bx) -> Bx {
    [a[0].min(b[0]), a[1].min(b[1]), a[2].max(b[2]), a[3].max(b[3])]
}

pub(crate) fn bx_shift(a: Bx, d: P) -> Bx {
    [a[0] + d.0, a[1] + d.1, a[2] + d.0, a[3] + d.1]
}

/// Euclidean gap between two boxes (0 when they overlap or touch).
pub fn bx_gap(a: Bx, b: Bx) -> f64 {
    let dx = (a[0] - b[2]).max(b[0] - a[2]).max(0.0);
    let dy = (a[1] - b[3]).max(b[1] - a[3]).max(0.0);
    (dx * dx + dy * dy).sqrt()
}

/// A footprint's courtyard rings, or its bounding box when it has none (as `place`).
pub fn courtyard_rings(f: &Footprint) -> Vec<Vec<P>> {
    if f.courtyard.is_empty() {
        let b = f.bbox;
        return vec![vec![(b[0], b[1]), (b[2], b[1]), (b[2], b[3]), (b[0], b[3])]];
    }
    f.courtyard.iter().map(|c| c.outer.clone()).collect()
}

pub(crate) fn rings_box(rs: &[Vec<P>]) -> Bx {
    let mut b = [f64::INFINITY, f64::INFINITY, f64::NEG_INFINITY, f64::NEG_INFINITY];
    for r in rs {
        for p in r {
            b = bx_union(b, [p.0, p.1, p.0, p.1]);
        }
    }
    b
}

/// The box of everything a footprint occupies: courtyard (or bbox) and pad copper.
pub(crate) fn fp_box(f: &Footprint, layers: &[String]) -> Bx {
    let mut b = rings_box(&courtyard_rings(f));
    for p in &f.pads {
        for it in pad_items(f, p, layers) {
            let (x0, y0, x1, y1) = it.shape.bbox();
            b = bx_union(b, [x0 - it.r, y0 - it.r, x1 + it.r, y1 + it.r]);
        }
    }
    b
}

/// `f` translated by `d` exactly as `Model::apply` moves it (a `Move` to the new position).
fn moved(f: &Footprint, d: P, cu: &[String]) -> Footprint {
    let mut g = f.clone();
    if d == (0.0, 0.0) {
        return g;
    }
    let mv = Move { reference: f.reference.clone(), x: f.x + d.0, y: f.y + d.1, rot: f.rot, side: f.side.clone() };
    // movable footprints own no rule areas (eligibility), so the board's list needs no update
    move_footprint(&mut g, &mv, cu, &mut []);
    g
}

pub(crate) fn has_drill(f: &Footprint) -> bool {
    f.pads.iter().any(|p| p.drill > 0.0)
}

/// Some point of every ring inside the board (the outline polygons; no outline: anywhere).
fn inside_board(obs: &Obstacles, rings: &[Vec<P>]) -> bool {
    obs.inside.is_empty() || rings.iter().flatten().all(|&p| obs.inside.iter().any(|s| s.contains(p) || s.distance(&Shape::Point(p)) <= TOL))
}

/// Do two pad items of different footprints break their clearance (copper on one layer, different nets)?
pub(crate) fn pads_clash(a: &Item, b: &Item, rules: &Rules) -> bool {
    if a.layer.is_none() || a.layer != b.layer {
        return false;
    }
    if !a.net.is_empty() && a.net == b.net {
        return false;
    }
    let c = rules.clr(&a.net, &b.net).max(a.clr.unwrap_or(0.0)).max(b.clr.unwrap_or(0.0));
    a.shape.distance(&b.shape) - a.r - b.r < c - TOL
}

/// Exact placement legality of footprint `f` (pad items `its`) against the static obstacles `obs` (everything that
/// never moves) and the `others` (footprints where they are now; with their pad items when they are not in `obs`):
/// the module doc's "Legality". `charge` is told the work of each pad-to-pad comparison (budget units). Shared by
/// `spread-place`, `place-opt` and `rubber-band-parts`.
pub(crate) fn placement_legal<'f>(obs: &Obstacles, rules: &Rules, cu: &[String], f: &Footprint, its: &[Item], others: impl Iterator<Item = (&'f Footprint, Option<&'f [Item]>)>, charge: &dyn Fn(u64)) -> bool {
    let rings = courtyard_rings(f);
    if !inside_board(obs, &rings) {
        return false;
    }
    let side_cu = if f.side == "B" { "B.Cu" } else { "F.Cu" };
    for r in &rings {
        if !obs.keepout_ok(&Shape::Poly(r.clone(), vec![]), 0.0, Some(side_cu), "footprint") {
            return false;
        }
    }
    for it in its {
        let Some(l) = it.layer else { continue };
        if !obs.copper_conflicts(&it.shape, it.r, &it.net, l, rules, None, true).is_empty() {
            return false;
        }
        if !obs.edge_ok(&it.shape, it.r) || !obs.keepout_ok(&it.shape, it.r, Some(&cu[l]), "pad") {
            return false;
        }
    }
    for (g, gits) in others {
        if g.side == f.side && courtyards_overlap(&rings, &courtyard_rings(g)) {
            return false;
        }
        if let Some(gits) = gits {
            charge((its.len() * gits.len()) as u64 / 4 + 1);
            if its.iter().any(|a| gits.iter().any(|b| pads_clash(a, b, rules))) {
                return false;
            }
        }
    }
    true
}

// ------------------------------------------------------------------------------------------------ engine

struct Eng<'a> {
    ctx: &'a Ctx,
    rules: &'a Rules,
    cu: Vec<String>,
    /// input footprints
    f0: Vec<Footprint>,
    /// current footprints (moved ones translated)
    cur: Vec<Footprint>,
    disp: Vec<P>,
    /// may be tried (movable and legal at the start)
    tryable: Vec<bool>,
    /// not in the static obstacles: its pads are checked pairwise (movable at the start)
    dynamic: Vec<bool>,
    box0: Vec<Bx>,
    halo: Vec<f64>,
    drill: Vec<bool>,
    near: Vec<Vec<usize>>,
    /// pad items per footprint at its current place
    items: Vec<Vec<Item>>,
    /// nets of the wirelength: pads (footprint, pad index)
    nets: BTreeMap<String, Vec<(usize, usize)>>,
    /// footprint -> its wirelength nets
    fp_nets: Vec<Vec<String>>,
    obs: Obstacles,
    p: &'a SpreadParams,
    /// budget left untouched for the never-worse scores
    reserve: u64,
}

impl<'a> Eng<'a> {
    fn live(&self) -> bool {
        !self.ctx.budget.exhausted() && self.ctx.budget.remaining() > self.reserve
    }

    fn pen(&self, i: usize, j: usize, bi: Bx) -> f64 {
        if self.cur[i].side != self.cur[j].side && !self.drill[i] && !self.drill[j] {
            return 0.0;
        }
        let bj = bx_shift(self.box0[j], self.disp[j]);
        let e = self.halo[i] + self.halo[j] - bx_gap(bi, bj);
        if e > 0.0 {
            e * e
        } else {
            0.0
        }
    }

    /// overlap penalty of footprint i at displacement d against its neighbours where they are now
    fn local(&self, i: usize, d: P) -> f64 {
        let bi = bx_shift(self.box0[i], d);
        self.near[i].iter().map(|&j| self.pen(i, j, bi)).sum()
    }

    fn pad_xy(&self, fi: usize, pi: usize, over: Option<(usize, P)>) -> P {
        let d = match over {
            Some((k, d)) if k == fi => d,
            _ => self.disp[fi],
        };
        let p = &self.f0[fi].pads[pi];
        (p.x + d.0, p.y + d.1)
    }

    fn hpwl(&self, net: &str, over: Option<(usize, P)>) -> f64 {
        let mut b = [f64::INFINITY, f64::INFINITY, f64::NEG_INFINITY, f64::NEG_INFINITY];
        for &(fi, pi) in &self.nets[net] {
            let q = self.pad_xy(fi, pi, over);
            b = bx_union(b, [q.0, q.1, q.0, q.1]);
        }
        (b[2] - b[0]) + (b[3] - b[1])
    }

    /// cost change of moving footprint i to displacement d
    fn delta(&self, i: usize, d: P) -> f64 {
        let mut x = self.local(i, d) - self.local(i, self.disp[i]);
        for n in &self.fp_nets[i] {
            x += self.p.wl_weight * (self.hpwl(n, Some((i, d))) - self.hpwl(n, None));
        }
        x
    }

    /// Exact legality of footprint `i` as `f` (pad items `its`) against the board as it is now.
    fn legal(&self, i: usize, f: &Footprint, its: &[Item]) -> bool {
        self.ctx.budget.spend(4 + 2 * its.len() as u64 + self.near[i].len() as u64);
        let others = self.near[i].iter().map(|&j| (&self.cur[j], self.dynamic[j].then(|| self.items[j].as_slice())));
        placement_legal(&self.obs, self.rules, &self.cu, f, its, others, &|n| {
            self.ctx.budget.spend(n);
        })
    }

    fn items_of(&self, f: &Footprint) -> Vec<Item> {
        f.pads.iter().flat_map(|p| pad_items(f, p, &self.cu)).filter(|it| it.layer.is_some()).collect()
    }

    /// One greedy pass. Returns the number of accepted moves.
    fn pass(&mut self) -> usize {
        let mut order: Vec<(f64, usize)> = (0..self.cur.len()).filter(|&i| self.tryable[i]).map(|i| (self.local(i, self.disp[i]), i)).collect();
        // most crowded first; ties by reference (unique for movable footprints), then index
        order.sort_by(|a, b| b.0.total_cmp(&a.0).then_with(|| self.f0[a.1].reference.cmp(&self.f0[b.1].reference)).then(a.1.cmp(&b.1)));
        let dirs: [P; 8] = [(1.0, 0.0), (1.0, 1.0), (0.0, 1.0), (-1.0, 1.0), (-1.0, 0.0), (-1.0, -1.0), (0.0, -1.0), (1.0, -1.0)];
        let mut accepted = 0;
        for &(_, i) in &order {
            if !self.live() {
                break;
            }
            let d0 = self.disp[i];
            'steps: for k in 0..3 {
                let s = self.p.step / f64::from(1u32 << k);
                let mut cands: Vec<(f64, usize, P)> = vec![];
                for (di, dir) in dirs.iter().enumerate() {
                    // diagonal moves keep both components on the step grid
                    let d = (d0.0 + dir.0 * s, d0.1 + dir.1 * s);
                    if (d.0 * d.0 + d.1 * d.1).sqrt() > self.p.max_move + 1e-9 {
                        continue;
                    }
                    self.ctx.budget.spend(1 + self.near[i].len() as u64 + 4 * self.fp_nets[i].len() as u64);
                    let x = self.delta(i, d);
                    if x < -1e-9 {
                        cands.push((x, di, d));
                    }
                }
                cands.sort_by(|a, b| a.0.total_cmp(&b.0).then(a.1.cmp(&b.1)));
                for (_, _, d) in cands {
                    if !self.live() {
                        break 'steps;
                    }
                    let f = moved(&self.f0[i], d, &self.cu);
                    let its = self.items_of(&f);
                    if self.legal(i, &f, &its) {
                        self.cur[i] = f;
                        self.items[i] = its;
                        self.disp[i] = d;
                        accepted += 1;
                        break 'steps;
                    }
                }
            }
        }
        accepted
    }
}

/// The routing pitch of the board: track width plus clearance of the median net (by that sum) with pads; 0.4 mm
/// without one.
pub(crate) fn pitch_of(m: &Model, rules: &Rules) -> f64 {
    let nets: BTreeSet<&str> = m.footprints.iter().flat_map(|f| f.pads.iter().map(|p| p.net.as_str())).filter(|n| !n.is_empty()).collect();
    let mut v: Vec<f64> = nets.iter().map(|n| rules.width(n) + rules.clr(n, n)).filter(|x| x.is_finite() && *x > 0.0).collect();
    v.sort_by(f64::total_cmp);
    v.get(v.len() / 2).copied().unwrap_or(0.4)
}

/// Footprints that may move (module doc, "Who moves"; the start legality is checked by the engine).
fn eligible(m: &Model, p: &SpreadParams) -> Vec<bool> {
    eligible_by(m, p.movable.as_ref(), p.freeze.as_ref(), &|_| false)
}

/// As `eligible` for any stage: `movable` / `freeze` by reference, and `tolerate(track)` says which tracks on a
/// footprint's pads do not hold it (a stage that drags them along). A via on a pad always holds the footprint.
pub(crate) fn eligible_by(m: &Model, movable: Option<&Regex>, freeze: Option<&Regex>, tolerate: &dyn Fn(&crate::model::Track) -> bool) -> Vec<bool> {
    let cu = m.layer_names();
    let mut refs: BTreeMap<&str, usize> = BTreeMap::new();
    for f in &m.footprints {
        *refs.entry(f.reference.as_str()).or_default() += 1;
    }
    let graphic: BTreeSet<&str> = m.copper.iter().map(|c| c.reference.as_str()).filter(|r| !r.is_empty()).collect();
    let mut by_net_t: BTreeMap<&str, Vec<usize>> = BTreeMap::new();
    for (i, t) in m.tracks.iter().enumerate() {
        by_net_t.entry(t.net.as_str()).or_default().push(i);
    }
    let mut by_net_v: BTreeMap<&str, Vec<usize>> = BTreeMap::new();
    for (i, v) in m.vias.iter().enumerate() {
        by_net_v.entry(v.net.as_str()).or_default().push(i);
    }
    m.footprints
        .iter()
        .map(|f| {
            if f.locked || f.pads.is_empty() || has_drill(f) || f.reference.is_empty() || refs[f.reference.as_str()] != 1 || !f.rule_areas.is_empty() || graphic.contains(f.reference.as_str()) {
                return false;
            }
            if movable.map(|r| !r.is_match(&f.reference)).unwrap_or(false) || freeze.map(|r| r.is_match(&f.reference)).unwrap_or(false) {
                return false;
            }
            // no copper on its pads (a track or via of the pad's net touching the pad copper on a shared layer)
            for pd in &f.pads {
                for it in pad_items(f, pd, &cu) {
                    let Some(l) = it.layer else { continue };
                    for &ti in by_net_t.get(pd.net.as_str()).into_iter().flatten() {
                        let t = &m.tracks[ti];
                        if !tolerate(t) && t.layer == cu[l] && track_shape(t).distance(&it.shape) <= t.w / 2.0 + it.r + TOL {
                            return false;
                        }
                    }
                    for &vi in by_net_v.get(pd.net.as_str()).into_iter().flatten() {
                        let v = &m.vias[vi];
                        if via_layers(&cu, &v.top, &v.bot).contains(&l) && Shape::Point((v.x, v.y)).distance(&it.shape) <= v.d / 2.0 + it.r + TOL {
                            return false;
                        }
                    }
                }
            }
            true
        })
        .collect()
}

/// One search from the input with `frozen` footprints held; the moves (reference -> displacement), sorted.
fn search(b: &Board, ctx: &Ctx, p: &SpreadParams, rules: &Rules, frozen: &BTreeSet<usize>, reserve: u64) -> Vec<(usize, P)> {
    let m = b.model();
    let cu = m.layer_names();
    let mov = eligible(m, p);
    if !mov.iter().any(|&x| x) {
        return vec![];
    }
    // static obstacles: every footprint that never moves, tracks, vias, teardrops, copper graphics, spokes
    let ms = Model { footprints: m.footprints.iter().zip(&mov).filter(|(_, &mv)| !mv).map(|(f, _)| f.clone()).collect(), ..m.clone() };
    let obs = Obstacles::new(&ms, rules, &|_| false, true);
    ctx.budget.spend(cost_units(b));
    let n = m.footprints.len();
    let box0: Vec<Bx> = m.footprints.iter().map(|f| fp_box(f, &cu)).collect();
    let pitch = pitch_of(m, rules);
    let halo: Vec<f64> = m.footprints.iter().map(|f| p.halo * pitch * (f.pads.len() as f64).sqrt().clamp(1.0, 8.0)).collect();
    let halo_max = halo.iter().cloned().fold(0.0, f64::max);
    let tree: RTree<GeomWithData<Rectangle<[f64; 2]>, usize>> =
        RTree::bulk_load(box0.iter().enumerate().filter(|(_, b)| b[0].is_finite()).map(|(i, b)| GeomWithData::new(Rectangle::from_corners([b[0], b[1]], [b[2], b[3]]), i)).collect());
    // two footprints closer than this at the start may interact (each moves at most max_move)
    let reach = |i: usize| 2.0 * p.max_move + halo[i] + halo_max + obs.max_clr + 2.0 * TOL;
    let near: Vec<Vec<usize>> = (0..n)
        .map(|i| {
            if !mov[i] || !box0[i][0].is_finite() {
                return vec![];
            }
            let r = reach(i);
            let b = box0[i];
            let mut js: Vec<usize> = tree
                .locate_in_envelope_intersecting(&AABB::from_corners([b[0] - r, b[1] - r], [b[2] + r, b[3] + r]))
                .map(|e| e.data)
                .filter(|&j| j != i && bx_gap(b, box0[j]) <= r)
                .collect();
            js.sort_unstable();
            js
        })
        .collect();
    // fixed footprints need neighbour lists too: a movable neighbour's penalty is read from its own list (symmetric
    // through `near[i]` of the movable one), so nothing else is needed for them
    let zone_nets = m.zone_nets();
    let mut pads_of: BTreeMap<String, Vec<(usize, usize)>> = BTreeMap::new();
    for (fi, f) in m.footprints.iter().enumerate() {
        for (pi, pd) in f.pads.iter().enumerate() {
            if !pd.net.is_empty() && !zone_nets.contains(&pd.net) {
                pads_of.entry(pd.net.clone()).or_default().push((fi, pi));
            }
        }
    }
    pads_of.retain(|_, v| v.len() >= 2 && v.len() <= p.max_net_pads && v.iter().any(|&(fi, _)| mov[fi]));
    let mut fp_nets: Vec<Vec<String>> = vec![vec![]; n];
    for (net, v) in &pads_of {
        let fs: BTreeSet<usize> = v.iter().map(|x| x.0).collect();
        for fi in fs {
            fp_nets[fi].push(net.clone());
        }
    }
    let mut e = Eng {
        ctx,
        rules,
        cu: cu.clone(),
        f0: m.footprints.clone(),
        cur: m.footprints.clone(),
        disp: vec![(0.0, 0.0); n],
        tryable: mov.iter().enumerate().map(|(i, &x)| x && !frozen.contains(&i)).collect(),
        dynamic: mov.clone(),
        box0,
        halo,
        drill: m.footprints.iter().map(has_drill).collect(),
        near,
        items: vec![],
        nets: pads_of,
        fp_nets,
        obs,
        p,
        reserve,
    };
    e.items = e.cur.iter().map(|f| e.items_of(f)).collect();
    // a footprint moves only from a legal place
    for i in 0..n {
        if e.tryable[i] {
            let f = e.cur[i].clone();
            let its = e.items[i].clone();
            if !e.legal(i, &f, &its) {
                e.tryable[i] = false;
            }
        }
    }
    for _ in 0..p.rounds {
        if !e.live() || e.pass() == 0 {
            break;
        }
    }
    (0..n).filter(|&i| e.disp[i] != (0.0, 0.0)).map(|i| (i, e.disp[i])).collect()
}

fn edits_of(m: &Model, mv: &[(usize, P)]) -> Edits {
    let moves = mv
        .iter()
        .map(|&(i, d)| {
            let f = &m.footprints[i];
            Move { reference: f.reference.clone(), x: f.x + d.0, y: f.y + d.1, rot: f.rot, side: f.side.clone() }
        })
        .collect();
    Edits { engine: "spread-place".into(), rip_mode: "none".into(), moves, ..Default::default() }
}

/// The spreading of `b` (module doc).
pub fn spread(b: &Board, ctx: &Ctx, p: &SpreadParams, name: &str) -> anyhow::Result<Board> {
    let m = b.model();
    if m.footprints.is_empty() || p.max_move <= 0.0 || p.rounds == 0 {
        return Ok(b.clone());
    }
    // the two fast scores of the never-worse check and the obstacle build per attempt
    let reserve = 4 * cost_units(b) + 1000;
    if ctx.budget.remaining() <= reserve + cost_units(b) {
        return Ok(b.clone());
    }
    let rules = ctx.rules(b);
    let s_in = score::fast(b, ctx);
    let mut frozen: BTreeSet<usize> = BTreeSet::new();
    for attempt in 0..ATTEMPTS {
        let mv = search(b, ctx, p, &rules, &frozen, reserve);
        if mv.is_empty() {
            ctx.event(name, "spread", serde_json::json!({"attempt": attempt, "moved": 0}));
            return Ok(b.clone());
        }
        let out = b.try_apply(&edits_of(m, &mv))?;
        let s_out = score::fast(&out, ctx);
        let worse: BTreeSet<&String> = s_out.per_net.iter().filter(|(n, u)| **u > s_in.per_net.get(*n).copied().unwrap_or(0)).map(|(n, _)| n).collect();
        let total: f64 = mv.iter().map(|(_, d)| (d.0 * d.0 + d.1 * d.1).sqrt()).sum();
        ctx.event(name, "spread", serde_json::json!({"attempt": attempt, "moved": mv.len(), "total_mm": (total * 1000.0).round() / 1000.0, "worse_nets": worse.len()}));
        if worse.is_empty() && s_out.unrouted <= s_in.unrouted {
            return Ok(out);
        }
        let before = frozen.len();
        for &(i, _) in &mv {
            if m.footprints[i].pads.iter().any(|pd| worse.contains(&pd.net)) {
                frozen.insert(i);
            }
        }
        if frozen.len() == before || ctx.budget.remaining() <= reserve + cost_units(b) {
            break;
        }
    }
    Ok(b.clone())
}

// ------------------------------------------------------------------------------------------------ tests

#[cfg(test)]
mod tests {
    use super::*;
    use crate::zoo::{fixtures, Budget};
    use serde_json::json;

    fn pad(num: &str, net: &str, x: f64, y: f64, w: f64, h: f64) -> serde_json::Value {
        json!({"num": num, "net": net, "x": x, "y": y, "w": w, "h": h, "layers": ["F.Cu"], "type": "smd",
               "poly": [[x - w / 2.0, y - h / 2.0], [x + w / 2.0, y - h / 2.0], [x + w / 2.0, y + h / 2.0], [x - w / 2.0, y + h / 2.0]]})
    }

    /// a 0805-like two-pad part with a 2.0 x 1.2 courtyard
    fn part(r: &str, x: f64, y: f64, n1: &str, n2: &str) -> serde_json::Value {
        json!({"ref": r, "x": x, "y": y, "side": "F", "bbox": [x - 1.0, y - 0.6, x + 1.0, y + 0.6],
               "courtyard": [{"outer": [[x - 1.0, y - 0.6], [x + 1.0, y - 0.6], [x + 1.0, y + 0.6], [x - 1.0, y + 0.6]]}],
               "pads": [pad("1", n1, x - 0.825, y, 0.8, 0.95), pad("2", n2, x + 0.825, y, 0.8, 0.95)]})
    }

    fn board(size: f64, fps: Vec<serde_json::Value>, nets: &[&str], tracks: serde_json::Value) -> Model {
        let ns: serde_json::Map<String, serde_json::Value> = nets.iter().map(|n| (n.to_string(), json!({"class": "Default"}))).collect();
        serde_json::from_value(json!({
            "layers": [{"id": 0, "name": "F.Cu"}, {"id": 31, "name": "B.Cu"}],
            "rules": {"copper_edge": 0.3, "hole_clearance": 0.25, "hole_to_hole": 0.25, "min_clearance": 0.0, "min_track": 0.1, "min_via_d": 0.4, "min_drill": 0.2},
            "netclasses": {"Default": {"clearance": 0.2, "track": 0.2, "via_d": 0.6, "via_drill": 0.3}},
            "nets": ns,
            "outline": [{"outer": [[0, 0], [size, 0], [size, size], [0, size]], "holes": []}],
            "outline_bbox": [0, 0, size, size],
            "footprints": fps, "tracks": tracks, "vias": [], "zones": []
        }))
        .unwrap()
    }

    /// a crowded cluster: a 4 x 3 grid of parts with 0.1 mm between courtyards, chained by nets, plus a locked part
    fn cluster() -> Model {
        let mut fps = vec![];
        let mut nets = vec![];
        for j in 0..3 {
            for i in 0..4 {
                let k = j * 4 + i;
                let (x, y) = (10.0 + 2.1 * i as f64, 10.0 + 1.3 * j as f64);
                let (a, b) = (format!("N{k}"), format!("N{}", k + 1));
                fps.push(part(&format!("R{k}"), x, y, &a, &b));
                nets.push(a);
            }
        }
        nets.push("N12".into());
        let mut lk = part("R99", 10.0, 16.0, "N0", "N12");
        lk["locked"] = json!(true);
        fps.push(lk);
        let nr: Vec<&str> = nets.iter().map(|s| s.as_str()).collect();
        board(30.0, fps, &nr, json!([]))
    }

    fn run(m: Model, seed: u64) -> (Board, Board) {
        let b = Board::new(m);
        let ctx = Ctx::new(crate::config::Config::default(), seed, Budget::new(50_000_000, None));
        let out = Spread::default().run(&b, &ctx).unwrap();
        (b, out)
    }

    /// The independent check of a spread board (not the engine's own code path): every pair of footprints on a side
    /// has disjoint courtyards, pads of different footprints and nets keep the net-class clearance, every pad is
    /// inside the board by the copper-to-edge distance.
    fn assert_placement_legal(m: &Model) {
        let rules = Rules::new(m, &crate::config::Config::default());
        let cu = m.layer_names();
        let items: Vec<Vec<Item>> = m.footprints.iter().map(|f| f.pads.iter().flat_map(|p| pad_items(f, p, &cu)).collect()).collect();
        for i in 0..m.footprints.len() {
            for j in i + 1..m.footprints.len() {
                let (a, b) = (&m.footprints[i], &m.footprints[j]);
                if a.side == b.side {
                    assert!(!courtyards_overlap(&courtyard_rings(a), &courtyard_rings(b)), "courtyards {} {}", a.reference, b.reference);
                }
                for x in &items[i] {
                    for y in &items[j] {
                        if x.layer.is_some() && x.layer == y.layer && (x.net.is_empty() || x.net != y.net) {
                            let d = x.shape.distance(&y.shape) - x.r - y.r;
                            assert!(d >= rules.clr(&x.net, &y.net) - 1e-6, "pads {}.{:?} {}.{:?}: {d}", a.reference, x.tag, b.reference, y.tag);
                        }
                    }
                }
            }
        }
        let size = m.outline_bbox[2];
        for f in &m.footprints {
            for it in items.iter().flatten().filter(|it| it.refd == f.reference) {
                let (x0, y0, x1, y1) = it.shape.bbox();
                assert!(x0 - it.r >= 0.3 - 1e-6 && y0 - it.r >= 0.3 - 1e-6 && x1 + it.r <= size - 0.3 + 1e-6 && y1 + it.r <= size - 0.3 + 1e-6, "edge {}", f.reference);
            }
        }
    }

    /// The spreading cost recomputed from scratch (module doc, "Cost"; default parameters, no zones): the sum of
    /// the halo penalties over all pairs that see each other, plus the weighted HPWL.
    fn cost(m: &Model) -> f64 {
        let cu = m.layer_names();
        let p = SpreadParams::default();
        let pitch = 0.4;
        let bs: Vec<Bx> = m.footprints.iter().map(|f| fp_box(f, &cu)).collect();
        let h: Vec<f64> = m.footprints.iter().map(|f| p.halo * pitch * (f.pads.len() as f64).sqrt().clamp(1.0, 8.0)).collect();
        let mut t = 0.0;
        for i in 0..bs.len() {
            for j in i + 1..bs.len() {
                if m.footprints[i].side == m.footprints[j].side || has_drill(&m.footprints[i]) || has_drill(&m.footprints[j]) {
                    t += (h[i] + h[j] - bx_gap(bs[i], bs[j])).max(0.0).powi(2);
                }
            }
        }
        let mut nets: BTreeMap<&str, Bx> = BTreeMap::new();
        let mut cnt: BTreeMap<&str, usize> = BTreeMap::new();
        for f in &m.footprints {
            for pd in f.pads.iter().filter(|pd| !pd.net.is_empty()) {
                let e = nets.entry(&pd.net).or_insert([f64::INFINITY, f64::INFINITY, f64::NEG_INFINITY, f64::NEG_INFINITY]);
                *e = bx_union(*e, [pd.x, pd.y, pd.x, pd.y]);
                *cnt.entry(&pd.net).or_default() += 1;
            }
        }
        for (n, b) in nets {
            if (2..=p.max_net_pads).contains(&cnt[n]) {
                t += p.wl_weight * ((b[2] - b[0]) + (b[3] - b[1]));
            }
        }
        t
    }

    /// pairs of footprints whose boxes (courtyard and pads) touch
    fn touching(m: &Model) -> usize {
        let cu = m.layer_names();
        let bs: Vec<Bx> = m.footprints.iter().map(|f| fp_box(f, &cu)).collect();
        (0..bs.len()).flat_map(|i| (i + 1..bs.len()).map(move |j| (i, j))).filter(|&(i, j)| bx_gap(bs[i], bs[j]) <= 1e-9).count()
    }

    fn by_ref<'m>(m: &'m Model, r: &str) -> &'m Footprint {
        m.footprints.iter().find(|f| f.reference == r).unwrap()
    }

    #[test]
    fn spreads_a_crowded_cluster_legally() {
        let (b, out) = run(cluster(), 0);
        assert_ne!(out.hash(), b.hash(), "something moved");
        assert_placement_legal(out.model());
        assert!(cost(out.model()) < cost(b.model()) - 0.1, "cost {} -> {}", cost(b.model()), cost(out.model()));
        assert!(touching(out.model()) < touching(b.model()), "touching pairs {} -> {}", touching(b.model()), touching(out.model()));
        // locked parts and the max move hold; rotation and side never change
        let p = SpreadParams::default();
        for (f0, f1) in b.model().footprints.iter().zip(&out.model().footprints) {
            assert_eq!(f0.reference, f1.reference);
            let d = ((f1.x - f0.x).powi(2) + (f1.y - f0.y).powi(2)).sqrt();
            assert!(d <= p.max_move + 1e-6, "{} moved {d}", f0.reference);
            assert_eq!((f0.rot, &f0.side), (f1.rot, &f1.side));
            if f0.locked {
                assert_eq!((f0.x, f0.y), (f1.x, f1.y), "locked {} moved", f0.reference);
            }
        }
    }

    #[test]
    fn deterministic_and_seed_free() {
        let (_, a) = run(cluster(), 0);
        let (_, b) = run(cluster(), 0);
        let (_, c) = run(cluster(), 99);
        assert_eq!(a.hex(), b.hex());
        assert_eq!(a.hex(), c.hex(), "the search uses no randomness");
        let pool = rayon::ThreadPoolBuilder::new().num_threads(3).build().unwrap();
        let d = pool.install(|| run(cluster(), 0).1);
        assert_eq!(a.hex(), d.hex());
    }

    #[test]
    fn writeback_moves_exactly_the_spread_parts() {
        let (b, out) = run(cluster(), 0);
        let (ed, _) = crate::zoo::writeback::writeback(b.model(), out.model());
        let moved: Vec<&str> = b.model().footprints.iter().zip(&out.model().footprints).filter(|(x, y)| (x.x, x.y) != (y.x, y.y)).map(|(x, _)| x.reference.as_str()).collect();
        let mut got: Vec<&str> = ed.moves.iter().map(|m| m.reference.as_str()).collect();
        got.sort();
        let mut want = moved.clone();
        want.sort();
        assert_eq!(got, want);
        assert!(ed.rip_uuids.is_empty() && ed.routes.is_empty());
    }

    #[test]
    fn parts_with_copper_through_hole_or_frozen_stay() {
        let mut m = cluster();
        // R5 has a track on its pad 2 (net N6), R6 is through-hole, R7 matches freeze
        m.tracks = serde_json::from_value(json!([{"net": "N6", "layer": "F.Cu", "a": [m.footprints[5].pads[1].x, m.footprints[5].pads[1].y], "b": [m.footprints[5].pads[1].x, 4.0], "w": 0.2, "uuid": "t1"}])).unwrap();
        m.footprints[6].pads[0].drill = 0.4;
        m.footprints[6].pads[0].layers = vec!["F.Cu".into(), "B.Cu".into()];
        let mut cfg = crate::config::Config::default();
        cfg.spread.freeze = Some("R7".into());
        let b = Board::new(m);
        let ctx = Ctx::new(cfg, 0, Budget::new(50_000_000, None));
        let out = Spread::default().run(&b, &ctx).unwrap();
        for r in ["R5", "R6", "R7", "R99"] {
            let f0 = b.model().footprints.iter().find(|f| f.reference == r).unwrap();
            let f1 = out.model().footprints.iter().find(|f| f.reference == r).unwrap();
            assert_eq!((f0.x, f0.y), (f1.x, f1.y), "{r} moved");
        }
        assert_ne!(out.hash(), b.hash(), "the others still spread");
        assert_placement_legal(out.model());
        // the track still ends on R5's pad and is untouched
        assert_eq!(out.model().tracks.len(), 1);
    }

    #[test]
    fn keepouts_and_edges_hold() {
        let mut m = cluster();
        // a no-footprints keepout right of the cluster, a board edge just below it
        m.rule_areas = serde_json::from_value(json!([{"name": "K", "layers": ["F.Cu"], "outline": [{"outer": [[17.6, 5.0], [25.0, 5.0], [25.0, 20.0], [17.6, 20.0]]}], "no_footprints": true}])).unwrap();
        let (b, out) = run(m, 0);
        assert_ne!(out.hash(), b.hash());
        for f in &out.model().footprints {
            let bx = rings_box(&courtyard_rings(f));
            assert!(bx[2] < 17.6, "{} entered the keepout: {bx:?}", f.reference);
        }
        assert_placement_legal(out.model());
    }

    #[test]
    fn a_part_in_conflict_at_the_start_stays() {
        let mut m = cluster();
        // R2 overlaps R3's courtyard at the start
        let d = 0.3;
        let f = m.footprints.iter_mut().find(|f| f.reference == "R2").unwrap();
        let mv = Move { reference: f.reference.clone(), x: f.x + d, y: f.y, rot: 0.0, side: "F".into() };
        move_footprint(f, &mv, &["F.Cu".to_string(), "B.Cu".to_string()], &mut []);
        let (b, out) = run(m, 0);
        assert_ne!(out.hash(), b.hash(), "the others still spread");
        assert_eq!(by_ref(out.model(), "R2").x, by_ref(b.model(), "R2").x);
    }

    #[test]
    fn no_change_without_room_or_parts() {
        for (n, m) in fixtures::all() {
            let (b, out) = run(m, 0);
            let ctx = Ctx::plain(0);
            let (s0, s1) = (score::fast(&b, &ctx), score::fast(&out, &ctx));
            assert!(s1.per_net.iter().all(|(k, u)| *u <= s0.per_net.get(k).copied().unwrap_or(0)), "{n}: a net got worse");
            assert_placement_legal(out.model());
        }
        // max_move 0: nothing moves
        let mut cfg = crate::config::Config::default();
        cfg.spread.max_move = Some(0.0);
        let b = Board::new(cluster());
        let out = Spread::default().run(&b, &Ctx::new(cfg, 0, Budget::new(50_000_000, None))).unwrap();
        assert_eq!(out.hex(), b.hex());
    }

    #[test]
    fn wirelength_pulls_connected_parts_in_but_keeps_their_halo() {
        // two parts joined by net B in open space, 1.55 mm apart (box gap): the wirelength pulls them together until
        // the halos (2 x 0.4 x sqrt 2 = 1.13 mm) push back
        let m = board(30.0, vec![part("R1", 10.0, 10.0, "A", "B"), part("R2", 14.0, 10.0, "B", "C")], &["A", "B", "C"], json!([]));
        let (_, out) = run(m, 0);
        let cu = out.model().layer_names();
        let g = bx_gap(fp_box(by_ref(out.model(), "R1"), &cu), fp_box(by_ref(out.model(), "R2"), &cu));
        assert!(g < 1.55 - 0.1 && g > 0.8, "gap {g}");
        // with no wirelength weight nothing pulls and nothing pushes
        let mut cfg = crate::config::Config::default();
        cfg.spread.wirelength_weight = Some(0.0);
        let m = board(30.0, vec![part("R1", 10.0, 10.0, "A", "B"), part("R2", 14.0, 10.0, "B", "C")], &["A", "B", "C"], json!([]));
        let b = Board::new(m);
        let out = Spread::default().run(&b, &Ctx::new(cfg, 0, Budget::new(50_000_000, None))).unwrap();
        assert_eq!(out.hex(), b.hex());
    }

    #[test]
    fn params_merge_and_validate() {
        let mut c = SpreadCfg { max_move: Some(1.5), rounds: Some(3), ..Default::default() };
        let p = SpreadParams::default().merged(&c).unwrap();
        assert_eq!((p.max_move, p.rounds, p.step), (1.5, 3, 0.5));
        c.step = Some(0.0);
        assert!(SpreadParams::default().merged(&c).is_err());
        c.step = None;
        c.max_net_pads = Some(1);
        assert!(SpreadParams::default().merged(&c).is_err());
        assert!(crate::config::Config::parse("[spread]\nmax_move = -1\n").unwrap().validate().is_err());
        assert!(crate::config::Config::parse("[spread]\nmovable = 'R.*'\nhalo = 2.0\n").unwrap().validate().is_ok());
        assert!(crate::config::Config::parse("[spread]\nbogus = 1\n").is_err());
    }

    /// Property check: on random crowded rows the output is always legal, within max_move, and its cost (halo
    /// penalty plus weighted wirelength, recomputed from scratch) is no larger than the input's.
    #[test]
    fn property_random_rows() {
        let mut s: u64 = 0x2545_F491_4F6C_DD1D;
        let mut rnd = || {
            s ^= s << 13;
            s ^= s >> 7;
            s ^= s << 17;
            (s >> 11) as f64 / (1u64 << 53) as f64
        };
        for case in 0..12 {
            let n = 4 + (rnd() * 8.0) as usize;
            let mut fps = vec![];
            let mut nets = vec![];
            let mut x = 4.0;
            for k in 0..n {
                let y = 10.0 + (rnd() * 4.0).floor() * 1.25;
                fps.push(part(&format!("R{k}"), x, y, &format!("M{k}"), &format!("M{}", k + 1)));
                nets.push(format!("M{k}"));
                x += 2.05 + rnd() * 0.3;
            }
            nets.push(format!("M{n}"));
            let nr: Vec<&str> = nets.iter().map(|s| s.as_str()).collect();
            let m = board(40.0, fps, &nr, json!([]));
            let (b, out) = run(m, case);
            assert_placement_legal(out.model());
            assert!(cost(out.model()) <= cost(b.model()) + 1e-9, "case {case}: {} -> {}", cost(b.model()), cost(out.model()));
            for (f0, f1) in b.model().footprints.iter().zip(&out.model().footprints) {
                assert!(((f1.x - f0.x).powi(2) + (f1.y - f0.y).powi(2)).sqrt() <= 2.0 + 1e-6);
            }
        }
    }
}