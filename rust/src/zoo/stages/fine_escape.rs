//! `fine-escape` (Post): a fine-grid transactional router for the signal connections the lattice routers leave
//! (Round 2 ticket T3; a port of the rex escape router `scripts/rex_complete/esc_route.py` + `esc_astar.c`,
//! docs/design/DESIGN-AUTOROUTER.md section 16 E36-E43).
//!
//! **Why.** The open ends left by the zoo routers sit in BGA / QFN channels (0.45 mm between 0.35 mm vias on rex)
//! that the routers' lattices cannot thread. A raster at a quarter of the clearance can.
//!
//! **Model.** Per transaction a window (the target net's copper and pads, plus a margin of a few via pitches) is
//! rasterised at `g = clearance / 4` (clamped to 0.02 .. 0.05 mm) into per-plane cover counts: one plane per routing
//! layer (`derive::routing_layers`) for track centres, one for through-via centres. Every copper item of the board
//! (`Obstacles` items: pads, tracks, vias, holes, copper graphics, teardrops, thermal spokes) adds its keep-off disc
//! / capsule / offset polygon: item radius + clearance + half the new width (via: its radius, hole clearance and
//! hole-to-hole for the drill) + a margin of one cell (covers the discretisation: a sampled point is within one cell
//! of a checked cell centre). **Zone fills** of other nets on routing layers: a fill of a net that has fill on two
//! or more layers costs `FILL_PEN` per step (and a via there one more via): KiCad refills around new copper and the
//! net stays joined through its other layers; a fill of a single-layer zone net is a wall (new copper could split
//! it). When a kept transaction crossed a costed fill, the stage scores its output with `score::fast` (which refills)
//! and returns the input if any net lost a connection. Fills on plane layers only see the via's hole (an antipad).
//! The board edge band (`copper_edge`) and rule-area keep-outs are walls. Counts are split into hard (pads, locked
//! copper, zone-net copper, frozen nets) and soft (unlocked tracks / vias of signal nets: rippable).
//!
//! **Search.** 8-neighbour A* per layer plus through-via moves (cost `VIA_PITCHES` via pitches), octile heuristic to
//! the goal box, one budget unit per expansion. A net's components (`conn::components`, KiCad's anchor rule) are
//! joined from the largest one: sources / goals are cells inside its pads (a track end there is in the pad copper),
//! track ends and via centres (with a stub to the exact point). The path is string-pulled per layer (straight runs
//! through free cells only) and its vias placed at the layer changes.
//!
//! **Transactions (E38).** Per target net: route it with soft cells at `pen` per cell; the soft items the new copper
//! conflicts with (exact clearance check) are ripped (whole tracks / vias) and their nets queued and routed with
//! `pen * VICTIM_MULT` (they may rip again; a net ripped `HMAX` times becomes hard); at most `POPS` pops. Any failure,
//! an exact clearance violation of the transaction's new copper (`check_new_copper` against the window's copper), or
//! a touched net with more components than before restores the snapshot. A done target is frozen. A ripped track
//! that leaves the window keeps its parts outside an inner box (re-added as new copper), so the victim's open ends
//! lie inside the window. Passes: (1) every target with rip (soft cells only cost, so a path without victims wins
//! when one exists), cheapest window first, a multi-component target again while it gains; (2) the still open ones
//! with seeded cost noise and victim order (E40). After each kept transaction the touched nets' dangling leaves in
//! the window (tracks / vias with at most one contact) are removed. Never worse by construction; the stage returns the input when nothing was kept.
//!
//! **Z3 arm** (`fine-escape-z3`, feature `smt`): for each congested corner (greedy clusters of two to `MAX_CORNER`
//! open targets whose gap boxes overlap) a small bounded Z3 `Optimize` model chooses each target's main layer (blocked fraction of its straight
//! gap per layer, vias needed to reach it, same-layer crossings of the targets' gaps) and the order (most constrained
//! first); the router then prefers that layer (other layers' steps cost more). The blocked fractions come from exact
//! point probes of the obstacle model; planning stops at a tenth of the stage's budget. rlimit-bounded, seeded,
//! charged (rlimit / 4 units).
//!
//! **Options** (`FxParams`, config `[fine_escape]`, all off by default; P1d ports of rex esc_route.py): `nets`
//! (targets), `hard` / `soft` (rippable nets) as anchored regexes on the full or short net name (E48 / E68);
//! protected pours (`protect`, `protect_vias`, `protect_auto`): a protected zone's fills (its outline where a layer
//! has no fill yet) are hard for tracks on that layer and, with `protect_vias`, for vias on every layer (E86: a
//! signal via holed a tested rail's pour); `reduce` (stage `fine-escape-reduce-vias`): after the open targets, every
//! complete signal net with many vias is ripped whole and re-routed at a high via cost, kept only when the board's
//! via count drops (E42 / E67). Margin graphics (`edge_items`) are board edges like the outline (P1-T1).
//!
//! What it departs from in the python tool: windows per transaction instead of one board window (the cost of a
//! search is bounded by its window), fills modelled, layers / rules / sizes derived from the board (no names), no
//! hard-coded nets.

use std::cmp::Reverse;
use std::collections::{BTreeMap, BTreeSet, BinaryHeap, VecDeque};

use regex::Regex;

use crate::config::{self, FineEscapeCfg};
use crate::geom::{dist, pseg, Shape, P};
use crate::model::Model;
use crate::obstacles::{check_new_copper, same_copper, Item, Kind as IK, NetRoute, NewVia, Obstacles, Routes, Seg, TOL};
use crate::route::conn;
use crate::route::general::Edits;
use crate::rules::Rules;
use crate::zoo::ir::obstacles::ObsParams;
use crate::zoo::registry::Registry;
use crate::zoo::{derive, Board, Ctx, Kind, Stage};

/// Via cost in via pitches (via diameter + clearance).
pub const VIA_PITCHES: f64 = 4.0;
/// Soft cell cost in mm of path length (E42: pen 300 cells at 0.025 mm).
pub const PEN_MM: f64 = 7.5;
/// Victims' pen multiplier (E38).
pub const VICTIM_MULT: f32 = 4.0;
/// Queue pops per transaction (E38).
pub const POPS: usize = 60;
/// A net ripped this many times in one transaction becomes hard (E37 / E38).
pub const HMAX: u32 = 2;
/// Window margin in via pitches (clamped to 1 .. 5 mm).
pub const MARGIN_PITCHES: f64 = 3.0;
/// Most cells of one window plane.
pub const MAX_CELLS: usize = 1_200_000;
/// Budget units per this many raster cells painted (calibrated against the A* expansion rate).
pub const CELLS_PER_UNIT: u64 = 16;
/// Noise of the retry pass: uniform 0 .. this many grid steps per cell (E40).
pub const NOISE: f32 = 3.0;
/// Extra cost per step inside a crossable fill (grid steps; a via there costs one more via).
pub const FILL_PEN: f32 = 1.0;
/// Via cost of the reduce-vias mode in via pitches (E42 used 4..10 mm at 0.35 + 0.1 mm vias: about 9..22 pitches).
pub const REDUCE_VIA_PITCHES: f64 = 12.0;

const NONE: u32 = u32::MAX;
const CHUNK: u64 = 4096;

#[derive(Clone, Debug)]
pub struct FxParams {
    pub rip: bool,
    pub retry_noise: bool,
    pub z3: bool,
    pub pen_mm: f64,
    /// units left unspent for a following stage, in full-board charges (`cost_units`): a `prune-stubs2` after this
    /// stage needs about two (its item pass and its `score::fast` check)
    pub reserve: f64,
    /// only the open nets matching this (`config::rx` anchored; full or short name, `config::net_match`) are targets
    pub nets: Option<Regex>,
    /// nets matching this are never ripped (their copper is hard)
    pub hard: Option<Regex>,
    /// when set, only signal nets matching this are rippable (default: every signal net is)
    pub soft: Option<Regex>,
    /// protected pours (E86): the zones of the nets matching this are hard keep-outs for tracks on their layers and,
    /// with `protect_vias`, for vias (also on plane layers)
    pub protect: Option<Regex>,
    /// `protect` blocks vias too (default true; false = rex `zone_prot.py` `novia`)
    pub protect_vias: bool,
    /// protect every outer-layer (first / last copper layer) pour except the largest zone net's (the ground), tracks
    /// only (rex `b8/zone_prot.py`)
    pub protect_auto: bool,
    /// after the open targets: re-route complete nets with many vias at a higher via cost (E42 / E67)
    pub reduce: Option<Reduce>,
}

/// reduce-vias mode (rex esc_route.py `REDUCE`, E42 / E67): every complete signal net matching `nets` with more than
/// `min_vias` vias, most vias first, is ripped whole (unlocked copper) and re-routed in one transaction with via cost
/// `via_pitches`; the transaction is kept iff the board's via count drops, or stays equal while the target loses vias
/// and every net the transaction touched ends with at most `equal_cap` vias.
#[derive(Clone, Debug)]
pub struct Reduce {
    pub nets: Option<Regex>,
    pub via_pitches: f64,
    pub equal_cap: Option<usize>,
    pub min_vias: usize,
}

impl Default for Reduce {
    fn default() -> Self {
        Reduce { nets: None, via_pitches: REDUCE_VIA_PITCHES, equal_cap: None, min_vias: 2 }
    }
}

impl Default for FxParams {
    fn default() -> Self {
        FxParams { rip: true, retry_noise: true, z3: false, pen_mm: PEN_MM, reserve: 0.0, nets: None, hard: None, soft: None, protect: None, protect_vias: true, protect_auto: false, reduce: None }
    }
}

impl FxParams {
    /// These parameters with the `[fine_escape]` section of the config over them (a key that is set wins).
    pub fn merged(&self, c: &FineEscapeCfg) -> anyhow::Result<FxParams> {
        let r = |o: &Option<String>| o.as_deref().map(config::rx).transpose();
        let mut p = self.clone();
        if c.nets.is_some() {
            p.nets = r(&c.nets)?;
        }
        if c.hard_nets.is_some() {
            p.hard = r(&c.hard_nets)?;
        }
        if c.soft_nets.is_some() {
            p.soft = r(&c.soft_nets)?;
        }
        if c.protect_nets.is_some() {
            p.protect = r(&c.protect_nets)?;
        }
        if let Some(v) = c.protect_vias {
            p.protect_vias = v;
        }
        match c.protect_auto.as_deref() {
            None => {}
            Some("outer-pours") => p.protect_auto = true,
            Some("" | "none" | "off") => p.protect_auto = false,
            Some(x) => anyhow::bail!("[fine_escape] protect_auto: unknown mode {x:?} (outer-pours | none)"),
        }
        if let Some(rc) = &c.reduce_vias {
            let d = p.reduce.clone().unwrap_or_default();
            p.reduce = Some(Reduce {
                nets: if rc.nets.is_some() { r(&rc.nets)? } else { d.nets },
                via_pitches: rc.via_pitches.unwrap_or(d.via_pitches),
                equal_cap: rc.equal_cap.or(d.equal_cap),
                min_vias: rc.min_vias.unwrap_or(d.min_vias),
            });
        }
        Ok(p)
    }

    /// a net's copper may be ripped by the filters (`hard` / `soft`; the kind and lock are checked elsewhere)
    fn rippable(&self, net: &str) -> bool {
        !self.hard.as_ref().is_some_and(|r| config::net_match(r, net)) && self.soft.as_ref().is_none_or(|r| config::net_match(r, net))
    }
}

pub struct FineEscape {
    pub name: String,
    pub p: FxParams,
}

impl Default for FineEscape {
    fn default() -> Self {
        FineEscape { name: "fine-escape".into(), p: FxParams::default() }
    }
}

pub fn register(r: &mut Registry) {
    r.stage(FineEscape::default(), "fine-grid (clearance / 4) transactional A* for the open signal connections: rip soft neighbours, restore on any failure (E38), fills of single-layer zone nets are walls, others cost");
    r.stage(FineEscape { name: "fine-escape-norip".into(), p: FxParams { rip: false, retry_noise: false, ..FxParams::default() } }, "fine-escape without rip-up (E36)");
    r.stage(FineEscape { name: "fine-escape-reduce-vias".into(), p: FxParams { reduce: Some(Reduce::default()), ..FxParams::default() } }, "fine-escape, then re-route complete signal nets with more than two vias at a high via cost; kept only when the board's via count drops (E42 / E67)");
    #[cfg(feature = "smt")]
    r.stage(FineEscape { name: "fine-escape-z3".into(), p: FxParams { z3: true, ..FxParams::default() } }, "fine-escape with a bounded Z3 layer / order plan per congested corner; needs --features smt");
}

// ------------------------------------------------------------------------------------------------ store

#[derive(Clone, Debug)]
struct Unit {
    slots: Vec<u32>,
    net: u32,
    uuid: Option<String>,
    alive: bool,
    rippable: bool,
    /// transaction that created it (NONE: input copper)
    tx: u32,
}

/// The board's copper as items, with rip units (a track, or a via with its per-layer items and hole) and a bucket
/// index.
struct Store {
    items: Vec<Item>,
    alive: Vec<bool>,
    unit: Vec<u32>,
    net: Vec<u32>,
    units: Vec<Unit>,
    nets: Vec<String>,
    net_ix: BTreeMap<String, u32>,
    by_net: Vec<Vec<u32>>,
    /// rippable kind (signal net)
    sig: Vec<bool>,
    frozen: Vec<bool>,
    bx0: f64,
    by0: f64,
    bs: f64,
    bnx: usize,
    bny: usize,
    buckets: Vec<Vec<u32>>,
    /// zone fills (non-teardrop) as (item, net index)
    fills: Vec<Item>,
    /// per fill: crossing it costs (the net has fill on two or more layers) instead of walling
    fill_soft: Vec<bool>,
    /// per net: new copper of it is rippable (`FxParams::rippable`; all true by default)
    soft_new: Vec<bool>,
    /// protected pours (`FxParams::protect` / `protect_auto`)
    prot: Vec<Prot>,
    stamp: Vec<u32>,
    gen: u32,
}

/// A protected pour polygon on one layer: a hard keep-out for tracks there and, with `vias`, for vias.
#[derive(Clone, Debug)]
struct Prot {
    outer: Vec<P>,
    holes: Vec<Vec<P>>,
    net: String,
    layer: usize,
    vias: bool,
    clr: Option<f64>,
}

/// The protected pours of the board (`FxParams::protect`, `protect_auto`): per zone layer its fill polygons, or the
/// zone outline where that layer has no fill yet (a planned pour). A fill is the copper KiCad keeps: new copper that
/// keeps clearance from it cannot cut it, and the zone's own knock-outs around other nets' pads stay usable (an
/// outline would wall in every pad it covers). Outline polygons shared by several layers block vias once.
fn protected(m: &Model, obs: &Obstacles, p: &FxParams) -> Vec<Prot> {
    if p.protect.is_none() && !p.protect_auto {
        return vec![];
    }
    let names = m.layer_names();
    let (first, last) = (names.first().cloned().unwrap_or_default(), names.last().cloned().unwrap_or_default());
    let area = |o: &crate::model::PolyH| {
        let ring = |r: &[P]| (0..r.len()).map(|i| { let (a, b) = (r[i], r[(i + 1) % r.len()]); a.0 * b.1 - b.0 * a.1 }).sum::<f64>().abs() / 2.0;
        ring(&o.outer) - o.holes.iter().map(|h| ring(h)).sum::<f64>()
    };
    // the ground: the zone net with the largest outline area summed over its zones' layers
    let mut tot: BTreeMap<&str, f64> = BTreeMap::new();
    for z in m.zones.iter().filter(|z| !z.teardrop && !z.net.is_empty()) {
        *tot.entry(z.net.as_str()).or_default() += z.outline.iter().map(area).sum::<f64>() * z.layers.len().max(1) as f64;
    }
    let gnd = tot.iter().max_by(|a, b| a.1.partial_cmp(b.1).unwrap().then(b.0.cmp(a.0))).map(|x| x.0.to_string());
    let mut out = vec![];
    for z in m.zones.iter().filter(|z| !z.teardrop && !z.net.is_empty()) {
        let explicit = p.protect.as_ref().is_some_and(|r| config::net_match(r, &z.net));
        let auto = p.protect_auto && gnd.as_deref() != Some(z.net.as_str());
        if !explicit && !auto {
            continue;
        }
        let vias = explicit && p.protect_vias;
        let mut outline_vias_done = false;
        for lname in &z.layers {
            if !(explicit || *lname == first || *lname == last) {
                continue;
            }
            let Some(li) = obs.layer_index(lname) else { continue };
            let fill = z.fills.get(lname).filter(|v| v.iter().any(|q| q.outer.len() >= 3));
            let (polys, from_outline) = match fill {
                Some(f) => (f, false),
                None => (&z.outline, true),
            };
            let v = vias && !(from_outline && outline_vias_done);
            for q in polys.iter().filter(|q| q.outer.len() >= 3) {
                out.push(Prot { outer: q.outer.clone(), holes: q.holes.clone(), net: z.net.clone(), layer: li, vias: v, clr: z.clearance });
            }
            if from_outline && v {
                outline_vias_done = true;
            }
        }
    }
    out
}

impl Store {
    fn new(m: &Model, obs: &Obstacles, p: &FxParams) -> Store {
        let kinds = derive::net_kinds(m);
        let mut nets: Vec<String> = m.nets.keys().cloned().collect();
        for it in &obs.items {
            if !it.net.is_empty() && !m.nets.contains_key(&it.net) {
                nets.push(it.net.clone());
            }
        }
        nets.sort();
        nets.dedup();
        let net_ix: BTreeMap<String, u32> = nets.iter().enumerate().map(|(i, n)| (n.clone(), i as u32)).collect();
        let soft_new: Vec<bool> = nets.iter().map(|n| p.rippable(n)).collect();
        let sig: Vec<bool> = nets.iter().zip(&soft_new).map(|(n, &f)| f && kinds.get(n) == Some(&derive::NetKind::Signal)).collect();
        let locked: BTreeSet<&str> = m.tracks.iter().filter(|t| t.locked).filter_map(|t| t.uuid.as_deref()).chain(m.vias.iter().filter(|v| v.locked).filter_map(|v| v.uuid.as_deref())).collect();
        let (x0, y0, x1, y1) = (m.outline_bbox[0] - 2.0, m.outline_bbox[1] - 2.0, m.outline_bbox[2] + 2.0, m.outline_bbox[3] + 2.0);
        let bs = 1.0;
        let bnx = (((x1 - x0) / bs).ceil() as usize).clamp(1, 4096);
        let bny = (((y1 - y0) / bs).ceil() as usize).clamp(1, 4096);
        let mut s = Store {
            items: vec![],
            alive: vec![],
            unit: vec![],
            net: vec![],
            units: vec![],
            by_net: vec![vec![]; nets.len()],
            nets,
            net_ix,
            sig,
            frozen: vec![],
            bx0: x0,
            by0: y0,
            bs,
            bnx,
            bny,
            buckets: vec![vec![]; bnx * bny],
            fills: vec![],
            fill_soft: vec![],
            soft_new,
            prot: protected(m, obs, p),
            stamp: vec![],
            gen: 0,
        };
        s.frozen = vec![false; s.nets.len()];
        let mut by_uuid: BTreeMap<String, u32> = BTreeMap::new();
        for it in &obs.items {
            let u = match (it.kind, it.refd.is_empty(), it.tag.as_ref()) {
                (IK::Track | IK::Via | IK::Hole, true, Some(uu)) => {
                    let n = s.net_ix.get(&it.net).copied().unwrap_or(NONE);
                    let id = *by_uuid.entry(uu.clone()).or_insert_with(|| {
                        let rip = n != NONE && s.sig[n as usize] && !locked.contains(uu.as_str());
                        s.units.push(Unit { slots: vec![], net: n, uuid: Some(uu.clone()), alive: true, rippable: rip, tx: NONE });
                        (s.units.len() - 1) as u32
                    });
                    id
                }
                _ => NONE,
            };
            let slot = s.push(it.clone(), u);
            if u != NONE {
                s.units[u as usize].slots.push(slot);
            }
        }
        let multi = |n: &str| derive::fill_layers(m, n).len() >= 2;
        let mut multi_c: BTreeMap<String, bool> = BTreeMap::new();
        for z in m.zones.iter().filter(|z| !z.teardrop && !z.net.is_empty()) {
            let soft = *multi_c.entry(z.net.clone()).or_insert_with(|| multi(&z.net));
            for (lname, polys) in &z.fills {
                let Some(li) = obs.layer_index(lname) else { continue };
                for p in polys.iter().filter(|p| p.outer.len() >= 3) {
                    s.fills.push(Item { shape: Shape::Poly(p.outer.clone(), p.holes.clone()), r: 0.0, net: z.net.clone(), layer: Some(li), kind: IK::Track, refd: "zone".into(), tag: None, clr: z.clearance });
                    s.fill_soft.push(soft);
                }
            }
        }
        s
    }

    fn push(&mut self, it: Item, unit: u32) -> u32 {
        let slot = self.items.len() as u32;
        let n = self.net_ix.get(&it.net).copied().unwrap_or(NONE);
        let (x0, y0, x1, y1) = it.shape.bbox();
        let r = it.r;
        self.items.push(it);
        self.alive.push(true);
        self.unit.push(unit);
        self.net.push(n);
        self.stamp.push(0);
        if n != NONE {
            self.by_net[n as usize].push(slot);
        }
        let (i0, j0, i1, j1) = self.brange(x0 - r, y0 - r, x1 + r, y1 + r);
        for j in j0..=j1 {
            for i in i0..=i1 {
                self.buckets[j * self.bnx + i].push(slot);
            }
        }
        slot
    }

    fn brange(&self, x0: f64, y0: f64, x1: f64, y1: f64) -> (usize, usize, usize, usize) {
        let f = |v: f64, o: f64, n: usize| (((v - o) / self.bs).floor().max(0.0) as usize).min(n - 1);
        (f(x0, self.bx0, self.bnx), f(y0, self.by0, self.bny), f(x1, self.bx0, self.bnx), f(y1, self.by0, self.bny))
    }

    /// Alive slots whose bbox (+ r) meets the box, ascending.
    fn query(&mut self, x0: f64, y0: f64, x1: f64, y1: f64) -> Vec<u32> {
        self.gen = self.gen.wrapping_add(1);
        if self.gen == 0 {
            self.stamp.iter_mut().for_each(|s| *s = 0);
            self.gen = 1;
        }
        let (i0, j0, i1, j1) = self.brange(x0, y0, x1, y1);
        let mut out = vec![];
        for j in j0..=j1 {
            for i in i0..=i1 {
                for &s in &self.buckets[j * self.bnx + i] {
                    let su = s as usize;
                    if self.stamp[su] == self.gen || !self.alive[su] {
                        continue;
                    }
                    self.stamp[su] = self.gen;
                    let it = &self.items[su];
                    let (a, b, c, d) = it.shape.bbox();
                    if c + it.r >= x0 && a - it.r <= x1 && d + it.r >= y0 && b - it.r <= y1 {
                        out.push(s);
                    }
                }
            }
        }
        out.sort_unstable();
        out
    }

    fn net_items(&self, n: u32) -> Vec<u32> {
        self.by_net[n as usize].iter().copied().filter(|&s| self.alive[s as usize]).collect()
    }

    /// Pad components of net `n` (slot lists).
    fn comps(&self, n: u32) -> Vec<Vec<u32>> {
        let sl = self.net_items(n);
        let refs: Vec<&Item> = sl.iter().map(|&s| &self.items[s as usize]).collect();
        conn::components(&refs).into_iter().map(|c| c.into_iter().map(|i| sl[i]).collect()).collect()
    }

    fn soft(&self, slot: u32) -> bool {
        let u = self.unit[slot as usize];
        u != NONE && self.units[u as usize].rippable && !self.frozen[self.units[u as usize].net as usize]
    }

    fn kill(&mut self, u: u32) {
        self.units[u as usize].alive = false;
        for k in 0..self.units[u as usize].slots.len() {
            let s = self.units[u as usize].slots[k];
            self.alive[s as usize] = false;
        }
    }

    fn revive(&mut self, u: u32) {
        self.units[u as usize].alive = true;
        for k in 0..self.units[u as usize].slots.len() {
            let s = self.units[u as usize].slots[k];
            self.alive[s as usize] = true;
        }
    }

    /// A new unit (track or via) of net `n` made by transaction `tx`.
    fn add_unit(&mut self, n: u32, items: Vec<Item>, tx: u32) -> u32 {
        let u = self.units.len() as u32;
        self.units.push(Unit { slots: vec![], net: n, uuid: None, alive: true, rippable: self.soft_new[n as usize], tx });
        for it in items {
            let s = self.push(it, u);
            self.units[u as usize].slots.push(s);
        }
        u
    }
}

// ------------------------------------------------------------------------------------------------ raster

#[derive(Clone, Copy, Debug)]
struct Run {
    plane: u8,
    row: u32,
    x0: u32,
    x1: u32,
}

/// Geometry of one window: cell centres `x0 + i g`, `y0 + j g`.
#[derive(Clone, Debug)]
struct Win {
    x0: f64,
    y0: f64,
    g: f64,
    nx: usize,
    ny: usize,
}

impl Win {
    fn p(&self) -> usize {
        self.nx * self.ny
    }
    fn pt(&self, c: usize) -> P {
        (self.x0 + (c % self.nx) as f64 * self.g, self.y0 + (c / self.nx) as f64 * self.g)
    }
    fn cell(&self, p: P) -> Option<usize> {
        let i = ((p.0 - self.x0) / self.g).round();
        let j = ((p.1 - self.y0) / self.g).round();
        if i < 1.0 || j < 1.0 || i >= (self.nx - 1) as f64 || j >= (self.ny - 1) as f64 {
            return None;
        }
        Some(j as usize * self.nx + i as usize)
    }
    fn x1(&self) -> f64 {
        self.x0 + (self.nx - 1) as f64 * self.g
    }
    fn y1(&self) -> f64 {
        self.y0 + (self.ny - 1) as f64 * self.g
    }
}

/// Runs of cells whose centre is within `r` of `shape` (polygons: inside or within `r` of the boundary), clipped to
/// the window, on `plane`. `work` counts the cells tested.
fn shape_runs(w: &Win, s: &Shape, r: f64, plane: u8, out: &mut Vec<Run>, work: &mut u64) {
    match s {
        Shape::Point(p) => capsule_runs(w, *p, *p, r, plane, out, work),
        Shape::Line(v) => {
            for k in 0..v.len().saturating_sub(1) {
                capsule_runs(w, v[k], v[k + 1], r, plane, out, work);
            }
            if v.len() == 1 {
                capsule_runs(w, v[0], v[0], r, plane, out, work);
            }
        }
        Shape::Poly(outer, holes) => poly_runs(w, outer, holes, r, plane, out, work),
    }
}

fn capsule_runs(w: &Win, a: P, b: P, r: f64, plane: u8, out: &mut Vec<Run>, work: &mut u64) {
    let (y0, y1) = (a.1.min(b.1) - r, a.1.max(b.1) + r);
    let j0 = ((y0 - w.y0) / w.g).ceil().max(0.0) as i64;
    let j1 = (((y1 - w.y0) / w.g).floor() as i64).min(w.ny as i64 - 1);
    if j0 > j1 || (a.0.max(b.0) + r) < w.x0 || (a.0.min(b.0) - r) > w.x1() {
        return;
    }
    let (dx, dy) = (b.0 - a.0, b.1 - a.1);
    for j in j0..=j1 {
        let y = w.y0 + j as f64 * w.g;
        // x range of the centreline within the band |y' - y| <= r, widened by r
        let (lo, hi) = if dy.abs() < 1e-12 {
            (a.0.min(b.0), a.0.max(b.0))
        } else {
            let t0 = ((y - r - a.1) / dy).clamp(0.0, 1.0);
            let t1 = ((y + r - a.1) / dy).clamp(0.0, 1.0);
            let (xa, xb) = (a.0 + t0 * dx, a.0 + t1 * dx);
            (xa.min(xb), xa.max(xb))
        };
        let i0 = ((lo - r - w.x0) / w.g).ceil().max(0.0) as i64;
        let i1 = (((hi + r - w.x0) / w.g).floor() as i64).min(w.nx as i64 - 1);
        let mut start: i64 = -1;
        let mut last: i64 = -2;
        for i in i0..=i1 {
            *work += 1;
            let x = w.x0 + i as f64 * w.g;
            let d = if a == b { dist((x, y), a) } else { pseg((x, y), a, b) };
            if d < r {
                if start < 0 {
                    start = i;
                }
                last = i;
            } else if start >= 0 {
                break;
            }
        }
        if start >= 0 {
            out.push(Run { plane, row: j as u32, x0: start as u32, x1: last as u32 + 1 });
        }
    }
}

/// Inside the polygon (scanline, even-odd over outer + holes) or within `r` of an edge.
fn poly_runs(w: &Win, outer: &[P], holes: &[Vec<P>], r: f64, plane: u8, out: &mut Vec<Run>, work: &mut u64) {
    let rings: Vec<&[P]> = std::iter::once(outer).chain(holes.iter().map(|h| h.as_slice())).collect();
    let (mut bx0, mut by0, mut bx1, mut by1) = (f64::INFINITY, f64::INFINITY, f64::NEG_INFINITY, f64::NEG_INFINITY);
    for p in outer {
        bx0 = bx0.min(p.0);
        by0 = by0.min(p.1);
        bx1 = bx1.max(p.0);
        by1 = by1.max(p.1);
    }
    if bx1 + r < w.x0 || bx0 - r > w.x1() || by1 + r < w.y0 || by0 - r > w.y1() {
        return;
    }
    // interior by scanline over the edges that span some row of the window (others cross no row)
    let (ylo, yhi) = (w.y0 - w.g, w.y1() + w.g);
    let mut edges: Vec<(P, P)> = vec![];
    for ring in &rings {
        let n = ring.len();
        for k in 0..n {
            let (p, q) = (ring[k], ring[(k + 1) % n]);
            if p.1.max(q.1) >= ylo && p.1.min(q.1) <= yhi && p.1 != q.1 {
                edges.push((p, q));
            }
        }
    }
    *work += (outer.len() + holes.iter().map(|h| h.len()).sum::<usize>()) as u64 / 8;
    let j0 = ((by0 - w.y0) / w.g).ceil().max(0.0) as i64;
    let j1 = (((by1 - w.y0) / w.g).floor() as i64).min(w.ny as i64 - 1);
    let mut xs: Vec<f64> = vec![];
    for j in j0..=j1 {
        let y = w.y0 + j as f64 * w.g;
        xs.clear();
        for &(p, q) in &edges {
            if (p.1 <= y) != (q.1 <= y) {
                xs.push(p.0 + (y - p.1) / (q.1 - p.1) * (q.0 - p.0));
            }
        }
        *work += edges.len() as u64 / 4 + 1;
        xs.sort_by(|a, b| a.partial_cmp(b).unwrap());
        for pair in xs.chunks(2) {
            if pair.len() < 2 {
                break;
            }
            let i0 = ((pair[0] - w.x0) / w.g).ceil().max(0.0) as i64;
            let i1 = (((pair[1] - w.x0) / w.g).floor() as i64).min(w.nx as i64 - 1);
            if i0 <= i1 {
                *work += (i1 - i0 + 1) as u64;
                out.push(Run { plane, row: j as u32, x0: i0 as u32, x1: i1 as u32 + 1 });
            }
        }
    }
    if r > 0.0 {
        for ring in &rings {
            let n = ring.len();
            for k in 0..n {
                let (p, q) = (ring[k], ring[(k + 1) % n]);
                if p.0.max(q.0) + r < w.x0 || p.0.min(q.0) - r > w.x1() || p.1.max(q.1) + r < w.y0 || p.1.min(q.1) - r > w.y1() {
                    continue;
                }
                capsule_runs(w, p, q, r, plane, out, work);
            }
        }
    }
}

/// Per-transaction raster of one window (module doc).
struct Raster {
    w: Win,
    /// routing planes (track centres), then the via plane
    nl: usize,
    lmap: Vec<usize>,
    lrev: Vec<Option<usize>>,
    hard: Vec<u16>,
    soft: Vec<u16>,
    /// cover of fills that may be crossed at a cost (refilled by KiCad)
    fillc: Vec<u16>,
    /// runs of each painted slot and whether it was painted soft
    masks: BTreeMap<u32, (Vec<Run>, bool)>,
    tw: f64,
    vd: f64,
    vdr: f64,
    /// clearance used for every item: max over the class of the item and of the routed nets
    croute: f64,
    margin: f64,
    work: u64,
}

impl Raster {
    fn vplane(&self) -> usize {
        self.nl
    }

    fn add(&mut self, runs: &[Run], soft: bool, sign: i32) {
        let p = self.w.p();
        let nx = self.w.nx;
        let arr = if soft { &mut self.soft } else { &mut self.hard };
        for r in runs {
            let base = r.plane as usize * p + r.row as usize * nx;
            for c in &mut arr[base + r.x0 as usize..base + r.x1 as usize] {
                *c = if sign > 0 { c.saturating_add(1) } else { c.saturating_sub(1) };
            }
            self.work += (r.x1 - r.x0) as u64;
        }
    }

    /// Keep-off runs of item `it` (module doc).
    fn item_runs(&mut self, it: &Item, rules: &Rules, out: &mut Vec<Run>) {
        let m = self.margin;
        let c_it = rules.clearance(if it.net.is_empty() { None } else { Some(it.net.as_str()) }, None).max(self.croute).max(it.clr.unwrap_or(0.0));
        let hcl = rules.hole_clearance.max(it.clr.unwrap_or(0.0));
        let mut work = 0;
        let vp = self.vplane() as u8;
        match (it.kind, it.layer) {
            (IK::Hole, _) => {
                for p in 0..self.nl {
                    shape_runs(&self.w, &it.shape, it.r + hcl + self.tw / 2.0 + m, p as u8, out, &mut work);
                }
                let rv = (it.r + hcl + self.vd / 2.0).max(it.r + rules.hole_to_hole + self.vdr / 2.0) + m;
                shape_runs(&self.w, &it.shape, rv, vp, out, &mut work);
            }
            (_, Some(l)) => {
                if let Some(p) = self.lrev.get(l).copied().flatten() {
                    shape_runs(&self.w, &it.shape, it.r + c_it + self.tw / 2.0 + m, p as u8, out, &mut work);
                }
                // a via's per-layer items have one disc: its first layer paints the via plane
                let via_dup = l > 0 && (it.kind == IK::Via || it.refd == "newvia");
                if !via_dup {
                    let rv = (it.r + c_it + self.vd / 2.0).max(it.r + hcl + self.vdr / 2.0) + m;
                    shape_runs(&self.w, &it.shape, rv, vp, out, &mut work);
                }
            }
            _ => {}
        }
        self.work += work;
    }

    fn paint(&mut self, st: &Store, slot: u32, rules: &Rules) {
        if self.masks.contains_key(&slot) {
            return;
        }
        let mut runs = vec![];
        self.item_runs(&st.items[slot as usize], rules, &mut runs);
        let soft = st.soft(slot);
        self.add(&runs, soft, 1);
        self.masks.insert(slot, (runs, soft));
    }

    fn unpaint(&mut self, slot: u32) {
        if let Some((runs, soft)) = self.masks.remove(&slot) {
            self.add(&runs, soft, -1);
        }
    }

    /// Hard static walls: outside the board, the edge band, keep-outs, fills of other nets on routing layers, the
    /// protected pours of nets other than `target`.
    fn walls(&mut self, obs: &Obstacles, st: &Store, rules: &Rules, target: u32) {
        let p = self.w.p();
        let m = self.margin;
        let vp = self.vplane();
        let mut runs = vec![];
        let mut work = 0;
        // outside the outline (all planes)
        if !obs.inside.is_empty() {
            let mut inside = vec![0u8; p];
            let mut ir = vec![];
            for s in &obs.inside {
                if let Shape::Poly(o, h) = s {
                    poly_runs(&self.w, o, h, 0.0, 0, &mut ir, &mut work);
                }
            }
            for r in &ir {
                let b = r.row as usize * self.w.nx;
                inside[b + r.x0 as usize..b + r.x1 as usize].iter_mut().for_each(|c| *c = 1);
            }
            for pl in 0..=self.nl {
                for (h, &ins) in self.hard[pl * p..(pl + 1) * p].iter_mut().zip(&inside) {
                    if ins == 0 {
                        *h = h.saturating_add(1);
                    }
                }
            }
            for e in &obs.edge {
                for pl in 0..self.nl {
                    shape_runs(&self.w, e, obs.copper_edge + self.tw / 2.0 + m, pl as u8, &mut runs, &mut work);
                }
                shape_runs(&self.w, e, obs.copper_edge + self.vd / 2.0 + m, vp as u8, &mut runs, &mut work);
            }
            // inside a solid Margin shape (its ring above keeps the band)
            for s in &obs.edge_solid {
                if let Shape::Poly(o, h) = s {
                    for pl in 0..=self.nl {
                        poly_runs(&self.w, o, h, 0.0, pl as u8, &mut runs, &mut work);
                    }
                }
            }
        }
        for (shapes, ra) in &obs.keepouts {
            for s in shapes {
                if ra.no_tracks {
                    for pl in 0..self.nl {
                        if ra.layers.iter().any(|x| *x == obs.layers[self.lmap[pl]]) {
                            shape_runs(&self.w, s, self.tw / 2.0 + m, pl as u8, &mut runs, &mut work);
                        }
                    }
                }
                if ra.no_vias {
                    shape_runs(&self.w, s, self.vd / 2.0 + m, vp as u8, &mut runs, &mut work);
                }
            }
        }
        let mut fr = vec![];
        let (wx0, wy0, wx1, wy1) = (self.w.x0, self.w.y0, self.w.x1(), self.w.y1());
        for (fi, f) in st.fills.iter().enumerate() {
            let Some(l) = f.layer else { continue };
            let Some(pl) = self.lrev.get(l).copied().flatten() else { continue };
            let Shape::Poly(o, holes) = &f.shape else { continue };
            let c = rules.clearance(Some(f.net.as_str()), None).max(self.croute).max(f.clr.unwrap_or(0.0));
            let rr = c + self.tw.max(self.vd) / 2.0 + m;
            // holes entirely outside the window do not change the parity inside it
            let near = |r: &Vec<P>| r.iter().fold((f64::INFINITY, f64::INFINITY, f64::NEG_INFINITY, f64::NEG_INFINITY), |b, p| (b.0.min(p.0), b.1.min(p.1), b.2.max(p.0), b.3.max(p.1)));
            let hs: Vec<Vec<P>> = holes.iter().filter(|h| {
                let b = near(h);
                b.2 + rr >= wx0 && b.0 - rr <= wx1 && b.3 + rr >= wy0 && b.1 - rr <= wy1
            }).cloned().collect();
            let dst = if st.fill_soft[fi] { &mut fr } else { &mut runs };
            poly_runs(&self.w, o, &hs, c + self.tw / 2.0 + m, pl as u8, dst, &mut work);
            poly_runs(&self.w, o, &hs, c + self.vd / 2.0 + m, vp as u8, dst, &mut work);
        }
        // protected pours (E86): hard for tracks on their layer, and for vias (any layer) where they protect vias
        let tname = st.nets.get(target as usize).map(|s| s.as_str()).unwrap_or("");
        for pr in st.prot.iter().filter(|pr| pr.net != tname) {
            let c = rules.clearance(Some(pr.net.as_str()), None).max(self.croute).max(pr.clr.unwrap_or(0.0));
            let rr = c + self.tw.max(self.vd) / 2.0 + m;
            // holes entirely outside the window do not change the parity inside it
            let near = |r: &Vec<P>| {
                let b = r.iter().fold((f64::INFINITY, f64::INFINITY, f64::NEG_INFINITY, f64::NEG_INFINITY), |b, p| (b.0.min(p.0), b.1.min(p.1), b.2.max(p.0), b.3.max(p.1)));
                b.2 + rr >= wx0 && b.0 - rr <= wx1 && b.3 + rr >= wy0 && b.1 - rr <= wy1
            };
            let hs: Vec<Vec<P>> = pr.holes.iter().filter(|h| near(h)).cloned().collect();
            if let Some(pl) = self.lrev.get(pr.layer).copied().flatten() {
                poly_runs(&self.w, &pr.outer, &hs, c + self.tw / 2.0 + m, pl as u8, &mut runs, &mut work);
            }
            if pr.vias {
                poly_runs(&self.w, &pr.outer, &hs, c + self.vd / 2.0 + m, vp as u8, &mut runs, &mut work);
            }
        }
        let (p, nx) = (self.w.p(), self.w.nx);
        for r in &fr {
            let base = r.plane as usize * p + r.row as usize * nx;
            for c in &mut self.fillc[base + r.x0 as usize..base + r.x1 as usize] {
                *c = c.saturating_add(1);
            }
        }
        self.work += work;
        self.add(&runs, false, 1);
    }
}

// ------------------------------------------------------------------------------------------------ search

struct Search {
    dist: Vec<f32>,
    prev: Vec<u32>,
    seen: Vec<u32>,
    mark: Vec<u32>,
    gen: u32,
    heap: BinaryHeap<Reverse<u64>>,
}

impl Search {
    fn new() -> Search {
        Search { dist: vec![], prev: vec![], seen: vec![], mark: vec![], gen: 0, heap: BinaryHeap::new() }
    }
    fn reset(&mut self, n: usize) {
        if self.dist.len() < n {
            self.dist.resize(n, 0.0);
            self.prev.resize(n, NONE);
            self.seen.resize(n, 0);
            self.mark.resize(n, 0);
        }
        self.gen = self.gen.wrapping_add(2);
        if self.gen < 2 {
            self.seen.iter_mut().for_each(|s| *s = 0);
            self.mark.iter_mut().for_each(|s| *s = 0);
            self.gen = 2;
        }
        self.heap.clear();
    }
}

/// An anchor: a cell of a component and the exact point a stub must reach (None: the cell is inside the copper).
#[derive(Clone, Copy, Debug)]
struct Anchor {
    state: usize,
    exact: Option<P>,
    _comp: u32,
}

struct Plan<'a> {
    rs: &'a Raster,
    pen: f32,
    noise: Option<&'a [f32]>,
    /// extra cost per step on each routing plane (Z3 layer preference)
    lpen: Vec<f32>,
    vc: f32,
    vias: bool,
    /// cost of a step in a crossable fill (grid steps)
    fill_pen: f32,
}

/// A* over the raster (module doc). `free`: states that are never walls (the anchors). Returns the path (states,
/// source first) and the number of expansions; None when no path or the budget ran out (`*out` set).
fn astar(pl: &Plan, sr: &mut Search, src: &[Anchor], goal: &[Anchor], ctx: &Ctx, out_of_budget: &mut bool) -> (Option<Vec<usize>>, u64) {
    let rs = pl.rs;
    let w = &rs.w;
    let p = w.p();
    let nl = rs.nl;
    let n = nl * p;
    sr.reset(n);
    let (g_src, g_goal) = (sr.gen, sr.gen + 1);
    let (mut gx0, mut gy0, mut gx1, mut gy1) = (usize::MAX, usize::MAX, 0usize, 0usize);
    for a in goal {
        sr.mark[a.state] = g_goal;
        let c = a.state % p;
        let (i, j) = (c % w.nx, c / w.nx);
        gx0 = gx0.min(i);
        gx1 = gx1.max(i);
        gy0 = gy0.min(j);
        gy1 = gy1.max(j);
    }
    let h = |c: usize| -> f32 {
        let (i, j) = (c % w.nx, c / w.nx);
        let dx = if i < gx0 { gx0 - i } else { i.saturating_sub(gx1) } as f32;
        let dy = if j < gy0 { gy0 - j } else { j.saturating_sub(gy1) } as f32;
        dx.max(dy) + 0.414_213_56 * dx.min(dy)
    };
    let key = |f: f32, s: usize| -> u64 { ((f.max(0.0).to_bits() as u64) << 32) | s as u64 };
    for a in src {
        if sr.mark[a.state] != g_goal {
            sr.mark[a.state] = g_src;
        }
    }
    let blocked = |s: usize, mark: &[u32]| -> bool { rs.hard[s] > 0 && mark[s] != g_src && mark[s] != g_goal };
    let soft_cost = |s: usize| -> Option<f32> {
        let k = rs.soft[s];
        if k == 0 {
            Some(0.0)
        } else if pl.pen.is_infinite() {
            None
        } else {
            Some(k as f32 * pl.pen)
        }
    };
    for a in src {
        sr.seen[a.state] = sr.gen;
        sr.dist[a.state] = 0.0;
        sr.prev[a.state] = NONE;
        sr.heap.push(Reverse(key(h(a.state % p), a.state)));
    }
    const DJ: [i64; 8] = [0, 0, 1, -1, 1, 1, -1, -1];
    const DI: [i64; 8] = [1, -1, 0, 0, 1, -1, 1, -1];
    const DC: [f32; 8] = [1.0, 1.0, 1.0, 1.0, std::f32::consts::SQRT_2, std::f32::consts::SQRT_2, std::f32::consts::SQRT_2, std::f32::consts::SQRT_2];
    let vplane = rs.vplane() * p;
    let mut exp: u64 = 0;
    let mut found = NONE as usize;
    while let Some(Reverse(k)) = sr.heap.pop() {
        let s = (k & 0xffff_ffff) as usize;
        let f = f32::from_bits((k >> 32) as u32);
        let c = s % p;
        let d = sr.dist[s];
        if f > d + h(c) + 1e-3 {
            continue;
        }
        exp += 1;
        if exp.is_multiple_of(CHUNK) && !ctx.budget.spend(CHUNK) {
            *out_of_budget = true;
            return (None, exp);
        }
        if sr.mark[s] == g_goal {
            found = s;
            break;
        }
        let l = s / p;
        let (i, j) = ((c % w.nx) as i64, (c / w.nx) as i64);
        let lp = pl.lpen.get(l).copied().unwrap_or(0.0);
        for q in 0..8 {
            let (jj, ii) = (j + DJ[q], i + DI[q]);
            if jj < 0 || ii < 0 || jj >= w.ny as i64 || ii >= w.nx as i64 {
                continue;
            }
            let t = l * p + jj as usize * w.nx + ii as usize;
            if blocked(t, &sr.mark) {
                continue;
            }
            if q >= 4 && blocked(l * p + j as usize * w.nx + ii as usize, &sr.mark) && blocked(l * p + jj as usize * w.nx + i as usize, &sr.mark) {
                continue;
            }
            let Some(sc) = soft_cost(t) else { continue };
            let nz = pl.noise.map(|z| z[t % p]).unwrap_or(0.0);
            let fp = if rs.fillc[t] > 0 { pl.fill_pen } else { 0.0 };
            let nd = d + DC[q] * (1.0 + lp + fp) + sc + nz;
            if sr.seen[t] != sr.gen || nd < sr.dist[t] {
                sr.seen[t] = sr.gen;
                sr.dist[t] = nd;
                sr.prev[t] = s as u32;
                sr.heap.push(Reverse(key(nd + h(t % p), t)));
            }
        }
        if pl.vias && rs.hard[vplane + c] == 0 {
            let Some(svc) = (if rs.soft[vplane + c] == 0 { Some(0.0) } else if pl.pen.is_infinite() { None } else { Some(rs.soft[vplane + c] as f32 * pl.pen) }) else { continue };
            for l2 in 0..nl {
                if l2 == l {
                    continue;
                }
                let t = l2 * p + c;
                if blocked(t, &sr.mark) {
                    continue;
                }
                let Some(sc) = soft_cost(t) else { continue };
                let fp = if rs.fillc[vplane + c] > 0 { pl.vc } else { 0.0 };
                let nd = d + pl.vc + svc + sc + fp;
                if sr.seen[t] != sr.gen || nd < sr.dist[t] {
                    sr.seen[t] = sr.gen;
                    sr.dist[t] = nd;
                    sr.prev[t] = s as u32;
                    sr.heap.push(Reverse(key(nd + h(c), t)));
                }
            }
        }
    }
    ctx.budget.spend(exp % CHUNK);
    if found == NONE as usize {
        return (None, exp);
    }
    let mut path = vec![found];
    while sr.prev[*path.last().unwrap()] != NONE {
        path.push(sr.prev[*path.last().unwrap()] as usize);
    }
    path.reverse();
    (Some(path), exp)
}

/// String-pulled geometry of a path: (plane, a, b) segments and via points.
fn simplify(rs: &Raster, path: &[usize]) -> (Vec<(usize, P, P)>, Vec<P>) {
    let w = &rs.w;
    let p = w.p();
    let mut runs: Vec<Vec<usize>> = vec![vec![path[0]]];
    let mut vias = vec![];
    for k in 1..path.len() {
        if path[k] / p != path[k - 1] / p {
            vias.push(w.pt(path[k] % p));
            runs.push(vec![path[k]]);
        } else {
            runs.last_mut().unwrap().push(path[k]);
        }
    }
    let near: BTreeSet<usize> = path
        .iter()
        .flat_map(|&s| {
            let c = s % p;
            let (i, j) = ((c % w.nx) as i64, (c / w.nx) as i64);
            let l = s / p;
            (-1i64..=1).flat_map(move |dj| (-1i64..=1).map(move |di| (l, j + dj, i + di)))
        })
        .filter(|&(_, j, i)| j >= 0 && i >= 0 && (j as usize) < w.ny && (i as usize) < w.nx)
        .map(|(l, j, i)| l * p + j as usize * w.nx + i as usize)
        .collect();
    let mut segs = vec![];
    for run in &runs {
        let l = run[0] / p;
        let free = |a: P, b: P| -> bool {
            let len = dist(a, b);
            let k = ((len / (w.g * 0.5)).ceil() as usize).max(1);
            for s in 0..=k {
                let t = s as f64 / k as f64;
                let q = (a.0 + (b.0 - a.0) * t, a.1 + (b.1 - a.1) * t);
                let i = ((q.0 - w.x0) / w.g).round() as i64;
                let j = ((q.1 - w.y0) / w.g).round() as i64;
                if i < 0 || j < 0 || i as usize >= w.nx || j as usize >= w.ny {
                    return false;
                }
                let st = l * p + j as usize * w.nx + i as usize;
                if (rs.hard[st] > 0 || rs.soft[st] > 0) && !near.contains(&st) {
                    return false;
                }
            }
            true
        };
        let pts: Vec<P> = run.iter().map(|&s| w.pt(s % p)).collect();
        let mut k = 0;
        let mut out = vec![pts[0]];
        while k + 1 < pts.len() {
            let mut m = k + 1;
            while m + 1 < pts.len() && free(pts[k], pts[m + 1]) {
                m += 1;
            }
            out.push(pts[m]);
            k = m;
        }
        for q in out.windows(2) {
            if q[0] != q[1] {
                segs.push((l, q[0], q[1]));
            }
        }
    }
    (segs, vias)
}

// ------------------------------------------------------------------------------------------------ engine

#[derive(Default, Clone, Debug, serde::Serialize)]
struct Stats {
    targets: usize,
    done: Vec<String>,
    tx: usize,
    reverted: usize,
    illegal: usize,
    expansions: u64,
    raster_work: u64,
    victims: usize,
    pruned: usize,
    z3_corners: usize,
    z3_rlimit: u64,
    out_of_budget: bool,
    skipped: usize,
}

struct Engine<'a> {
    ctx: &'a Ctx,
    rules: &'a Rules,
    obs_skel: Obstacles,
    /// the input board's obstacle model (exact point probes of the Z3 plan)
    #[cfg_attr(not(feature = "smt"), allow(dead_code))]
    obs: std::sync::Arc<Obstacles>,
    st: Store,
    sr: Search,
    routing: Vec<usize>,
    lrev: Vec<Option<usize>>,
    g: f64,
    via_ok: bool,
    p: FxParams,
    stats: Stats,
    rng: u64,
    oob: bool,
    tx_id: u32,
    why: &'static str,
    /// a kept transaction's new copper crosses a fill that KiCad will refill (the result is checked at the end)
    crossed: bool,
    /// via cost in via pitches (`VIA_PITCHES`; `Reduce::via_pitches` in the reduce-vias pass)
    via_pitches: f64,
}

/// reduce-vias state of one transaction: the mode, the board's and the target's via counts before it
struct RedTx<'r> {
    r: &'r Reduce,
    v0: usize,
    tv0: usize,
}

/// Journal of a transaction (undo log).
#[derive(Default)]
struct Tx {
    born: Vec<u32>,
    killed: Vec<u32>,
    hist: BTreeMap<u32, u32>,
    frozen: Vec<u32>,
    touched: BTreeSet<u32>,
    comps0: BTreeMap<u32, usize>,
}

impl<'a> Engine<'a> {
    fn next_rand(&mut self) -> u64 {
        self.rng = crate::zoo::mix_seed(self.rng, 0x5eed);
        self.rng
    }

    fn charge(&mut self, n: u64) -> bool {
        if !self.ctx.budget.spend(n) {
            self.oob = true;
        }
        !self.oob
    }

    /// Track width and via of net `x` near its components (neck-down regions apply).
    fn sizes(&self, x: u32, pts: &[P]) -> (f64, f64, f64) {
        let net = &self.st.nets[x as usize];
        let mut w = self.rules.width(net);
        let mut via = self.rules.via(net);
        for p in pts {
            w = w.min(self.rules.width_at(net, p.0, p.1, None));
            let v = self.rules.via_at(net, p.0, p.1);
            if v.0 < via.0 {
                via = v;
            }
        }
        // the narrowest width / smallest via the rules give this net anywhere (a neck-down region of its package):
        // the fine router threads the same channels the escape regions were made for
        for i in self.rules.regions_of(net) {
            if let Some(rw) = self.rules.region_width(i) {
                w = w.min(rw);
            }
            if let Some(v) = self.rules.region_via(i) {
                if v.0 < via.0 {
                    via = v;
                }
            }
        }
        let min_t = self.rules.setup.get("min_track").copied().unwrap_or(0.0);
        (w.max(min_t).max(0.01), via.0, via.1)
    }

    /// Window of a target: its pads' and copper's bbox plus the margin (the closest pair of components when too big).
    /// `whole`: the bbox of every component or nothing (reduce-vias: the whole net is re-routed in one window).
    fn window(&self, x: u32, comps: &[Vec<u32>], vd: f64, whole_only: bool) -> Option<(f64, f64, f64, f64)> {
        let c = self.rules.clearance(Some(self.st.nets[x as usize].as_str()), None);
        let margin = (MARGIN_PITCHES * (vd + c)).clamp(1.0, 5.0);
        let bb = |sl: &[u32]| -> (f64, f64, f64, f64) {
            let mut b = (f64::INFINITY, f64::INFINITY, f64::NEG_INFINITY, f64::NEG_INFINITY);
            for &s in sl {
                let it = &self.st.items[s as usize];
                if it.kind == IK::Hole {
                    continue;
                }
                let (a0, a1, a2, a3) = it.shape.bbox();
                b = (b.0.min(a0 - it.r), b.1.min(a1 - it.r), b.2.max(a2 + it.r), b.3.max(a3 + it.r));
            }
            b
        };
        let cells = |b: (f64, f64, f64, f64)| ((b.2 - b.0 + 2.0 * margin) / self.g) * ((b.3 - b.1 + 2.0 * margin) / self.g);
        let all: Vec<u32> = comps.iter().flatten().copied().collect();
        let whole = bb(&all);
        if whole_only {
            if !whole.0.is_finite() || cells(whole) > MAX_CELLS as f64 {
                return None;
            }
            return Some((whole.0 - margin, whole.1 - margin, whole.2 + margin, whole.3 + margin));
        }
        // the gap: the closest pair of points between the largest component and any other one
        let big = (0..comps.len()).max_by_key(|&i| (comps[i].len(), Reverse(i)))?;
        let mut best: Option<(f64, P, P)> = None;
        for (i, c) in comps.iter().enumerate() {
            if i == big {
                continue;
            }
            if let Some((p, q)) = self.closest_points(&comps[big], c) {
                let d = dist(p, q);
                if best.map(|b| d < b.0).unwrap_or(true) {
                    best = Some((d, p, q));
                }
            }
        }
        let (_, p, q) = best?;
        let gapb = (p.0.min(q.0), p.1.min(q.1), p.0.max(q.0), p.1.max(q.1));
        let b = if cells(whole) <= 1.5 * cells(gapb) && cells(whole) <= MAX_CELLS as f64 { whole } else { gapb };
        if cells(b) > MAX_CELLS as f64 {
            return None;
        }
        Some((b.0 - margin, b.1 - margin, b.2 + margin, b.3 + margin))
    }

    fn closest_points(&self, a: &[u32], b: &[u32]) -> Option<(P, P)> {
        let pts = |sl: &[u32]| -> Vec<P> {
            sl.iter()
                .flat_map(|&s| {
                    let it = &self.st.items[s as usize];
                    match (&it.shape, it.kind) {
                        (_, IK::Hole) => vec![],
                        _ if matches!(it.refd.as_str(), "zone" | "spoke" | "graphic" | "nettie") && it.kind != IK::Pad => vec![],
                        (Shape::Line(v), _) if v.len() >= 2 => vec![v[0], *v.last().unwrap()],
                        (sh, _) => vec![sh.centroid()],
                    }
                })
                .collect()
        };
        let (pa, pb) = (pts(a), pts(b));
        let mut best: Option<(f64, P, P)> = None;
        for &x in &pa {
            for &y in &pb {
                let d = dist(x, y);
                if best.map(|bb| d < bb.0).unwrap_or(true) {
                    best = Some((d, x, y));
                }
            }
        }
        best.map(|b| (b.1, b.2))
    }

    /// Build the raster of a window for target `x` with sizes (w, vd, vdr).
    fn raster(&mut self, bx: (f64, f64, f64, f64), x: u32, sizes: (f64, f64, f64)) -> Raster {
        let g = self.g;
        let nx = (((bx.2 - bx.0) / g).ceil() as usize + 1).max(3);
        let ny = (((bx.3 - bx.1) / g).ceil() as usize + 1).max(3);
        let w = Win { x0: bx.0, y0: bx.1, g, nx, ny };
        let nl = self.routing.len();
        let p = w.p();
        // clearance of the routed nets: the target's class and every rippable net with copper in the window
        let slots = self.st.query(bx.0 - 2.0, bx.1 - 2.0, bx.2 + 2.0, bx.3 + 2.0);
        let mut croute = self.rules.clearance(Some(self.st.nets[x as usize].as_str()), None);
        let mut seen = BTreeSet::new();
        for &s in &slots {
            if self.st.soft(s) {
                let n = self.st.net[s as usize];
                if seen.insert(n) {
                    croute = croute.max(self.rules.clearance(Some(self.st.nets[n as usize].as_str()), None));
                }
            }
        }
        let mut rs = Raster {
            w,
            nl,
            lmap: self.routing.clone(),
            lrev: self.lrev.clone(),
            hard: vec![0; (nl + 1) * p],
            soft: vec![0; (nl + 1) * p],
            fillc: vec![0; (nl + 1) * p],
            masks: BTreeMap::new(),
            tw: sizes.0,
            vd: sizes.1,
            vdr: sizes.2,
            croute,
            margin: g * 1.05,
            work: 0,
        };
        rs.walls(&self.obs_skel, &self.st, self.rules, x);
        let mut charged = rs.work / CELLS_PER_UNIT;
        self.charge(charged);
        let reach = 1.0 + sizes.1;
        let slots = self.st.query(bx.0 - reach, bx.1 - reach, bx.2 + reach, bx.3 + reach);
        for (k, s) in slots.into_iter().enumerate() {
            if self.oob {
                break;
            }
            rs.paint(&self.st, s, self.rules);
            if k % 64 == 63 {
                let due = rs.work / CELLS_PER_UNIT;
                if !self.charge(due - charged) {
                    break;
                }
                charged = due;
            }
        }
        self.charge((rs.work / CELLS_PER_UNIT).saturating_sub(charged) + 1);
        self.stats.raster_work += rs.work;
        rs.work = 0;
        rs
    }

    /// Anchors of component `ci` (slots) on the routing planes, inside the window.
    fn anchors(&self, rs: &Raster, comp: &[u32], ci: u32, out: &mut Vec<Anchor>) {
        let w = &rs.w;
        let p = w.p();
        for &s in comp {
            let it = &self.st.items[s as usize];
            let Some(l) = it.layer else { continue };
            let Some(pl) = rs.lrev.get(l).copied().flatten() else { continue };
            match it.kind {
                IK::Pad => {
                    let (x0, y0, x1, y1) = it.shape.bbox();
                    let (x0, y0, x1, y1) = (x0 - it.r, y0 - it.r, x1 + it.r, y1 + it.r);
                    let i0 = ((x0 - w.x0) / w.g).ceil().max(1.0) as i64;
                    let i1 = (((x1 - w.x0) / w.g).floor() as i64).min(w.nx as i64 - 2);
                    let j0 = ((y0 - w.y0) / w.g).ceil().max(1.0) as i64;
                    let j1 = (((y1 - w.y0) / w.g).floor() as i64).min(w.ny as i64 - 2);
                    let mut any = false;
                    let need = rs.tw / 2.0;
                    let ring: Option<Shape> = match &it.shape {
                        Shape::Poly(o, _) => {
                            let mut r = o.clone();
                            r.push(o[0]);
                            Some(Shape::Line(r))
                        }
                        _ => None,
                    };
                    for j in j0..=j1 {
                        for i in i0..=i1 {
                            let c = j as usize * w.nx + i as usize;
                            let q = w.pt(c);
                            let ok = match (&it.shape, &ring) {
                                (Shape::Poly(..), Some(rg)) => it.shape.contains(q) && rg.distance(&Shape::Point(q)) >= need,
                                (Shape::Point(cn), _) => dist(q, *cn) <= it.r - need,
                                _ => false,
                            };
                            if ok {
                                any = true;
                                out.push(Anchor { state: pl * p + c, exact: None, _comp: ci });
                            }
                        }
                    }
                    if !any {
                        let cn = it.shape.centroid();
                        if let Some(c) = w.cell(cn) {
                            out.push(Anchor { state: pl * p + c, exact: Some(cn), _comp: ci });
                        }
                    }
                }
                IK::Track | IK::New | IK::Via => {
                    if it.refd == "zone" || it.refd == "spoke" || it.refd == "graphic" || it.refd == "nettie" {
                        continue;
                    }
                    let ends: Vec<P> = match &it.shape {
                        Shape::Point(q) => vec![*q],
                        Shape::Line(v) if !v.is_empty() => vec![v[0], *v.last().unwrap()],
                        _ => vec![],
                    };
                    for e in ends {
                        if let Some(c) = w.cell(e) {
                            out.push(Anchor { state: pl * p + c, exact: Some(e), _comp: ci });
                        }
                    }
                }
                _ => {}
            }
        }
    }

    fn own_slots(&mut self, rs: &Raster, x: u32) -> Vec<u32> {
        let w = &rs.w;
        let net = self.st.nets[x as usize].clone();
        let reach = 1.0 + rs.vd;
        let sl = self.st.query(w.x0 - reach, w.y0 - reach, w.x1() + reach, w.y1() + reach);
        sl.into_iter().filter(|&s| same_copper(&self.st.items[s as usize], &net) || (self.st.net[s as usize] == x && self.st.items[s as usize].kind == IK::Hole)).collect()
    }

    /// Route every component of net `x` together inside the raster's window. Victims are queued. Returns ok.
    #[allow(clippy::too_many_arguments)]
    fn route_net(&mut self, rs: &mut Raster, x: u32, tx: &mut Tx, queue: &mut VecDeque<u32>, pen: f32, lpen: &[f32], noise: Option<&[f32]>) -> bool {
        let netname = self.st.nets[x as usize].clone();
        let st = &self.st;
        tx.comps0.entry(x).or_insert_with(|| st.comps(x).len());
        tx.touched.insert(x);
        let own = self.own_slots(rs, x);
        for &s in &own {
            rs.unpaint(s);
        }
        // own holes keep hole-to-hole for new vias
        let mut h2h = vec![];
        {
            let mut work = 0;
            for &s in &own {
                let it = &self.st.items[s as usize];
                if it.kind == IK::Hole {
                    shape_runs(&rs.w, &it.shape, it.r + self.rules.hole_to_hole + rs.vdr / 2.0 + rs.margin, rs.vplane() as u8, &mut h2h, &mut work);
                }
            }
            rs.work += work;
        }
        rs.add(&h2h.clone(), false, 1);
        let mut ok = true;
        let mut new_slots: Vec<u32> = vec![];
        for round in 0..16 {
            let comps = self.st.comps(x);
            if comps.len() <= 1 {
                break;
            }
            let mut anc: Vec<Vec<Anchor>> = vec![];
            for (ci, c) in comps.iter().enumerate() {
                let mut a = vec![];
                self.anchors(rs, c, ci as u32, &mut a);
                anc.push(a);
            }
            let src_i = (0..comps.len()).filter(|&i| !anc[i].is_empty()).max_by_key(|&i| (comps[i].len(), Reverse(i)));
            let goals: Vec<Anchor> = match src_i {
                Some(si) => anc.iter().enumerate().filter(|(i, _)| *i != si).flat_map(|(_, a)| a.iter().copied()).collect(),
                None => vec![],
            };
            if src_i.is_none() || goals.is_empty() {
                // nothing more to join inside this window: after some progress the transaction's connectivity check
                // decides (a target may stay partly open, a victim may not)
                if round == 0 {
                    self.why = if src_i.is_none() { "no-source-anchor" } else { "no-goal-anchor" };
                    ok = false;
                }
                break;
            }
            let src_i = src_i.unwrap();
            let vc = ((self.via_pitches * (rs.vd + rs.croute)) / rs.w.g) as f32;
            let plan = Plan { rs, pen, noise, lpen: lpen.to_vec(), vc, vias: self.via_ok, fill_pen: FILL_PEN };
            let mut oob = false;
            let (path, exp) = astar(&plan, &mut self.sr, &anc[src_i], &goals, self.ctx, &mut oob);
            self.stats.expansions += exp;
            if oob {
                self.oob = true;
            }
            let Some(path) = path else {
                self.why = if oob { "budget" } else { "no-path" };
                ok = false;
                break;
            };
            let (mut segs, vias) = simplify(rs, &path);
            let p = rs.w.p();
            // stubs to the exact anchor points
            let first = path[0];
            let last = *path.last().unwrap();
            if let Some(a) = anc[src_i].iter().find(|a| a.state == first) {
                if let Some(e) = a.exact {
                    let q = rs.w.pt(first % p);
                    if dist(q, e) > 1e-6 {
                        segs.insert(0, (first / p, e, q));
                    }
                }
            }
            if let Some(a) = goals.iter().find(|a| a.state == last) {
                if let Some(e) = a.exact {
                    let q = rs.w.pt(last % p);
                    if dist(q, e) > 1e-6 {
                        segs.push((last / p, q, e));
                    }
                }
            }
            // new items
            let mut items_t: Vec<(Vec<Item>, bool)> = vec![];
            for &(pl, a, b) in &segs {
                let l = rs.lmap[pl];
                items_t.push((vec![Item { shape: Shape::seg(a, b), r: rs.tw / 2.0, net: netname.clone(), layer: Some(l), kind: IK::New, refd: "new".into(), clr: None, tag: None }], false));
            }
            for &v in &vias {
                let mut its: Vec<Item> = (0..self.obs_skel.layers.len()).map(|l| Item { shape: Shape::Point(v), r: rs.vd / 2.0, net: netname.clone(), layer: Some(l), kind: IK::New, refd: "newvia".into(), clr: None, tag: None }).collect();
                its.push(Item { shape: Shape::Point(v), r: rs.vdr / 2.0, net: netname.clone(), layer: None, kind: IK::Hole, refd: "newvia".into(), clr: None, tag: None });
                items_t.push((its, true));
            }
            // victims: soft items the new copper conflicts with (exact)
            let mut victims: BTreeSet<u32> = BTreeSet::new();
            for (its, _) in &items_t {
                for it in its {
                    let (a0, a1, a2, a3) = it.shape.bbox();
                    let reach = it.r + 1.0;
                    for s in self.st.query(a0 - reach, a1 - reach, a2 + reach, a3 + reach) {
                        if !self.st.soft(s) || same_copper(&self.st.items[s as usize], &netname) || self.st.net[s as usize] == x {
                            continue;
                        }
                        if conflict(it, &self.st.items[s as usize], &netname, self.rules) {
                            victims.insert(self.st.unit[s as usize]);
                        }
                    }
                }
            }
            if !victims.is_empty() && pen.is_infinite() {
                self.why = "victim-in-norip";
                ok = false;
                break;
            }
            let mut vnets = BTreeSet::new();
            for &u in &victims {
                for k in 0..self.st.units[u as usize].slots.len() {
                    let s = self.st.units[u as usize].slots[k];
                    rs.unpaint(s);
                }
                let vn = self.st.units[u as usize].net;
                let st = &self.st;
                tx.comps0.entry(vn).or_insert_with(|| st.comps(vn).len());
                // a track that leaves the window keeps its parts outside an inner box: the victim's ends are then
                // inside the window (anchors) and only the window's part is re-routed
                let keep = self.outside_parts(rs, u);
                self.st.kill(u);
                tx.killed.push(u);
                for it in keep {
                    let nu = self.st.add_unit(vn, vec![it], self.tx_id);
                    tx.born.push(nu);
                    let sl = self.st.units[nu as usize].slots[0];
                    rs.paint(&self.st, sl, self.rules);
                }
                vnets.insert(vn);
            }
            self.stats.victims += victims.len();
            let mut vl: Vec<u32> = vnets.into_iter().collect();
            if noise.is_some() {
                // seeded shuffle of the victims' order (E40)
                for i in (1..vl.len()).rev() {
                    let j = (self.next_rand() % (i as u64 + 1)) as usize;
                    vl.swap(i, j);
                }
            }
            for vn in vl {
                let h = tx.hist.entry(vn).or_insert(0);
                *h += 1;
                if *h >= HMAX && !self.st.frozen[vn as usize] {
                    self.freeze(rs, vn);
                    tx.frozen.push(vn);
                }
                tx.touched.insert(vn);
                if !queue.contains(&vn) {
                    queue.push_back(vn);
                }
            }
            for (its, _) in items_t {
                let u = self.st.add_unit(x, its, self.tx_id);
                tx.born.push(u);
                for k in 0..self.st.units[u as usize].slots.len() {
                    new_slots.push(self.st.units[u as usize].slots[k]);
                }
            }
            if self.oob {
                ok = false;
                break;
            }
        }
        // own copper (old and new) back into the raster
        rs.add(&h2h, false, -1);
        for &s in own.iter().chain(new_slots.iter()) {
            if self.st.alive[s as usize] {
                rs.paint(&self.st, s, self.rules);
            }
        }
        ok
    }

    /// The parts of track unit `u` outside the window inset by a few cells (empty: a via, an arc, or a track
    /// inside the inset box).
    fn outside_parts(&self, rs: &Raster, u: u32) -> Vec<Item> {
        let un = &self.st.units[u as usize];
        if un.slots.len() != 1 {
            return vec![];
        }
        let it = &self.st.items[un.slots[0] as usize];
        let Shape::Line(v) = &it.shape else { return vec![] };
        if v.len() != 2 || it.layer.is_none() {
            return vec![];
        }
        let (a, b) = (v[0], v[1]);
        for inset in [3.0 * rs.w.g + it.r + rs.tw, 2.0 * rs.w.g] {
            if let Some(out) = self.clip_out(rs, it, a, b, inset) {
                return out;
            }
        }
        vec![]
    }

    /// Parts of segment a-b outside the window inset by `inset`; None when it does not meet that box.
    fn clip_out(&self, rs: &Raster, it: &Item, a: P, b: P, inset: f64) -> Option<Vec<Item>> {
        let (bx0, by0, bx1, by1) = (rs.w.x0 + inset, rs.w.y0 + inset, rs.w.x1() - inset, rs.w.y1() - inset);
        if bx0 >= bx1 || by0 >= by1 {
            return None;
        }
        // Liang-Barsky: the parameter range [t0, t1] of the segment inside the box
        let (dx, dy) = (b.0 - a.0, b.1 - a.1);
        let (mut t0, mut t1) = (0.0f64, 1.0f64);
        for (p, q) in [(-dx, a.0 - bx0), (dx, bx1 - a.0), (-dy, a.1 - by0), (dy, by1 - a.1)] {
            if p.abs() < 1e-12 {
                if q < 0.0 {
                    return None;
                }
                continue;
            }
            let r = q / p;
            if p < 0.0 {
                t0 = t0.max(r);
            } else {
                t1 = t1.min(r);
            }
        }
        if t0 >= t1 {
            return None;
        }
        if t0 <= 0.0 && t1 >= 1.0 {
            // wholly inside: rip all of it (its ends are in the window)
            return Some(vec![]);
        }
        let at = |t: f64| (a.0 + dx * t, a.1 + dy * t);
        let mut out = vec![];
        for (p, q) in [(a, at(t0)), (at(t1), b)] {
            if dist(p, q) > 1e-6 {
                out.push(Item { shape: Shape::seg(p, q), r: it.r, net: it.net.clone(), layer: it.layer, kind: IK::New, refd: "new".into(), clr: None, tag: None });
            }
        }
        Some(out)
    }

    fn freeze(&mut self, rs: &mut Raster, n: u32) {
        let sl: Vec<u32> = rs.masks.keys().copied().filter(|&s| self.st.net[s as usize] == n).collect();
        for &s in &sl {
            rs.unpaint(s);
        }
        self.st.frozen[n as usize] = true;
        for &s in &sl {
            rs.paint(&self.st, s, self.rules);
        }
    }

    fn rollback(&mut self, tx: Tx) {
        // revive first, then kill what the transaction made (a unit made and ripped within it stays dead)
        for &u in tx.killed.iter().rev() {
            self.st.revive(u);
        }
        for &u in tx.born.iter().rev() {
            self.st.kill(u);
        }
        for &n in &tx.frozen {
            self.st.frozen[n as usize] = false;
        }
    }

    /// Exact check of a transaction's new copper against the copper around its window.
    fn legal(&mut self, rs: &Raster, tx: &Tx) -> bool {
        let mut routes: Routes = Routes::new();
        let mut minx = f64::INFINITY;
        let mut miny = f64::INFINITY;
        let mut maxx = f64::NEG_INFINITY;
        let mut maxy = f64::NEG_INFINITY;
        let mine: BTreeSet<u32> = tx.born.iter().copied().filter(|&u| self.st.units[u as usize].alive).collect();
        if mine.is_empty() {
            return true;
        }
        for &u in &mine {
            let un = &self.st.units[u as usize];
            let net = self.st.nets[un.net as usize].clone();
            let r = routes.entry(net).or_default();
            let mut via: Option<(P, f64, f64)> = None;
            for &s in &un.slots {
                let it = &self.st.items[s as usize];
                let (a0, a1, a2, a3) = it.shape.bbox();
                minx = minx.min(a0);
                miny = miny.min(a1);
                maxx = maxx.max(a2);
                maxy = maxy.max(a3);
                match (&it.shape, it.refd.as_str(), it.kind) {
                    (Shape::Line(v), "new", _) => r.segs.push(Seg { layer: self.obs_skel.layers[it.layer.unwrap()].clone(), a: v[0], b: v[1], w: it.r * 2.0 }),
                    (Shape::Point(q), "new", _) => r.segs.push(Seg { layer: self.obs_skel.layers[it.layer.unwrap()].clone(), a: *q, b: *q, w: it.r * 2.0 }),
                    (Shape::Point(q), "newvia", IK::Hole) => via = Some((*q, via.map(|v| v.1).unwrap_or(0.0), it.r * 2.0)),
                    (Shape::Point(q), "newvia", _) => via = Some((*q, it.r * 2.0, via.map(|v| v.2).unwrap_or(0.0))),
                    _ => {}
                }
            }
            if let Some((q, d, dr)) = via {
                r.vias.push(NewVia { xy: q, d, drill: dr, layers: None });
            }
        }
        let reach = 2.0 + rs.vd;
        let others: Vec<u32> = self.st.query(minx - reach, miny - reach, maxx + reach, maxy + reach).into_iter().filter(|&s| !mine.contains(&self.st.unit[s as usize])).collect();
        let mut obs = self.obs_skel.clone();
        obs.items = others.iter().map(|&s| self.st.items[s as usize].clone()).collect();
        obs.build();
        self.charge((others.len() as u64 + 16) * 4);
        let bad = check_new_copper(&obs, &routes, self.rules);
        bad.is_empty()
    }

    /// Does the transaction's new copper cross a crossable fill (sampled on the raster)?
    fn crosses_fill(&self, rs: &Raster, tx: &Tx) -> bool {
        let p = rs.w.p();
        for &u in &tx.born {
            if !self.st.units[u as usize].alive {
                continue;
            }
            for &s in &self.st.units[u as usize].slots {
                let it = &self.st.items[s as usize];
                let (pl, pts): (usize, Vec<P>) = match (&it.shape, it.layer, it.refd.as_str()) {
                    (Shape::Line(v), Some(l), "new") => {
                        let Some(pl) = rs.lrev.get(l).copied().flatten() else { continue };
                        let k = ((dist(v[0], v[1]) / rs.w.g).ceil() as usize).max(1);
                        (pl, (0..=k).map(|i| (v[0].0 + (v[1].0 - v[0].0) * i as f64 / k as f64, v[0].1 + (v[1].1 - v[0].1) * i as f64 / k as f64)).collect())
                    }
                    (Shape::Point(q), None, "newvia") => (rs.vplane(), vec![*q]),
                    _ => continue,
                };
                if pts.iter().any(|&q| rs.w.cell(q).map(|c| rs.fillc[pl * p + c] > 0).unwrap_or(false)) {
                    return true;
                }
            }
        }
        false
    }

    /// Remove dangling leaves (tracks / vias with at most one contact) of the touched nets inside the window.
    fn prune(&mut self, rs: &Raster, tx: &mut Tx) {
        let w = &rs.w;
        let (x0, y0, x1, y1) = (w.x0, w.y0, w.x1(), w.y1());
        for &n in &tx.touched.clone() {
            let k0 = self.st.comps(n).len();
            loop {
                let sl = self.st.net_items(n);
                let mut removed = false;
                // contacts per unit
                let units: BTreeSet<u32> = sl.iter().map(|&s| self.st.unit[s as usize]).filter(|&u| u != NONE).collect();
                for u in units {
                    let un = &self.st.units[u as usize];
                    if !un.alive || !un.rippable {
                        continue;
                    }
                    let inside = un.slots.iter().any(|&s| {
                        let (a, b, c, d) = self.st.items[s as usize].shape.bbox();
                        c >= x0 && a <= x1 && d >= y0 && b <= y1
                    });
                    if !inside {
                        continue;
                    }
                    let mut contacts: BTreeSet<u32> = BTreeSet::new();
                    for &s in &un.slots {
                        let a = &self.st.items[s as usize];
                        if a.kind == IK::Hole {
                            continue;
                        }
                        for &t in &sl {
                            let ut = self.st.unit[t as usize];
                            if (ut == u && ut != NONE) || t == s {
                                continue;
                            }
                            let b = &self.st.items[t as usize];
                            if b.kind == IK::Hole || matches!(b.refd.as_str(), "spoke" | "graphic" | "nettie") {
                                continue;
                            }
                            if a.layer != b.layer && a.layer.is_some() && b.layer.is_some() {
                                continue;
                            }
                            if a.shape.distance(&b.shape) - a.r - b.r <= 1e-6 && conn::touches(a, b) {
                                contacts.insert(if ut == NONE { NONE - 1 - t } else { ut });
                            }
                        }
                    }
                    self.charge(sl.len() as u64 / 8 + 1);
                    if contacts.len() <= 1 {
                        self.st.kill(u);
                        tx.killed.push(u);
                        if self.st.comps(n).len() > k0 {
                            self.st.revive(u);
                            tx.killed.pop();
                        } else {
                            removed = true;
                            self.stats.pruned += 1;
                        }
                    }
                }
                if !removed {
                    break;
                }
            }
        }
    }

    /// One transaction for target `x` (module doc). Returns true when kept.
    fn transaction(&mut self, x: u32, rip: bool, noise: bool, lpen: Option<Vec<f32>>) -> bool {
        self.transaction_ex(x, rip, noise, lpen, Tx::default(), None)
    }

    /// Vias (alive units with a hole) of the whole board.
    fn board_vias(&mut self) -> usize {
        self.charge(self.st.units.len() as u64 / 64 + 1);
        self.st.units.iter().filter(|u| u.alive && u.slots.iter().any(|&s| self.st.items[s as usize].kind == IK::Hole)).count()
    }

    /// Vias of net `n` (pads' holes are not units).
    fn net_vias(&self, n: u32) -> usize {
        self.st.by_net[n as usize].iter().filter(|&&s| self.st.alive[s as usize] && self.st.unit[s as usize] != NONE && self.st.items[s as usize].kind == IK::Hole).count()
    }

    /// reduce-vias transaction for complete net `x` (`Reduce`): rip its unlocked copper, re-route it in one window
    /// with the mode's via cost, keep it only on a via gain. Returns true when kept.
    fn reduce_tx(&mut self, x: u32, r: &Reduce) -> bool {
        if self.oob {
            return false;
        }
        let v0 = self.board_vias();
        let tv0 = self.net_vias(x);
        let mut pre = Tx::default();
        let units: BTreeSet<u32> = self.st.net_items(x).into_iter().map(|s| self.st.unit[s as usize]).filter(|&u| u != NONE && self.st.units[u as usize].rippable).collect();
        for u in units {
            self.st.kill(u);
            pre.killed.push(u);
        }
        let vp = std::mem::replace(&mut self.via_pitches, r.via_pitches);
        let kept = self.transaction_ex(x, true, false, None, pre, Some(RedTx { r, v0, tv0 }));
        self.via_pitches = vp;
        kept
    }

    /// `transaction` with a journal `tx` that may already hold rips (reduce-vias: undone with the transaction) and
    /// the reduce-vias acceptance rule.
    fn transaction_ex(&mut self, x: u32, rip: bool, noise: bool, lpen: Option<Vec<f32>>, mut tx: Tx, red: Option<RedTx>) -> bool {
        if self.oob {
            self.rollback(tx);
            return false;
        }
        let comps = self.st.comps(x);
        if comps.len() <= 1 {
            let nothing = red.is_none();
            self.rollback(tx);
            return nothing;
        }
        let pts: Vec<P> = comps.iter().flatten().filter(|&&s| self.st.items[s as usize].kind == IK::Pad).map(|&s| self.st.items[s as usize].shape.centroid()).collect();
        let sizes = self.sizes(x, &pts);
        let Some(bx) = self.window(x, &comps, sizes.1, red.is_some()) else {
            self.rollback(tx);
            return false;
        };
        // affordable? a raster costs about 4 cell visits per cell and plane (walls, items), the search up to one
        // expansion per state
        let est = ((bx.2 - bx.0) / self.g + 1.0) * ((bx.3 - bx.1) / self.g + 1.0) * (self.routing.len() + 1) as f64;
        if (8.0 * est / CELLS_PER_UNIT as f64) as u64 > self.ctx.budget.remaining() {
            self.stats.skipped += 1;
            self.rollback(tx);
            return false;
        }
        self.tx_id += 1;
        let mut rs = self.raster(bx, x, sizes);
        if self.oob {
            self.rollback(tx);
            return false;
        }
        let pen = if rip { (self.p.pen_mm / self.g) as f32 } else { f32::INFINITY };
        let zv: Vec<f32>;
        let noise_v = if noise {
            let p = rs.w.p();
            let mut r = self.next_rand();
            zv = (0..p)
                .map(|_| {
                    r = crate::zoo::mix_seed(r, 1);
                    (r >> 40) as f32 / (1u64 << 24) as f32 * NOISE
                })
                .collect();
            self.charge(p as u64 / CELLS_PER_UNIT);
            Some(zv.as_slice())
        } else {
            None
        };
        let lp = lpen.unwrap_or_else(|| vec![0.0; rs.nl]);
        self.why = "";
        let mut queue: VecDeque<u32> = VecDeque::from([x]);
        let mut pops = 0;
        let mut ok = true;
        while let Some(n) = queue.pop_front() {
            if pops >= POPS {
                self.why = "pops";
                ok = false;
                break;
            }
            pops += 1;
            let pn = if n == x { pen } else { pen * VICTIM_MULT };
            let lpn = if n == x { lp.clone() } else { vec![0.0; rs.nl] };
            if !self.route_net(&mut rs, n, &mut tx, &mut queue, pn, &lpn, noise_v) {
                if n != x {
                    self.why = match self.why {
                        "no-path" => "victim-no-path",
                        "no-source-anchor" | "no-goal-anchor" => "victim-no-anchor",
                        w => w,
                    };
                }
                ok = false;
                break;
            }
        }
        let w2 = rs.work;
        rs.work = 0;
        self.stats.raster_work += w2;
        self.charge(w2 / CELLS_PER_UNIT);
        if ok && !queue.is_empty() {
            ok = false;
        }
        if ok {
            // connectivity: the target gained, no touched net lost
            for (&n, &k0) in &tx.comps0 {
                let k = self.st.comps(n).len();
                if (n == x && k >= k0) || k > k0 {
                    self.why = "connectivity";
                    ok = false;
                    break;
                }
            }
        }
        let mut red_ev = None;
        if let (true, Some(rd)) = (ok, &red) {
            // reduce-vias: the target complete again and fewer vias on the board (or equal under `equal_cap`)
            let v1 = self.board_vias();
            let tv1 = self.net_vias(x);
            let complete = self.st.comps(x).len() <= 1;
            let equal = rd.r.equal_cap.is_some_and(|cap| v1 == rd.v0 && tv1 < rd.tv0 && tx.touched.iter().all(|&n| self.net_vias(n) <= cap));
            if !complete || !(v1 < rd.v0 || equal) {
                ok = false;
                self.why = if complete { "no-via-gain" } else { "connectivity" };
            }
            red_ev = Some(serde_json::json!({"net": self.st.nets[x as usize], "board_vias": [rd.v0, v1], "net_vias": [rd.tv0, tv1], "equal": equal && v1 == rd.v0}));
        }
        if ok && !self.legal(&rs, &tx) {
            ok = false;
            self.why = "illegal";
            self.stats.illegal += 1;
        }
        self.stats.tx += 1;
        self.ctx.event("fine-escape", "tx", serde_json::json!({"net": self.st.nets[x as usize], "rip": rip, "noise": noise, "kept": ok && !self.oob, "why": if ok { "" } else { self.why }, "pops": pops, "victims": tx.killed.len(), "cells": rs.w.p(), "used": self.ctx.budget.used(), "w": rs.tw, "vd": rs.vd, "vdr": rs.vdr, "c": rs.croute, "g": rs.w.g}));
        if let Some(mut ev) = red_ev {
            ev["kept"] = serde_json::json!(ok && !self.oob);
            ev["why"] = serde_json::json!(if ok { "" } else { self.why });
            self.ctx.event("fine-escape", "reduce", ev);
        }
        if !ok || self.oob {
            self.rollback(tx);
            self.stats.reverted += 1;
            return false;
        }
        if !self.crossed {
            self.crossed = self.crosses_fill(&rs, &tx);
        }
        self.prune(&rs, &mut tx);
        // a done target is frozen (E38)
        if self.st.comps(x).len() <= 1 {
            self.st.frozen[x as usize] = true;
        }
        true
    }
}

/// Exact clearance conflict of new item `n` (net `net`) with existing item `e` (as `Obstacles::copper_conflicts` /
/// `hole_conflicts`).
fn conflict(n: &Item, e: &Item, net: &str, rules: &Rules) -> bool {
    let d = n.shape.distance(&e.shape) - n.r - e.r;
    match (n.kind, e.kind) {
        (IK::Hole, IK::Hole) => d < rules.hole_to_hole - TOL,
        (IK::Hole, _) => e.layer.is_some() && d < rules.hole_clearance.max(e.clr.unwrap_or(0.0)) - TOL,
        (_, IK::Hole) => n.layer.is_some() && d < rules.hole_clearance.max(e.clr.unwrap_or(0.0)) - TOL,
        _ => n.layer == e.layer && d < rules.clr(net, &e.net).max(e.clr.unwrap_or(0.0)) - TOL,
    }
}

impl Stage for FineEscape {
    fn name(&self) -> &str {
        &self.name
    }
    fn kind(&self) -> Kind {
        Kind::Post
    }
    fn run(&self, b: &Board, ctx: &Ctx) -> anyhow::Result<Board> {
        if self.p.reserve > 0.0 {
            let keep = (crate::zoo::cost_units(b) as f64 * self.p.reserve) as u64;
            let rem = ctx.budget.remaining();
            if rem <= keep {
                return Ok(b.clone());
            }
            let inner = FineEscape { name: self.name.clone(), p: FxParams { reserve: 0.0, ..self.p.clone() } };
            return inner.run(b, &ctx.with_budget(ctx.budget.sub(rem - keep)));
        }
        // `[fine_escape]` of the config over the registered parameters (an empty section: these as they are)
        let p = if ctx.cfg.fine_escape == FineEscapeCfg::default() { self.p.clone() } else { self.p.merged(&ctx.cfg.fine_escape)? };
        let m = b.model();
        let sig = derive::signal_nets(m);
        if sig.is_empty() || ctx.budget.exhausted() {
            return Ok(b.clone());
        }
        let rules = ctx.rules(b);
        let obs = ctx.ir::<Obstacles>(b, &ObsParams::default());
        let routing_names = derive::routing_layers(m);
        let routing: Vec<usize> = routing_names.iter().filter_map(|l| obs.layer_index(l)).collect();
        if routing.is_empty() {
            return Ok(b.clone());
        }
        let mut lrev = vec![None; obs.layers.len()];
        for (pl, &l) in routing.iter().enumerate() {
            lrev[l] = Some(pl);
        }
        let st = Store::new(m, &obs, &p);
        ctx.budget.spend(st.items.len() as u64 + 1);
        // targets: open signal nets
        let mut targets: Vec<(f64, u32)> = vec![];
        for n in &sig {
            if p.nets.as_ref().is_some_and(|r| !config::net_match(r, n)) {
                continue;
            }
            let Some(&x) = st.net_ix.get(n) else { continue };
            let comps = st.comps(x);
            if comps.len() < 2 {
                continue;
            }
            targets.push((0.0, x));
        }
        ctx.budget.spend(st.items.len() as u64 / 4 + 1);
        if targets.is_empty() && p.reduce.is_none() {
            return Ok(b.clone());
        }
        // everything but the copper (P1-T1: built from the board, so the Margin `edge_items` and any later model field
        // reach the walls and the exact check)
        let skel_model = Model { footprints: vec![], tracks: vec![], vias: vec![], zones: vec![], copper: vec![], ..m.clone() };
        let mut obs_skel = Obstacles::new(&skel_model, &rules, &|_| false, true);
        obs_skel.slack = 0.0;
        let c0 = rules.clearance(None, None).max(rules.min_clearance);
        let g = (c0 / 4.0).clamp(0.02, 0.05);
        let mut e = Engine {
            ctx,
            rules: &rules,
            obs_skel,
            obs: obs.clone(),
            st,
            sr: Search::new(),
            routing,
            lrev,
            g,
            via_ok: rules.via_type_ok("through"),
            p: p.clone(),
            stats: Stats::default(),
            rng: crate::zoo::mix_seed(ctx.seed, 0xf1e5),
            oob: false,
            tx_id: 0,
            why: "",
            crossed: false,
            via_pitches: VIA_PITCHES,
        };
        // cheapest first: the area of the target's window (no window: last)
        for t in targets.iter_mut() {
            let comps = e.st.comps(t.1);
            let pts: Vec<P> = comps.iter().flatten().filter(|&&s| e.st.items[s as usize].kind == IK::Pad).map(|&s| e.st.items[s as usize].shape.centroid()).collect();
            let sz = e.sizes(t.1, &pts);
            t.0 = match e.window(t.1, &comps, sz.1, false) {
                Some(b) => (b.2 - b.0) * (b.3 - b.1),
                None => f64::INFINITY,
            };
        }
        targets.sort_by(|a, b| a.0.partial_cmp(&b.0).unwrap().then(e.st.nets[a.1 as usize].cmp(&e.st.nets[b.1 as usize])));
        e.stats.targets = targets.len();
        let mut open: Vec<u32> = targets.iter().map(|t| t.1).collect();
        let plan = if p.z3 { z3_plan(&mut e, &open) } else { BTreeMap::new() };
        if p.z3 {
            // the plan's order: corners first in the solver's order, then the rest as before (stable sort)
            let mut keyed: Vec<(usize, u32)> = open.iter().map(|&x| (plan.get(&x).map(|v| v.0).unwrap_or(usize::MAX), x)).collect();
            keyed.sort_by_key(|k| k.0);
            let ord: Vec<u32> = keyed.into_iter().map(|k| k.1).collect();
            open = ord;
        }
        let passes: Vec<(bool, bool)> = {
            // with rip the soft cells only cost: a path without victims is found when one exists, so no separate
            // no-rip pass (it would pay every window twice)
            let mut v = vec![(p.rip, false)];
            if p.rip && p.retry_noise {
                v.push((true, true));
            }
            v
        };
        for (rip, noise) in passes {
            let mut still = vec![];
            for &x in &open {
                if e.oob {
                    still.push(x);
                    continue;
                }
                let lp = plan.get(&x).map(|v| v.1.clone());
                let mut kept = e.transaction(x, rip, noise, lp.clone());
                // a multi-component target that gained: its next gap gets its own window
                let mut more = 0;
                while kept && e.st.comps(x).len() > 1 && more < 4 && !e.oob {
                    kept = e.transaction(x, rip, noise, lp.clone());
                    more += 1;
                }
                if e.st.comps(x).len() > 1 {
                    still.push(x);
                }
            }
            open = still;
            if open.is_empty() || e.oob {
                break;
            }
        }
        if let Some(r) = &p.reduce {
            reduce_pass(&mut e, &sig, r);
        }
        e.stats.out_of_budget = e.oob;
        // output: input copper that died, new copper alive
        let mut rip: Vec<String> = vec![];
        let mut routes: Routes = Routes::new();
        for un in &e.st.units {
            if un.tx == NONE {
                if !un.alive {
                    if let Some(u) = &un.uuid {
                        rip.push(u.clone());
                    }
                }
                continue;
            }
            if !un.alive {
                continue;
            }
            let net = e.st.nets[un.net as usize].clone();
            let r: &mut NetRoute = routes.entry(net).or_default();
            let mut via: Option<(P, f64, f64)> = None;
            for &s in &un.slots {
                let it = &e.st.items[s as usize];
                match (&it.shape, it.refd.as_str(), it.kind) {
                    (Shape::Line(v), "new", _) => r.segs.push(Seg { layer: obs.layers[it.layer.unwrap()].clone(), a: v[0], b: v[1], w: it.r * 2.0 }),
                    (Shape::Point(q), "newvia", IK::Hole) => via = Some((*q, via.map(|v| v.1).unwrap_or(0.0), it.r * 2.0)),
                    (Shape::Point(q), "newvia", _) => via = Some((*q, it.r * 2.0, via.map(|v| v.2).unwrap_or(0.0))),
                    _ => {}
                }
            }
            if let Some((q, d, dr)) = via {
                r.vias.push(NewVia { xy: q, d, drill: dr, layers: None });
            }
        }
        for t in &targets {
            if e.st.comps(t.1).len() <= 1 {
                e.stats.done.push(e.st.nets[t.1 as usize].clone());
            }
        }
        ctx.event(&self.name, "fine-escape", serde_json::to_value(&e.stats).unwrap_or_default());
        routes.retain(|_, r| !r.segs.is_empty() || !r.vias.is_empty());
        if rip.is_empty() && routes.is_empty() {
            return Ok(b.clone());
        }
        rip.sort();
        let ed = Edits { engine: self.name.clone(), rip_mode: "none".into(), rip_uuids: rip, routes, ..Default::default() };
        let out = b.try_apply(&ed).unwrap_or_else(|_| b.clone());
        if e.crossed {
            // new copper in a fill that KiCad refills: no net may lose a connection (the fast scorer refills)
            let (s0, s1) = (crate::zoo::score::fast(b, ctx), crate::zoo::score::fast(&out, ctx));
            let worse: Vec<&String> = s1.per_net.iter().filter(|(n, &k)| k > s0.per_net.get(*n).copied().unwrap_or(0)).map(|x| x.0).collect();
            if !worse.is_empty() || s1.unrouted >= s0.unrouted {
                ctx.event(&self.name, "fallback", serde_json::json!({"worse": worse, "before": s0.unrouted, "after": s1.unrouted}));
                return Ok(b.clone());
            }
        }
        Ok(out)
    }
}

/// The reduce-vias pass (`Reduce`): complete signal nets matching `r.nets` with more than `r.min_vias` vias, most
/// vias first (then by name), one `reduce_tx` each.
fn reduce_pass(e: &mut Engine, sig: &[String], r: &Reduce) {
    let mut ts: Vec<(usize, u32)> = vec![];
    for n in sig {
        if r.nets.as_ref().is_some_and(|rx| !config::net_match(rx, n)) {
            continue;
        }
        let Some(&x) = e.st.net_ix.get(n) else { continue };
        if !e.st.soft_new[x as usize] || e.st.comps(x).len() > 1 {
            continue;
        }
        let k = e.net_vias(x);
        if k > r.min_vias {
            ts.push((k, x));
        }
    }
    e.charge(ts.len() as u64 + 1);
    ts.sort_by(|a, b| b.0.cmp(&a.0).then(e.st.nets[a.1 as usize].cmp(&e.st.nets[b.1 as usize])));
    let (mut kept, v0) = (0, e.board_vias());
    for &(_, x) in &ts {
        if e.oob {
            break;
        }
        if e.reduce_tx(x, r) {
            kept += 1;
        }
    }
    let v1 = e.board_vias();
    e.ctx.event("fine-escape", "reduce-vias", serde_json::json!({"targets": ts.len(), "kept": kept, "board_vias": [v0, v1], "via_pitches": r.via_pitches, "equal_cap": r.equal_cap}));
}

/// Z3 plan: target -> (order key, per-plane extra step cost). Empty without the smt feature.
#[cfg(not(feature = "smt"))]
fn z3_plan(_e: &mut Engine, _open: &[u32]) -> BTreeMap<u32, (usize, Vec<f32>)> {
    BTreeMap::new()
}

#[cfg(feature = "smt")]
fn z3_plan(e: &mut Engine, open: &[u32]) -> BTreeMap<u32, (usize, Vec<f32>)> {
    z3arm::plan(e, open)
}

#[cfg(feature = "smt")]
mod z3arm {
    //! The Z3 corner plan (module doc of `fine_escape`).
    use super::*;
    use z3::ast::Bool;
    use z3::{Optimize, Params, SatResult};

    /// The layer variables of group `k`, one per layer: `x_{k}_{l}`.
    fn layer_vars(k: usize, nl: usize) -> Vec<Bool> {
        let mut v = Vec::with_capacity(nl);
        for l in 0..nl {
            v.push(Bool::new_const(format!("x_{k}_{l}")));
        }
        v
    }

    /// rlimit per corner and per budget unit charged (as z3-window: 4 rlimit per unit)
    pub const RLIMIT: u64 = 2_000_000;
    pub const RLIMIT_PER_UNIT: u64 = 4;
    /// extra step cost on the layers a target was not assigned (in grid steps per step)
    pub const OFF_LAYER: f32 = 1.0;
    /// most targets in one corner model
    pub const MAX_CORNER: usize = 12;

    struct Gap {
        x: u32,
        a: P,
        b: P,
        /// pad layers (routing planes) at both ends
        la: Vec<usize>,
        lb: Vec<usize>,
        bbox: (f64, f64, f64, f64),
    }

    fn rlimit_of(st: &z3::Statistics) -> u64 {
        match st.value("rlimit count") {
            Some(z3::StatisticsValue::UInt(v)) => v as u64,
            Some(z3::StatisticsValue::Double(v)) => v as u64,
            None => 0,
        }
    }

    pub fn plan(e: &mut Engine, open: &[u32]) -> BTreeMap<u32, (usize, Vec<f32>)> {
        let nl = e.routing.len();
        let mut out = BTreeMap::new();
        if nl < 2 {
            return out;
        }
        // the straight gap of every target (closest pair of points between its largest component and the nearest)
        let mut gaps: Vec<Gap> = vec![];
        for &x in open {
            let comps = e.st.comps(x);
            if comps.len() < 2 {
                continue;
            }
            let big = (0..comps.len()).max_by_key(|&i| (comps[i].len(), Reverse(i))).unwrap();
            let mut best: Option<(f64, usize, P, P)> = None;
            for (i, c) in comps.iter().enumerate() {
                if i == big {
                    continue;
                }
                if let Some((p, q)) = e.closest_points(&comps[big], c) {
                    let d = dist(p, q);
                    if best.map(|b| d < b.0).unwrap_or(true) {
                        best = Some((d, i, p, q));
                    }
                }
            }
            let Some((_, i, a, b)) = best else { continue };
            let lay = |c: &[u32]| -> Vec<usize> {
                let mut v: Vec<usize> = c.iter().filter_map(|&s| e.st.items[s as usize].layer.and_then(|l| e.lrev.get(l).copied().flatten())).collect();
                v.sort();
                v.dedup();
                v
            };
            let pad = 1.0;
            gaps.push(Gap { x, a, b, la: lay(&comps[big]), lb: lay(&comps[i]), bbox: (a.0.min(b.0) - pad, a.1.min(b.1) - pad, a.0.max(b.0) + pad, a.1.max(b.1) + pad) });
        }
        // corners: greedy clusters of gaps whose boxes overlap the cluster's box, at most MAX_CORNER gaps and a
        // quarter of a window's cells each (in the heuristic order: cheapest gap first)
        let n = gaps.len();
        let mut used = vec![false; n];
        let mut groups: Vec<Vec<usize>> = vec![];
        let area = |b: (f64, f64, f64, f64)| ((b.2 - b.0) / e.g) * ((b.3 - b.1) / e.g);
        for i in 0..n {
            if used[i] {
                continue;
            }
            used[i] = true;
            let mut g = vec![i];
            let mut bb = gaps[i].bbox;
            loop {
                let mut grew = false;
                for j in 0..n {
                    if used[j] || g.len() >= MAX_CORNER {
                        continue;
                    }
                    let q = gaps[j].bbox;
                    if !(bb.2 >= q.0 && q.2 >= bb.0 && bb.3 >= q.1 && q.3 >= bb.1) {
                        continue;
                    }
                    let nb = (bb.0.min(q.0), bb.1.min(q.1), bb.2.max(q.2), bb.3.max(q.3));
                    if area(nb) > MAX_CELLS as f64 / 4.0 {
                        continue;
                    }
                    bb = nb;
                    used[j] = true;
                    g.push(j);
                    grew = true;
                }
                if !grew {
                    break;
                }
            }
            groups.push(g);
        }
        let mut order_base = 0usize;
        let cap = e.ctx.budget.used() + e.ctx.budget.remaining() / 10;
        for gidx in groups {
            if e.ctx.budget.used() > cap || e.oob {
                break;
            }
            if gidx.len() < 2 {
                continue;
            }
            let gidx: Vec<usize> = gidx.into_iter().take(MAX_CORNER).collect();
            // blocked fraction of each gap per plane from the hard copper of one raster of the corner
            let bx = gidx.iter().fold((f64::INFINITY, f64::INFINITY, f64::NEG_INFINITY, f64::NEG_INFINITY), |b, &i| {
                let q = gaps[i].bbox;
                (b.0.min(q.0), b.1.min(q.1), b.2.max(q.2), b.3.max(q.3))
            });
            if ((bx.2 - bx.0) / e.g) * ((bx.3 - bx.1) / e.g) > MAX_CELLS as f64 {
                continue;
            }
            // blocked fraction of each gap per routing layer: exact probes of a track of the target's width
            // against the input copper, every two grid steps (one budget unit per 8 items a probe meets)
            let mut beta = vec![vec![0i64; nl]; gidx.len()];
            let mut probes = 0u64;
            for (k, &i) in gidx.iter().enumerate() {
                let (a, b) = (gaps[i].a, gaps[i].b);
                let net = e.st.nets[gaps[i].x as usize].clone();
                let (tw, _, _) = e.sizes(gaps[i].x, &[a, b]);
                let len = dist(a, b);
                let steps = ((len / (2.0 * e.g)).ceil() as usize).clamp(1, 4000);
                for l in 0..nl {
                    let lay = e.routing[l];
                    let mut blocked = 0;
                    for st in 0..=steps {
                        let t = st as f64 / steps as f64;
                        let q = (a.0 + (b.0 - a.0) * t, a.1 + (b.1 - a.1) * t);
                        probes += 1;
                        if !e.obs.copper_conflicts(&Shape::Point(q), tw / 2.0, &net, lay, e.rules, None, true).is_empty() {
                            blocked += 1;
                        }
                    }
                    beta[k][l] = (100 * blocked / (steps + 1)) as i64;
                }
                e.charge(probes * 4);
                probes = 0;
                if e.oob {
                    break;
                }
            }
            if e.oob {
                break;
            }
            let vd_c = e.sizes(gaps[gidx[0]].x, &[gaps[gidx[0]].a]);
            let pitch = vd_c.1 + e.rules.clearance(None, None);
            // the model
            let seed = (e.next_rand() % 1_000_000_007) as u32;
            let mut zc = z3::Config::new();
            zc.set_param_value("rlimit", &RLIMIT.to_string());
            let res = z3::with_z3_config(&zc, || -> Option<(Vec<usize>, u64)> {
                let opt = Optimize::new();
                let mut prm = Params::new();
                prm.set_u32("random_seed", seed);
                let _ = opt.set_params(&prm);
                let xs: Vec<Vec<Bool>> = (0..gidx.len()).map(|k| layer_vars(k, nl)).collect();
                for row in &xs {
                    opt.assert(z3::ast::atmost(row.iter(), 1));
                    opt.assert(z3::ast::atleast(row.iter(), 1));
                }
                for (k, &i) in gidx.iter().enumerate() {
                    for l in 0..nl {
                        // blocked percentage, plus a via (worth 25) for each end whose pads are not on the layer
                        let vias = (!gaps[i].la.contains(&l)) as i64 + (!gaps[i].lb.contains(&l)) as i64;
                        let wgt = beta[k][l] + 25 * vias;
                        if wgt > 0 {
                            opt.assert_soft(&xs[k][l].not(), wgt as u64, None);
                        }
                    }
                }
                for (k1, &i) in gidx.iter().enumerate() {
                    for (k2, &j) in gidx.iter().enumerate().skip(k1 + 1) {
                        let cross = crate::geom::segs_cross(gaps[i].a, gaps[i].b, gaps[j].a, gaps[j].b) || crate::geom::segseg(gaps[i].a, gaps[i].b, gaps[j].a, gaps[j].b) < 2.0 * pitch;
                        if !cross {
                            continue;
                        }
                        for l in 0..nl {
                            let both = Bool::and(&[&xs[k1][l], &xs[k2][l]]);
                            opt.assert_soft(&both.not(), 60u64, None);
                        }
                    }
                }
                let r = opt.check(&[]);
                let used = rlimit_of(&opt.get_statistics());
                if r != SatResult::Sat {
                    return None;
                }
                let md = opt.get_model()?;
                let mut lay = vec![];
                for row in &xs {
                    let l = (0..nl).find(|&l| md.eval(&row[l], true).and_then(|v| v.as_bool()).unwrap_or(false)).unwrap_or(0);
                    lay.push(l);
                }
                Some((lay, used))
            });
            e.stats.z3_corners += 1;
            let Some((lay, used)) = res else {
                e.charge(RLIMIT / RLIMIT_PER_UNIT);
                e.stats.z3_rlimit += RLIMIT;
                continue;
            };
            e.stats.z3_rlimit += used;
            e.charge(used / RLIMIT_PER_UNIT + 1);
            // order: most constrained first (fewest planes with a low blocked fraction), then the heuristic order
            let mut ord: Vec<(usize, usize)> = gidx
                .iter()
                .enumerate()
                .map(|(k, &i)| {
                    let free = (0..nl).filter(|&l| beta[k][l] < 30).count();
                    (free, open.iter().position(|&y| y == gaps[i].x).unwrap_or(0))
                })
                .collect::<Vec<_>>()
                .into_iter()
                .enumerate()
                .map(|(k, (f, pos))| (f * 10_000 + pos, k))
                .collect();
            ord.sort();
            for (rank, &(_, k)) in ord.iter().enumerate() {
                let i = gidx[k];
                let mut lp = vec![OFF_LAYER; nl];
                lp[lay[k]] = 0.0;
                out.insert(gaps[i].x, (order_base + rank, lp));
            }
            order_base += ord.len();
        }
        out
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::zoo::{fixtures, score, Budget};

    /// two_nets (2 layers) plus net W (pads at (15, 6) and (15, 14), F.Cu) joined by an unlocked F.Cu track across
    /// SIG1's path; locked FAST_A walls close F.Cu above and below W and the whole of B.Cu at x = 15. SIG1 can only
    /// cross on F.Cu through W's track: rip it, and W re-routes over B.Cu beside the wall.
    fn wall_board() -> Model {
        let mut m = fixtures::two_nets();
        let pad = |num: &str, y: f64| serde_json::json!({"num": num, "net": "W", "x": 15.0, "y": y, "w": 0.8, "h": 0.95, "layers": ["F.Cu"], "type": "smd",
            "poly": [[14.6, y - 0.475], [15.4, y - 0.475], [15.4, y + 0.475], [14.6, y + 0.475]]});
        m.footprints.push(serde_json::from_value(serde_json::json!({"ref": "R3", "x": 15.0, "y": 10.0, "side": "F", "bbox": [14.5, 5.5, 15.5, 14.5], "pads": [pad("1", 6.0), pad("2", 14.0)]})).unwrap());
        m.nets.insert("W".into(), Default::default());
        m.tracks = serde_json::from_value(serde_json::json!([
            {"net": "W", "layer": "F.Cu", "a": [15.0, 6.0], "b": [15.0, 14.0], "w": 0.3, "uuid": "w1"},
            {"net": "FAST_A", "layer": "F.Cu", "a": [15.0, 0.8], "b": [15.0, 5.0], "w": 0.3, "uuid": "f1", "locked": true},
            {"net": "FAST_A", "layer": "F.Cu", "a": [15.0, 15.0], "b": [15.0, 29.2], "w": 0.3, "uuid": "f2", "locked": true},
            {"net": "FAST_A", "layer": "B.Cu", "a": [15.0, 0.8], "b": [15.0, 29.2], "w": 0.3, "uuid": "f3", "locked": true}
        ])).unwrap();
        m
    }

    #[test]
    fn routes_a_simple_connection_legally() {
        let b = Board::new(fixtures::two_nets());
        let ctx = Ctx::new(crate::config::Config::default(), 3, Budget::new(20_000_000, None));
        let out = FineEscape::default().run(&b, &ctx).unwrap();
        let c = Ctx::plain(0);
        assert!(score::fast(&out, &c).unrouted < score::fast(&b, &c).unrouted);
        let (_, ev) = crate::zoo::guard::legality(&b, &out, &c.rules(&out));
        assert!(ev.is_empty(), "{ev:?}");
    }

    #[test]
    fn rips_a_blocking_track_and_reroutes_it() {
        let b = Board::new(wall_board());
        let c = Ctx::plain(0);
        let s0 = score::fast(&b, &c);
        assert_eq!(s0.per_net.get("SIG1"), Some(&1));
        assert!(!s0.per_net.contains_key("W"));
        let ctx = Ctx::new(crate::config::Config::default(), 3, Budget::new(50_000_000, None));
        let out = FineEscape::default().run(&b, &ctx).unwrap();
        let s1 = score::fast(&out, &c);
        assert!(!s1.per_net.contains_key("SIG1"), "SIG1 routes through W's old track: {:?}", s1.per_net);
        assert!(!s1.per_net.contains_key("W"), "W re-routed: {:?}", s1.per_net);
        assert!(!out.model().tracks.iter().any(|t| t.uuid.as_deref() == Some("w1")), "W's track was ripped");
        let (_, ev) = crate::zoo::guard::legality(&b, &out, &c.rules(&out));
        assert!(ev.is_empty(), "{ev:?}");
        // without rip SIG1 cannot cross: the input comes back
        let ctx2 = Ctx::new(crate::config::Config::default(), 3, Budget::new(50_000_000, None));
        let nr = FineEscape { name: "t".into(), p: FxParams { rip: false, retry_noise: false, ..FxParams::default() } }.run(&b, &ctx2).unwrap();
        assert_eq!(nr.hex(), b.hex());
    }

    #[test]
    fn a_victim_that_cannot_reroute_restores_the_board() {
        // as wall_board, but B.Cu is closed for W too (a locked wall on B.Cu all around x = 14 .. 16)
        let mut m = wall_board();
        for x in [14.0, 16.0] {
            m.tracks.push(serde_json::from_value(serde_json::json!({"net": "FAST_A", "layer": "B.Cu", "a": [x, 0.8], "b": [x, 29.2], "w": 0.3, "uuid": format!("g{x}"), "locked": true})).unwrap());
        }
        m.tracks.retain(|t| t.uuid.as_deref() != Some("f3"));
        // B.Cu between 14 and 16 is free, but W's vias would land there and SIG1 then too: make SIG1's pads only
        // reachable on F.Cu by walling B.Cu around both resistors
        for (x0, x1) in [(8.0, 12.0), (18.0, 22.0)] {
            m.tracks.push(serde_json::from_value(serde_json::json!({"net": "FAST_A", "layer": "B.Cu", "a": [x0, 10.0], "b": [x1, 10.0], "w": 2.0, "uuid": format!("h{x0}"), "locked": true})).unwrap());
        }
        let b = Board::new(m);
        let ctx = Ctx::new(crate::config::Config::default(), 3, Budget::new(50_000_000, None));
        let out = FineEscape::default().run(&b, &ctx).unwrap();
        let c = Ctx::plain(0);
        let (s0, s1) = (score::fast(&b, &c), score::fast(&out, &c));
        assert!(s1.unrouted <= s0.unrouted);
        assert!(!s1.per_net.contains_key("W"), "never worse");
        let (_, ev) = crate::zoo::guard::legality(&b, &out, &c.rules(&out));
        assert!(ev.is_empty(), "{ev:?}");
    }

    #[test]
    fn deterministic_and_within_budget() {
        let b = Board::new(fixtures::crossing());
        let run = || {
            let ctx = Ctx::new(crate::config::Config::default(), 9, Budget::new(3_000_000, None));
            let o = FineEscape::default().run(&b, &ctx).unwrap();
            (o.hex(), ctx.budget.used())
        };
        let (h1, u1) = run();
        let (h2, u2) = run();
        assert_eq!(h1, h2);
        assert_eq!(u1, u2);
        assert!(u1 as f64 <= 3_000_000.0 * 1.05, "{u1}");
    }

    #[test]
    fn fills_of_other_nets_are_walls() {
        // SIG1 between R1.2 and R2.1 on one layer, a GND fill strip across the straight path from y 0 to 30
        let mut m = fixtures::two_nets();
        m.layers.truncate(1);
        m.zones = serde_json::from_value(serde_json::json!([{"net": "GND", "layers": ["F.Cu"], "name": "g",
            "outline": [{"outer": [[14.0, 0.5], [16.0, 0.5], [16.0, 29.5], [14.0, 29.5]]}],
            "fills": {"F.Cu": [{"outer": [[14.0, 0.5], [16.0, 0.5], [16.0, 29.5], [14.0, 29.5]], "holes": []}]}}]))
        .unwrap();
        let b = Board::new(m);
        let ctx = Ctx::new(crate::config::Config::default(), 1, Budget::new(20_000_000, None));
        let out = FineEscape::default().run(&b, &ctx).unwrap();
        // the only way across is through the fill: nothing routes
        assert_eq!(out.hex(), b.hex());
    }

    #[test]
    fn empty_and_complete_boards_are_unchanged() {
        for m in [fixtures::empty_netlist(), fixtures::routed()] {
            let b = Board::new(m);
            let ctx = Ctx::new(crate::config::Config::default(), 1, Budget::new(1_000_000, None));
            assert_eq!(FineEscape::default().run(&b, &ctx).unwrap().hex(), b.hex());
        }
    }

    /// P1-T1: Margin graphics (`edge_items`) are board edges for fine-escape too. SIG1 of `syn_model` runs straight
    /// from (10.825, 10) to (19.175, 10); a Margin stroke at x = 15 crosses that path.
    #[test]
    fn fine_escape_respects_margin() {
        let c = Ctx::plain(0);
        let run = |m: Model| {
            let b = Board::new(m);
            let ctx = Ctx::new(crate::config::Config::default(), 3, Budget::new(20_000_000, None));
            let out = FineEscape::default().run(&b, &ctx).unwrap();
            let (_, ev) = crate::zoo::guard::legality(&b, &out, &c.rules(&out));
            (b, out, ev)
        };
        // without Margin graphics: the straight path routes
        let (b, out, ev) = run(crate::obstacles::tests::syn_model());
        assert!(ev.is_empty(), "{ev:?}");
        assert!(score::fast(&out, &c).unrouted < score::fast(&b, &c).unrouted);
        // a stroke over the whole height (y 2 .. 28): no legal path inside the window, nothing (illegal) is added
        let (b, out, ev) = run(crate::obstacles::tests::syn_margin());
        assert!(ev.is_empty(), "{ev:?}");
        assert_eq!(out.hex(), b.hex());
        // a stroke from y 8.5 down: the path goes around its end, legally (zoo-final crossed it)
        let mut m = crate::obstacles::tests::syn_model();
        m.edge_items = vec![crate::model::PolyH { outer: vec![(14.9, 8.5), (15.1, 8.5), (15.1, 28.0), (14.9, 28.0)], holes: vec![] }];
        let (b, out, ev) = run(m);
        assert!(ev.is_empty(), "{ev:?}");
        assert!(score::fast(&out, &c).unrouted < score::fast(&b, &c).unrouted, "routes around the stroke");
        // exact: every new track keeps copper_edge from the Margin shape
        let mo = out.model();
        let r = c.rules(&out);
        let full = Obstacles::new(mo, &r, &|_| false, true);
        for t in &mo.tracks {
            assert!(full.edge_ok(&crate::obstacles::track_shape(t), t.w / 2.0), "{t:?}");
        }
    }

    fn run_p(b: &Board, p: FxParams, cfg: crate::config::Config) -> Board {
        let ctx = Ctx::new(cfg, 3, Budget::new(50_000_000, None));
        FineEscape { name: "t".into(), p }.run(b, &ctx).unwrap()
    }

    fn new_copper(b: &Board, out: &Board) -> (Vec<crate::model::Track>, Vec<crate::model::Via>) {
        let (mi, mo) = (b.model(), out.model());
        let t = mo.tracks.iter().filter(|t| !mi.tracks.iter().any(|u| u.a == t.a && u.b == t.b && u.layer == t.layer)).cloned().collect();
        let v = mo.vias.iter().filter(|v| !mi.vias.iter().any(|u| u.x == v.x && u.y == v.y)).cloned().collect();
        (t, v)
    }

    /// E86: two_nets on four layers with a +2V5 pour on F.Cu (strip x 14 .. 16, full height) and In2.Cu (x 12 .. 18,
    /// a plane layer): a multi-layer zone net, so today SIG1 crosses the F.Cu strip at a cost (KiCad refills) and its
    /// vias may hole the In2 pour. With `protect` the pour is a keep-out for tracks and vias alike: SIG1 vias down
    /// outside x 11.5 .. 18.5 and crosses on B.Cu.
    #[test]
    fn protected_pour_blocks_tracks_and_vias() {
        let mut m = fixtures::two_nets();
        let ls = ["F.Cu", "In1.Cu", "In2.Cu", "B.Cu"];
        m.layers = ls.iter().enumerate().map(|(i, n)| serde_json::from_value(serde_json::json!({"id": i, "name": n})).unwrap()).collect();
        m.nets.insert("/PWR/+2V5".into(), Default::default());
        let sq = |x0: f64, x1: f64| serde_json::json!([{"outer": [[x0, 0.5], [x1, 0.5], [x1, 29.5], [x0, 29.5]], "holes": []}]);
        m.zones = serde_json::from_value(serde_json::json!([
            {"net": "/PWR/+2V5", "layers": ["F.Cu"], "name": "a", "outline": sq(14.0, 16.0), "fills": {"F.Cu": sq(14.0, 16.0)}},
            {"net": "/PWR/+2V5", "layers": ["In2.Cu"], "name": "b", "outline": sq(12.0, 18.0), "fills": {"In2.Cu": sq(12.0, 18.0)}},
            {"net": "GND", "layers": ["In1.Cu"], "name": "g", "outline": sq(0.5, 29.5), "fills": {"In1.Cu": sq(0.5, 29.5)}}
        ]))
        .unwrap();
        let b = Board::new(m);
        let c = Ctx::plain(0);
        let s0 = score::fast(&b, &c).unrouted;
        // without: SIG1 routes through the pour area (a track across the F.Cu strip or a via inside x 12 .. 18)
        let base = run_p(&b, FxParams::default(), Default::default());
        let (t, v) = new_copper(&b, &base);
        let inside = |x: f64| (12.0..=18.0).contains(&x);
        let across = |t: &crate::model::Track| t.layer == "F.Cu" && t.a.0.min(t.b.0) < 16.0 && t.a.0.max(t.b.0) > 14.0;
        assert!(score::fast(&base, &c).unrouted < s0);
        assert!(t.iter().any(across) || v.iter().any(|v| inside(v.x)), "today's route crosses the pour: {t:?} {v:?}");
        // a protect regex that matches no zone net: today's output
        let none = FxParams { protect: Some(crate::config::rx("NOPE").unwrap()), ..FxParams::default() };
        assert_eq!(run_p(&b, none, Default::default()).hex(), base.hex());
        // protected (short name, from the config section): routed around, no via within clearance of the pours, no
        // F.Cu track across the strip
        let mut cfg = crate::config::Config::default();
        cfg.fine_escape.protect_nets = Some(r"\+2V5".into());
        let out = run_p(&b, FxParams::default(), cfg);
        let (t, v) = new_copper(&b, &out);
        assert!(score::fast(&out, &c).unrouted < s0, "SIG1 still routes");
        assert!(!t.iter().any(across), "{t:?}");
        assert!(!v.is_empty() && v.iter().all(|v| v.x < 12.0 - 0.2 - v.d / 2.0 + 1e-6 || v.x > 18.0 + 0.2 + v.d / 2.0 - 1e-6), "{v:?}");
        let (_, ev) = crate::zoo::guard::legality(&b, &out, &c.rules(&out));
        assert!(ev.is_empty(), "{ev:?}");
        // vias allowed (zone_prot.py `novia`): tracks still keep off the strip
        let tracks_only = FxParams { protect: Some(crate::config::rx(r"\+2V5").unwrap()), protect_vias: false, ..FxParams::default() };
        let (t, _) = new_copper(&b, &run_p(&b, tracks_only, Default::default()));
        assert!(!t.iter().any(across), "{t:?}");
        // auto mode: the outer-layer pours but the ground's (GND has the largest outline here), tracks only
        let auto = FxParams { protect_auto: true, ..FxParams::default() };
        let (t, _) = new_copper(&b, &run_p(&b, auto, Default::default()));
        assert!(!t.iter().any(across), "{t:?}");
    }

    /// E48 / E68: net regexes are anchored and match the full or the short (last path element) name. rex's soft_re
    /// `^(?!DRAM_|...)` never saw `/CPU-DDR3, DDR3 MEM/DRAM_A4` (DDR nets ripped, E68) and `^\+` let `/P/+SATA_VP` move
    /// (E48).
    #[test]
    fn short_name_filters() {
        use crate::config::{net_match, rx};
        let ddr = "/CPU-DDR3, DDR3 MEM/DRAM_A4";
        let sata = "/P/+SATA_VP";
        let hard = rx(r"DRAM_.*|\+.*").unwrap();
        assert!(net_match(&hard, ddr) && net_match(&hard, sata));
        assert!(!net_match(&hard, "/UART4_CTS_B") && !net_match(&hard, "/X/DRAM_A4_TP/Y"));
        // anchored: a full-name-only match misses both (the E48 / E68 failure), a prefix does not match inside a name
        assert!(!hard.is_match(ddr) && !hard.is_match(sata));
        assert!(!net_match(&rx("DRAM").unwrap(), ddr));
        let p = FxParams { hard: Some(hard.clone()), ..FxParams::default() };
        assert!(!p.rippable(ddr) && !p.rippable(sata) && p.rippable("/UART4_TXD"));
        let p = FxParams { soft: Some(rx("UART4_.*").unwrap()), ..FxParams::default() };
        assert!(p.rippable("/S/UART4_TXD") && !p.rippable("/S/UART1_TXD"));
        // config: patterns compile through `rx` (merge), unknown auto mode is an error
        let mut c = crate::config::FineEscapeCfg { hard_nets: Some(r"DRAM_.*|\+.*".into()), nets: Some("UART4_.*".into()), ..Default::default() };
        let m = FxParams::default().merged(&c).unwrap();
        assert!(!m.rippable(ddr) && m.nets.as_ref().is_some_and(|r| net_match(r, "/S/UART4_RXD") && !net_match(r, "/S/UART1_RXD")));
        c.protect_auto = Some("everything".into());
        assert!(FxParams::default().merged(&c).is_err());
        let toml_cfg: crate::config::Config = toml::from_str("[fine_escape]\nhard_nets = 'DRAM_.*'\n[fine_escape.reduce_vias]\nequal_cap = 4\n").unwrap();
        let m = FxParams::default().merged(&toml_cfg.fine_escape).unwrap();
        assert_eq!(m.reduce.as_ref().map(|r| (r.equal_cap, r.min_vias, r.via_pitches)), Some((Some(4), 2, REDUCE_VIA_PITCHES)));

        // on a board: wall_board's W (as `/S/W`) must be ripped for SIG1 to cross. hard `W` (short name): nothing
        // routes; soft `SIG.*` (W not soft): same; nets `W` (SIG1 not a target): nothing either
        let m = serde_json::from_str::<Model>(&serde_json::to_string(&wall_board()).unwrap().replace("\"W\"", "\"/S/W\"")).unwrap();
        let b = Board::new(m);
        assert_ne!(run_p(&b, FxParams::default(), Default::default()).hex(), b.hex(), "W is ripped by default");
        for (k, v) in [("hard", "W"), ("soft", "SIG.*"), ("nets", "W")] {
            let mut cfg = crate::config::Config::default();
            let f = &mut cfg.fine_escape;
            match k {
                "hard" => f.hard_nets = Some(v.into()),
                "soft" => f.soft_nets = Some(v.into()),
                _ => f.nets = Some(v.into()),
            }
            assert_eq!(run_p(&b, FxParams::default(), cfg).hex(), b.hex(), "{k} = {v}");
        }
        // nets `SIG1` (full or short): the default result
        let mut cfg = crate::config::Config::default();
        cfg.fine_escape.nets = Some("SIG1".into());
        assert_eq!(run_p(&b, FxParams::default(), cfg).hex(), run_p(&b, FxParams::default(), Default::default()).hex());
    }

    /// two_nets with SIG1 routed: pad R1.2 (10.825, 10) -> `pts` -> pad R2.1 (19.175, 10), alternating F.Cu / B.Cu
    /// with a via at every inner point
    fn routed_sig1(pts: &[(f64, f64)]) -> Model {
        let mut m = fixtures::two_nets();
        let mut all = vec![(10.825, 10.0)];
        all.extend_from_slice(pts);
        all.push((19.175, 10.0));
        let mut tr = vec![];
        for i in 0..all.len() - 1 {
            let l = if i % 2 == 0 { "F.Cu" } else { "B.Cu" };
            tr.push(serde_json::json!({"net": "SIG1", "layer": l, "a": [all[i].0, all[i].1], "b": [all[i + 1].0, all[i + 1].1], "w": 0.2, "uuid": format!("s{i}")}));
        }
        let vias: Vec<_> = pts.iter().enumerate().map(|(i, p)| serde_json::json!({"net": "SIG1", "x": p.0, "y": p.1, "d": 0.6, "drill": 0.3, "uuid": format!("v{i}")})).collect();
        m.tracks = serde_json::from_value(serde_json::Value::Array(tr)).unwrap();
        m.vias = serde_json::from_value(serde_json::Value::Array(vias)).unwrap();
        m
    }

    /// E42 / E67: reduce-vias keeps a re-route only when the board's via count drops.
    #[test]
    fn reduce_vias_accepts_only_gains() {
        let c = Ctx::plain(0);
        let red = |min_vias: usize, equal_cap: Option<usize>| FxParams { reduce: Some(Reduce { min_vias, equal_cap, ..Reduce::default() }), ..FxParams::default() };
        let vias = |b: &Board| b.model().vias.len();
        // a 4-via detour where a via-less route exists: re-routed, board vias 4 -> 0, still complete and legal
        let b = Board::new(routed_sig1(&[(12.0, 13.0), (13.5, 13.0), (16.5, 13.0), (18.0, 13.0)]));
        assert_eq!(score::fast(&b, &c).unrouted, 0);
        assert_eq!(run_p(&b, FxParams::default(), Default::default()).hex(), b.hex(), "complete board: the default stage does nothing");
        let out = run_p(&b, red(2, None), Default::default());
        assert!(vias(&out) < vias(&b), "{} -> {}", vias(&b), vias(&out));
        assert_eq!(score::fast(&out, &c).unrouted, 0);
        let (_, ev) = crate::zoo::guard::legality(&b, &out, &c.rules(&out));
        assert!(ev.is_empty(), "{ev:?}");
        // not above min_vias: untouched
        assert_eq!(run_p(&b, red(4, None), Default::default()).hex(), b.hex());
        // the net filter
        let f = FxParams { reduce: Some(Reduce { nets: Some(crate::config::rx("FAST_.*").unwrap()), ..Reduce::default() }), ..FxParams::default() };
        assert_eq!(run_p(&b, f, Default::default()).hex(), b.hex());
        // no better route: a locked F.Cu wall at x = 15 over the whole height forces SIG1 to B.Cu (two vias at
        // least): the input comes back unchanged, with or without equal_cap (the target never loses a via)
        let mut m = routed_sig1(&[(13.0, 12.0), (17.0, 12.0)]);
        m.tracks.push(serde_json::from_value(serde_json::json!({"net": "FAST_A", "layer": "F.Cu", "a": [15.0, 0.8], "b": [15.0, 29.2], "w": 0.3, "uuid": "f1", "locked": true})).unwrap());
        let b = Board::new(m);
        assert_eq!(score::fast(&b, &c).unrouted, 0);
        assert_eq!(run_p(&b, red(1, None), Default::default()).hex(), b.hex());
        assert_eq!(run_p(&b, red(1, Some(8)), Default::default()).hex(), b.hex());
    }

    #[test]
    fn capsule_and_polygon_runs() {
        let w = Win { x0: 0.0, y0: 0.0, g: 0.1, nx: 101, ny: 101 };
        let mut out = vec![];
        let mut work = 0;
        capsule_runs(&w, (5.0, 5.0), (5.0, 5.0), 1.0, 0, &mut out, &mut work);
        let cells: u32 = out.iter().map(|r| r.x1 - r.x0).sum();
        // ~ pi r^2 / g^2 = 314
        assert!((300..330).contains(&cells), "{cells}");
        out.clear();
        // cell centres 1.1 .. 2.9 inside a 1.05 .. 2.95 square: 19 x 19; a hole of 1.45 .. 1.95 removes 5 x 5
        poly_runs(&w, &[(1.05, 1.05), (2.95, 1.05), (2.95, 2.95), (1.05, 2.95)], &[vec![(1.45, 1.45), (1.95, 1.45), (1.95, 1.95), (1.45, 1.95)]], 0.0, 0, &mut out, &mut work);
        let cells: u32 = out.iter().map(|r| r.x1 - r.x0).sum();
        assert_eq!(cells, 19 * 19 - 5 * 5);
    }
}
