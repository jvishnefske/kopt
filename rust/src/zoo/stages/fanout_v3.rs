//! Plane fan-out v3 (`fanout-v3`, `fanout-v3-rip`): the metered, deterministic, config-free successor of
//! `fanout-v2*` (`place.rs`). Joins every open pad group of a plane net (`derive::NetKind::Plane`) to the net's
//! main fill by a through via, with the via sizes of the board's own rules.
//!
//! 1. **Via sizes** ([`via_sizes`]): the net-class via raised to the board minimums (`min_via_d`, `min_drill`,
//!    `min_annular`, and the `via_diameter` / `hole_size` / `annular_width` minimums of the custom rules), then the
//!    smallest legal via; nothing below them (KiCad `via_diameter`, `drill_out_of_range`, `annular_width`).
//! 2. **Sites.** Per open pad: a via in the pad (SMD pads, any pad), and lattice points around it (one global
//!    lattice, step a third of the smallest via pitch, so neighbouring pads of one net generate the same points and
//!    may share a via) up to a stub length cap in units of the pad's pitch (the distance to the nearest other pad
//!    of its footprint). A site must land in the net's main fill as it will be after the refill (`ir::fill_safe`:
//!    inside the stored fill, a margin from its edge, clear of every foreign item and of this stage's own new
//!    copper, not enclosed by knock-outs) and pass the exact via / stub checks. Cost: stub length in pad pitches;
//!    a via in the pad costs nothing inside a dense package (`ir::escape::detect`: arrays and rings), elsewhere more
//!    than any adjacent site (used only when no adjacent site is legal or free). A two-pad passive next to a dense
//!    package with a pad on a plane net (a decoupling capacitor, recognised by geometry, not by name) gets a short
//!    cap, a higher length weight and a penalty for sites towards its other pad.
//! 3. **Joint assignment**: min-cost max-flow (`ir::flow`) of open groups to sites (a lattice site may serve up to
//!    four pads of its net), committed in cost order with exact checks against the copper committed so far (also
//!    hole-to-hole within one net, and the landing rings of other nets' new vias); losers re-matched, a few rounds.
//! 4. **Maze stubs** for groups without a straight site: a bounded Lee search on the `Grid` IR on the pad layer,
//!    path length capped (1.5 x the straight cap), to the nearest cell where a via lands.
//! 5. **Tracks** for what is still open: a Lee search over the routing layers to the nearest copper of the net's
//!    main group, a fill cell that is safe after the refill, or a safe via landing (what `zone-connect`'s track phase
//!    does, with refill-safe targets).
//! 6. `fanout-v3-rip` only: a site blocked by the tracks / vias of exactly one small signal net (<= 4 pads) is
//!    taken by ripping that net, placing the via and re-routing the net (`zoo::rip::transaction`, kept only when the
//!    unrouted count drops).
//!
//! Everything is charged to the budget (lattice points, exact checks, landing tests and probe samples, flow scans,
//! search nodes); no wall clock, no hash-order iteration. Registered pipelines: `pathfinder-v1-wfv3` /
//! `pathfinder-v1-wfv3r` = the standard wrapper (`arena::STD_WRAP`) around `pathfinder-v1` with this stage in place
//! of `zone-connect-vias`.

use std::cmp::Reverse;
use std::collections::{BTreeMap, BTreeSet, BinaryHeap};

use crate::geom::{dist, Shape, P};
use crate::model::Model;
use crate::obstacles::{check_new_copper, Item, Kind as IK, NetRoute, NewVia, Obstacles, Routes, Seg};
use crate::route::conn;
use crate::route::general::{self, Edits};
use crate::route::grid::Grid;
use crate::rules::Rules;
use crate::zoo::algos::greedy_lee::{realise, Maze, NONE};
use crate::zoo::derive::{self, NetKind};
use crate::zoo::ir::escape;
use crate::zoo::ir::fill_safe::{FillSafe, FillSafeParams};
use crate::zoo::ir::flow::Network;
use crate::zoo::ir::grid::GridParams;
use crate::zoo::ir::obstacles::ObsParams;
use crate::zoo::registry::Registry;
use crate::zoo::{score, Board, Ctx, Kind, Stage};

/// via in a pad outside a dense package: more than any adjacent site (in pad pitches)
const VIP_PEN: f64 = 8.0;
/// legal sites kept per pad before the matching (more are evaluated when they are used up)
const SITES_PER_PAD: usize = 4;
/// pads one lattice via may serve
const SHARE: i64 = 4;
/// matching / commit rounds
const ROUNDS: usize = 6;
/// rip transactions per run
const RIP_MAX: usize = 12;
/// signal nets with at most this many pads may be ripped
const RIP_MAX_PADS: usize = 4;
/// work units charged per exact check (via or track against the obstacle model)
const CHECK_UNITS: u64 = 4;

pub struct FanoutV3 {
    pub name: String,
    pub rip: bool,
    pub tracks: bool,
}

impl FanoutV3 {
    pub fn plain() -> FanoutV3 {
        FanoutV3 { name: "fanout-v3".into(), rip: false, tracks: true }
    }
    pub fn rip() -> FanoutV3 {
        FanoutV3 { name: "fanout-v3-rip".into(), rip: true, tracks: true }
    }
}

/// The standard wrapper around a registered router with `fanout-v3*` in place of `zone-connect-vias` (built from
/// the registry when it first runs: the registry is not complete while files register).
pub struct Wrapped {
    pub name: String,
    pub router: String,
    pub fanout: String,
}

pub fn register(r: &mut Registry) {
    r.stage(FanoutV3::plain(), "plane fan-out v3: metered min-cost via sites in the board's via rules, refill-safe landings, maze stubs, tracks");
    r.stage(FanoutV3::rip(), "fanout-v3 + rip one small blocking signal net per site and re-route it (rip transaction)");
    #[cfg(feature = "zoo-research")]
    r.algo(Wrapped { name: "pathfinder-v1-wfv3".into(), router: "pathfinder-v1".into(), fanout: "fanout-v3".into() }, "standard wrapper with fanout-v3 in place of zone-connect-vias, router pathfinder-v1");
    #[cfg(feature = "zoo-research")]
    r.algo(Wrapped { name: "pathfinder-v1-wfv3r".into(), router: "pathfinder-v1".into(), fanout: "fanout-v3-rip".into() }, "standard wrapper with fanout-v3-rip in place of zone-connect-vias, router pathfinder-v1");
}

impl Stage for Wrapped {
    fn name(&self) -> &str {
        &self.name
    }
    fn kind(&self) -> Kind {
        Kind::Route
    }
    fn run(&self, b: &Board, ctx: &Ctx) -> anyhow::Result<Board> {
        let reg = crate::zoo::registry::registry();
        let e = reg.get(&self.router).ok_or_else(|| anyhow::anyhow!("{}: no router {}", self.name, self.router))?;
        let tpl = crate::zoo::arena::STD_WRAP.replace("?zone-connect-vias", &format!("?{}", self.fanout));
        let w = crate::zoo::arena::wrap_entries(&[e], &tpl)?;
        let p = w.into_iter().next().ok_or_else(|| anyhow::anyhow!("{}: wrap failed", self.name))?;
        p.stage.run(b, ctx)
    }
}

impl Stage for FanoutV3 {
    fn name(&self) -> &str {
        &self.name
    }
    fn kind(&self) -> Kind {
        Kind::Pre
    }
    fn run(&self, b: &Board, ctx: &Ctx) -> anyhow::Result<Board> {
        let m = b.model();
        if m.zone_nets().is_empty() {
            return Ok(b.clone());
        }
        let nets = open_plane_nets(b, ctx);
        if nets.is_empty() {
            return Ok(b.clone());
        }
        // phase 1 (sites, assignment) on the input; the grid phases on its result, so that the new vias and the
        // groups they joined are copper of the main group there
        let (b1, rings) = match Fan::new(b, ctx, &nets, &self.name) {
            Some(mut f) => {
                f.assign();
                let r = f.added.rings.clone();
                (f.finish("phase1"), r)
            }
            None => (b.clone(), vec![]),
        };
        let nets1 = if ctx.budget.exhausted() { vec![] } else { open_plane_nets(&b1, ctx) };
        let mut cur = match (nets1.is_empty(), Fan::new(&b1, ctx, &nets1, &self.name)) {
            (false, Some(mut f)) => {
                for (xy, r, n, l) in rings {
                    f.added.push_ring(xy, r, &n, l);
                }
                f.grid_phases(self.tracks);
                f.finish("grid")
            }
            _ => b1,
        };
        // split planes (P1c-2): groups still open after the main landings may land on the fill of another
        // pad-bearing group of their net. Gated on the input's FillSafe (built above, already charged): boards
        // without a split plane spend nothing here and keep their outputs.
        let split = ctx.ir::<FillSafe>(b, &FillSafeParams::default());
        if nets.iter().any(|n| !split.other_groups(n).is_empty()) && !ctx.budget.exhausted() {
            cur = crate::zoo::stages::zone_connect::split_plane_vias(&cur, ctx, &self.name);
        }
        if self.rip && !ctx.budget.exhausted() {
            cur = rip_phase(&cur, ctx, &self.name)?;
        }
        Ok(cur)
    }
}

/// The open zone nets of `b` that have fill (`NetKind::Plane`).
fn open_plane_nets(b: &Board, ctx: &Ctx) -> Vec<String> {
    let m = b.model();
    let open = score::fast(b, ctx);
    let kinds = derive::net_kinds(m);
    derive::zone_nets_scored(m).into_iter().filter(|n| open.per_net.contains_key(n) && kinds.get(n) == Some(&NetKind::Plane)).collect()
}

// ------------------------------------------------------------------------------------------- rules

/// Legal through-via sizes (diameter, drill) for `net`, preferred first: the net-class via raised to the board
/// minimums, then the smallest legal via. Empty when through vias are not allowed.
pub fn via_sizes(m: &Model, rules: &Rules, net: &str) -> Vec<(f64, f64)> {
    if !rules.via_type_ok("through") {
        return vec![];
    }
    let s = |k: &str| rules.setup.get(k).copied().unwrap_or(0.0);
    let (mut dmin, mut hmin, mut amin) = (s("min_via_d"), s("min_drill"), s("min_annular"));
    let (mut dmax, mut hmax) = (f64::INFINITY, f64::INFINITY);
    for r in &m.dru {
        for c in &r.constraints {
            let (lo, hi) = (c.min.unwrap_or(0.0), c.max.unwrap_or(f64::INFINITY));
            match c.kind.as_str() {
                "via_diameter" => {
                    dmin = dmin.max(lo);
                    dmax = dmax.min(hi);
                }
                "hole_size" => {
                    hmin = hmin.max(lo);
                    hmax = hmax.min(hi);
                }
                "annular_width" => amin = amin.max(lo),
                _ => {}
            }
        }
    }
    let (cd, cdr) = rules.via(net);
    let cdr = cdr.max(hmin);
    let cd = cd.max(cdr + 2.0 * amin).max(dmin);
    let mut v = vec![(cd, cdr)];
    if hmin > 0.0 {
        v.push((dmin.max(hmin + 2.0 * amin), hmin));
    }
    // a conditional maximum below the minimums is not a global rule: ignore it then
    let fits = |x: &(f64, f64)| (dmax < dmin || x.0 <= dmax + 1e-9) && (hmax < hmin || x.1 <= hmax + 1e-9);
    v.retain(|x| x.0 > 0.0 && x.1 > 0.0 && x.0 > x.1 && fits(x));
    v.dedup_by(|a, b| (a.0 - b.0).abs() < 1e-9 && (a.1 - b.1).abs() < 1e-9);
    v
}

/// Stub widths for `net`, preferred first: the class width, then the board minimum.
fn widths(rules: &Rules, net: &str) -> Vec<f64> {
    let w = rules.width(net);
    let wmin = rules.setup.get("min_track").copied().unwrap_or(0.0);
    let mut v = vec![w];
    if wmin > 0.0 && wmin < w - 1e-9 {
        v.push(wmin);
    }
    v
}

// ------------------------------------------------------------------------------------------- new copper

/// New copper of this stage, bucketed for the exact checks of the next candidates.
struct Added {
    items: Vec<Item>,
    cell: f64,
    buckets: BTreeMap<(i64, i64), Vec<usize>>,
    /// landing rings of the new vias: (centre, ring radius, net, fill layer)
    rings: Vec<(P, f64, String, usize)>,
    ring_buckets: BTreeMap<(i64, i64), Vec<usize>>,
}

fn route_items(obs: &Obstacles, net: &str, r: &NetRoute) -> Vec<Item> {
    let mut out = vec![];
    for s in &r.segs {
        if let Some(l) = obs.layer_index(&s.layer) {
            out.push(Item { shape: Shape::seg(s.a, s.b), r: s.w / 2.0, net: net.into(), layer: Some(l), kind: IK::New, refd: "new".into(), clr: None, tag: None });
        }
    }
    for v in &r.vias {
        for l in 0..obs.layers.len() {
            out.push(Item { shape: Shape::Point(v.xy), r: v.d / 2.0, net: net.into(), layer: Some(l), kind: IK::New, refd: "newvia".into(), clr: None, tag: None });
        }
        out.push(Item { shape: Shape::Point(v.xy), r: v.drill / 2.0, net: net.into(), layer: None, kind: IK::Hole, refd: "newvia".into(), clr: None, tag: None });
    }
    out
}

impl Added {
    fn new(cell: f64) -> Added {
        Added { items: vec![], cell: cell.max(0.5), buckets: BTreeMap::new(), rings: vec![], ring_buckets: BTreeMap::new() }
    }

    fn keys(&self, bb: (f64, f64, f64, f64), reach: f64) -> Vec<(i64, i64)> {
        let c = self.cell;
        let (i0, i1) = (((bb.0 - reach) / c).floor() as i64, ((bb.2 + reach) / c).floor() as i64);
        let (j0, j1) = (((bb.1 - reach) / c).floor() as i64, ((bb.3 + reach) / c).floor() as i64);
        let mut v = vec![];
        for i in i0..=i1 {
            for j in j0..=j1 {
                v.push((i, j));
            }
        }
        v
    }

    fn near(&self, s: &Shape, reach: f64) -> Vec<usize> {
        let mut v: Vec<usize> = self.keys(s.bbox(), reach).iter().filter_map(|k| self.buckets.get(k)).flatten().cloned().collect();
        v.sort_unstable();
        v.dedup();
        v
    }

    fn push(&mut self, items: Vec<Item>) {
        for it in items {
            let k = self.items.len();
            for key in self.keys(it.shape.bbox(), 0.0) {
                self.buckets.entry(key).or_default().push(k);
            }
            self.items.push(it);
        }
    }

    fn push_ring(&mut self, xy: P, r: f64, net: &str, layer: usize) {
        let k = self.rings.len();
        for key in self.keys((xy.0, xy.1, xy.0, xy.1), r) {
            self.ring_buckets.entry(key).or_default().push(k);
        }
        self.rings.push((xy, r, net.into(), layer));
    }

    /// `mine` (copper of `net`) keeps clearance, hole clearance and hole-to-hole (also within one net) to everything
    /// added so far, and stays out of the landing rings of other nets' new vias.
    fn clear(&self, obs: &Obstacles, rules: &Rules, net: &str, mine: &[Item], reach: f64) -> bool {
        for m in mine {
            for k in self.near(&m.shape, m.r + reach) {
                let it = &self.items[k];
                let d = m.shape.distance(&it.shape) - m.r - it.r;
                match (m.kind == IK::Hole, it.kind == IK::Hole) {
                    (true, true) => {
                        if d < obs.hole_to_hole - 1e-6 && !(it.net == net && m.shape.distance(&it.shape) < 1e-9) {
                            return false;
                        }
                    }
                    (true, false) | (false, true) => {
                        if it.net != net && d < obs.hole_clearance - 1e-6 {
                            return false;
                        }
                    }
                    (false, false) => {
                        if it.layer == m.layer && it.net != net && d < rules.clr(net, &it.net) - 1e-6 {
                            return false;
                        }
                    }
                }
            }
            if m.kind == IK::Hole {
                continue;
            }
            let mut ks: Vec<usize> = self.keys(m.shape.bbox(), m.r).iter().filter_map(|k| self.ring_buckets.get(k)).flatten().cloned().collect();
            ks.sort_unstable();
            ks.dedup();
            for k in ks {
                let (c, rr, n, l) = &self.rings[k];
                if n != net && m.layer == Some(*l) && Shape::Point(*c).distance(&m.shape) - m.r - rules.clr(net, n) < *rr - 1e-6 {
                    return false;
                }
            }
        }
        true
    }

    /// New copper of another net keeps the refilled zone of `net` out of disc (p, r) on `layer`.
    fn knocks(&self, rules: &Rules, net: &str, layer: usize, p: P, r: f64) -> bool {
        let pt = Shape::Point(p);
        for k in self.near(&pt, r + 2.0 * self.cell) {
            let it = &self.items[k];
            if it.net == net || (it.layer.is_some() && it.layer != Some(layer)) {
                continue;
            }
            if pt.distance(&it.shape) - it.r - rules.clr(net, &it.net) < r - 1e-9 {
                return true;
            }
        }
        false
    }
}

// ------------------------------------------------------------------------------------------- the fan-out

#[derive(Clone, Debug)]
struct PadInfo {
    net: String,
    xy: P,
    /// stub layer (obstacle index): the pad's copper layer if it is a routing layer
    layer: Option<usize>,
    smd: bool,
    /// obstacle item of the pad on `layer`
    item: Option<usize>,
    /// pitch unit: distance to the nearest other pad of the footprint
    unit: f64,
    in_pkg: bool,
    /// decoupling geometry: the other pad's centre
    decap: Option<P>,
    /// a via already sits in this pad
    has_via: bool,
}

#[derive(Clone, Debug)]
struct Site {
    net: String,
    xy: P,
    d: f64,
    drill: f64,
    layer: usize,
    vip: bool,
    committed: bool,
    dead: bool,
}

#[derive(Clone, Debug)]
struct Cand {
    site: usize,
    cost: i64,
    stub: Option<Seg>,
    banned: bool,
}

struct PadState {
    /// lattice points by estimated cost, not yet evaluated
    todo: Vec<(f64, (i64, i64))>,
    next: usize,
    cands: Vec<Cand>,
    vip_done: bool,
}

struct Demand {
    net: String,
    pads: Vec<usize>,
    done: bool,
    how: &'static str,
}

struct Fan<'a> {
    b: &'a Board,
    ctx: &'a Ctx,
    stage: &'a str,
    rules: std::sync::Arc<Rules>,
    obs: std::sync::Arc<Obstacles>,
    fs: std::sync::Arc<FillSafe>,
    pads: Vec<PadInfo>,
    states: Vec<PadState>,
    demands: Vec<Demand>,
    sites: Vec<Site>,
    site_at: BTreeMap<(String, i64, i64, i64), usize>,
    vip_at: BTreeMap<usize, usize>,
    sizes: BTreeMap<String, Vec<(f64, f64)>>,
    widths: BTreeMap<String, Vec<f64>>,
    step: f64,
    t: f64,
    added: Added,
    routes: Routes,
    stats: BTreeMap<&'static str, u64>,
    out_of_budget: bool,
    /// grid cells of copper joined to the main group in the grid phases, per net (targets for later demands)
    joined: BTreeMap<String, BTreeSet<usize>>,
    /// pad sites for the via-in-pad attribution of the scorer (`general::pad_loads`) and their via counts
    pad_sites: general::PadSites,
    pad_load: BTreeMap<(String, usize), usize>,
}

fn pad_dist(it: &Item, p: P) -> f64 {
    (it.shape.distance(&Shape::Point(p)) - it.r).max(0.0)
}

impl<'a> Fan<'a> {
    fn new(b: &'a Board, ctx: &'a Ctx, nets: &[String], stage: &'a str) -> Option<Fan<'a>> {
        let m = b.model();
        let rules = ctx.rules(b);
        let obs = ctx.ir::<Obstacles>(b, &ObsParams::default());
        let fs = ctx.ir::<FillSafe>(b, &FillSafeParams::default());
        let npads: u64 = m.footprints.iter().map(|f| f.pads.len() as u64).sum();
        if !ctx.budget.spend(npads.max(1)) {
            return None;
        }
        let routing: BTreeSet<usize> = derive::routing_layers(m).iter().filter_map(|l| obs.layer_index(l)).collect();
        let pkgs = escape::detect(m);
        let mut in_pkg: BTreeSet<(usize, usize)> = BTreeSet::new();
        let mut pkg_boxes: Vec<([f64; 4], f64)> = vec![];
        for pk in &pkgs {
            for pp in &pk.pads {
                in_pkg.insert((pk.fp, pp.pad));
            }
            pkg_boxes.push((m.footprints[pk.fp].bbox, pk.pitch.0.max(pk.pitch.1)));
        }
        // pad items by (ref, num, layer)
        // (several pads of a footprint may share a number: the item nearest the pad centre is picked below)
        let mut pad_item: BTreeMap<(&str, &str, usize), Vec<usize>> = BTreeMap::new();
        for (i, it) in obs.items.iter().enumerate() {
            if it.kind == IK::Pad {
                if let (Some(l), Some(t)) = (it.layer, it.tag.as_deref()) {
                    pad_item.entry((it.refd.as_str(), t, l)).or_default().push(i);
                }
            }
        }
        let mut sizes = BTreeMap::new();
        let mut wid = BTreeMap::new();
        let mut step = f64::INFINITY;
        let mut t = rules.setup.get("min_track").copied().unwrap_or(0.0);
        for n in nets {
            let v = via_sizes(m, &rules, n);
            if let Some(x) = v.last() {
                step = step.min((x.0 + rules.clr(n, "")) / 3.0);
            }
            if t <= 0.0 {
                t = rules.width(n) / 2.0;
            }
            sizes.insert(n.clone(), v);
            wid.insert(n.clone(), widths(&rules, n));
        }
        if !step.is_finite() || step <= 0.0 {
            return None;
        }
        let t = t.max(1e-3);
        let netset: BTreeSet<&String> = nets.iter().collect();
        let mut pads = vec![];
        let mut states = vec![];
        let mut demands = vec![];
        let mut idx: BTreeMap<String, Vec<(usize, usize)>> = BTreeMap::new();
        for (fi, f) in m.footprints.iter().enumerate() {
            for (pi, p) in f.pads.iter().enumerate() {
                if netset.contains(&p.net) {
                    idx.entry(format!("{}.{}", f.reference, p.num)).or_default().push((fi, pi));
                }
            }
        }
        let mut pad_of: BTreeMap<(usize, usize), usize> = BTreeMap::new();
        for n in nets {
            let Some(nf) = fs.nets.get(n) else { continue };
            if nf.layers.is_empty() || sizes.get(n).map(|v| v.is_empty()).unwrap_or(true) {
                continue;
            }
            let pn = &nf.plane;
            let mut groups: BTreeMap<usize, Vec<usize>> = BTreeMap::new();
            for (ci, cp) in pn.cpads.iter().enumerate() {
                let g = pn.group[ci];
                if g == pn.main {
                    continue;
                }
                for (key, centre) in cp {
                    let Some(&(fi, pi)) = idx.get(key).and_then(|v| v.iter().min_by(|a, b| {
                        let pa = &m.footprints[a.0].pads[a.1];
                        let pb = &m.footprints[b.0].pads[b.1];
                        dist((pa.x, pa.y), *centre).partial_cmp(&dist((pb.x, pb.y), *centre)).unwrap().then(a.cmp(b))
                    })) else { continue };
                    let k = *pad_of.entry((fi, pi)).or_insert_with(|| {
                        let f = &m.footprints[fi];
                        let p = &f.pads[pi];
                        let layer = p.layers.iter().filter_map(|l| obs.layer_index(l)).find(|l| routing.contains(l));
                        let item = layer.and_then(|l| pad_item.get(&(f.reference.as_str(), p.num.as_str(), l))).and_then(|v| {
                            v.iter().copied().min_by(|&a, &b| {
                                let (da, db) = (pad_dist(&obs.items[a], (p.x, p.y)), pad_dist(&obs.items[b], (p.x, p.y)));
                                let (ca, cb) = (dist(obs.items[a].shape.centroid(), (p.x, p.y)), dist(obs.items[b].shape.centroid(), (p.x, p.y)));
                                da.partial_cmp(&db).unwrap().then(ca.partial_cmp(&cb).unwrap()).then(a.cmp(&b))
                            })
                        });
                        let unit = f.pads.iter().enumerate().filter(|(j, _)| *j != pi).map(|(_, q)| dist((p.x, p.y), (q.x, q.y))).filter(|d| *d > p.w.min(p.h) / 2.0).fold(f64::INFINITY, f64::min);
                        let unit = if unit.is_finite() { unit } else { p.w.max(p.h) + rules.clr(n, "") };
                        let near_pkg = pkg_boxes.iter().any(|(bb, pitch)| {
                            let dd = 4.0 * pitch;
                            !(f.bbox[0] > bb[2] + dd || f.bbox[2] < bb[0] - dd || f.bbox[1] > bb[3] + dd || f.bbox[3] < bb[1] - dd)
                        });
                        let decap = (f.pads.len() == 2 && f.pads.iter().all(|q| q.drill <= 0.0) && near_pkg && !in_pkg.contains(&(fi, pi))).then(|| {
                            let q = &f.pads[1 - pi];
                            (q.x, q.y)
                        });
                        let has_via = item.map(|it| m.vias.iter().any(|v| v.net == p.net && pad_dist(&obs.items[it], (v.x, v.y)) <= 1e-9)).unwrap_or(false);
                        pads.push(PadInfo { net: n.clone(), xy: (p.x, p.y), layer, smd: p.drill <= 0.0, item, unit, in_pkg: in_pkg.contains(&(fi, pi)), decap, has_via });
                        states.push(PadState { todo: vec![], next: 0, cands: vec![], vip_done: false });
                        pads.len() - 1
                    });
                    let e = groups.entry(g).or_default();
                    if !e.contains(&k) {
                        e.push(k);
                    }
                }
            }
            for (_, ps) in groups {
                if !ps.is_empty() {
                    demands.push(Demand { net: n.clone(), pads: ps, done: false, how: "" });
                }
            }
        }
        if demands.is_empty() {
            return None;
        }
        let cell = sizes.values().flatten().map(|x| x.0).fold(0.0, f64::max) * 4.0;
        let pad_sites = general::pad_sites(&obs);
        let mut pad_load: BTreeMap<(String, usize), usize> = BTreeMap::new();
        let mut vias_of: BTreeMap<&str, Vec<P>> = BTreeMap::new();
        for v in &m.vias {
            vias_of.entry(v.net.as_str()).or_default().push((v.x, v.y));
        }
        for (n, vs) in vias_of {
            for (i, l) in general::pad_loads(&pad_sites, n, &vs) {
                pad_load.insert((n.to_string(), i), l.len());
            }
        }
        Some(Fan {
            b,
            ctx,
            stage,
            rules,
            obs,
            fs,
            pads,
            states,
            demands,
            sites: vec![],
            site_at: BTreeMap::new(),
            vip_at: BTreeMap::new(),
            sizes,
            widths: wid,
            step,
            t,
            added: Added::new(cell),
            routes: Routes::new(),
            stats: BTreeMap::new(),
            out_of_budget: false,
            joined: BTreeMap::new(),
            pad_sites,
            pad_load,
        })
    }

    fn spend(&mut self, n: u64) -> bool {
        if self.out_of_budget || !self.ctx.budget.spend(n) {
            self.out_of_budget = true;
            return false;
        }
        true
    }

    fn stat(&mut self, k: &'static str) {
        *self.stats.entry(k).or_default() += 1;
    }

    /// (cap, length weight) of a pad: the straight stub cap in mm and the cost per pad pitch.
    fn cap(&self, pi: usize) -> (f64, f64) {
        let p = &self.pads[pi];
        let vd = self.sizes[&p.net][0].0 + self.rules.clr(&p.net, "");
        match p.decap {
            Some(_) => (p.unit.clamp(1.5 * vd, 4.0 * vd), 3.0),
            None => ((2.0 * p.unit).clamp(2.0 * vd, 8.0 * vd), 1.0),
        }
    }

    /// Lattice points around pad `pi` within its cap, by estimated cost.
    fn lattice(&mut self, pi: usize) {
        let (cap, wl) = self.cap(pi);
        let p = self.pads[pi].clone();
        let s = self.step;
        let Some(item) = p.item.map(|i| self.obs.items[i].clone()) else { return };
        let bb = item.shape.bbox();
        // no main fill within reach of the pad on any layer: no lattice point can land
        let reach = cap + item.r + ((bb.2 - bb.0).hypot(bb.3 - bb.1)) / 2.0;
        let near = self.fs.fill_layers(&p.net).into_iter().any(|l| self.fs.inside(&p.net, l, p.xy) || self.fs.edge_dist(&p.net, l, p.xy) <= reach);
        self.spend(4);
        if !near {
            self.stat("no_fill_near");
            return;
        }
        let (i0, i1) = (((bb.0 - item.r - cap) / s).floor() as i64, ((bb.2 + item.r + cap) / s).ceil() as i64);
        let (j0, j1) = (((bb.1 - item.r - cap) / s).floor() as i64, ((bb.3 + item.r + cap) / s).ceil() as i64);
        let mut v = vec![];
        for i in i0..=i1 {
            for j in j0..=j1 {
                let q = (i as f64 * s, j as f64 * s);
                let de = pad_dist(&item, q);
                if de <= 1e-9 || de > cap {
                    continue;
                }
                let mut c = de / p.unit * wl;
                if let Some(o) = p.decap {
                    let (ax, ay) = (q.0 - p.xy.0, q.1 - p.xy.1);
                    let (bx, by) = (o.0 - p.xy.0, o.1 - p.xy.1);
                    if ax * bx + ay * by > 0.0 {
                        c += 1.0;
                    }
                }
                v.push((c, (i, j)));
            }
        }
        let n = v.len() as u64;
        v.sort_by(|a, b| a.0.partial_cmp(&b.0).unwrap().then(a.1.cmp(&b.1)));
        self.states[pi].todo = v;
        self.spend(n.max(1));
    }

    /// Landing of a via (`d`) of `net` at `xy` after the refill, with this stage's new copper: the fill layer.
    /// `excl`: the layer of the copper that reaches the via (a via landing on that layer only joins nothing new:
    /// KiCad `via_dangling`).
    fn lands(&mut self, net: &str, xy: P, d: f64, excl: Option<usize>) -> Option<usize> {
        if !self.spend(2) {
            return None;
        }
        let allowed: Vec<usize> = self.fs.fill_layers(net).into_iter().filter(|l| Some(*l) != excl).collect();
        if allowed.is_empty() {
            self.stat("land_same_layer");
            return None;
        }
        let added = &self.added;
        let rules = &self.rules;
        let extra = |l: usize, q: P, r: f64| added.knocks(rules, net, l, q, r);
        let r = self.fs.land(&self.obs, &self.rules, net, xy, d / 2.0, self.t, Some(&allowed), &extra);
        if r.is_none() {
            // diagnostics only (event counts)
            let ls = self.fs.fill_layers(net);
            let k = if !ls.iter().any(|&l| self.fs.inside(net, l, xy)) {
                "land_outside"
            } else if !ls.iter().any(|&l| self.fs.inside(net, l, xy) && self.fs.edge_dist(net, l, xy) >= d / 2.0 + self.t) {
                "land_edge"
            } else {
                "land_knocked"
            };
            self.stat(k);
        }
        r
    }

    /// The same-net pad the scorer attributes a via at `xy` to (`general::pad_loads`), if any.
    fn attributed(&self, net: &str, xy: P) -> Option<usize> {
        general::pad_loads(&self.pad_sites, net, &[xy]).first().map(|x| x.0)
    }

    /// A via at `xy` would be a second via in a pad (the scorer's `via_violations`).
    fn slot_taken(&self, net: &str, xy: P) -> bool {
        self.attributed(net, xy).map(|i| self.pad_load.get(&(net.to_string(), i)).copied().unwrap_or(0) >= 1).unwrap_or(false)
    }

    /// Record new vias of `net` in the pad loads.
    fn load_vias(&mut self, net: &str, vias: &[NewVia]) {
        for v in vias {
            if let Some(i) = self.attributed(net, v.xy) {
                *self.pad_load.entry((net.to_string(), i)).or_default() += 1;
            }
        }
    }

    /// The vias of a route would make a pad hold two vias.
    fn route_slots_taken(&self, net: &str, vias: &[NewVia]) -> bool {
        let mut seen: BTreeSet<usize> = BTreeSet::new();
        vias.iter().any(|v| match self.attributed(net, v.xy) {
            Some(i) => self.pad_load.get(&(net.to_string(), i)).copied().unwrap_or(0) >= 1 || !seen.insert(i),
            None => false,
        })
    }

    /// Evaluate a via site of `net` at `xy` (sizes preferred first): (d, drill, fill layer).
    fn eval_via(&mut self, net: &str, xy: P, excl: Option<usize>) -> Option<(f64, f64, usize)> {
        if self.slot_taken(net, xy) {
            self.stat("pad_has_via");
            return None;
        }
        let all: Vec<usize> = (0..self.obs.layers.len()).collect();
        // inside a neck-down region (config or derived) its via first: the one source of package via sizes shared
        // with the Escape IR and the pattern stages (`Rules::via_at`)
        let mut cands = self.sizes[net].clone();
        if let Some(v) = self.rules.region_index_at(net, xy.0, xy.1, None).and_then(|i| self.rules.region_via(i)) {
            if v.0 > v.1 && !cands.iter().any(|c| (c.0 - v.0).abs() < 1e-9 && (c.1 - v.1).abs() < 1e-9) {
                cands.insert(0, v);
            }
        }
        for (d, dr) in cands {
            let Some(l) = self.lands(net, xy, d, excl) else { continue };
            if !self.spend(CHECK_UNITS) {
                return None;
            }
            if self.obs.check_via(xy, d, dr, net, &all, &self.rules).0 {
                return Some((d, dr, l));
            }
            self.stat("via_illegal");
        }
        None
    }

    fn site(&mut self, net: &str, key: (i64, i64), xy: P, excl: Option<usize>) -> Option<usize> {
        let ek = excl.map(|l| l as i64).unwrap_or(-1);
        if let Some(&s) = self.site_at.get(&(net.to_string(), key.0, key.1, ek)) {
            return (!self.sites[s].dead).then_some(s);
        }
        let r = self.eval_via(net, xy, excl);
        let s = self.sites.len();
        let (d, drill, layer) = r.unwrap_or((0.0, 0.0, 0));
        self.sites.push(Site { net: net.into(), xy, d, drill, layer, vip: false, committed: false, dead: r.is_none() });
        self.site_at.insert((net.to_string(), key.0, key.1, ek), s);
        r.map(|_| s)
    }

    /// A straight stub from the pad centre to `xy` (widths preferred first).
    fn stub(&mut self, pi: usize, xy: P) -> Option<Seg> {
        let p = &self.pads[pi];
        let l = p.layer?;
        let (net, a) = (p.net.clone(), p.xy);
        let lname = self.obs.layers[l].clone();
        for w in self.widths[&net].clone() {
            if !self.spend(CHECK_UNITS) {
                return None;
            }
            if self.obs.check_track(a, xy, w, &net, &lname, &self.rules).0 {
                return Some(Seg { layer: lname, a, b: xy, w });
            }
        }
        self.stat("stub_illegal");
        None
    }

    /// Evaluate more sites of pad `pi` until it has `SITES_PER_PAD` usable candidates (or none are left).
    fn fill_cands(&mut self, pi: usize) {
        if self.pads[pi].layer.is_none() || self.pads[pi].item.is_none() {
            return;
        }
        let net = self.pads[pi].net.clone();
        if !self.states[pi].vip_done {
            self.states[pi].vip_done = true;
            self.lattice(pi);
            let p = self.pads[pi].clone();
            if p.smd && !p.has_via {
                if let Some((d, dr, l)) = self.eval_via(&net, p.xy, p.layer) {
                    let s = self.sites.len();
                    self.sites.push(Site { net: net.clone(), xy: p.xy, d, drill: dr, layer: l, vip: true, committed: false, dead: false });
                    self.vip_at.insert(pi, s);
                    let cost = if p.in_pkg { 0.0 } else { VIP_PEN } + self.size_pen(&net, d);
                    self.states[pi].cands.push(Cand { site: s, cost: (cost * 1000.0) as i64, stub: None, banned: false });
                }
            }
        }
        loop {
            let usable = self.states[pi].cands.iter().filter(|c| !c.banned && !self.sites[c.site].dead).count();
            if usable >= SITES_PER_PAD || self.out_of_budget {
                break;
            }
            let st = &self.states[pi];
            if st.next >= st.todo.len() {
                break;
            }
            let (c, key) = st.todo[st.next];
            self.states[pi].next += 1;
            if !self.spend(1) {
                break;
            }
            let xy = (key.0 as f64 * self.step, key.1 as f64 * self.step);
            // not inside any pad (a via in a pad is the pad's own site)
            if self.in_any_pad(xy) {
                continue;
            }
            let excl = self.pads[pi].layer;
            let Some(s) = self.site(&net, key, xy, excl) else { continue };
            let Some(seg) = self.stub(pi, xy) else { continue };
            let cost = c + self.size_pen(&net, self.sites[s].d);
            self.states[pi].cands.push(Cand { site: s, cost: (cost * 1000.0) as i64, stub: Some(seg), banned: false });
        }
    }

    fn size_pen(&self, net: &str, d: f64) -> f64 {
        if (d - self.sizes[net][0].0).abs() < 1e-9 {
            0.0
        } else {
            0.25
        }
    }

    fn in_any_pad(&self, xy: P) -> bool {
        let pt = Shape::Point(xy);
        (0..self.obs.layers.len()).any(|l| self.obs.copper_conflicts(&pt, 0.0, "", l, &self.rules, Some(0.0), false).iter().any(|it| it.kind == IK::Pad && it.shape.distance(&pt) - it.r <= 1e-9))
    }

    /// Commit candidate `ci` of pad `pi` for its demand: exact checks against the new copper so far.
    fn commit(&mut self, pi: usize, ci: usize) -> bool {
        let c = self.states[pi].cands[ci].clone();
        let site = self.sites[c.site].clone();
        let net = site.net.clone();
        let mut nr = NetRoute::default();
        if let Some(s) = &c.stub {
            nr.segs.push(s.clone());
        }
        let new_via = !site.committed;
        if new_via && self.slot_taken(&net, site.xy) {
            self.sites[c.site].dead = true;
            self.stat("pad_has_via");
            return false;
        }
        if new_via {
            nr.vias.push(NewVia { xy: site.xy, d: site.d, drill: site.drill, layers: None });
        }
        if !self.spend(CHECK_UNITS * 2) {
            return false;
        }
        let mine = route_items(&self.obs, &net, &nr);
        let reach = self.obs.max_clr + self.obs.max_r;
        if !self.added.clear(&self.obs, &self.rules, &net, &mine, reach) {
            self.states[pi].cands[ci].banned = true;
            if new_via {
                // the via itself may be the problem: test it alone
                let vonly = route_items(&self.obs, &net, &NetRoute { segs: vec![], vias: nr.vias.clone() });
                if !self.added.clear(&self.obs, &self.rules, &net, &vonly, reach) {
                    self.sites[c.site].dead = true;
                }
            }
            self.stat("commit_conflict");
            return false;
        }
        if new_via {
            // the landing with the copper added since the site was evaluated, and not enclosed
            let r = site.d / 2.0;
            let lay = [site.layer];
            let added = &self.added;
            let rules = &self.rules;
            let extra = |l: usize, q: P, rr: f64| added.knocks(rules, &net, l, q, rr);
            let landed = self.fs.land(&self.obs, &self.rules, &net, site.xy, r, self.t, Some(&lay), &extra).is_some();
            let reach_p = r + 3.0 * (site.d + self.rules.clr(&net, ""));
            let (ok, work) = if landed { self.fs.probe(&self.obs, &self.rules, &net, site.layer, site.xy, r, self.t, reach_p, &extra) } else { (false, 0) };
            self.spend(work + 2);
            if !ok {
                self.sites[c.site].dead = true;
                self.stat(if landed { "enclosed" } else { "landing_lost" });
                return false;
            }
        }
        self.added.push(mine);
        self.load_vias(&net, &nr.vias);
        if new_via {
            self.added.push_ring(site.xy, site.d / 2.0 + self.t, &net, site.layer);
            self.sites[c.site].committed = true;
        }
        let e = self.routes.entry(net).or_default();
        e.segs.extend(nr.segs);
        e.vias.extend(nr.vias);
        true
    }

    /// Phase 1: sites, min-cost assignment, commit; a few rounds.
    fn assign(&mut self) {
        for round in 0..ROUNDS {
            if self.out_of_budget {
                break;
            }
            let open: Vec<usize> = (0..self.demands.len()).filter(|&d| !self.demands[d].done).collect();
            if open.is_empty() {
                break;
            }
            for &d in &open {
                for pi in self.demands[d].pads.clone() {
                    self.fill_cands(pi);
                }
            }
            // flow: s -> demand -> (pad, cand) -> site -> t
            let mut edges: Vec<(usize, usize, usize, i64)> = vec![]; // (demand slot, pad, cand, cost)
            let mut site_ids: BTreeMap<usize, usize> = BTreeMap::new();
            for (k, &d) in open.iter().enumerate() {
                for &pi in &self.demands[d].pads {
                    for (ci, c) in self.states[pi].cands.iter().enumerate() {
                        if c.banned || self.sites[c.site].dead {
                            continue;
                        }
                        let n = site_ids.len();
                        site_ids.entry(c.site).or_insert(n);
                        edges.push((k, pi, ci, c.cost));
                    }
                }
            }
            if edges.is_empty() {
                break;
            }
            let (nd, ns) = (open.len(), site_ids.len());
            let mut g = Network::new(nd + ns + 2);
            let (s, t) = (nd + ns, nd + ns + 1);
            for k in 0..nd {
                g.add_edge(s, k, 1, 0);
            }
            let mut arcs = vec![];
            for &(k, pi, ci, cost) in &edges {
                let site = self.states[pi].cands[ci].site;
                arcs.push(g.add_edge(k, nd + site_ids[&site], 1, cost));
            }
            for (&site, &j) in &site_ids {
                let cap = if self.sites[site].vip { 1 } else { SHARE };
                // a committed site is shared at no extra via cost
                g.add_edge(nd + j, t, cap, 0);
            }
            let budget = &self.ctx.budget;
            let mut meter = |u: u64| budget.spend(u);
            let res = g.min_cost_flow(s, t, nd as i64, &mut meter);
            if !res.complete {
                self.out_of_budget = true;
            }
            let mut chosen: Vec<(i64, usize, usize, usize)> = vec![]; // (cost, demand, pad, cand)
            for (e, &(k, pi, ci, cost)) in arcs.iter().zip(edges.iter()) {
                if g.flow(*e) > 0 {
                    chosen.push((cost, open[k], pi, ci));
                }
            }
            chosen.sort();
            let mut progress = false;
            for (_, d, pi, ci) in chosen {
                if self.demands[d].done || self.out_of_budget {
                    continue;
                }
                if self.commit(pi, ci) {
                    self.demands[d].done = true;
                    self.demands[d].how = if self.states[pi].cands[ci].stub.is_none() { "vip" } else { "stub" };
                    self.stat(if self.states[pi].cands[ci].stub.is_none() { "via_in_pad" } else { "stub" });
                }
                progress = true;
            }
            self.ctx.event(self.stage, "round", serde_json::json!({"round": round, "open": open.len(), "sites": ns}));
            if !progress {
                break;
            }
        }
    }

    /// Phases 2 and 3 on the grid: bounded maze stubs on the pad layer, then tracks over the routing layers.
    fn grid_phases(&mut self, tracks: bool) {
        let open_nets: BTreeSet<String> = self.demands.iter().filter(|d| !d.done).map(|d| d.net.clone()).collect();
        if open_nets.is_empty() || self.out_of_budget {
            return;
        }
        let m = self.b.model();
        let layers = derive::routing_layers(m);
        let nets: Vec<String> = open_nets.iter().cloned().collect();
        let g = self.ctx.ir::<Grid>(self.b, &GridParams { nets: nets.clone(), layers, pitch: None, obs: ObsParams::default() });
        if g.l == 0 || g.nx == 0 || g.ny == 0 {
            return;
        }
        let kernels = g.kernels(&self.rules);
        let mut mz = Maze::new(&g);
        // walls of the copper committed in phase 1
        let (cells, vias) = self.raster(&g, &self.routes.clone());
        mz.wall(&cells, &vias, &kernels);
        for pass in 0..(if tracks { 2 } else { 1 }) {
            // walls of a net's new copper go up after its last demand (not during: they would block its own paths;
            // its joined copper is a target for its later demands instead)
            let mut pending: (Vec<usize>, Vec<usize>) = (vec![], vec![]);
            let mut cur_net = String::new();
            for d in 0..self.demands.len() {
                if self.demands[d].done || self.out_of_budget {
                    continue;
                }
                let net = self.demands[d].net.clone();
                if net != cur_net {
                    mz.wall(&pending.0, &pending.1, &kernels);
                    pending = (vec![], vec![]);
                    cur_net = net.clone();
                }
                let (Some(&k), Some(&ni)) = (g.cls_of.get(&net), g.ni.get(&net)) else { continue };
                let found = if pass == 0 { self.maze_stub(&mut mz, &g, k, ni, d) } else { self.track(&mut mz, &g, k, ni, d) };
                if let Some(r) = found {
                    let (cells, vias) = self.raster(&g, &[(net.clone(), r)].into_iter().collect());
                    let mut j: Vec<usize> = cells.clone();
                    for pi in self.demands[d].pads.clone() {
                        j.extend(self.pad_cells(&mz, k, ni, pi, None));
                    }
                    self.joined.entry(net.clone()).or_default().extend(j);
                    pending.0.extend(cells);
                    pending.1.extend(vias);
                    self.demands[d].done = true;
                    self.demands[d].how = if pass == 0 { "maze" } else { "track" };
                    self.stat(if pass == 0 { "maze_stub" } else { "track" });
                }
            }
            mz.wall(&pending.0, &pending.1, &kernels);
        }
    }

    /// Grid cells (flat) and via plane cells covered by routes (for the maze walls).
    fn raster(&self, g: &Grid, routes: &Routes) -> (Vec<usize>, Vec<usize>) {
        let mut cells = vec![];
        let mut vias = vec![];
        let inb = |y: i64, x: i64| y >= 0 && x >= 0 && (y as usize) < g.ny && (x as usize) < g.nx;
        for r in routes.values() {
            for s in &r.segs {
                let Some(li) = self.obs.layer_index(&s.layer).and_then(|ol| g.lmap.iter().position(|&x| x == ol)) else { continue };
                let n = (dist(s.a, s.b) / (g.p / 2.0)).ceil().max(1.0) as usize;
                for i in 0..=n {
                    let t = i as f64 / n as f64;
                    let (y, x) = g.cell_of(s.a.0 + (s.b.0 - s.a.0) * t, s.a.1 + (s.b.1 - s.a.1) * t);
                    if inb(y, x) {
                        cells.push(g.flat(li, y as usize, x as usize));
                    }
                }
            }
            for v in &r.vias {
                let (y, x) = g.cell_of(v.xy.0, v.xy.1);
                if inb(y, x) {
                    vias.push(y as usize * g.nx + x as usize);
                }
            }
        }
        cells.sort_unstable();
        cells.dedup();
        vias.sort_unstable();
        vias.dedup();
        (cells, vias)
    }

    /// Bounded Dijkstra on the maze from `src`; `tgt(cell)` > 0 ends it (1: copper there, 2: a via there).
    #[allow(clippy::too_many_arguments)]
    fn search(&mut self, mz: &mut Maze, k: usize, ni: i32, src: &[usize], one_layer: Option<usize>, max_d: f64, via_cost: f64, tgt: &mut dyn FnMut(&mut Self, usize) -> u8) -> Option<(Vec<usize>, u8)> {
        let g = mz.g;
        let (nx, ny, nl) = (g.nx, g.ny, g.l);
        let plane = nx * ny;
        let mut heap: BinaryHeap<Reverse<(u64, usize)>> = BinaryHeap::new();
        let mut seen: Vec<usize> = vec![];
        let srcset: BTreeSet<usize> = src.iter().cloned().collect();
        for &s in src {
            if mz.dist[s].is_infinite() {
                seen.push(s);
            }
            mz.dist[s] = 0.0;
            mz.prev[s] = NONE;
            heap.push(Reverse((0, s)));
        }
        let mut found = (NONE, 0u8);
        let mut pops = 0u64;
        while let Some(Reverse((pr, u))) = heap.pop() {
            if (pr as f64) > mz.dist[u] * 1e6 + 0.5 {
                continue;
            }
            pops += 1;
            if pops.is_multiple_of(256) && !self.spend(256) {
                break;
            }
            if !srcset.contains(&u) {
                let t = tgt(self, u);
                if t != 0 {
                    found = (u, t);
                    break;
                }
            }
            let (l, y, x) = g.unflat(u);
            let du = mz.dist[u];
            let mut relax = |v: usize, c: f64, mz: &mut Maze, heap: &mut BinaryHeap<Reverse<(u64, usize)>>| {
                let nd = du + c;
                if nd <= max_d && nd < mz.dist[v] {
                    if mz.dist[v].is_infinite() {
                        seen.push(v);
                    }
                    mz.dist[v] = nd;
                    mz.prev[v] = u;
                    heap.push(Reverse(((nd * 1e6) as u64, v)));
                }
            };
            for (dy, dx, c) in [(-1i64, 0i64, 1.0), (1, 0, 1.0), (0, -1, 1.0), (0, 1, 1.0), (-1, -1, 1.5), (-1, 1, 1.5), (1, -1, 1.5), (1, 1, 1.5)] {
                let (yy, xx) = (y as i64 + dy, x as i64 + dx);
                if yy < 0 || xx < 0 || yy >= ny as i64 || xx >= nx as i64 {
                    continue;
                }
                let v = g.flat(l, yy as usize, xx as usize);
                if mz.usable(k, ni, v) {
                    relax(v, c, mz, &mut heap);
                }
            }
            if one_layer.is_none() {
                let p = y * nx + x;
                if mz.via_ok(k, ni, p) {
                    for l2 in 0..nl {
                        let v = l2 * plane + p;
                        if l2 != l && mz.usable(k, ni, v) {
                            relax(v, via_cost, mz, &mut heap);
                        }
                    }
                }
            }
        }
        self.spend(pops % 256);
        let path = (found.0 != NONE).then(|| {
            let mut p = vec![found.0];
            while mz.prev[*p.last().unwrap()] != NONE {
                p.push(mz.prev[*p.last().unwrap()]);
            }
            p.reverse();
            (p, found.1)
        });
        for v in seen {
            mz.dist[v] = f64::INFINITY;
            mz.prev[v] = NONE;
        }
        path
    }

    /// Source cells of pad `pi` on grid layer `gl` (or every routing layer the pad is on).
    fn pad_cells(&self, mz: &Maze, k: usize, ni: i32, pi: usize, gl: Option<usize>) -> Vec<usize> {
        let g = mz.g;
        let Some(it) = self.pads[pi].item else { return vec![] };
        let item = &self.obs.items[it];
        let mut v = vec![];
        for (li, &ol) in g.lmap.iter().enumerate() {
            if gl.map(|x| x != li).unwrap_or(false) {
                continue;
            }
            if Some(ol) != item.layer && gl.is_some() {
                continue;
            }
            if Some(ol) == item.layer {
                v.extend(g.copper_cells(item, li).into_iter().filter(|&f| mz.usable(k, ni, f)));
            }
        }
        v
    }

    /// The via-landing target test at plane cell of flat cell `u` (cached per demand by the caller).
    fn via_target(&mut self, g: &Grid, net: &str, u: usize) -> Option<(f64, f64)> {
        let (l, y, x) = g.unflat(u);
        let xy = g.xy(y, x);
        self.eval_via(net, xy, Some(g.lmap[l])).map(|(d, dr, _)| (d, dr))
    }

    /// Exact check of a grid route of `net` (alone and against the new copper), then commit it.
    fn try_commit_route(&mut self, net: &str, r: NetRoute) -> bool {
        if !self.spend(CHECK_UNITS * (r.segs.len() + r.vias.len()) as u64 + 1) {
            return false;
        }
        if self.route_slots_taken(net, &r.vias) {
            self.stat("pad_has_via");
            return false;
        }
        let one: Routes = [(net.to_string(), r.clone())].into_iter().collect();
        if !check_new_copper(&self.obs, &one, &self.rules).is_empty() {
            self.stat("route_rejected");
            return false;
        }
        let mine = route_items(&self.obs, net, &r);
        let reach = self.obs.max_clr + self.obs.max_r;
        if !self.added.clear(&self.obs, &self.rules, net, &mine, reach) {
            self.stat("route_conflict");
            return false;
        }
        // every new via of the route lands and is not enclosed
        let mut rings = vec![];
        for v in &r.vias {
            let added = &self.added;
            let rules = &self.rules;
            let extra = |l: usize, q: P, rr: f64| added.knocks(rules, net, l, q, rr);
            let Some(l) = self.fs.land(&self.obs, &self.rules, net, v.xy, v.d / 2.0, self.t, None, &extra) else {
                continue;
            };
            let reach_p = v.d / 2.0 + 3.0 * (v.d + self.rules.clr(net, ""));
            let (ok, work) = self.fs.probe(&self.obs, &self.rules, net, l, v.xy, v.d / 2.0, self.t, reach_p, &extra);
            self.spend(work);
            if ok {
                rings.push((v.xy, v.d / 2.0 + self.t, l));
            }
        }
        if !r.vias.is_empty() && rings.is_empty() {
            self.stat("route_landing_lost");
            return false;
        }
        self.added.push(mine);
        self.load_vias(net, &r.vias);
        for (xy, rr, l) in rings {
            self.added.push_ring(xy, rr, net, l);
        }
        let e = self.routes.entry(net.to_string()).or_default();
        e.segs.extend(r.segs);
        e.vias.extend(r.vias);
        true
    }

    /// Phase 2: a bounded maze stub on the pad layer from a pad of demand `d` to a cell where a via lands.
    fn maze_stub(&mut self, mz: &mut Maze, g: &Grid, k: usize, ni: i32, d: usize) -> Option<NetRoute> {
        let net = self.demands[d].net.clone();
        for pi in self.demands[d].pads.clone() {
            let Some(ol) = self.pads[pi].layer else { continue };
            let Some(gl) = g.lmap.iter().position(|&x| x == ol) else { continue };
            let src = self.pad_cells(mz, k, ni, pi, Some(gl));
            if src.is_empty() {
                continue;
            }
            let (cap, _) = self.cap(pi);
            let max_d = 1.5 * cap / g.p;
            let mut cache: BTreeMap<usize, Option<(f64, f64)>> = BTreeMap::new();
            let pad_it = self.pads[pi].item.map(|i| self.obs.items[i].clone());
            let mut tgt = |this: &mut Self, u: usize| -> u8 {
                let (_, y, x) = g.unflat(u);
                let c = y * g.nx + x;
                if !mz_via_ok(g, k, ni, c) {
                    return 0;
                }
                let xy = g.xy(y, x);
                if pad_it.as_ref().map(|it| pad_dist(it, xy) <= 1e-9).unwrap_or(false) {
                    return 0;
                }
                let v = *cache.entry(c).or_insert_with(|| this.via_target(g, &net, u));
                if v.is_some() {
                    2
                } else {
                    0
                }
            };
            let Some((path, _)) = self.search(mz, k, ni, &src, Some(gl), max_d, 0.0, &mut tgt) else { continue };
            let &e = path.last()?;
            let (_, y, x) = g.unflat(e);
            let (vd, vdr) = cache.get(&(y * g.nx + x)).copied().flatten()?;
            let mut r = realise(g, k, &[path]);
            r.vias.push(NewVia { xy: g.xy(y, x), d: vd, drill: vdr, layers: None });
            if self.try_commit_route(&net, r.clone()) {
                return Some(r);
            }
        }
        None
    }

    /// Phase 3: a track from demand `d`'s pads to the net's main-group copper, a refill-safe fill cell on a routing
    /// layer, or a refill-safe via landing.
    fn track(&mut self, mz: &mut Maze, g: &Grid, k: usize, ni: i32, d: usize) -> Option<NetRoute> {
        let net = self.demands[d].net.clone();
        let mut src = vec![];
        for pi in self.demands[d].pads.clone() {
            src.extend(self.pad_cells(mz, k, ni, pi, None));
        }
        src.sort_unstable();
        src.dedup();
        if src.is_empty() {
            return None;
        }
        // the main group's copper (pads, tracks, vias of components joined to the main fill)
        let nf = self.fs.nets.get(&net)?;
        let items: Vec<&Item> = self.obs.items.iter().filter(|it| it.net == net && it.refd != "zone").collect();
        let comps = conn::components(&items);
        let mut tree: BTreeSet<usize> = BTreeSet::new();
        if comps.len() == nf.plane.group.len() {
            for (ci, comp) in comps.iter().enumerate() {
                if nf.plane.group[ci] != nf.plane.main {
                    continue;
                }
                for &i in comp {
                    let it = items[i];
                    if it.kind == IK::Hole {
                        continue;
                    }
                    if let Some(li) = it.layer.and_then(|ol| g.lmap.iter().position(|&x| x == ol)) {
                        tree.extend(g.copper_cells(it, li));
                    }
                }
            }
        }
        if let Some(j) = self.joined.get(&net) {
            tree.extend(j.iter().cloned());
        }
        let w = self.widths[&net][0];
        let mut vcache: BTreeMap<usize, Option<(f64, f64)>> = BTreeMap::new();
        let fill_layers = self.fs.fill_layers(&net);
        let srcset: BTreeSet<usize> = src.iter().cloned().collect();
        let mut tgt = |this: &mut Self, u: usize| -> u8 {
            if srcset.contains(&u) {
                return 0;
            }
            if tree.contains(&u) {
                return 1;
            }
            let (l, y, x) = g.unflat(u);
            let xy = g.xy(y, x);
            let ol = g.lmap[l];
            if fill_layers.contains(&ol) && this.fs.inside(&net, ol, xy) {
                if !this.spend(2) {
                    return 0;
                }
                let added = &this.added;
                let rules = &this.rules;
                let extra = |ll: usize, q: P, r: f64| added.knocks(rules, &net, ll, q, r);
                if this.fs.land(&this.obs, &this.rules, &net, xy, w / 2.0, this.t, Some(&[ol]), &extra).is_some() {
                    return 1;
                }
            }
            let c = y * g.nx + x;
            if !mz_via_ok(g, k, ni, c) {
                return 0;
            }
            let v = match vcache.get(&u) {
                Some(v) => *v,
                None => {
                    let v = this.via_target(g, &net, u);
                    vcache.insert(u, v);
                    v
                }
            };
            if v.is_some() {
                2
            } else {
                0
            }
        };
        let (path, how) = self.search(mz, k, ni, &src, None, f64::INFINITY, 10.0, &mut tgt)?;
        let &e = path.last()?;
        let (_, y, x) = g.unflat(e);
        let mut r = realise(g, k, &[path]);
        if how == 2 {
            let (vd, vdr) = vcache.get(&e).copied().flatten()?;
            let xy = g.xy(y, x);
            if !r.vias.iter().any(|v| v.xy == xy) {
                r.vias.push(NewVia { xy, d: vd, drill: vdr, layers: None });
            }
        }
        // the router's own layer-change vias: board-rule sizes
        let sizes = self.sizes[&net].clone();
        for v in r.vias.iter_mut() {
            if !sizes.iter().any(|s| (s.0 - v.d).abs() < 1e-9 && (s.1 - v.drill).abs() < 1e-9) {
                v.d = sizes[0].0;
                v.drill = sizes[0].1;
            }
        }
        if how == 1 && r.vias.is_empty() {
            // a track into a fill or onto main copper: no landing ring needed
            if !self.spend(CHECK_UNITS * r.segs.len() as u64 + 1) {
                return None;
            }
            let one: Routes = [(net.clone(), r.clone())].into_iter().collect();
            if !check_new_copper(&self.obs, &one, &self.rules).is_empty() {
                self.stat("route_rejected");
                return None;
            }
            let mine = route_items(&self.obs, &net, &r);
            let reach = self.obs.max_clr + self.obs.max_r;
            if !self.added.clear(&self.obs, &self.rules, &net, &mine, reach) {
                return None;
            }
            self.added.push(mine);
            let en = self.routes.entry(net).or_default();
            en.segs.extend(r.segs.iter().cloned());
            return Some(r);
        }
        if how == 1 {
            // layer-change vias of the router need no landing: commit with the plain checks
            let one: Routes = [(net.clone(), r.clone())].into_iter().collect();
            if self.route_slots_taken(&net, &r.vias) || !self.spend(CHECK_UNITS * (r.segs.len() + r.vias.len()) as u64) || !check_new_copper(&self.obs, &one, &self.rules).is_empty() {
                return None;
            }
            let mine = route_items(&self.obs, &net, &r);
            let reach = self.obs.max_clr + self.obs.max_r;
            if !self.added.clear(&self.obs, &self.rules, &net, &mine, reach) {
                return None;
            }
            self.added.push(mine);
            self.load_vias(&net, &r.vias);
            let en = self.routes.entry(net).or_default();
            en.segs.extend(r.segs.iter().cloned());
            en.vias.extend(r.vias.iter().cloned());
            return Some(r);
        }
        self.try_commit_route(&net, r.clone()).then_some(r)
    }

    fn finish(&mut self, phase: &str) -> Board {
        let open = self.demands.iter().filter(|d| !d.done).count();
        let mut ev = serde_json::json!({"phase": phase, "demands": self.demands.len(), "open": open, "sites": self.sites.len(), "out_of_budget": self.out_of_budget});
        for (k, v) in &self.stats {
            ev[*k] = serde_json::json!(v);
        }
        self.ctx.event(self.stage, "summary", ev);
        if self.routes.is_empty() {
            return self.b.clone();
        }
        // the exact check of everything together (the incremental checks should make this a no-op)
        let mut routes = std::mem::take(&mut self.routes);
        for r in routes.values_mut() {
            r.segs = general::split_at_junctions(&r.segs);
        }
        let bad = check_new_copper(&self.obs, &routes, &self.rules);
        if !bad.is_empty() {
            self.ctx.event(self.stage, "dropped", serde_json::json!({"nets": bad.keys().collect::<Vec<_>>()}));
        }
        routes.retain(|n, _| !bad.contains_key(n));
        self.b.apply(&Edits { engine: self.stage.into(), rip_mode: "none".into(), routes, no_merge: true, ..Default::default() })
    }
}

fn mz_via_ok(g: &Grid, k: usize, ni: i32, c: usize) -> bool {
    let v = g.vmask[k][c];
    v == crate::route::grid::FREE || v == ni
}

// ------------------------------------------------------------------------------------------- rip phase

/// Phase 6 (`fanout-v3-rip`): for each still open plane-net pad group, the cheapest via site whose only obstacles are
/// the tracks / vias of one small signal net; rip it, place the via, re-route it (kept only if unrouted drops).
fn rip_phase(b: &Board, ctx: &Ctx, stage: &str) -> anyhow::Result<Board> {
    let mut cur = b.clone();
    let mut tried: BTreeSet<(String, String)> = BTreeSet::new();
    let mut kept = 0usize;
    for _ in 0..RIP_MAX {
        if ctx.budget.exhausted() {
            break;
        }
        let Some((net, victim, route)) = rip_candidate(&cur, ctx, &tried) else { break };
        tried.insert((net.clone(), victim.clone()));
        let place = |rb: &Board, ctx: &Ctx, _nets: &[String]| -> anyhow::Result<Board> {
            let rules = ctx.rules(rb);
            let obs = ctx.ir::<Obstacles>(rb, &ObsParams::default());
            let one: Routes = [(net.clone(), route.clone())].into_iter().collect();
            ctx.budget.spend(CHECK_UNITS * 2);
            if !check_new_copper(&obs, &one, &rules).is_empty() {
                return Ok(rb.clone());
            }
            let placed = rb.try_apply(&Edits { engine: stage.into(), rip_mode: "none".into(), routes: one, no_merge: true, ..Default::default() })?;
            let c = crate::zoo::stages::complete::Complete::default();
            crate::zoo::algos::pathfinder_v1::route_board(&placed, ctx, &c.opts, None, Some(vec![victim.clone()]), crate::zoo::algos::pathfinder_v1::RANK, stage)
        };
        let out = crate::zoo::rip::transaction(&cur, ctx, std::slice::from_ref(&net), std::slice::from_ref(&victim), &place)?;
        if out.hex() != cur.hex() {
            kept += 1;
            cur = out;
        }
    }
    ctx.event(stage, "rip", serde_json::json!({"tried": tried.len(), "kept": kept}));
    Ok(cur)
}

/// The best rip candidate on board `b`: (zone net, signal net to rip, via + stub).
fn rip_candidate(b: &Board, ctx: &Ctx, tried: &BTreeSet<(String, String)>) -> Option<(String, String, NetRoute)> {
    let m = b.model();
    let open = score::fast(b, ctx);
    let kinds = derive::net_kinds(m);
    let rules = ctx.rules(b);
    let obs = ctx.ir::<Obstacles>(b, &ObsParams::default());
    let fs = ctx.ir::<FillSafe>(b, &FillSafeParams::default());
    let pads = m.pad_counts();
    let all: Vec<usize> = (0..obs.layers.len()).collect();
    let routing: BTreeSet<usize> = derive::routing_layers(m).iter().filter_map(|l| obs.layer_index(l)).collect();
    let locked: BTreeSet<&str> = m.tracks.iter().filter(|t| t.locked).filter_map(|t| t.uuid.as_deref()).chain(m.vias.iter().filter(|v| v.locked).filter_map(|v| v.uuid.as_deref())).collect();
    let rippable = |it: &Item| -> Option<String> {
        let ok = matches!(it.kind, IK::Track | IK::Via | IK::Hole)
            && it.refd.is_empty()
            && kinds.get(&it.net) == Some(&NetKind::Signal)
            && pads.get(&it.net).copied().unwrap_or(0) <= RIP_MAX_PADS
            && !it.tag.as_deref().map(|t| locked.contains(t)).unwrap_or(false);
        ok.then(|| it.net.clone())
    };
    let mut best: Option<(f64, String, String, NetRoute)> = None;
    for (net, nf) in &fs.nets {
        if !open.per_net.contains_key(net) || kinds.get(net) != Some(&NetKind::Plane) || nf.layers.is_empty() {
            continue;
        }
        let sizes = via_sizes(m, &rules, net);
        let Some(&(d, dr)) = sizes.first() else { continue };
        let w = widths(&rules, net)[0];
        let pn = &nf.plane;
        let step = (d + rules.clr(net, "")) / 3.0;
        for (ci, cp) in pn.cpads.iter().enumerate() {
            if pn.group[ci] == pn.main {
                continue;
            }
            for (key, centre) in cp {
                let Some((fr, num)) = key.rsplit_once('.') else { continue };
                let Some(it) = obs
                    .items
                    .iter()
                    .filter(|it| it.kind == IK::Pad && it.refd == fr && it.tag.as_deref() == Some(num) && it.layer.map(|l| routing.contains(&l)).unwrap_or(false))
                    .min_by(|a, b| dist(a.shape.centroid(), *centre).partial_cmp(&dist(b.shape.centroid(), *centre)).unwrap())
                    .filter(|it| dist(it.shape.centroid(), *centre) < 1e-3)
                else {
                    continue;
                };
                let l = it.layer.unwrap();
                let lname = obs.layers[l].clone();
                let cap = 2.0 * (d + rules.clr(net, ""));
                let n = (cap / step).ceil() as i64;
                let (cx, cy) = ((centre.0 / step).round() as i64, (centre.1 / step).round() as i64);
                for i in -n..=n {
                    for j in -n..=n {
                        if !ctx.budget.spend(1) {
                            return best.map(|b| (b.1, b.2, b.3));
                        }
                        let xy = ((cx + i) as f64 * step, (cy + j) as f64 * step);
                        let de = pad_dist(it, xy);
                        if de > cap || de <= 1e-9 && dist(xy, *centre) > 1e-9 {
                            continue;
                        }
                        let cost = de;
                        if best.as_ref().map(|b| cost >= b.0).unwrap_or(false) {
                            continue;
                        }
                        let none = |_: usize, _: P, _: f64| false;
                        if fs.land(&obs, &rules, net, xy, d / 2.0, rules.setup.get("min_track").copied().unwrap_or(0.1).max(1e-3), None, &none).is_none() {
                            continue;
                        }
                        ctx.budget.spend(CHECK_UNITS * 2);
                        let (_, vb) = obs.check_via(xy, d, dr, net, &all, &rules);
                        let (_, tb) = if de > 1e-9 { obs.check_track(*centre, xy, w, net, &lname, &rules) } else { (true, vec![]) };
                        let hits: Vec<&Item> = vb.into_iter().chain(tb).collect();
                        if hits.is_empty() {
                            continue; // free: the plain stages take it
                        }
                        let vs: BTreeSet<Option<String>> = hits.iter().map(|h| rippable(h)).collect();
                        if vs.len() != 1 {
                            continue;
                        }
                        let Some(Some(victim)) = vs.into_iter().next() else { continue };
                        if tried.contains(&(net.clone(), victim.clone())) {
                            continue;
                        }
                        // the edge / keep-outs must allow the via
                        if !obs.edge_ok(&Shape::Point(xy), d / 2.0) {
                            continue;
                        }
                        let mut r = NetRoute { segs: vec![], vias: vec![NewVia { xy, d, drill: dr, layers: None }] };
                        if de > 1e-9 {
                            r.segs.push(Seg { layer: lname.clone(), a: *centre, b: xy, w });
                        }
                        best = Some((cost, net.clone(), victim, r));
                    }
                }
            }
        }
    }
    best.map(|b| (b.1, b.2, b.3))
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::zoo::fixtures;

    #[test]
    fn via_sizes_follow_the_board_rules() {
        let mut m = fixtures::ball_field();
        let rules = Rules::new(&m, &crate::config::Config::default());
        // class 0.6 / 0.3, board minimum 0.4 / 0.2 (no annular minimum)
        assert_eq!(via_sizes(&m, &rules, "GND"), vec![(0.6, 0.3), (0.4, 0.2)]);
        m.rules.insert("min_annular".into(), 0.15);
        let rules = Rules::new(&m, &crate::config::Config::default());
        // 0.3 + 2 x 0.15 = 0.6; the minimum via grows to 0.2 + 0.3 = 0.5
        assert_eq!(via_sizes(&m, &rules, "GND"), vec![(0.6, 0.3), (0.5, 0.2)]);
        m.dru = crate::rules::parse_dru("(version 1)(rule v (constraint via_diameter (min 0.55mm)))");
        let rules = Rules::new(&m, &crate::config::Config::default());
        assert_eq!(via_sizes(&m, &rules, "GND"), vec![(0.6, 0.3), (0.55, 0.2)]);
        for (d, dr) in via_sizes(&m, &rules, "GND") {
            assert!(d >= 0.55 && dr >= 0.2 && (d - dr) / 2.0 >= 0.15 - 1e-9);
        }
    }

    #[test]
    fn joins_the_ball_field_plane_within_the_rules() {
        let b = Board::new(fixtures::ball_field());
        let ctx = Ctx::plain(0);
        let before = score::fast(&b, &ctx);
        assert!(before.zone_unrouted > 0);
        let out = FanoutV3::plain().run(&b, &ctx).unwrap();
        let after = score::fast(&out, &ctx);
        assert_eq!(after.zone_unrouted, 0, "{:?}", after.per_net);
        let rules = ctx.rules(&b);
        for v in &out.model().vias {
            assert!(v.d >= 0.4 - 1e-9 && v.drill >= 0.2 - 1e-9, "via below the rules: {v:?}");
        }
        // legal against the input board
        let obs = ctx.ir::<Obstacles>(&b, &ObsParams::default());
        let mut routes = Routes::new();
        for v in &out.model().vias {
            routes.entry(v.net.clone()).or_default().vias.push(NewVia { xy: (v.x, v.y), d: v.d, drill: v.drill, layers: None });
        }
        assert!(check_new_copper(&obs, &routes, &rules).is_empty());
        // deterministic
        let again = FanoutV3::plain().run(&b, &Ctx::plain(0)).unwrap();
        assert_eq!(again.hex(), out.hex());
    }

    #[test]
    fn decap_gets_a_short_stub_and_bga_ball_a_via_in_pad() {
        // a BGA with GND balls over a GND plane on B.Cu, and a 0402-like decap next to it
        let mut m = escape::tests::bga_board(5, &|_, _| true, true);
        let gnd = "GND".to_string();
        m.nets.insert(gnd.clone(), serde_json::from_value(serde_json::json!({"class": "Default"})).unwrap());
        for (k, p) in m.footprints[0].pads.iter_mut().enumerate() {
            if k % 3 == 0 {
                p.net = gnd.clone();
            }
        }
        let cap: crate::model::Footprint = serde_json::from_value(serde_json::json!({"ref": "C9", "x": 20.0, "y": 15.0, "side": "F", "bbox": [19.3, 14.6, 20.7, 15.4],
            "pads": [{"num": "1", "net": "GND", "x": 19.5, "y": 15.0, "w": 0.6, "h": 0.6, "layers": ["F.Cu"], "type": "smd", "poly": [[19.2, 14.7], [19.8, 14.7], [19.8, 15.3], [19.2, 15.3]]},
                     {"num": "2", "net": "N0_0", "x": 20.5, "y": 15.0, "w": 0.6, "h": 0.6, "layers": ["F.Cu"], "type": "smd", "poly": [[20.2, 14.7], [20.8, 14.7], [20.8, 15.3], [20.2, 15.3]]}]})).unwrap();
        m.footprints.push(cap);
        m.zones = serde_json::from_value(serde_json::json!([{"net": "GND", "layers": ["B.Cu"], "name": "G", "outline": [{"outer": [[0, 0], [30, 0], [30, 30], [0, 30]]}],
            "fills": {"B.Cu": [{"outer": [[0.5, 0.5], [29.5, 0.5], [29.5, 29.5], [0.5, 29.5]], "holes": []}]}}])).unwrap();
        let b = Board::new(m);
        let sink = std::sync::Arc::new(crate::zoo::MemSink::default());
        let mut ctx = Ctx::plain(0);
        ctx.log = sink.clone();
        let before = score::fast(&b, &ctx).per_net.get("GND").copied().unwrap_or(0);
        assert!(before > 0);
        let out = FanoutV3::plain().run(&b, &ctx).unwrap();
        let after = score::fast(&out, &ctx).per_net.get("GND").copied().unwrap_or(0);
        assert_eq!(after, 0, "GND open {after}");
        let om = out.model();
        // the decap's via is close to its pad and not between its pads
        let v = om.vias.iter().filter(|v| v.net == "GND").min_by(|a, b| dist((a.x, a.y), (19.5, 15.0)).partial_cmp(&dist((b.x, b.y), (19.5, 15.0))).unwrap()).unwrap();
        assert!(dist((v.x, v.y), (19.5, 15.0)) < 1.2, "decap via at {:?}", (v.x, v.y));
        assert!(v.x <= 19.5 + 1e-9, "decap via towards the other pad: {:?}", (v.x, v.y));
        // inside the package: vias in the balls (centres)
        let balls: Vec<P> = om.footprints.iter().find(|f| f.reference == "U1").unwrap().pads.iter().filter(|p| p.net == "GND").map(|p| (p.x, p.y)).collect();
        let vip = om.vias.iter().filter(|v| balls.iter().any(|c| dist(*c, (v.x, v.y)) < 1e-6)).count();
        assert!(vip > 0, "no via in a ball: {:?}", sink.0.lock().unwrap());
    }

    #[test]
    fn metered_and_stops_on_a_tight_budget() {
        let b = Board::new(fixtures::ball_field());
        let ctx = Ctx::new(crate::config::Config::default(), 0, crate::zoo::Budget::new(1000, None));
        let out = FanoutV3::plain().run(&b, &ctx).unwrap();
        assert!(ctx.budget.used() <= 1050, "used {}", ctx.budget.used());
        let _ = out;
    }

    #[test]
    fn split_plane_pad_joins_the_small_piece() {
        let ctx = Ctx::plain(0);
        let fan = FanoutV3 { name: "fanout-v3".into(), rip: false, tracks: false };
        let b = Board::new(fixtures::split_plane(true));
        let before = score::fast(&b, &ctx).unrouted;
        let out = fan.run(&b, &ctx).unwrap();
        assert_eq!(score::fast(&out, &ctx).unrouted, before - 1);
        let (_, ev) = crate::zoo::guard::legality(&b, &out, &ctx.rules(&out));
        assert!(ev.is_empty(), "{ev:?}");
        // pad-less island: nothing to join
        let b2 = Board::new(fixtures::split_plane(false));
        let out2 = fan.run(&b2, &ctx).unwrap();
        assert_eq!(score::fast(&out2, &ctx).unrouted, score::fast(&b2, &ctx).unrouted);
    }
}
