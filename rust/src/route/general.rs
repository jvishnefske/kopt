//! General router (port of kopt/route/general.py): negotiated congestion (PathFinder) on a half-pitch 3D grid,
//! exact realisation check, anytime checkpoint of the best legal partial routing.
//!
//! Per iteration: (re)route nets that are unrouted / in conflict / failed the exact check; conflicts raise
//! history; the conflict-free subset is realised (merged 0/45/90 segments + through vias) and checked exactly
//! (obstacles::check_new_copper); violators get forbidden cells (fixed copper) or history (net-net);
//! Runner.offer(metrics) checkpoints the edits when the rank key improves.

use regex::Regex;
use serde::{Deserialize, Serialize};
use serde_json::{json, Value};
use std::collections::{BTreeMap, BTreeSet, HashMap, HashSet};
use std::time::Instant;

use super::conn;
use super::diagnose::{iter_stats, net_record, Diag};
use super::diffpair;
use super::grid::{kernel, Grid, BLOCK};
use super::pathfinder::{KSel, Kernel, Params, State};
use crate::config::net_match;
use crate::geom::{merge_collinear, snap, Shape, P};
use crate::model::Model;
use crate::obstacles::{check_new_copper, Item, Kind, NetRoute, NewVia, Obstacles, Reason, RipItem, Routes, Seg};
use crate::rank::Metrics;
use crate::rules::Rules;
use crate::runner::Runner;

#[derive(Clone, Debug, Serialize, Deserialize)]
#[serde(default)]
pub struct RouteOpts {
    pub nets: Option<String>,
    pub netclass: Vec<String>,
    pub skip_nets: Option<String>,
    pub include_zone_nets: bool,
    pub rip: String,
    pub layers: Option<String>,
    pub pitch: Option<f64>,
    pub via_cost: f64,
    pub layer_dirs: Option<String>,
    pub iterations: usize,
    pub pres_fac: f64,
    pub pres_growth: f64,
    pub hist_fac: f64,
    pub bend_cost: f64,
    /// hard limit on vias attributed to one pad (a via counts for a same-net pad when it lies within VIA_IN_PAD_MM of its outline)
    pub max_vias_per_pad: usize,
    /// seeds the net-order jitter and the ant walks (no other randomness in the search)
    pub seed: u64,
    /// grow each connection with ant-colony walks first (falls back to PathFinder when no ant reaches a target)
    pub aco: bool,
    pub aco_ants: usize,
    /// conflict legalizer: `drop-all` (every net in conflict is dropped) or `mis` (greedy drop of the highest-degree
    /// conflict node until no overused cell is left; DESIGN-AUTOROUTER section 12)
    pub legalizer: String,
    /// collect the step-0 diagnostics (reason classes, conflict graph, stage timings) into RouteResult::diag
    pub diagnose: bool,
    /// remove existing copper of no value before routing (audit-copper prune set: floating, dangling and a joint
    /// set of redundant items; KiCad connectivity unchanged). Emitted as `rip_uuids` (DESIGN-AUTOROUTER section 13)
    pub prune: bool,
    /// nets routed first (in this order) before the rest of `net_order` (`--rip blockers`: the failed nets whose
    /// FreeCopper path was found, then the ripped nets)
    pub first: Vec<String>,
    /// stop this route() call after this many seconds (0 = only the runner's limit); one round of `--rip blockers`
    pub round_s: f64,
    /// `--rip blockers`: probe the failed nets with FreeCopper at the end of the call (RouteResult::blockers)
    pub probe_blockers: bool,
    /// time budget of that probe, s (0 = no limit)
    pub probe_s: f64,
    /// stop this route() call after this many iterations (0 = no limit): a round of `--rip blockers` that does not
    /// depend on the machine's speed
    pub round_iters: usize,
    /// nets known to have no path on this call's masks (`--rip blockers --blocker-skip-dead`: they failed in the
    /// round before and none of their blockers was ripped since): not searched, counted as failed
    pub skip: Vec<String>,
    /// route a net as far as it goes when some of its terminals are walled in (each connection counts in KiCad)
    pub partial: bool,
    /// completion pass of the legalizer: every routed net the conflict legalizer drops is routed once more with the
    /// kept nets' copper as walls; those that find a path are kept too
    pub complete: bool,
    /// fly-by / point-to-point topology per net (`[[bus]]`, `zoo/stages/bus.rs`): the footprint references in chain
    /// order. Such a net is routed as a chain of legs between consecutive terminal components (the pads of the
    /// first reference, then the next ...; pads of other footprints, e.g. terminations, last), never as a tree:
    /// the copper of the earlier legs is a wall for the later ones except within `Chain::stub` of the terminals
    /// of the leg. Empty (the default): every net is a tree, as before.
    #[serde(skip_serializing_if = "BTreeMap::is_empty")]
    pub chains: BTreeMap<String, Chain>,
    /// per net: the copper layers it may put tracks on (vias still pass the others); a net not listed: every
    /// routing layer (`[[bus]] layers`)
    #[serde(skip_serializing_if = "BTreeMap::is_empty")]
    pub net_layers: BTreeMap<String, Vec<String>>,
}

/// What `Router::route_chain` found for one net.
struct ChainRoute {
    paths: Vec<Vec<usize>>,
    own: Vec<usize>,
    groups: usize,
    ok: bool,
}

/// The topology of a chain net (`RouteOpts::chains`).
#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct Chain {
    /// footprint references in chain order
    pub refs: Vec<String>,
    /// mm around a chain terminal within which a later leg may touch an earlier one (the stub at that terminal)
    pub stub: f64,
}

impl Default for RouteOpts {
    fn default() -> Self {
        RouteOpts {
            nets: None,
            netclass: vec![],
            skip_nets: None,
            include_zone_nets: false,
            rip: "none".into(),
            layers: None,
            pitch: None,
            via_cost: 10.0,
            layer_dirs: None,
            iterations: 60,
            pres_fac: 0.5,
            pres_growth: 1.6,
            hist_fac: 1.0,
            bend_cost: 0.3,
            max_vias_per_pad: 1,
            seed: 0,
            aco: false,
            aco_ants: 16,
            legalizer: "mis".into(),
            diagnose: false,
            prune: false,
            first: vec![],
            round_s: 0.0,
            probe_blockers: false,
            probe_s: 30.0,
            round_iters: 0,
            skip: vec![],
            partial: false,
            complete: false,
            chains: BTreeMap::new(),
            net_layers: BTreeMap::new(),
        }
    }
}

/// Nets chosen by --nets / --netclass / --skip-nets (>= 2 pads; zone nets skipped unless included).
pub fn select_nets(m: &Model, o: &RouteOpts) -> Vec<String> {
    let pads = m.pad_counts();
    let zn = m.zone_nets();
    let r = o.nets.as_deref().and_then(|p| crate::config::rx(p).ok());
    let sk = o.skip_nets.as_deref().and_then(|p| crate::config::rx(p).ok());
    let mut out = vec![];
    for (n, info) in &m.nets {
        if pads.get(n).copied().unwrap_or(0) < 2 {
            continue;
        }
        if let Some(r) = &r {
            if !net_match(r, n) {
                continue;
            }
        }
        if !o.netclass.is_empty() && !o.netclass.contains(&info.class) {
            continue;
        }
        if let Some(s) = &sk {
            if net_match(s, n) {
                continue;
            }
        }
        if zn.contains(n) && !o.include_zone_nets {
            continue;
        }
        out.push(n.clone());
    }
    out
}

/// --rip none | existing | area:x0,y0,x1,y1  -> predicate on existing copper of selected nets.
pub fn rip_predicate(mode: &str, nets: &[String]) -> Box<dyn Fn(RipItem) -> bool> {
    let set: HashSet<String> = nets.iter().cloned().collect();
    match mode {
        // blockers: existing copper is kept; the nets to rip are chosen per round and removed by uuid
        "none" | "" | "blockers" => Box::new(|_| false),
        "existing" => Box::new(move |it| match it {
            RipItem::Track(t) => set.contains(&t.net) && !t.locked,
            RipItem::Via(v) => set.contains(&v.net) && !v.locked,
        }),
        m if m.starts_with("area:") => {
            let v: Vec<f64> = m[5..].split(',').filter_map(|x| x.parse().ok()).collect();
            let (x0, y0, x1, y1) = (v[0], v[1], v[2], v[3]);
            let ins = move |p: P| x0 <= p.0 && p.0 <= x1 && y0 <= p.1 && p.1 <= y1;
            Box::new(move |it| match it {
                RipItem::Track(t) => set.contains(&t.net) && !t.locked && ins(t.a) && ins(t.b),
                RipItem::Via(v) => set.contains(&v.net) && !v.locked && ins((v.x, v.y)),
            })
        }
        other => panic!("--rip: unknown mode {}", other),
    }
}

/// `base` or the item's uuid is in `uuids` (existing copper removed by uuid: --prune, --rip blockers)
pub fn rip_with_uuids(base: Box<dyn Fn(RipItem) -> bool>, uuids: std::sync::Arc<HashSet<String>>) -> Box<dyn Fn(RipItem) -> bool> {
    Box::new(move |it| {
        let u = match &it {
            RipItem::Track(t) => t.uuid.as_ref(),
            RipItem::Via(v) => v.uuid.as_ref(),
        };
        if u.map(|u| uuids.contains(u)).unwrap_or(false) {
            return true;
        }
        base(it)
    })
}

/// Edits file: what the python side applies with kopt.writer (rip, moves, new copper).
#[derive(Clone, Debug, Default, Serialize, Deserialize)]
pub struct Edits {
    pub engine: String,
    pub rip_nets: Vec<String>,
    pub rip_mode: String,
    #[serde(default)]
    pub rip_uuids: Vec<String>,
    #[serde(default)]
    pub moves: Vec<Move>,
    #[serde(default)]
    pub copper_moves: Vec<CopperMove>,
    pub routes: Routes,
    #[serde(default)]
    pub outline: Option<[f64; 4]>,
    #[serde(default)]
    pub metrics: Metrics,
    /// the segments are final: the writer must not merge collinear neighbours again (junction splits would be lost)
    #[serde(default)]
    pub no_merge: bool,
}

#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct Move {
    #[serde(rename = "ref")]
    pub reference: String,
    pub x: f64,
    pub y: f64,
    pub rot: f64,
    pub side: String,
}

/// translate an existing track/via (by uuid) with its body
#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct CopperMove {
    pub uuid: String,
    pub dx: f64,
    pub dy: f64,
}

/// A via counts for a same-net pad when it lies within this distance of the pad outline (same as E1 / viapad.py).
pub const VIA_IN_PAD_MM: f64 = 0.3;

/// One pad as the router sees it: identity `refd:num`, centroid, outline bbox grown by VIA_IN_PAD_MM.
#[derive(Clone, Debug)]
pub struct PadSite {
    pub key: String,
    pub c: P,
    pub ext: (f64, f64, f64, f64),
}

/// net -> its pads (deduplicated per footprint pad, so a pad with copper on two layers counts once)
pub type PadSites = HashMap<String, Vec<PadSite>>;

pub fn pad_sites(obs: &Obstacles) -> PadSites {
    let mut out: PadSites = HashMap::new();
    let mut seen: HashSet<String> = HashSet::new();
    for it in &obs.items {
        if it.kind != Kind::Pad {
            continue;
        }
        let key = format!("{}:{}", it.refd, it.tag.clone().unwrap_or_default());
        if !seen.insert(key.clone()) {
            continue;
        }
        let (x0, y0, x1, y1) = it.shape.bbox();
        let e = VIA_IN_PAD_MM;
        out.entry(it.net.clone()).or_default().push(PadSite { key, c: it.shape.centroid(), ext: (x0 - e, y0 - e, x1 + e, y1 + e) });
    }
    out
}

/// Vias of one net attributed to pads: (pad index, vias). A via is attributed to the nearest same-net pad
/// whose grown outline contains it; vias away from every pad (mid-route) are not attributed.
pub fn pad_loads(pads: &PadSites, net: &str, vias: &[P]) -> Vec<(usize, Vec<P>)> {
    let Some(ps) = pads.get(net) else { return vec![] };
    let mut load: BTreeMap<usize, Vec<P>> = BTreeMap::new();
    for &v in vias {
        let best = ps
            .iter()
            .enumerate()
            .filter(|(_, p)| v.0 >= p.ext.0 && v.0 <= p.ext.2 && v.1 >= p.ext.1 && v.1 <= p.ext.3)
            .min_by(|a, b| crate::geom::dist(v, a.1.c).partial_cmp(&crate::geom::dist(v, b.1.c)).unwrap());
        if let Some((i, _)) = best {
            load.entry(i).or_default().push(v);
        }
    }
    load.into_iter().collect()
}

/// Pads of `net` with more than `limit` vias attributed: (pad key, its vias).
pub fn pad_overs(pads: &PadSites, net: &str, vias: &[P], limit: usize) -> Vec<(String, Vec<P>)> {
    let ps = match pads.get(net) {
        Some(p) => p,
        None => return vec![],
    };
    pad_loads(pads, net, vias).into_iter().filter(|(_, v)| v.len() > limit).map(|(i, v)| (ps[i].key.clone(), v)).collect()
}

/// Deterministic hash of (seed, net name) into [0, 1). Used only to jitter the net order.
fn unit_hash(seed: u64, name: &str) -> f64 {
    let mut h: u64 = 0xcbf2_9ce4_8422_2325 ^ seed.wrapping_mul(0x9E37_79B9_7F4A_7C15);
    for b in name.bytes() {
        h ^= b as u64;
        h = h.wrapping_mul(0x0100_0000_01b3);
    }
    h ^= h >> 30;
    h = h.wrapping_mul(0xbf58_476d_1ce4_e5b9);
    h ^= h >> 27;
    h = h.wrapping_mul(0x94d0_49bb_1331_11eb);
    h ^= h >> 31;
    (h >> 11) as f64 / (1u64 << 53) as f64
}

/// Routing order for `nets`: short nets first (pad bbox half perimeter), each perturbed by up to +10 % from
/// (seed, name); ties broken by name. A differential pair's two nets are placed back to back.
pub fn net_order(m: &Model, nets: &[String], seed: u64) -> Vec<String> {
    let mut hp: HashMap<&str, (f64, f64, f64, f64)> = HashMap::new();
    for f in &m.footprints {
        for p in &f.pads {
            let e = hp.entry(p.net.as_str()).or_insert((f64::INFINITY, f64::NEG_INFINITY, f64::INFINITY, f64::NEG_INFINITY));
            e.0 = e.0.min(p.x);
            e.1 = e.1.max(p.x);
            e.2 = e.2.min(p.y);
            e.3 = e.3.max(p.y);
        }
    }
    let score = |n: &str| {
        let base = hp.get(n).map(|e| (e.1 - e.0) + (e.3 - e.2)).unwrap_or(0.0);
        base * (1.0 + 0.1 * unit_hash(seed, n))
    };
    let mut order: Vec<String> = nets.to_vec();
    order.sort_by(|a, b| score(a).partial_cmp(&score(b)).unwrap().then_with(|| a.cmp(b)));
    let sel: HashSet<&str> = nets.iter().map(|s| s.as_str()).collect();
    let mut partner: HashMap<String, String> = HashMap::new();
    for (p, n) in diffpair::detect(nets) {
        if sel.contains(p.as_str()) && sel.contains(n.as_str()) {
            partner.insert(p.clone(), n.clone());
            partner.insert(n, p);
        }
    }
    let mut out: Vec<String> = vec![];
    let mut placed: HashSet<String> = HashSet::new();
    for n in order {
        if placed.contains(&n) {
            continue;
        }
        if let Some(q) = partner.get(&n).cloned() {
            if placed.insert(n.clone()) {
                out.push(n);
            }
            if placed.insert(q.clone()) {
                out.push(q);
            }
        } else {
            placed.insert(n.clone());
            out.push(n);
        }
    }
    out
}

pub struct Router {
    pub g: Grid,
    pub st: State,
    pub kt: Kernel,
    pub kvt: Kernel,
    pub kvv: Kernel,
    pub khh: Kernel,
    /// region kernels (track-track, via-track, via-via) between narrow region copper; None without regions
    pub kr: Option<(Kernel, Kernel, Kernel)>,
    /// global minus region kernels: the ring where narrow copper conflicts only with wide copper
    pub kd: Option<(Kernel, Kernel, Kernel)>,
    pub hh_back: usize,
    pub dirs: Vec<u8>,
    pub dirpen: f64,
    pub bendpen: f64,
    pub via_cost: f64,
    pub pres: f64,
    pub growth: f64,
    pub hist_fac: f64,
    pub comps: HashMap<String, Vec<Vec<usize>>>,
    pub stub: HashMap<String, HashMap<usize, P>>,
    pub ncomp0: HashMap<String, usize>,
    pub forbid: HashMap<String, HashSet<usize>>,
    pub forbid_v: HashMap<String, HashSet<usize>>,
    pub nets: Vec<String>,
    pub paths: HashMap<String, Vec<Vec<usize>>>,
    pub cells: HashMap<String, Vec<usize>>,
    pub vias: HashMap<String, Vec<usize>>,
    pub routed: HashMap<String, bool>,
    pub widths: HashMap<String, (f64, f64, f64)>,
    pub unreachable: Vec<String>,
    /// per net: refdes of the pads in components that have no usable cell
    pub unusable_refd: HashMap<String, Vec<String>>,
    pub pads: PadSites,
    pub max_pads: usize,
    /// ant colony: pheromone per grid cell (flat index as in Grid::flat), rng state, counters
    pub aco: bool,
    pub aco_ants: usize,
    pub ph: Vec<f32>,
    pub rng: u64,
    pub aco_hits: usize,
    pub aco_fallbacks: usize,
    /// searches give up at this instant (`st.aborted`): the run's time limit, or a probe's budget
    pub deadline: Option<Instant>,
    /// `--partial`: a net whose terminal components cannot all be joined (some are walled in) is routed as far as
    /// it goes; `missing[n]` = connections that route leaves open
    pub partial: bool,
    pub missing: HashMap<String, usize>,
    pocket: HashMap<String, Vec<i32>>,
    /// searches treat other nets' committed copper as walls and stay in the window (completion pass)
    pub hard: bool,
    /// work-unit meter of every search (zoo budget; `Runner::meter`); None = unmetered
    pub meter: Option<std::sync::Arc<crate::zoo::budget::Budget>>,
    /// chain nets (`RouteOpts::chains`): per net, the chain rank of each terminal component (index as in `comps`)
    /// and the stub radius in grid cells
    pub chain: HashMap<String, (Vec<usize>, i64)>,
    /// `RouteOpts::net_layers` per class-free net name: allowed grid layers
    pub net_layers: HashMap<String, Vec<bool>>,
    /// the allowed layers of the net `route_net` is routing (empty: all)
    cur_layers: Vec<bool>,
}

/// A terminal component whose flood stays under this many cells is walled in (`Router::pockets`).
pub const POCKET_CAP: usize = 4000;

/// What a later `--rip blockers` round takes over from an earlier one: the congestion history and the routed paths.
#[derive(Clone)]
pub struct RouterState {
    pub dims: (usize, usize, usize),
    pub hist: Vec<f32>,
    pub paths: HashMap<String, Vec<Vec<usize>>>,
    pub cells: HashMap<String, Vec<usize>>,
    pub vias: HashMap<String, Vec<usize>>,
    pub missing: HashMap<String, usize>,
}

impl Router {
    pub fn snapshot(&self) -> RouterState {
        let routed: Vec<&String> = self.nets.iter().filter(|n| self.routed[*n]).collect();
        RouterState {
            dims: (self.g.l, self.g.ny, self.g.nx),
            hist: self.st.hist.clone(),
            paths: routed.iter().map(|n| ((*n).clone(), self.paths[*n].clone())).collect(),
            cells: routed.iter().map(|n| ((*n).clone(), self.cells[*n].clone())).collect(),
            vias: routed.iter().map(|n| ((*n).clone(), self.vias[*n].clone())).collect(),
            missing: self.missing.clone(),
        }
    }

    /// Take over the history of `s` and, with `paths`, the routed paths of every net not in `skip` (nets whose
    /// terminals changed since: the newly ripped ones). The grid must have the same shape. Returns the nets adopted.
    pub fn adopt(&mut self, s: &RouterState, skip: &HashSet<String>, paths: bool) -> usize {
        if s.dims != (self.g.l, self.g.ny, self.g.nx) {
            return 0;
        }
        self.st.hist.copy_from_slice(&s.hist);
        let mut n_ad = 0;
        if paths {
            for n in self.nets.clone() {
                if skip.contains(&n) || self.routed[&n] {
                    continue;
                }
                if let Some(p) = s.paths.get(&n) {
                    self.paths.insert(n.clone(), p.clone());
                    self.cells.insert(n.clone(), s.cells[&n].clone());
                    self.vias.insert(n.clone(), s.vias[&n].clone());
                    if let Some(k) = s.missing.get(&n) {
                        self.missing.insert(n.clone(), *k);
                    }
                    self.commit(&n, 1);
                    self.routed.insert(n.clone(), true);
                    n_ad += 1;
                }
            }
        }
        n_ad
    }
}

impl Router {
    pub fn new(m: &Model, rules: &Rules, obs: &Obstacles, nets: &[String], layers: &[String], o: &RouteOpts, bbox: [f64; 4]) -> Router {
        let mut g = Grid::new(bbox, rules, obs, nets, layers, o.pitch);
        if !rules.via_type_ok("through") {
            for vm in g.vmask.iter_mut() {
                vm.iter_mut().for_each(|v| *v = BLOCK);
            }
        }
        let (kt, kvt, kvv) = g.kernels(rules);
        let kr = g.region_kernels(rules);
        let diff = |big: &Kernel, small: &Kernel| -> Kernel {
            let sm: HashSet<(i64, i64)> = small.iter().cloned().collect();
            big.iter().filter(|x| !sm.contains(x)).cloned().collect()
        };
        let kd = kr.as_ref().map(|r| (diff(&kt, &r.0), diff(&kvt, &r.1), diff(&kvv, &r.2)));
        let dr = g.classes.iter().map(|c| c.via_drill).fold(0.0, f64::max);
        let khh = kernel((dr + rules.hole_to_hole) / g.p);
        let hh_back = ((dr + rules.hole_to_hole) / g.p).ceil() as usize * 2 + 2;
        let st = State::new(g.l, g.ny, g.nx);
        let mut dirs = vec![0u8; g.l];
        for t in o.layer_dirs.as_deref().unwrap_or("").split(',') {
            if let Some((ln, d)) = t.split_once('=') {
                if let Some(i) = g.layers.iter().position(|x| x == ln) {
                    dirs[i] = match d.trim().to_lowercase().as_str() {
                        "h" => 1,
                        "v" => 2,
                        _ => 0,
                    };
                }
            }
        }
        let mut by_net: HashMap<&str, Vec<&Item>> = HashMap::new();
        for it in &obs.items {
            if g.ni.contains_key(&it.net) {
                by_net.entry(&it.net).or_default().push(it);
            }
        }
        let mut r = Router {
            st,
            kt,
            kvt,
            kvv,
            khh,
            kr,
            kd,
            hh_back,
            dirs,
            dirpen: 0.5,
            bendpen: o.bend_cost,
            via_cost: o.via_cost,
            pres: o.pres_fac,
            growth: o.pres_growth,
            hist_fac: o.hist_fac,
            comps: HashMap::new(),
            stub: HashMap::new(),
            ncomp0: HashMap::new(),
            forbid: HashMap::new(),
            forbid_v: HashMap::new(),
            nets: vec![],
            paths: HashMap::new(),
            cells: HashMap::new(),
            vias: HashMap::new(),
            routed: HashMap::new(),
            widths: nets.iter().map(|n| (n.clone(), (rules.width(n), rules.via(n).0, rules.via(n).1))).collect(),
            unreachable: vec![],
            unusable_refd: HashMap::new(),
            pads: pad_sites(obs),
            max_pads: o.max_vias_per_pad,
            aco: o.aco,
            aco_ants: o.aco_ants.max(1),
            ph: if o.aco { vec![1.0f32; g.l * g.ny * g.nx] } else { vec![] },
            rng: o.seed.wrapping_mul(0x9E37_79B9_7F4A_7C15) | 1,
            aco_hits: 0,
            aco_fallbacks: 0,
            deadline: None,
            partial: o.partial,
            missing: HashMap::new(),
            pocket: HashMap::new(),
            hard: false,
            meter: None,
            chain: HashMap::new(),
            net_layers: HashMap::new(),
            cur_layers: vec![],
            g,
        };
        for (n, ls) in &o.net_layers {
            r.net_layers.insert(n.clone(), r.g.layers.iter().map(|l| ls.contains(l)).collect());
        }
        for n in nets {
            let items = by_net.get(n.as_str()).cloned().unwrap_or_default();
            let comps = conn::components(&items);
            let k = r.g.cls_of[n];
            let mut cells_out = vec![];
            let mut ranks = vec![];
            let order = o.chains.get(n);
            let mut stub = HashMap::new();
            for comp in &comps {
                let mut cs: BTreeSet<usize> = BTreeSet::new();
                for &i in comp {
                    let it = items[i];
                    if it.kind == Kind::Hole {
                        continue;
                    }
                    let li = match it.layer.and_then(|ol| r.g.lmap.iter().position(|&x| x == ol)) {
                        Some(li) => li,
                        None => continue,
                    };
                    let mut got: Vec<usize> = r.g.copper_cells(it, li).into_iter().filter(|&f| r.usable_k(k, f, n)).collect();
                    if got.is_empty() && it.kind == Kind::Pad {
                        got = r.nearest(it, li, k, n);
                        let c = it.shape.centroid();
                        for &f in &got {
                            stub.insert(f, (snap(c.0), snap(c.1)));
                        }
                    }
                    cs.extend(got);
                }
                if !cs.is_empty() {
                    cells_out.push(cs.into_iter().collect::<Vec<_>>());
                    if let Some(order) = order {
                        // the earliest chain footprint with a pad in the component; none (a termination): last
                        let rank = comp.iter().filter(|&&i| items[i].kind == Kind::Pad).filter_map(|&i| order.refs.iter().position(|r| *r == items[i].refd)).min();
                        ranks.push(rank.unwrap_or(order.refs.len()));
                    }
                } else {
                    let refds: BTreeSet<String> = comp.iter().map(|&i| items[i].refd.clone()).filter(|x| !x.is_empty()).collect();
                    r.unusable_refd.entry(n.clone()).or_default().extend(refds);
                }
            }
            let n0 = comps.len().saturating_sub(1);
            if n0 > 0 && cells_out.len() < comps.len() {
                r.unreachable.push(n.clone());
            }
            r.comps.insert(n.clone(), cells_out);
            if let Some(order) = order {
                let cells = (order.stub.max(0.0) / r.g.p).ceil() as i64;
                r.chain.insert(n.clone(), (ranks, cells));
            }
            r.stub.insert(n.clone(), stub);
            r.ncomp0.insert(n.clone(), n0);
        }
        r.nets = nets.iter().filter(|n| r.ncomp0[*n] > 0).cloned().collect();
        for n in r.nets.clone() {
            r.paths.insert(n.clone(), vec![]);
            r.cells.insert(n.clone(), vec![]);
            r.vias.insert(n.clone(), vec![]);
            r.routed.insert(n.clone(), false);
        }
        let _ = m;
        r
    }

    fn usable_k(&self, k: usize, f: usize, n: &str) -> bool {
        let v = self.g.mask[k][f];
        v == -1 || v == self.g.ni[n]
    }

    fn nearest(&self, it: &Item, li: usize, k: usize, n: &str) -> Vec<usize> {
        let c = it.shape.centroid();
        let (y, x) = self.g.cell_of(c.0, c.1);
        let (bx0, by0, bx1, by1) = it.shape.bbox();
        let rr = ((it.r + 2.0 * self.g.p + (bx1 - bx0).max(by1 - by0)) / self.g.p).ceil() as i64;
        let mut best: Option<(f64, usize)> = None;
        for dy in -rr..=rr {
            for dx in -rr..=rr {
                let (yy, xx) = (y + dy, x + dx);
                if yy < 0 || xx < 0 || yy >= self.g.ny as i64 || xx >= self.g.nx as i64 {
                    continue;
                }
                let f = self.g.flat(li, yy as usize, xx as usize);
                if self.usable_k(k, f, n) {
                    let p = self.g.xy(yy as usize, xx as usize);
                    let d = crate::geom::dist(p, c);
                    if best.map(|b| d < b.0).unwrap_or(true) {
                        best = Some((d, f));
                    }
                }
            }
        }
        best.map(|b| vec![b.1]).unwrap_or_default()
    }

    pub(crate) fn search(&mut self, k: usize, ni: i32, src: &[usize], tg: &[usize], full: bool) -> (Vec<usize>, bool) {
        let g = &self.g;
        let mut ys = vec![];
        let mut xs = vec![];
        for &f in src.iter().chain(tg) {
            let (_, y, x) = g.unflat(f);
            ys.push(y as i64);
            xs.push(x as i64);
        }
        let (ymin, ymax) = (*ys.iter().min().unwrap(), *ys.iter().max().unwrap());
        let (xmin, xmax) = (*xs.iter().min().unwrap(), *xs.iter().max().unwrap());
        let win = if full {
            [0, g.ny as i64 - 1, 0, g.nx as i64 - 1]
        } else {
            // the completion pass has only the window (no whole-grid retry): a wider one, 40 cells or half the extent
            let (m0, fr) = if self.hard { (40, 0.5) } else { (10, 0.25) };
            let my = m0.max((fr * (ymax - ymin) as f64) as i64);
            let mx = m0.max((fr * (xmax - xmin) as f64) as i64);
            [(ymin - my).max(0), (ymax + my).min(g.ny as i64 - 1), (xmin - mx).max(0), (xmax + mx).min(g.nx as i64 - 1)]
        };
        let (mut ty0, mut ty1, mut tx0, mut tx1) = (i64::MAX, i64::MIN, i64::MAX, i64::MIN);
        for &f in tg {
            let (_, y, x) = g.unflat(f);
            ty0 = ty0.min(y as i64);
            ty1 = ty1.max(y as i64);
            tx0 = tx0.min(x as i64);
            tx1 = tx1.max(x as i64);
        }
        let p = Params { pres: self.pres, via_cost: self.via_cost, dirs: &self.dirs, dirpen: self.dirpen, bendpen: self.bendpen, k_hh: &self.khh, hh_back: self.hh_back, narrow: &self.g.breg[k], rvia: &self.g.vreg[k], deadline: self.deadline, hard: self.hard, meter: self.meter.as_deref(), layers: &self.cur_layers };
        let (mask, vmask) = (&self.g.mask[k], &self.g.vmask[k]);
        self.st.search(mask, vmask, ni, src, win, [ty0, ty1, tx0, tx1], &p)
    }

    fn rand01(&mut self) -> f64 {
        // xorshift64*
        let mut x = self.rng;
        x ^= x >> 12;
        x ^= x << 25;
        x ^= x >> 27;
        self.rng = x;
        (x.wrapping_mul(0x2545_F491_4F6C_DD1D) >> 11) as f64 / (1u64 << 53) as f64
    }

    /// Ant-colony connection of the tree `src` to the target cells `tg` (ni = own net, k = its class).
    /// Each ant starts on a random tree cell and walks 4-neighbour and via moves, stepping only onto cells usable
    /// by this net and not occupied by another net's committed copper (occ_t / occ_v == 0). Choice is roulette on
    /// pheromone^1 * attraction^2 (attraction = 1 / (1 + cells to the target box)); visited cells are not revisited.
    /// The shortest ant that reaches a target wins and deposits pheromone on its cells.
    /// true when a via at plane index `pidx` would be inside the hole-to-hole radius of an existing or this-ant via
    fn via_too_close(&self, pidx: usize, mine: &[usize]) -> bool {
        let r = (self.hh_back / 2) as i64;
        let (ny, nx) = (self.g.ny as i64, self.g.nx as i64);
        let (py, px) = ((pidx / self.g.nx) as i64, (pidx % self.g.nx) as i64);
        let near = |q: usize| {
            let (qy, qx) = ((q / self.g.nx) as i64, (q % self.g.nx) as i64);
            (qy - py).abs() <= r && (qx - px).abs() <= r
        };
        if mine.iter().any(|&q| near(q)) {
            return true;
        }
        for dy in -r..=r {
            for dx in -r..=r {
                let (yy, xx) = (py + dy, px + dx);
                if yy < 0 || xx < 0 || yy >= ny || xx >= nx {
                    continue;
                }
                if self.st.occ_v[(yy * nx + xx) as usize] != 0 {
                    return true;
                }
            }
        }
        false
    }

    fn aco_connect(&mut self, net: &str, k: usize, ni: i32, src: &[usize], tg: &[usize]) -> Vec<usize> {
        // same-net pads as grid boxes: a via inside a box counts for that pad (as in pad_loads)
        let boxes: Vec<(usize, usize, usize, usize)> = self
            .pads
            .get(net)
            .map(|ps| {
                ps.iter()
                    .map(|p| {
                        let (y0, x0) = self.g.cell_of(p.ext.0, p.ext.1);
                        let (y1, x1) = self.g.cell_of(p.ext.2, p.ext.3);
                        (y0.max(0) as usize, x0.max(0) as usize, (y1.max(0) as usize).min(self.g.ny - 1), (x1.max(0) as usize).min(self.g.nx - 1))
                    })
                    .collect()
            })
            .unwrap_or_default();
        let mut pad_load = vec![0usize; boxes.len()];
        let over_pad = |pidx: usize, load: &[usize], nx: usize, cap: usize| {
            let (y, x) = (pidx / nx, pidx % nx);
            boxes.iter().enumerate().any(|(i, b)| y >= b.0 && y <= b.2 && x >= b.1 && x <= b.3 && load[i] >= cap)
        };
        let cap = self.max_pads;
        let (ny, nx, nl) = (self.g.ny, self.g.nx, self.g.l);
        let (mut ty0, mut ty1, mut tx0, mut tx1) = (i64::MAX, i64::MIN, i64::MAX, i64::MIN);
        for &f in tg {
            let (_, y, x) = self.g.unflat(f);
            ty0 = ty0.min(y as i64);
            ty1 = ty1.max(y as i64);
            tx0 = tx0.min(x as i64);
            tx1 = tx1.max(x as i64);
        }
        let max_steps = 3 * (ny + nx);
        let mut best: Vec<usize> = vec![];
        for _ in 0..self.aco_ants {
            let s0 = src[((self.rand01() * src.len() as f64) as usize).min(src.len() - 1)];
            let mut path = vec![s0];
            let mut seen: HashSet<usize> = HashSet::new();
            seen.insert(s0);
            let mut ok = self.st.tgt[s0] != 0;
            let mut cur = s0;
            // plane indices of vias this ant has placed (hole-to-hole is checked against these and occ_v)
            let mut vias_here: Vec<usize> = vec![];
            let mut steps = 0;
            while !ok && steps < max_steps {
                steps += 1;
                let (l, y, x) = self.g.unflat(cur);
                let mut cand: Vec<(usize, f64)> = Vec::with_capacity(6);
                let (yi, xi) = (y as i64, x as i64);
                let push = |this: &Self, nf: usize, via: bool, cand: &mut Vec<(usize, f64)>, seen: &HashSet<usize>| {
                    if seen.contains(&nf) {
                        return;
                    }
                    let (nl2, ny2, nx2) = this.g.unflat(nf);
                    let _ = nl2;
                    let d = (ty0 - ny2 as i64).max(0).max(ny2 as i64 - ty1).max((tx0 - nx2 as i64).max(0).max(nx2 as i64 - tx1)) as f64;
                    let eta = 1.0 / (1.0 + d);
                    let tau = this.ph[nf] as f64;
                    let w = tau * eta * eta * if via { 0.5 } else { 1.0 };
                    cand.push((nf, w));
                };
                for (dy, dx) in [(-1i64, 0i64), (1, 0), (0, -1), (0, 1)] {
                    let (yy, xx) = (yi + dy, xi + dx);
                    if yy < 0 || xx < 0 || yy >= ny as i64 || xx >= nx as i64 {
                        continue;
                    }
                    let nf = self.g.flat(l, yy as usize, xx as usize);
                    let m = self.g.mask[k][nf];
                    if (m == -1 || m == ni) && self.st.occ_t[nf] == 0 {
                        push(self, nf, false, &mut cand, &seen);
                    }
                }
                let pidx = y * nx + x;
                for nl2 in [l.wrapping_sub(1), l + 1] {
                    if nl2 >= nl {
                        continue;
                    }
                    if self.g.vmask[k][pidx] == BLOCK || self.st.occ_v[pidx] != 0 || self.via_too_close(pidx, &vias_here) || over_pad(pidx, &pad_load, nx, cap) {
                        continue;
                    }
                    let nf = self.g.flat(nl2, y, x);
                    let m = self.g.mask[k][nf];
                    if (m == -1 || m == ni) && self.st.occ_t[nf] == 0 {
                        push(self, nf, true, &mut cand, &seen);
                    }
                }
                let tot: f64 = cand.iter().map(|c| c.1).sum();
                if cand.is_empty() || !(tot > 0.0) {
                    break;
                }
                let mut r = self.rand01() * tot;
                let mut pick = cand[cand.len() - 1].0;
                for (nf, w) in &cand {
                    if r < *w {
                        pick = *nf;
                        break;
                    }
                    r -= w;
                }
                if self.g.unflat(pick).0 != l {
                    vias_here.push(pidx);
                    for (i, b) in boxes.iter().enumerate() {
                        if pidx / nx >= b.0 && pidx / nx <= b.2 && pidx % nx >= b.1 && pidx % nx <= b.3 {
                            pad_load[i] += 1;
                        }
                    }
                }
                path.push(pick);
                seen.insert(pick);
                cur = pick;
                ok = self.st.tgt[cur] != 0;
            }
            if ok && (best.is_empty() || path.len() < best.len()) {
                best = path;
            }
        }
        if !best.is_empty() {
            let len = best.len() as f32;
            for &f in &best {
                self.ph[f] += 1.0 / len;
            }
            self.aco_hits += 1;
        }
        best
    }

    pub fn route_net(&mut self, n: &str) -> bool {
        self.cur_layers = self.net_layers.get(n).cloned().unwrap_or_default();
        let ok = self.route_net_in(n);
        self.cur_layers.clear();
        ok
    }

    fn route_net_in(&mut self, n: &str) -> bool {
        let k = self.g.cls_of[n];
        let ni = self.g.ni[n];
        let mut saved: Vec<(bool, usize, i32)> = vec![];
        for &f in self.forbid.get(n).into_iter().flatten() {
            saved.push((true, f, self.g.mask[k][f]));
            self.g.mask[k][f] = BLOCK;
        }
        for &f in self.forbid_v.get(n).into_iter().flatten() {
            saved.push((false, f, self.g.vmask[k][f]));
            self.g.vmask[k][f] = BLOCK;
        }
        let mut own: Vec<usize> = vec![];
        let plane = self.g.ny * self.g.nx;
        // terminal components with their pocket id (-1: open area; see `pockets`), smallest first as before
        let pk = self.pockets(n);
        let mut order: Vec<usize> = (0..self.comps[n].len()).collect();
        order.sort_by_key(|&i| self.comps[n][i].len());
        let mut remaining: Vec<(Vec<usize>, i32)> = order.iter().map(|&i| (self.comps[n][i].clone(), pk[i])).collect();
        let n_comps = remaining.len();
        let mut ok = n_comps >= 2;
        let mut paths = vec![];
        // groups of terminal components this call leaves apart (1 = the net is connected)
        let mut groups = 0usize;
        // two components in different pockets (or one in a pocket, one outside) have no path: the net cannot be
        // completed. Without `partial` that is a failure, found without a search.
        if ok && !self.partial && remaining.iter().any(|c| c.1 != remaining[0].1) {
            ok = false;
        }
        if ok && self.chain.contains_key(n) {
            let c = self.route_chain(n, k, ni, &pk);
            (paths, groups, ok) = (c.paths, c.groups, c.ok);
            own.extend(c.own);
            remaining.clear();
        }
        while ok && !remaining.is_empty() {
            let (first, pid) = remaining.remove(0);
            let mut tree: HashSet<usize> = first.into_iter().collect();
            groups += 1;
            loop {
                // only components of the same pocket (or of the open area) can be reached from this tree
                let tg: Vec<usize> = remaining.iter().filter(|c| c.1 == pid).flat_map(|c| c.0.iter().cloned()).collect();
                if tg.is_empty() {
                    break;
                }
                for &f in &tg {
                    self.st.tgt[f] = 1;
                }
                let mut src: Vec<usize> = tree.iter().cloned().collect();
                src.sort();
                let mut path = vec![];
                if self.aco {
                    path = self.aco_connect(n, k, ni, &src, &tg);
                    if path.is_empty() {
                        self.aco_fallbacks += 1;
                    }
                }
                if path.is_empty() {
                    let (p0, touched) = self.search(k, ni, &src, &tg, false);
                    path = p0;
                    // the completion pass stays in the window: a walled net would flood the board every time
                    if path.is_empty() && touched && !self.hard {
                        path = self.search(k, ni, &src, &tg, true).0;
                    }
                }
                for &f in &tg {
                    self.st.tgt[f] = 0;
                }
                if path.is_empty() {
                    // this tree reaches none of them; with `partial` the others may still join each other
                    if !self.partial || self.st.aborted {
                        ok = false;
                    }
                    break;
                }
                let end = *path.last().unwrap();
                let j = remaining.iter().position(|c| c.0.contains(&end)).unwrap();
                tree.extend(path.iter().cloned());
                tree.extend(remaining[j].0.iter().cloned());
                remaining.remove(j);
                for w in path.windows(2) {
                    if w[0] / plane != w[1] / plane {
                        let f2 = w[0] % plane;
                        self.st.own_vtmp[f2] += 1;
                        own.push(f2);
                    }
                }
                paths.push(path);
            }
        }
        if ok && paths.is_empty() {
            ok = false;
        }
        if ok {
            let term: HashSet<usize> = self.comps[n].iter().flatten().cloned().collect();
            let mut cells: Vec<usize> = paths.iter().flatten().cloned().filter(|f| !term.contains(f)).collect();
            cells.sort();
            cells.dedup();
            let mut vias = own.clone();
            vias.sort();
            vias.dedup();
            self.paths.insert(n.to_string(), paths);
            self.cells.insert(n.to_string(), cells);
            self.vias.insert(n.to_string(), vias);
            // connections this route leaves open: between its groups, and to components without a usable cell
            let unusable = (self.ncomp0[n] + 1).saturating_sub(n_comps);
            self.missing.insert(n.to_string(), if self.partial { groups.saturating_sub(1) + unusable } else { 0 });
        }
        for f2 in own {
            self.st.own_vtmp[f2] = 0;
        }
        for (t, f, v) in saved {
            if t {
                self.g.mask[k][f] = v;
            } else {
                self.g.vmask[k][f] = v;
            }
        }
        ok
    }

    /// Completion pass (`--complete`): `kept` are the routed nets the conflict legalizer keeps. Every other routed
    /// net (in `order`) is taken off the board and routed again with the copper of the kept nets as walls (window
    /// search only). A net that finds a path joins `kept` and leaves `conf`; one that does not gets its old path
    /// back, so the negotiation goes on from where it was. Returns the number of nets completed.
    pub fn complete(&mut self, order: &[String], kept: &mut Vec<String>, conf: &mut BTreeSet<String>) -> usize {
        let keep: HashSet<&String> = kept.iter().collect();
        let mut once: HashSet<&String> = HashSet::new();
        let dropped: Vec<String> = order.iter().filter(|n| self.routed.get(*n) == Some(&true) && !keep.contains(*n) && once.insert(*n)).cloned().collect();
        if dropped.is_empty() {
            return 0;
        }
        let mut old: HashMap<String, (Vec<Vec<usize>>, Vec<usize>, Vec<usize>, Option<usize>)> = HashMap::new();
        for n in &dropped {
            self.commit(n, -1);
            self.routed.insert(n.clone(), false);
            old.insert(n.clone(), (self.paths[n].clone(), self.cells[n].clone(), self.vias[n].clone(), self.missing.get(n).copied()));
        }
        let mut done = 0;
        let mut failed: Vec<String> = vec![];
        self.hard = true;
        for n in &dropped {
            let full_before = old[n].3.unwrap_or(0);
            if self.route_net(n) && self.missing.get(n).copied().unwrap_or(0) <= full_before {
                self.commit(n, 1);
                self.routed.insert(n.clone(), true);
                kept.push(n.clone());
                conf.remove(n);
                done += 1;
            } else {
                failed.push(n.clone());
            }
            self.st.aborted = false;
        }
        self.hard = false;
        for n in failed {
            let (p, c, v, m) = old.remove(&n).unwrap();
            self.paths.insert(n.clone(), p);
            self.cells.insert(n.clone(), c);
            self.vias.insert(n.clone(), v);
            match m {
                Some(k) => self.missing.insert(n.clone(), k),
                None => self.missing.remove(&n),
            };
            self.commit(&n, 1);
            self.routed.insert(n.clone(), true);
        }
        done
    }

    /// Chain mode of `route_net` (`RouteOpts::chains`): the terminal components in chain order (rank, then index),
    /// one leg from each to the next. The source of a leg is the previous terminal alone (never the copper of the
    /// earlier legs), and that copper, grown by the track / via exclusion kernels, is walled off for the later legs
    /// except within the chain's stub radius of the leg's own terminals, so the net stays a chain with stubs of at most
    /// that length. A leg that finds no path ends the chain there (`partial`: the next leg starts at the next
    /// terminal). Returns the legs, the via cells they use, the number of groups left apart (1 = connected) and
    /// whether the net counts as routed.
    fn route_chain(&mut self, n: &str, k: usize, ni: i32, pk: &[i32]) -> ChainRoute {
        let (mut paths, mut own, mut ok) = (vec![], vec![], true);
        let plane = self.g.ny * self.g.nx;
        let (nx, ny, nl) = (self.g.nx as i64, self.g.ny as i64, self.g.l);
        let (rank, stub_cells) = self.chain[n].clone();
        let comps = self.comps[n].clone();
        let mut ord: Vec<usize> = (0..comps.len()).collect();
        ord.sort_by_key(|&i| (rank[i], i));
        let all_term: HashSet<usize> = comps.iter().flatten().cloned().collect();
        // cells set to BLOCK for the later legs (flat index, old mask value); via cells likewise
        let mut saved_t: Vec<(usize, i32)> = vec![];
        let mut saved_v: Vec<(usize, i32)> = vec![];
        let mut groups = 1usize;
        for w in 1..ord.len() {
            let (a, b) = (ord[w - 1], ord[w]);
            let src: Vec<usize> = comps[a].clone();
            let tg: Vec<usize> = comps[b].clone();
            if pk[a] != pk[b] && (pk[a] >= 0 || pk[b] >= 0) {
                groups += 1;
                continue;
            }
            // the stub zone of this leg: within chain_stub (at least one cell) of either terminal, in the plane
            let s = stub_cells.max(1);
            let mut zone: HashSet<usize> = HashSet::new();
            for &f in src.iter().chain(&tg) {
                let (_, y, x) = self.g.unflat(f);
                for dy in -s..=s {
                    for dx in -s..=s {
                        let (yy, xx) = (y as i64 + dy, x as i64 + dx);
                        if yy >= 0 && xx >= 0 && yy < ny && xx < nx && dy * dy + dx * dx <= s * s {
                            zone.insert((yy * nx + xx) as usize);
                        }
                    }
                }
            }
            // open the zone for this leg (walls of earlier legs inside it are lifted, then put back)
            let mut lifted_t: Vec<(usize, i32)> = vec![];
            let mut lifted_v: Vec<(usize, i32)> = vec![];
            for &(f, old) in &saved_t {
                if zone.contains(&(f % plane)) && self.g.mask[k][f] == BLOCK {
                    lifted_t.push((f, self.g.mask[k][f]));
                    self.g.mask[k][f] = old;
                }
            }
            for &(c, old) in &saved_v {
                if zone.contains(&c) && self.g.vmask[k][c] == BLOCK {
                    lifted_v.push((c, self.g.vmask[k][c]));
                    self.g.vmask[k][c] = old;
                }
            }
            for &f in &tg {
                self.st.tgt[f] = 1;
            }
            let mut src_s = src.clone();
            src_s.sort();
            let (p0, touched) = self.search(k, ni, &src_s, &tg, false);
            let mut path = p0;
            if path.is_empty() && touched && !self.hard {
                path = self.search(k, ni, &src_s, &tg, true).0;
            }
            for &f in &tg {
                self.st.tgt[f] = 0;
            }
            for (f, v) in lifted_t {
                self.g.mask[k][f] = v;
            }
            for (c, v) in lifted_v {
                self.g.vmask[k][c] = v;
            }
            if path.is_empty() {
                if !self.partial || self.st.aborted {
                    ok = false;
                    break;
                }
                groups += 1;
                continue;
            }
            // wall this leg off for the later ones: its track cells grown by the track kernel on their layer, its
            // vias grown by the via-track kernel on every layer and the via-via kernel in the via plane
            let mut grow_t: Vec<(usize, i64, i64)> = vec![];
            let mut grow_v: Vec<(i64, i64)> = vec![];
            for (i, &f) in path.iter().enumerate() {
                let (l, y, x) = self.g.unflat(f);
                grow_t.push((l, y as i64, x as i64));
                if i > 0 && path[i - 1] / plane != f / plane {
                    let c = f % plane;
                    self.st.own_vtmp[c] += 1;
                    own.push(c);
                    grow_v.push((y as i64, x as i64));
                }
            }
            let wall_t = |f: usize, saved_t: &mut Vec<(usize, i32)>, mask: &mut [i32]| {
                if !all_term.contains(&f) && mask[f] != BLOCK {
                    saved_t.push((f, mask[f]));
                    mask[f] = BLOCK;
                }
            };
            for &(l, y, x) in &grow_t {
                for &(dy, dx) in &self.kt {
                    let (yy, xx) = (y + dy, x + dx);
                    if yy >= 0 && xx >= 0 && yy < ny && xx < nx {
                        let f = l * plane + (yy * nx + xx) as usize;
                        wall_t(f, &mut saved_t, &mut self.g.mask[k]);
                    }
                }
            }
            for &(y, x) in &grow_v {
                for &(dy, dx) in &self.kvt {
                    let (yy, xx) = (y + dy, x + dx);
                    if yy >= 0 && xx >= 0 && yy < ny && xx < nx {
                        for l in 0..nl {
                            let f = l * plane + (yy * nx + xx) as usize;
                            wall_t(f, &mut saved_t, &mut self.g.mask[k]);
                        }
                    }
                }
                for &(dy, dx) in &self.kvv {
                    let (yy, xx) = (y + dy, x + dx);
                    if yy >= 0 && xx >= 0 && yy < ny && xx < nx {
                        let c = (yy * nx + xx) as usize;
                        if self.g.vmask[k][c] != BLOCK {
                            saved_v.push((c, self.g.vmask[k][c]));
                            self.g.vmask[k][c] = BLOCK;
                        }
                    }
                }
            }
            // the track cells of the leg itself stay walled too (kernel (0, 0) is in kt)
            paths.push(path);
        }
        for (f, v) in saved_t.into_iter().rev() {
            self.g.mask[k][f] = v;
        }
        for (c, v) in saved_v.into_iter().rev() {
            self.g.vmask[k][c] = v;
        }
        ChainRoute { paths, own, groups, ok }
    }

    /// Pocket id per terminal component of `n` (index as in `self.comps[n]`): -1 when its flood on the net's masks
    /// reaches `POCKET_CAP` cells (the open area), else the id of the walled-in area it lies in (components that
    /// share one get the same id). The flood allows every move the search allows, so two components with different
    /// ids have no path between them. Cached: the masks are static, forbid cells only shrink the reach.
    pub fn pockets(&mut self, n: &str) -> Vec<i32> {
        if let Some(p) = self.pocket.get(n) {
            return p.clone();
        }
        let comps = self.comps[n].clone();
        let sets: Vec<Option<HashSet<usize>>> = comps.iter().map(|c| self.flood_set(n, c, POCKET_CAP)).collect();
        let mut ids = vec![-1i32; comps.len()];
        let mut next = 0;
        for i in 0..comps.len() {
            let Some(si) = &sets[i] else { continue };
            if ids[i] >= 0 {
                continue;
            }
            ids[i] = next;
            for j in i + 1..comps.len() {
                if ids[j] < 0 && sets[j].is_some() && comps[j].iter().any(|f| si.contains(f)) {
                    ids[j] = next;
                }
            }
            next += 1;
        }
        self.pocket.insert(n.to_string(), ids.clone());
        ids
    }

    pub fn commit(&mut self, n: &str, sign: i32) {
        let (c, v) = (self.cells[n].clone(), self.vias[n].clone());
        let ks = match self.g.cls_of.get(n) {
            Some(&k) => KSel { kt: &self.kt, kvt: &self.kvt, kvv: &self.kvv, r: self.kr.as_ref().map(|x| (&x.0, &x.1, &x.2)), d: self.kd.as_ref().map(|x| (&x.0, &x.1, &x.2)), narrow: &self.g.breg[k], rvia: &self.g.vreg[k] },
            None => KSel::plain(&self.kt, &self.kvt, &self.kvv),
        };
        self.st.add_net(&c, &v, &ks, sign);
        self.st.add_press(&c, &v, &ks, sign);
    }

    /// Per-cell / per-via conflict counts of routed net `n` against all others (kernels by region, see KSel).
    pub fn conflicts_of(&mut self, n: &str) -> (Vec<i64>, Vec<i64>) {
        let k = self.g.cls_of[n];
        let ks = KSel { kt: &self.kt, kvt: &self.kvt, kvv: &self.kvv, r: self.kr.as_ref().map(|x| (&x.0, &x.1, &x.2)), d: self.kd.as_ref().map(|x| (&x.0, &x.1, &x.2)), narrow: &self.g.breg[k], rvia: &self.g.vreg[k] };
        self.st.net_conflicts(&self.cells[n], &self.vias[n], &ks)
    }

    pub fn unroute(&mut self, n: &str) {
        if self.routed[n] {
            self.commit(n, -1);
        }
        self.routed.insert(n.to_string(), false);
        self.missing.remove(n);
        self.paths.insert(n.to_string(), vec![]);
        self.cells.insert(n.to_string(), vec![]);
        self.vias.insert(n.to_string(), vec![]);
    }

    pub fn realise(&self, n: &str) -> NetRoute {
        let g = &self.g;
        let k = g.cls_of[n];
        let mut segs = vec![];
        let mut vias = vec![];
        let mut vseen = HashSet::new();
        let stub = &self.stub[n];
        for p in &self.paths[n] {
            // runs of points on one layer with one width: a step between two cells of the same region has the
            // region width, any other step the class width (neck-down at the region border)
            let mut runs: Vec<(usize, f64, Vec<P>)> = vec![];
            let push = |runs: &mut Vec<(usize, f64, Vec<P>)>, l: usize, w: f64, a: P, b: P| match runs.last_mut() {
                Some(r) if r.0 == l && (r.1 - w).abs() < 1e-9 && *r.2.last().unwrap() == a => r.2.push(b),
                _ => runs.push((l, w, vec![a, b])),
            };
            if let Some(s) = stub.get(&p[0]) {
                let (l, y, x) = g.unflat(p[0]);
                push(&mut runs, l, self.stub_w(k, *s, p[0]), *s, g.xy(y, x));
            }
            for w2 in p.windows(2) {
                let (l0, y0, x0) = g.unflat(w2[0]);
                let (l1, y1, x1) = g.unflat(w2[1]);
                if l0 != l1 {
                    if vseen.insert((y1, x1)) {
                        let (d, dr) = g.via_at(k, y1 * g.nx + x1);
                        vias.push(NewVia { xy: g.xy(y1, x1), d, drill: dr, layers: None });
                    }
                    continue;
                }
                push(&mut runs, l0, g.seg_w(k, w2[0], w2[1]), g.xy(y0, x0), g.xy(y1, x1));
            }
            let last = *p.last().unwrap();
            if let Some(s) = stub.get(&last) {
                let (l, y, x) = g.unflat(last);
                push(&mut runs, l, self.stub_w(k, *s, last), g.xy(y, x), *s);
            }
            for (l, w, pts) in runs {
                let pts = merge_collinear(&pts);
                for w2 in pts.windows(2) {
                    segs.push(Seg { layer: g.layers[l].clone(), a: w2[0], b: w2[1], w });
                }
            }
        }
        // a later path of the net can branch off the middle of an earlier merged segment: split there
        let segs = if self.paths[n].len() > 1 { split_at_junctions(&segs) } else { segs };
        NetRoute { segs, vias }
    }

    /// Width of the stub from a pad centre `s` to its nearest usable cell `f`: narrow when both lie in one region.
    fn stub_w(&self, k: usize, s: P, f: usize) -> f64 {
        let g = &self.g;
        let (l, _, _) = g.unflat(f);
        let (y, x) = g.cell_of(s.0, s.1);
        if y < 0 || x < 0 || y as usize >= g.ny || x as usize >= g.nx {
            return g.classes[k].w;
        }
        g.seg_w(k, g.flat(l, y as usize, x as usize), f)
    }

    /// Exact check of realised nets; returns (clean routes, {net: reasons}).
    pub fn legal(&self, obs: &Obstacles, rules: &Rules, nets: &[String]) -> (Routes, BTreeMap<String, Vec<Reason>>) {
        let mut routes: Routes = nets.iter().map(|n| (n.clone(), self.realise(n))).collect();
        let mut allbad: BTreeMap<String, Vec<Reason>> = BTreeMap::new();
        // per-pad via limit: a net over the limit is dropped; feedback penalises its vias at those pads
        for n in nets {
            let Some(r) = routes.get(n) else { continue };
            let vias: Vec<P> = r.vias.iter().map(|v| v.xy).collect();
            let over = pad_overs(&self.pads, n, &vias, self.max_pads);
            if !over.is_empty() {
                routes.remove(n);
                allbad.entry(n.clone()).or_default().extend(over.into_iter().map(|(pad, vias)| Reason::PadVias { pad, vias }));
            }
        }
        for _ in 0..4 {
            let bad = check_new_copper(obs, &routes, rules);
            if bad.is_empty() {
                break;
            }
            for (n, why) in bad {
                routes.remove(&n);
                allbad.entry(n).or_default().extend(why);
            }
        }
        (routes, allbad)
    }

    pub fn feedback(&mut self, bad: &BTreeMap<String, Vec<Reason>>) {
        let g = &self.g;
        let mut add_t: Vec<(String, usize)> = vec![];
        let mut add_v: Vec<(String, usize)> = vec![];
        let mut add_h: Vec<usize> = vec![];
        for (n, why) in bad {
            for w in why {
                match w {
                    Reason::Fixed { layer, a, b, .. } => {
                        if let Some(li) = g.layers.iter().position(|x| x == layer) {
                            let len = crate::geom::dist(*a, *b);
                            let steps = ((len / (g.p / 2.0)) as usize).max(1);
                            for s in 0..=steps {
                                let t = s as f64 / steps as f64;
                                let (y, x) = g.cell_of(a.0 + t * (b.0 - a.0), a.1 + t * (b.1 - a.1));
                                if y >= 0 && x >= 0 && (y as usize) < g.ny && (x as usize) < g.nx {
                                    add_t.push((n.clone(), g.flat(li, y as usize, x as usize)));
                                }
                            }
                        }
                    }
                    Reason::FixedVia { xy, .. } => {
                        let (y, x) = g.cell_of(xy.0, xy.1);
                        if y >= 0 && x >= 0 && (y as usize) < g.ny && (x as usize) < g.nx {
                            add_v.push((n.clone(), y as usize * g.nx + x as usize));
                        }
                    }
                    Reason::PadVias { vias, .. } => {
                        // forbid the over-limit vias for this net and penalise them on every layer
                        for xy in vias {
                            let (y, x) = g.cell_of(xy.0, xy.1);
                            if y >= 0 && x >= 0 && (y as usize) < g.ny && (x as usize) < g.nx {
                                let f = y as usize * g.nx + x as usize;
                                add_v.push((n.clone(), f));
                                add_h.push(f);
                            }
                        }
                    }
                    _ => {}
                }
            }
        }
        for (n, f) in add_t {
            self.forbid.entry(n).or_default().insert(f);
        }
        for (n, f) in add_v {
            self.forbid_v.entry(n).or_default().insert(f);
        }
        let plane = self.g.ny * self.g.nx;
        for f in add_h {
            for l in 0..self.g.l {
                self.st.hist[l * plane + f] += 3.0 * self.hist_fac as f32;
            }
        }
        for n in bad.keys() {
            if let Some(c) = self.cells.get(n) {
                for &f in c {
                    self.st.hist[f] += 3.0 * self.hist_fac as f32;
                }
            }
        }
    }
}

/// vias, length, bends (degree-2 joints with a direction change) of new + kept copper (port of metrics.track_stats)
pub fn track_stats(segs: &[(String, String, P, P)], nvias: usize) -> (usize, f64, usize) {
    let mut length = 0.0;
    let mut ends: HashMap<(String, String, i64, i64), Vec<(f64, f64)>> = HashMap::new();
    for (net, l, a, b) in segs {
        length += crate::geom::dist(*a, *b);
        let k = |p: &P| ((p.0 * 1e4).round() as i64, (p.1 * 1e4).round() as i64);
        let (ka, kb) = (k(a), k(b));
        ends.entry((net.clone(), l.clone(), ka.0, ka.1)).or_default().push((b.0 - a.0, b.1 - a.1));
        ends.entry((net.clone(), l.clone(), kb.0, kb.1)).or_default().push((a.0 - b.0, a.1 - b.1));
    }
    let mut bends = 0;
    for ds in ends.values() {
        if ds.len() != 2 {
            continue;
        }
        let ((ax, ay), (bx, by)) = (ds[0], ds[1]);
        let (la, lb) = ((ax * ax + ay * ay).sqrt(), (bx * bx + by * by).sqrt());
        if la < 1e-9 || lb < 1e-9 {
            continue;
        }
        if (ax * bx + ay * by) / (la * lb) > -1.0 + 1e-6 {
            bends += 1;
        }
    }
    (nvias, (length * 1e4).round() / 1e4, bends)
}

/// Board metrics of `sel` nets (kept copper + new routes). `via_violations` = sum over pads of
/// max(0, vias - max_pads) (existing vias count too); `skew` = max |length P - length N| in mm over selected pairs.
#[allow(clippy::too_many_arguments)]
pub fn route_metrics(m: &Model, rip: &dyn Fn(RipItem) -> bool, sel: &HashSet<String>, routes: &Routes, unrouted: usize, unrouted_nets: usize, pads: &PadSites, max_pads: usize) -> Metrics {
    let mut segs = vec![];
    let mut nv = 0;
    let mut vias_of: HashMap<String, Vec<P>> = HashMap::new();
    for t in &m.tracks {
        if sel.contains(&t.net) && !rip(RipItem::Track(t)) {
            segs.push((t.net.clone(), t.layer.clone(), t.a, t.b));
        }
    }
    for v in &m.vias {
        if sel.contains(&v.net) && !rip(RipItem::Via(v)) {
            nv += 1;
            vias_of.entry(v.net.clone()).or_default().push((v.x, v.y));
        }
    }
    for (n, r) in routes {
        for s in &r.segs {
            segs.push((n.clone(), s.layer.clone(), s.a, s.b));
        }
        nv += r.vias.len();
        vias_of.entry(n.clone()).or_default().extend(r.vias.iter().map(|v| v.xy));
    }
    // sum over pads of max(0, vias_at_pad - limit)
    let via_viol: usize = vias_of.iter().map(|(n, vs)| pad_overs(pads, n, vs, max_pads).iter().map(|(_, v)| v.len() - max_pads).sum::<usize>()).sum();
    let mut len_of: HashMap<&str, f64> = HashMap::new();
    for (n, _, a, b) in &segs {
        *len_of.entry(n.as_str()).or_insert(0.0) += crate::geom::dist(*a, *b);
    }
    let names: Vec<String> = m.nets.keys().cloned().collect();
    let mut skew = 0.0f64;
    for (p, n) in diffpair::detect(&names) {
        if sel.contains(&p) && sel.contains(&n) {
            let lp = len_of.get(p.as_str()).copied().unwrap_or(0.0);
            let ln = len_of.get(n.as_str()).copied().unwrap_or(0.0);
            skew = skew.max((lp - ln).abs());
        }
    }
    let (v, l, b) = track_stats(&segs, nv);
    [("unrouted", unrouted as f64), ("unrouted_nets", unrouted_nets as f64), ("via_violations", via_viol as f64), ("drc", 0.0), ("vias", v as f64), ("length", l), ("skew", (skew * 1e4).round() / 1e4), ("bends", b as f64)]
        .into_iter()
        .map(|(k, x)| (k.to_string(), x))
        .collect()
}

pub struct RouteResult {
    pub routes: Routes,
    pub reason: String,
    pub report: Value,
    /// step-0 diagnostics (only with RouteOpts::diagnose)
    pub diag: Option<Value>,
    /// the runner accepted an improvement from this call (routes are this call's best)
    pub improved: bool,
    /// RouteOpts::probe_blockers: failed net -> foreign nets whose existing copper blocks its FreeCopper path
    /// (None: no path, or the path is blocked by pads / fixed copper that cannot be ripped)
    pub blockers: BTreeMap<String, Option<Vec<String>>>,
    /// router state at the end of the call (only with `keep`): what the next `--rip blockers` round can adopt
    pub state: Option<RouterState>,
    /// nets that found no path on this call's masks (not the nets dropped for conflicts)
    pub dead: Vec<String>,
}

/// State handed from one `--rip blockers` round to the next (see `Router::adopt`).
pub struct Adopt<'a> {
    pub state: &'a RouterState,
    pub skip: &'a HashSet<String>,
    /// take the routed paths too (else only the history)
    pub paths: bool,
}

/// Conflict graph of the routed nets in `conf`: an edge joins two nets when one occupies a cell or via inside the
/// other's conflict kernel, with the same offsets and layer rules as `Stage::net_conflicts` (kt: track-track on a
/// layer, kvt: track-via and via-track across layers, kvv: via-via). Pairs are (a, b) with a < b.
pub fn conflict_edges(r: &Router, conf: &BTreeSet<String>) -> BTreeSet<(String, String)> {
    let (nx, ny) = (r.g.nx as i64, r.g.ny as i64);
    let plane = (r.g.ny * r.g.nx) as usize;
    let nl = r.g.l as i64;
    let mut track_own: HashMap<usize, Vec<&str>> = HashMap::new();
    let mut via_own: HashMap<usize, Vec<&str>> = HashMap::new();
    for n in &r.nets {
        if !r.routed[n] {
            continue;
        }
        for &f in &r.cells[n] {
            track_own.entry(f).or_default().push(n.as_str());
        }
        for &f in &r.vias[n] {
            via_own.entry(f).or_default().push(n.as_str());
        }
    }
    let mut out: BTreeSet<(String, String)> = BTreeSet::new();
    let mut add = |a: &str, b: &str| {
        if a != b {
            out.insert(if a < b { (a.to_string(), b.to_string()) } else { (b.to_string(), a.to_string()) });
        }
    };
    let inb = |y: i64, x: i64| y >= 0 && x >= 0 && y < ny && x < nx;
    for n in conf {
        if !r.routed.get(n).copied().unwrap_or(false) {
            continue;
        }
        let kc = r.g.cls_of.get(n).copied();
        let ks = match kc {
            Some(k) => KSel { kt: &r.kt, kvt: &r.kvt, kvv: &r.kvv, r: r.kr.as_ref().map(|x| (&x.0, &x.1, &x.2)), d: r.kd.as_ref().map(|x| (&x.0, &x.1, &x.2)), narrow: &r.g.breg[k], rvia: &r.g.vreg[k] },
            None => KSel::plain(&r.kt, &r.kvt, &r.kvv),
        };
        for &f in &r.cells[n] {
            let (kt, kvt) = ks.of_track(f);
            let l = (f / plane) as i64;
            let p = (f % plane) as i64;
            let (y, x) = (p / nx, p % nx);
            for &(dy, dx) in kt {
                let (yy, xx) = (y + dy, x + dx);
                if inb(yy, xx) {
                    for m in track_own.get(&(((l * ny + yy) * nx + xx) as usize)).into_iter().flatten() {
                        add(n, m);
                    }
                }
            }
            for &(dy, dx) in kvt {
                let (yy, xx) = (y + dy, x + dx);
                if inb(yy, xx) {
                    for m in via_own.get(&((yy * nx + xx) as usize)).into_iter().flatten() {
                        add(n, m);
                    }
                }
            }
            if let (true, Some(d)) = (ks.is_narrow(f), ks.d) {
                for &(dy, dx) in d.0 {
                    let (yy, xx) = (y + dy, x + dx);
                    if inb(yy, xx) {
                        let g = ((l * ny + yy) * nx + xx) as usize;
                        for m in track_own.get(&g).into_iter().flatten() {
                            if !r.g.cls_of.get(*m).map(|&k| r.g.narrow(k, g)).unwrap_or(false) {
                                add(n, m);
                            }
                        }
                    }
                }
                for &(dy, dx) in d.1 {
                    let (yy, xx) = (y + dy, x + dx);
                    if inb(yy, xx) {
                        let g = (yy * nx + xx) as usize;
                        for m in via_own.get(&g).into_iter().flatten() {
                            if !r.g.cls_of.get(*m).map(|&k| r.g.region_via(k, g)).unwrap_or(false) {
                                add(n, m);
                            }
                        }
                    }
                }
            }
        }
        for &f in &r.vias[n] {
            if let (true, Some(d)) = (ks.is_rvia(f), ks.d) {
                let p = f as i64;
                let (y, x) = (p / nx, p % nx);
                for &(dy, dx) in d.1 {
                    let (yy, xx) = (y + dy, x + dx);
                    if inb(yy, xx) {
                        for l in 0..nl {
                            let g = ((l * ny + yy) * nx + xx) as usize;
                            for m in track_own.get(&g).into_iter().flatten() {
                                if !r.g.cls_of.get(*m).map(|&k| r.g.narrow(k, g)).unwrap_or(false) {
                                    add(n, m);
                                }
                            }
                        }
                    }
                }
                for &(dy, dx) in d.2 {
                    let (yy, xx) = (y + dy, x + dx);
                    if inb(yy, xx) {
                        let g = (yy * nx + xx) as usize;
                        for m in via_own.get(&g).into_iter().flatten() {
                            if !r.g.cls_of.get(*m).map(|&k| r.g.region_via(k, g)).unwrap_or(false) {
                                add(n, m);
                            }
                        }
                    }
                }
            }
            let (kvt, kvv) = ks.of_via(f);
            // via cells are plane indices
            let p = f as i64;
            let (y, x) = (p / nx, p % nx);
            for &(dy, dx) in kvt {
                let (yy, xx) = (y + dy, x + dx);
                if inb(yy, xx) {
                    for l in 0..nl {
                        for m in track_own.get(&(((l * ny + yy) * nx + xx) as usize)).into_iter().flatten() {
                            add(n, m);
                        }
                    }
                }
            }
            for &(dy, dx) in kvv {
                let (yy, xx) = (y + dy, x + dx);
                if inb(yy, xx) {
                    for m in via_own.get(&((yy * nx + xx) as usize)).into_iter().flatten() {
                        add(n, m);
                    }
                }
            }
        }
    }
    out
}

/// Greedy conflict legalizer (`--legalizer mis`): repeatedly drop the node of highest degree in the conflict graph
/// until no edge is left. Ties: the net with fewer connections (`cost`) goes first, then the smaller name.
/// Returns the dropped nets; every other net in the graph stays and is conflict-free.
pub fn greedy_drop(edges: &[(String, String)], cost: &dyn Fn(&str) -> usize) -> BTreeSet<String> {
    let mut adj: BTreeMap<String, BTreeSet<String>> = BTreeMap::new();
    for (a, b) in edges {
        adj.entry(a.clone()).or_default().insert(b.clone());
        adj.entry(b.clone()).or_default().insert(a.clone());
    }
    let mut dropped = BTreeSet::new();
    loop {
        let pick = adj
            .iter()
            .filter(|(_, nb)| !nb.is_empty())
            .max_by(|(an, anb), (bn, bnb)| anb.len().cmp(&bnb.len()).then_with(|| cost(bn).cmp(&cost(an))).then_with(|| bn.cmp(an)))
            .map(|(n, _)| n.clone());
        let Some(v) = pick else { break };
        let nb = adj.remove(&v).unwrap_or_default();
        for u in nb {
            if let Some(s) = adj.get_mut(&u) {
                s.remove(&v);
            }
        }
        dropped.insert(v);
    }
    dropped
}

/// Route `sel` nets on (model, obstacles). The runner gets offers; `materialize` writes edits.
#[allow(clippy::too_many_arguments)]
pub fn route(
    m: &Model,
    rules: &Rules,
    obs: &Obstacles,
    sel: &[String],
    layers: &[String],
    o: &RouteOpts,
    run: &mut Runner,
    rip: &dyn Fn(RipItem) -> bool,
    bbox: [f64; 4],
    make_edits: &dyn Fn(&Routes, &Metrics) -> Edits,
) -> RouteResult {
    route_adopt(m, rules, obs, sel, layers, o, run, rip, bbox, make_edits, None, false)
}

/// `route` with the state of an earlier call adopted first (`--rip blockers` rounds), and the final state returned
/// when `keep` is set.
#[allow(clippy::too_many_arguments)]
pub fn route_adopt(
    m: &Model,
    rules: &Rules,
    obs: &Obstacles,
    sel: &[String],
    layers: &[String],
    o: &RouteOpts,
    run: &mut Runner,
    rip: &dyn Fn(RipItem) -> bool,
    bbox: [f64; 4],
    make_edits: &dyn Fn(&Routes, &Metrics) -> Edits,
    adopt: Option<Adopt>,
    keep: bool,
) -> RouteResult {
    let t0 = Instant::now();
    let mut r = Router::new(m, rules, obs, sel, layers, o, bbox);
    r.meter = run.meter.clone();
    // no search runs past the run's time limit (a full-grid search of one net can take a minute)
    let run_deadline = run.t0 + std::time::Duration::from_secs_f64(run.time_limit.clamp(0.0, 1e9));
    r.deadline = Some(run_deadline);
    let adopted = match &adopt {
        Some(a) => {
            // a partially routed net that the last probe unblocked (it is in `first`) is routed afresh
            let mut skip: HashSet<String> = a.skip.clone();
            skip.extend(o.first.iter().filter(|n| a.state.missing.get(*n).copied().unwrap_or(0) > 0).cloned());
            let n = r.adopt(a.state, &skip, a.paths);
            run.log("adopt", json!({"nets": n, "paths": a.paths, "skip": a.skip.len()}));
            n
        }
        None => 0,
    };
    run.log("grid", json!({"nx": r.g.nx, "ny": r.g.ny, "layers": r.g.l, "pitch": r.g.p, "classes": r.g.classes.len(),
                           "regions": rules.regions.len(), "spoke_obstacles": obs.items.iter().filter(|i| i.refd == "spoke").count(),
                           "build_s": (t0.elapsed().as_secs_f64() * 100.0).round() / 100.0}));
    for n in &r.unreachable {
        run.log("warn", json!({"msg": "net has components without usable terminal cells", "net": n}));
    }
    run.log("nets", json!({"selected": sel.len(), "to_route": r.nets.len(), "already_connected": sel.len() - r.nets.len()}));
    let selset: HashSet<String> = sel.iter().cloned().collect();
    let mut order = net_order(m, &r.nets, o.seed);
    if !o.first.is_empty() {
        // (a net can be both unblocked and ripped: it must appear once)
        let mut seen_first: HashSet<&String> = HashSet::new();
        let fs: Vec<String> = o.first.iter().filter(|n| r.routed.contains_key(*n) && seen_first.insert(*n)).cloned().collect();
        let fset: HashSet<&String> = fs.iter().collect();
        let rest: Vec<String> = order.iter().filter(|n| !fset.contains(n)).cloned().collect();
        order = fs.iter().cloned().chain(rest).collect();
    }
    let mut improved = false;
    let mut last_legal: BTreeSet<String> = BTreeSet::new();
    let mut min_unr = usize::MAX;
    // with adopted paths only the nets without one are routed in the first iteration (conflicts follow as usual)
    let mut todo: Vec<String> = if adopted > 0 { order.iter().filter(|n| !r.routed[*n]).cloned().collect() } else { order.clone() };
    let mut best_routes = Routes::new();
    let mut reason = String::new();
    let mut hist_conf: Vec<usize> = vec![];
    let mut diag = if o.diagnose { Some(Diag::default()) } else { None };
    let mut dead: HashSet<String> = o.skip.iter().filter(|n| r.routed.get(*n) == Some(&false)).cloned().collect();
    if !dead.is_empty() {
        run.log("skip_dead", json!({"nets": dead.len()}));
    }
    let mis = o.legalizer == "mis";
    for it in 0..o.iterations {
        if let Some(rs) = run.stop_reason() {
            reason = rs;
            break;
        }
        if (o.round_s > 0.0 && t0.elapsed().as_secs_f64() > o.round_s) || (o.round_iters > 0 && it >= o.round_iters) {
            reason = "round".into();
            break;
        }
        let ti = Instant::now();
        let mut last = Instant::now();
        let mut failed = vec![];
        let tr = Instant::now();
        for (k, n) in todo.clone().iter().enumerate() {
            if run.should_stop() || (o.round_s > 0.0 && t0.elapsed().as_secs_f64() > o.round_s) {
                break;
            }
            // a net that found no path never finds one later in this call: the masks are static and its forbid
            // cells only grow (other nets' new copper is a cost, not a wall), so the full-grid search is not repeated
            if dead.contains(n) {
                failed.push(n.clone());
                continue;
            }
            r.unroute(n);
            if r.route_net(n) {
                r.commit(n, 1);
                r.routed.insert(n.clone(), true);
            } else if r.st.aborted {
                // the search hit the run's deadline: not a verdict on the net
                r.st.aborted = false;
                failed.push(n.clone());
                break;
            } else {
                failed.push(n.clone());
                dead.insert(n.clone());
            }
            if last.elapsed().as_secs_f64() > run.progress_s / 2.0 {
                run.log("routing", json!({"it": it, "done": k + 1, "of": todo.len()}));
                last = Instant::now();
            }
        }
        let t_route = tr.elapsed().as_secs_f64();
        if let Some(d) = diag.as_mut() {
            let tc = Instant::now();
            for n in &failed {
                if !d.nets.contains_key(n) {
                    let cls = r.classify_failed(n);
                    let mut rec = net_record(&r, obs, m, n, cls, it);
                    rec["e5"] = r.e5(n, obs, rules);
                    d.nets.insert(n.clone(), rec);
                }
            }
            d.add_time("classify", tc);
        }
        let mut conf: BTreeSet<String> = BTreeSet::new();
        let mut over = 0;
        let mut over_by: BTreeMap<String, usize> = BTreeMap::new();
        let tcf = Instant::now();
        for n in r.nets.clone() {
            if !r.routed[&n] {
                continue;
            }
            let (c, v) = (r.cells[&n].clone(), r.vias[&n].clone());
            let (cc, vc) = r.conflicts_of(&n);
            if cc.iter().any(|&x| x > 0) || vc.iter().any(|&x| x > 0) {
                conf.insert(n.clone());
                let kcls = r.g.cls_of[&n];
                for (i, &f) in c.iter().enumerate() {
                    if cc[i] > 0 {
                        over += 1;
                        r.st.hist[f] += r.hist_fac as f32;
                        // where the conflicts are: layer, and whether the cell is narrow region copper
                        *over_by.entry(format!("{}{}", r.g.layers[f / (r.g.ny * r.g.nx)], if r.g.narrow(kcls, f) { "/region" } else { "" })).or_default() += 1;
                    }
                }
                let nv = vc.iter().filter(|&&x| x > 0).count();
                if nv > 0 {
                    *over_by.entry("vias".into()).or_default() += nv;
                }
                let plane = r.g.ny * r.g.nx;
                for (i, &f) in v.iter().enumerate() {
                    if vc[i] > 0 {
                        for l in 0..r.g.l {
                            r.st.hist[l * plane + f] += r.hist_fac as f32;
                        }
                    }
                }
            }
        }
        let t_conf = tcf.elapsed().as_secs_f64();
        let edges = if mis || diag.is_some() { conflict_edges(&r, &conf) } else { BTreeSet::new() };
        let cand: Vec<String> = if mis {
            let ed: Vec<(String, String)> = edges.iter().cloned().collect();
            let dropped = greedy_drop(&ed, &|n: &str| r.ncomp0.get(n).copied().unwrap_or(0));
            r.nets.iter().filter(|n| r.routed[*n] && !dropped.contains(*n)).cloned().collect()
        } else {
            r.nets.iter().filter(|n| r.routed[*n] && !conf.contains(*n)).cloned().collect()
        };
        let tcp = Instant::now();
        let mut completed = 0usize;
        let mut cand = cand;
        if o.complete && !run.should_stop() {
            completed = r.complete(&order, &mut cand, &mut conf);
        }
        let t_comp = tcp.elapsed().as_secs_f64();
        let tl = Instant::now();
        let (routes, bad) = r.legal(obs, rules, &cand);
        let t_legal = tl.elapsed().as_secs_f64();
        if let Some(d) = diag.as_mut() {
            let dall: Vec<String> = r.nets.iter().filter(|n| r.routed[*n] && !conf.contains(*n)).cloned().collect();
            let dall_legal = r.legal(obs, rules, &dall).0.len();
            let st = iter_stats(&r, obs, rules, &conf, &edges, dall_legal, &bad, &mut d.t);
            d.iters.push(json!({"it": it, "conflict": st}));
        }
        let tf = Instant::now();
        r.feedback(&bad);
        let t_fb = tf.elapsed().as_secs_f64();
        // a partially routed net (`--partial`) still misses `missing[n]` connections
        let miss = |n: &String| r.missing.get(n).copied().unwrap_or(0);
        let unr: usize = r.nets.iter().map(|n| if routes.contains_key(n) { miss(n) } else { r.ncomp0[n] }).sum();
        let unr_n = r.nets.iter().filter(|n| !routes.contains_key(*n) || miss(n) > 0).count();
        min_unr = min_unr.min(unr);
        let mt = route_metrics(m, rip, &selset, &routes, unr, unr_n, &r.pads, r.max_pads);
        let nvia: usize = routes.values().map(|x| x.vias.len()).sum();
        run.log("iter", json!({"it": it, "routed": r.routed.values().filter(|x| **x).count(), "legal": routes.len(), "of": r.nets.len(),
            "overused": over, "over_by": over_by, "conflict_nets": conf.len(), "exact_bad": bad.len(), "unreachable": failed.len(), "vias": nvia,
            "length": mt["length"], "pres": (r.pres * 1000.0).round() / 1000.0, "s": (ti.elapsed().as_secs_f64() * 100.0).round() / 100.0,
            "completed": completed, "t_comp": round2(t_comp), "t_route": round2(t_route), "t_conf": round2(t_conf), "t_legal": round2(t_legal), "t_fb": round2(t_fb), "legalizer": o.legalizer}));
        let ed = make_edits(&routes, &mt);
        let mat: crate::runner::Materialize = Box::new(move |p: &std::path::Path| Ok(std::fs::write(p, serde_json::to_vec(&ed)?)?));
        let v = run.offer(mt, json!({"legal": routes.keys().collect::<Vec<_>>(), "iteration": it}), Some(mat), &format!("iter{}", it));
        if v == Some(crate::runner::Verdict::Improved) {
            best_routes = routes.clone();
            improved = true;
        }
        last_legal = routes.keys().cloned().collect();
        todo = order.iter().filter(|n| !r.routed[*n] || conf.contains(*n) || bad.contains_key(*n)).cloned().collect();
        if todo.is_empty() {
            reason = "converged".into();
            break;
        }
        let fset: HashSet<&String> = failed.iter().collect();
        if todo.iter().all(|n| fset.contains(n)) && conf.is_empty() && bad.is_empty() {
            reason = "blocked".into();
            break;
        }
        hist_conf.push(conf.len());
        let hl = hist_conf.len();
        if hl >= 4 && !conf.is_empty() && *hist_conf[hl - 3..].iter().min().unwrap() >= hist_conf[hl - 4] {
            let mut t: Vec<String> = order.iter().filter(|n| conf.contains(*n) || bad.contains_key(*n) || !r.routed[*n]).cloned().collect();
            t.extend(order.iter().filter(|n| r.routed[*n] && !conf.contains(*n) && !bad.contains_key(*n)).cloned());
            todo = t;
            run.log("ripall", json!({"it": it, "nets": todo.len()}));
            hist_conf.clear();
        }
        r.pres = (r.pres * r.growth).min(1e6);
    }
    if reason.is_empty() {
        reason = "iterations".into();
    }
    run.log("stop", json!({"reason": reason}));
    if let Some(d) = diag.as_mut() {
        for n in &r.unreachable {
            if !d.nets.contains_key(n) {
                let cls = if r.routed.get(n).copied().unwrap_or(false) { "unreachable_routed_anyway" } else { "unreachable_not_failed" };
                d.nets.insert(n.clone(), net_record(&r, obs, m, n, cls, usize::MAX));
            }
        }
    }
    let mut blockers = BTreeMap::new();
    if o.probe_blockers && !run.should_stop() {
        let tb = Instant::now();
        let mut pads_grid = pads_only_grid(&r, rules, obs, sel, layers, o, bbox);
        // failed nets with the fewest missing connections first; the probe stops at probe_s or the runner's limit
        let mut failed: Vec<String> = r.nets.iter().filter(|n| !last_legal.contains(*n) || r.missing.get(*n).copied().unwrap_or(0) > 0).cloned().collect();
        failed.sort_by_key(|n| (r.ncomp0[n], n.clone()));
        let mut probed = 0;
        let mut gaps: BTreeMap<String, f64> = BTreeMap::new();
        for n in &failed {
            if run.should_stop() || (o.probe_s > 0.0 && tb.elapsed().as_secs_f64() > o.probe_s) {
                break;
            }
            // the probe's own budget ends a search that is still running (it used to overrun by a full-grid search)
            let budget = if o.probe_s > 0.0 { tb + std::time::Duration::from_secs_f64(o.probe_s) } else { run_deadline };
            r.deadline = Some(budget.min(run_deadline));
            r.st.aborted = false;
            let fc = r.free_copper_gap(n, &mut pads_grid, obs, rules);
            if r.st.aborted {
                r.st.aborted = false;
                break;
            }
            probed += 1;
            if let Some((_, g)) = &fc {
                gaps.insert(n.clone(), *g);
            }
            blockers.insert(n.clone(), fc.map(|s| s.0.into_iter().collect::<Vec<_>>()));
        }
        let gv: Vec<f64> = gaps.values().copied().filter(|g| *g > 0.0).collect();
        run.log("blocker_gaps", json!({"gaps_mm": gaps}));
        run.log("blockers", json!({"failed": failed.len(), "probed": probed, "gap_le_0p2": gv.iter().filter(|g| **g <= 0.2).count(), "gap_gt_0p2": gv.iter().filter(|g| **g > 0.2).count(), "with_path": blockers.values().filter(|v| v.is_some()).count(), "s": round2(tb.elapsed().as_secs_f64())}));
    }
    let report = json!({"reason": reason, "call_min_unrouted": if min_unr == usize::MAX { Value::Null } else { json!(min_unr) }, "selected": sel.len(), "routed_legal": best_routes.len(), "to_route": r.nets.len(), "legalizer": o.legalizer,
        "unrouted_nets": r.nets.iter().filter(|n| !best_routes.contains_key(*n)).collect::<Vec<_>>(),
        "grid": {"nx": r.g.nx, "ny": r.g.ny, "layers": r.g.l, "pitch": r.g.p}});
    r.deadline = Some(run_deadline);
    let state = keep.then(|| r.snapshot());
    let mut dead: Vec<String> = dead.into_iter().collect();
    dead.sort();
    RouteResult { routes: best_routes, reason, report, diag: diag.map(|d| d.to_json()), improved, blockers, state, dead }
}

/// `--rip blockers` settings (DESIGN-AUTOROUTER section 13, step 4).
#[derive(Clone, Debug)]
pub struct BlockerCfg {
    /// most foreign nets ripped per round
    pub cap: usize,
    /// seconds of the first round (existing copper kept) and of every later round
    pub first_round_s: f64,
    pub round_s: f64,
    /// iterations of the first round and of every later round; when set (> 0) the rounds end by iteration count and
    /// the seconds above are not used, so that a seed gives one result whatever the machine's speed
    pub first_round_iters: usize,
    pub round_iters: usize,
    /// what a round takes over from the best round so far: "none" (a fresh router, as before), "hist" (the
    /// congestion history), "state" (history and the routed paths of the nets it does not rip)
    pub keep: String,
    /// a net that failed in a round is not searched in the next one unless one of the nets on its FreeCopper path
    /// (or the net itself) is ripped in between: its walls are still there. Saves the full-grid searches that
    /// re-prove it every round
    pub skip_dead: bool,
}

impl Default for BlockerCfg {
    fn default() -> Self {
        BlockerCfg { cap: 8, first_round_s: 150.0, round_s: 110.0, first_round_iters: 0, round_iters: 0, keep: "none".into(), skip_dead: false }
    }
}

/// Existing track and via uuids of `nets` (what ripping those nets removes).
pub fn kept_uuids(m: &Model, nets: &BTreeSet<String>) -> BTreeSet<String> {
    let mut out = BTreeSet::new();
    for t in &m.tracks {
        if nets.contains(&t.net) && !t.locked {
            if let Some(u) = &t.uuid {
                out.insert(u.clone());
            }
        }
    }
    for v in &m.vias {
        if nets.contains(&v.net) && !v.locked {
            if let Some(u) = &v.uuid {
                out.insert(u.clone());
            }
        }
    }
    out
}

/// `--rip blockers`: rounds of route(). Round 0 keeps the existing copper (minus `pruned`). After each round every
/// failed net gets the FreeCopper probe (foreign tracks/vias freed, pads kept); the foreign nets on the found paths are
/// ripped (all their existing tracks and vias, at most `cap` nets per round, nets needing the fewest rips first), and
/// the next round routes the unblocked failed nets first, then the ripped nets, then the rest, with the usual
/// negotiation and legalizer. A round that does not improve the runner's best is undone (its new rips are dropped and
/// those nets are not tried again). Returns the best round's result and its rip uuids, plus a per-round log.
#[allow(clippy::too_many_arguments)]
pub fn route_blockers(
    m: &Model,
    rules: &Rules,
    sel: &[String],
    layers: &[String],
    o: &RouteOpts,
    run: &mut Runner,
    pruned: &HashSet<String>,
    fills: bool,
    bbox: [f64; 4],
    cfg: &BlockerCfg,
    make: &dyn Fn(&Routes, &Metrics, &[String]) -> Edits,
) -> (RouteResult, Vec<String>, Vec<Value>) {
    let mut accepted: BTreeSet<String> = BTreeSet::new();
    let mut cand: BTreeSet<String> = BTreeSet::new();
    let mut tried_bad: HashSet<String> = HashSet::new();
    let mut first: Vec<String> = vec![];
    let mut best: Option<(RouteResult, Vec<String>)> = None;
    let mut log: Vec<Value> = vec![];
    let mut finishing = false;
    let by_iters = cfg.first_round_iters > 0 || cfg.round_iters > 0;
    let mut kept: Option<RouterState> = None;
    let mut last_blockers: BTreeMap<String, Option<Vec<String>>> = BTreeMap::new();
    let mut last_dead: HashSet<String> = HashSet::new();
    for round in 0.. {
        if run.should_stop() {
            break;
        }
        let mut uu: BTreeSet<String> = pruned.iter().cloned().collect();
        uu.extend(kept_uuids(m, &cand));
        let uv: Vec<String> = uu.iter().cloned().collect();
        let rip = rip_with_uuids(rip_predicate("none", sel), std::sync::Arc::new(uu.into_iter().collect()));
        let obs = Obstacles::with_fills(m, rules, &*rip, true, fills);
        let mut o2 = o.clone();
        o2.first = first.clone();
        if by_iters {
            o2.round_s = 0.0;
            o2.round_iters = if finishing { 0 } else if round == 0 { cfg.first_round_iters.max(1) } else { cfg.round_iters.max(1) };
            // every failed net is probed: a time budget would make the next round depend on the machine
            o2.probe_s = 0.0;
        } else {
            o2.round_s = if finishing { 0.0 } else if round == 0 { cfg.first_round_s } else { cfg.round_s };
        }
        o2.probe_blockers = !finishing;
        o2.skip = if cfg.skip_dead {
            // failed nets of the last accepted round whose blockers (and they themselves) are not among the new rips
            last_blockers.iter().filter(|(n, b)| last_dead.contains(*n) && !cand.contains(*n) && b.as_ref().map(|v| v.iter().all(|x| !cand.contains(x) || accepted.contains(x))).unwrap_or(true)).map(|x| x.0.clone()).collect()
        } else {
            vec![]
        };
        run.log("blocker_round", json!({"round": round, "ripped_nets": cand.len(), "rip_uuids": uv.len(), "first": first.len(), "finishing": finishing, "keep": cfg.keep}));
        let mk = |r: &Routes, mt: &Metrics| make(r, mt, &uv);
        let new_set: HashSet<String> = cand.difference(&accepted).cloned().collect();
        let ad = match (&kept, cfg.keep.as_str()) {
            (Some(st), "hist") => Some(Adopt { state: st, skip: &new_set, paths: false }),
            (Some(st), "state") => Some(Adopt { state: st, skip: &new_set, paths: true }),
            _ => None,
        };
        let mut res = route_adopt(m, rules, &obs, sel, layers, &o2, run, &*rip, bbox, &mk, ad, cfg.keep != "none");
        let new_nets: Vec<String> = cand.difference(&accepted).cloned().collect();
        run.log("blocker_round_end", json!({"round": round, "improved": res.improved, "min_unrouted": res.report["call_min_unrouted"], "new": new_nets.len()}));
        log.push(json!({"round": round, "ripped_nets": cand.iter().collect::<Vec<_>>(), "new": new_nets, "improved": res.improved, "min_unrouted": res.report["call_min_unrouted"],
                        "best_key": run.best.as_ref().map(|b| b.key.clone()), "t": round2(run.elapsed())}));
        let blockers = res.blockers.clone();
        // the history always carries on; the paths are those of the last accepted round
        let st = res.state.take();
        if res.improved || best.is_none() {
            accepted = cand.clone();
            kept = st;
            last_blockers = blockers.clone();
            last_dead = res.dead.iter().cloned().collect();
            best = Some((res, uv.clone()));
        } else {
            if let (Some(k), Some(s)) = (kept.as_mut(), st) {
                if k.dims == s.dims {
                    k.hist = s.hist;
                }
            }
            tried_bad.extend(new_nets);
            cand = accepted.clone();
        }
        if finishing {
            break;
        }
        // choose the next rips: failed nets whose FreeCopper path needs the fewest foreign nets first
        let mut opts: Vec<(&String, &Vec<String>)> = blockers.iter().filter_map(|(n, b)| b.as_ref().map(|v| (n, v))).filter(|(_, v)| !v.is_empty() && v.iter().all(|x| !tried_bad.contains(x))).collect();
        opts.sort_by(|a, b| a.1.len().cmp(&b.1.len()).then(a.0.cmp(b.0)));
        let mut new: BTreeSet<String> = BTreeSet::new();
        let mut unblocked: Vec<String> = vec![];
        for (n, v) in opts {
            let add: Vec<&String> = v.iter().filter(|x| !cand.contains(*x) && !new.contains(*x)).collect();
            if new.len() + add.len() > cfg.cap {
                continue;
            }
            new.extend(add.into_iter().cloned());
            unblocked.push(n.clone());
        }
        if new.is_empty() {
            if by_iters || run.remaining() > 30.0 {
                finishing = true;
                first = vec![];
                continue;
            }
            break;
        }
        first = unblocked.into_iter().chain(new.iter().cloned()).collect();
        cand.extend(new);
    }
    let (res, uv) = best.unwrap_or_else(|| (RouteResult { routes: Routes::new(), reason: "time".into(), report: json!({}), diag: None, improved: false, blockers: BTreeMap::new(), state: None, dead: vec![] }, pruned.iter().cloned().collect()));
    (res, uv, log)
}

/// Split every segment at the points where another segment of the same net and layer ends in its interior (a
/// T junction). KiCad's dangling-track test (`TestTrackEndpointDangling`) measures a short branch against the END
/// POINTS of the track it lands on: a branch shorter than half its width that starts in the middle of a long
/// segment is reported as `track_dangling` although it is connected. With the trunk split at the junction, the
/// branch starts on an end point of both halves.
pub fn split_at_junctions(segs: &[Seg]) -> Vec<Seg> {
    (0..segs.len()).flat_map(|i| split_seg_at_junctions(i, segs)).collect()
}

/// The parts of `segs[i]` in `split_at_junctions(segs)` (in order; none for a zero-length segment): O(n) for one
/// segment where the whole split is O(n^2).
pub fn split_seg_at_junctions(i: usize, segs: &[Seg]) -> Vec<Seg> {
    let eps = 1e-6;
    let mut out = vec![];
    {
        let s = &segs[i];
        let len = crate::geom::dist(s.a, s.b);
        if len < eps {
            return out;
        }
        // parameters along s of other segments' end points that lie on s, strictly inside it
        let mut ts: Vec<f64> = vec![];
        for (j, o) in segs.iter().enumerate() {
            if i == j || o.layer != s.layer {
                continue;
            }
            for p in [o.a, o.b] {
                if crate::geom::pseg(p, s.a, s.b) > eps {
                    continue;
                }
                let t = ((p.0 - s.a.0) * (s.b.0 - s.a.0) + (p.1 - s.a.1) * (s.b.1 - s.a.1)) / (len * len);
                if t * len > eps && (1.0 - t) * len > eps {
                    ts.push(t);
                }
            }
        }
        ts.sort_by(|a, b| a.partial_cmp(b).unwrap());
        ts.dedup_by(|a, b| (*a - *b).abs() * len < eps);
        let mut prev = s.a;
        for t in ts {
            let q = (snap(s.a.0 + t * (s.b.0 - s.a.0)), snap(s.a.1 + t * (s.b.1 - s.a.1)));
            out.push(Seg { layer: s.layer.clone(), a: prev, b: q, w: s.w });
            prev = q;
        }
        out.push(Seg { layer: s.layer.clone(), a: prev, b: s.b, w: s.w });
    }
    out
}

/// `kopt-rs tidy`: existing tracks that a short track of their net (shorter than half its width) ends on
/// mid-segment are replaced by their two halves (see `split_at_junctions`). Nothing else changes: same copper, same connectivity. Arcs and locked tracks
/// are left alone. Returns the edits (rip by uuid + the halves as routes) and the number of tracks split.
pub fn tidy(m: &Model) -> (Edits, usize) {
    let mut ed = Edits { engine: "kopt-rs tidy".into(), rip_mode: "none".into(), no_merge: true, ..Default::default() };
    let mut by: BTreeMap<(String, String), Vec<&crate::model::Track>> = BTreeMap::new();
    for t in &m.tracks {
        if !t.net.is_empty() {
            by.entry((t.net.clone(), t.layer.clone())).or_default().push(t);
        }
    }
    let mut n = 0;
    for ((net, _), ts) in &by {
        let segs: Vec<Seg> = ts.iter().map(|t| Seg { layer: t.layer.clone(), a: t.a, b: t.b, w: t.w }).collect();
        for (i, t) in ts.iter().enumerate() {
            if t.mid.is_some() || t.locked || t.uuid.is_none() {
                continue;
            }
            // split this one against all the others of its net and layer
            // only branches shorter than half their width matter to KiCad's test; longer ones are left as they are
            let mut one = vec![segs[i].clone()];
            one.extend(segs.iter().enumerate().filter(|(j, o)| *j != i && crate::geom::dist(o.a, o.b) < o.w / 2.0 + 1e-6).map(|x| x.1.clone()));
            let parts: Vec<Seg> = split_at_junctions(&one).into_iter().filter(|p| {
                crate::geom::pseg(p.a, segs[i].a, segs[i].b) < 1e-6 && crate::geom::pseg(p.b, segs[i].a, segs[i].b) < 1e-6 && (p.w - segs[i].w).abs() < 1e-9
            }).collect();
            // the parts of segment i are the first ones returned; take those that add up to it
            let mut mine: Vec<Seg> = vec![];
            let mut at = segs[i].a;
            for p in &parts {
                if p.a == at && mine.iter().map(|q| crate::geom::dist(q.a, q.b)).sum::<f64>() < crate::geom::dist(segs[i].a, segs[i].b) - 1e-6 {
                    at = p.b;
                    mine.push(p.clone());
                }
            }
            if mine.len() > 1 && at == segs[i].b {
                ed.rip_uuids.push(t.uuid.clone().unwrap());
                ed.routes.entry(net.clone()).or_default().segs.extend(mine);
                n += 1;
            }
        }
    }
    (ed, n)
}

/// Restore pass (`kopt-rs restore`, DESIGN-AUTOROUTER section 15): nets that have more missing connections on `m`
/// than on the reference board `m0` (they were ripped and not fully routed again) get their copper of `m0` back when
/// it is still exact-legal on `m` without their present copper. One net at a time, most missing connections first;
/// a restored net is part of the board for the next. Nets with arcs or locked copper are left alone. Returns the
/// edits (rip of the net's present copper by uuid, its old copper as routes) and a report.
pub fn restore(m: &Model, m0: &Model, rules: &Rules, sel: &[String]) -> (Edits, Value) {
    let count = |mm: &Model| {
        let obs = Obstacles::new(mm, rules, &|_| false, true);
        conn::unrouted(&obs, &Routes::new(), sel, &BTreeMap::new())
    };
    let (u1, u0) = (count(m), count(m0));
    let mut worse: Vec<(String, usize, usize)> = sel.iter().filter_map(|n| {
        let (a, b) = (u0.get(n).copied().unwrap_or(0), u1.get(n).copied().unwrap_or(0));
        (b > a).then(|| (n.clone(), a, b))
    }).collect();
    worse.sort_by(|x, y| (y.2 - y.1).cmp(&(x.2 - x.1)).then(x.0.cmp(&y.0)));
    let mut cur = m.clone();
    let mut ed = Edits { engine: "kopt-rs restore".into(), rip_mode: "none".into(), ..Default::default() };
    let mut log = vec![];
    for (n, a, b) in &worse {
        let old_t: Vec<&crate::model::Track> = m0.tracks.iter().filter(|t| &t.net == n).collect();
        let old_v: Vec<&crate::model::Via> = m0.vias.iter().filter(|v| &v.net == n).collect();
        if old_t.iter().any(|t| t.mid.is_some()) || cur.tracks.iter().any(|t| &t.net == n && (t.locked || t.uuid.is_none())) || cur.vias.iter().any(|v| &v.net == n && (v.locked || v.uuid.is_none())) {
            log.push(json!({"net": n, "before": a, "now": b, "restored": false, "why": "arc, locked or unnamed copper"}));
            continue;
        }
        let route = NetRoute {
            segs: old_t.iter().map(|t| Seg { layer: t.layer.clone(), a: t.a, b: t.b, w: t.w }).collect(),
            vias: old_v.iter().map(|v| NewVia { xy: (v.x, v.y), d: v.d, drill: v.drill, layers: None }).collect(),
        };
        let mut without = cur.clone();
        without.tracks.retain(|t| &t.net != n);
        without.vias.retain(|v| &v.net != n);
        let obs = Obstacles::new(&without, rules, &|_| false, true);
        let mut rt = Routes::new();
        rt.insert(n.clone(), route.clone());
        let bad = check_new_copper(&obs, &rt, rules);
        if !bad.is_empty() {
            let why: Vec<String> = bad.values().flatten().take(2).map(|r| format!("{:?}", r)).collect();
            log.push(json!({"net": n, "before": a, "now": b, "restored": false, "why": why}));
            continue;
        }
        // through vias only on a board that allows nothing else
        ed.rip_uuids.extend(cur.tracks.iter().filter(|t| &t.net == n).filter_map(|t| t.uuid.clone()));
        ed.rip_uuids.extend(cur.vias.iter().filter(|v| &v.net == n).filter_map(|v| v.uuid.clone()));
        cur = without;
        for t in &old_t {
            cur.tracks.push(crate::model::Track { uuid: None, ..(*t).clone() });
        }
        for v in &old_v {
            cur.vias.push(crate::model::Via { uuid: None, ..(*v).clone() });
        }
        ed.routes.insert(n.clone(), route);
        log.push(json!({"net": n, "before": a, "now": b, "restored": true, "tracks": old_t.len(), "vias": old_v.len()}));
    }
    let after = count(&cur);
    let rep = json!({"worse_than_reference": worse.len(), "restored": ed.routes.len(),
        "unrouted_before": u1.values().sum::<usize>(), "unrouted_after": after.values().sum::<usize>(), "reference": u0.values().sum::<usize>(), "nets": log});
    (ed, rep)
}

/// The router's grid with every selected net's existing tracks and vias removed (pads, holes of pads, zone-net and
/// no-net copper, edges and keepouts stay): the FreeCopper probe's masks.
pub fn pads_only_grid(r: &Router, rules: &Rules, obs: &Obstacles, sel: &[String], layers: &[String], o: &RouteOpts, bbox: [f64; 4]) -> Grid {
    let selset: HashSet<&String> = sel.iter().collect();
    let mut op = obs.clone();
    op.items.retain(|it| !(selset.contains(&it.net) && it.refd != "zone" && (matches!(it.kind, Kind::Track | Kind::Via) || (it.kind == Kind::Hole && it.refd.is_empty()))));
    op.build();
    let mut g = Grid::new(bbox, rules, &op, sel, layers, o.pitch);
    if !rules.via_type_ok("through") {
        for vm in g.vmask.iter_mut() {
            vm.iter_mut().for_each(|v| *v = BLOCK);
        }
    }
    assert_eq!((g.nx, g.ny, g.l, g.classes.len()), (r.g.nx, r.g.ny, r.g.l, r.g.classes.len()));
    g
}

fn round2(x: f64) -> f64 {
    (x * 100.0).round() / 100.0
}

/// regex helper for tests and CLI
pub fn re(p: &str) -> Regex {
    Regex::new(p).unwrap()
}

pub fn shape_of_seg(s: &Seg) -> Shape {
    Shape::seg(s.a, s.b)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::config::Config;
    use crate::obstacles::{tests::syn_model, Obstacles, Seg};

    /// two nets of equal pad spread (ties in net order) on a 30x30 board
    fn tie_model() -> Model {
        let pad = |net: &str, x: f64, y: f64| serde_json::json!({"num": "1", "net": net, "x": x, "y": y, "w": 0.8, "h": 0.95, "layers": ["F.Cu"], "type": "smd",
            "poly": [[x-0.4,y-0.475],[x+0.4,y-0.475],[x+0.4,y+0.475],[x-0.4,y+0.475]]});
        let mut fps = vec![];
        let names = ["N1", "N2", "N3", "N4", "N5", "N6"];
        for (i, n) in names.iter().enumerate() {
            let y = 4.0 + 4.0 * i as f64;
            fps.push(serde_json::json!({"ref": format!("R{i}"), "x": 5.0, "y": y, "pads": [pad(n, 5.0, y), pad(n, 7.0, y)]}));
        }
        let nets: serde_json::Map<String, serde_json::Value> = names.iter().map(|n| (n.to_string(), serde_json::json!({"class": "Default"}))).collect();
        serde_json::from_value(serde_json::json!({
            "layers": [{"id":0,"name":"F.Cu"},{"id":2,"name":"B.Cu"}],
            "rules": {"copper_edge":0.3,"hole_clearance":0.25,"hole_to_hole":0.25,"min_clearance":0.0,"min_track":0.1,"min_via_d":0.4,"min_drill":0.2},
            "netclasses": {"Default":{"clearance":0.2,"track":0.2,"via_d":0.6,"via_drill":0.3}},
            "nets": nets, "outline": [{"outer": [[0,0],[30,0],[30,30],[0,30]], "holes": []}], "outline_bbox": [0,0,30,30],
            "footprints": fps
        })).unwrap()
    }

    fn order_of(m: &Model, seed: u64) -> Vec<String> {
        let nets: Vec<String> = m.nets.keys().cloned().collect();
        net_order(m, &nets, seed)
    }

    #[test]
    fn seed_changes_order_and_same_seed_repeats() {
        let m = tie_model();
        let base = order_of(&m, 7);
        assert_eq!(base, order_of(&m, 7));
        let differs = (0..16u64).any(|s| order_of(&m, s) != base);
        assert!(differs, "no seed in 0..16 changed the order of equal-length nets");
        let mut sorted = base.clone();
        sorted.sort();
        assert_eq!(sorted, vec!["N1", "N2", "N3", "N4", "N5", "N6"]);
    }

    #[test]
    fn pair_nets_are_consecutive() {
        let mut m = tie_model();
        // rename N1/N2 to a P/N pair and check they stay adjacent for every seed
        m.nets.insert("D_P".into(), m.nets["N1"].clone());
        m.nets.insert("D_N".into(), m.nets["N2"].clone());
        m.nets.remove("N1");
        m.nets.remove("N2");
        for f in m.footprints.iter_mut() {
            for p in f.pads.iter_mut() {
                p.net = match p.net.as_str() { "N1" => "D_P".into(), "N2" => "D_N".into(), o => o.into() };
            }
        }
        for s in 0..8u64 {
            let o = order_of(&m, s);
            let ip = o.iter().position(|n| n == "D_P").unwrap();
            let inn = o.iter().position(|n| n == "D_N").unwrap();
            assert_eq!((ip as i64 - inn as i64).abs(), 1, "seed {s}: {o:?}");
        }
    }

    /// pad sites of SIG1 in syn_model: centroids (10.825,10) and (19.175,10)
    fn sig1_pads() -> PadSites {
        let m = syn_model();
        let r = Rules::new(&m, &Config::default());
        let ob = Obstacles::new(&m, &r, &|_| false, true);
        pad_sites(&ob)
    }

    #[test]
    fn via_attribution_to_pads() {
        let pads = sig1_pads();
        let near_a = [(10.4, 10.0), (11.2, 10.0)];
        // two vias at the same pad: over a limit of 1, fine at 2
        assert_eq!(pad_overs(&pads, "SIG1", &near_a, 1).len(), 1);
        assert_eq!(pad_overs(&pads, "SIG1", &near_a, 2).len(), 0);
        // one via at each pad passes a limit of 1
        assert!(pad_overs(&pads, "SIG1", &[(10.4, 10.0), (19.6, 10.0)], 1).is_empty());
        // a mid-route via far from both pads is not attributed
        assert!(pad_overs(&pads, "SIG1", &[(15.0, 10.0), (10.4, 10.0)], 1).is_empty());
        // vias of a net with no pads are ignored
        assert!(pad_overs(&pads, "NOPE", &near_a, 1).is_empty());
    }

    #[test]
    fn router_legal_rejects_second_via_at_pad() {
        let m = syn_model();
        let rules = Rules::new(&m, &Config::default());
        let obs = Obstacles::new(&m, &rules, &|_| false, true);
        let layers = m.layer_names();
        let nets = vec!["SIG1".to_string()];
        // two vias at pad A (both within VIA_IN_PAD_MM of its outline), realised as two layer changes
        let via_path = |r: &Router, xy: (f64, f64)| {
            let li0 = r.g.layers.iter().position(|x| x == "F.Cu").unwrap();
            let li1 = r.g.layers.iter().position(|x| x == "B.Cu").unwrap();
            let (y, x) = r.g.cell_of(xy.0, xy.1);
            vec![r.g.flat(li0, y as usize, x as usize), r.g.flat(li1, y as usize, x as usize)]
        };
        let build = |limit: usize| {
            let o = RouteOpts { max_vias_per_pad: limit, ..Default::default() };
            let mut r = Router::new(&m, &rules, &obs, &nets, &layers, &o, m.outline_bbox);
            let p1 = via_path(&r, (10.4, 10.0));
            let p2 = via_path(&r, (11.2, 10.0));
            r.paths.insert("SIG1".into(), vec![p1, p2]);
            r.legal(&obs, &rules, &nets)
        };
        let (routes1, bad1) = build(1);
        assert!(!routes1.contains_key("SIG1"), "limit 1 must drop the net");
        assert!(bad1["SIG1"].iter().any(|x| matches!(x, Reason::PadVias { .. })));
        let (routes2, _) = build(2);
        assert_eq!(routes2["SIG1"].vias.len(), 2, "limit 2 keeps both vias");
    }

    #[test]
    fn metrics_skew_and_via_violations() {
        // X_P is 10 mm, X_N is 7 mm: skew 3 mm
        let m: Model = serde_json::from_value(serde_json::json!({
            "layers": [{"id":0,"name":"F.Cu"}],
            "rules": {"copper_edge":0.3,"min_track":0.1},
            "netclasses": {"Default":{"clearance":0.2,"track":0.2,"via_d":0.6,"via_drill":0.3}},
            "nets": {"X_P": {"class": "Default"}, "X_N": {"class": "Default"}},
            "outline": [], "outline_bbox": [0,0,30,30], "footprints": [],
            "tracks": [
                {"net": "X_P", "layer": "F.Cu", "a": [0.0, 0.0], "b": [10.0, 0.0], "w": 0.2},
                {"net": "X_N", "layer": "F.Cu", "a": [0.0, 5.0], "b": [7.0, 5.0], "w": 0.2}
            ]
        })).unwrap();
        let sel: HashSet<String> = ["X_P", "X_N"].iter().map(|s| s.to_string()).collect();
        let mt = route_metrics(&m, &|_| false, &sel, &Routes::new(), 0, 0, &PadSites::new(), 1);
        assert!((mt["skew"] - 3.0).abs() < 1e-9, "skew {}", mt["skew"]);
        assert_eq!(mt["via_violations"], 0.0);
        // a route with two vias at SIG1's pad counts one excess via at limit 1
        let obs_m = syn_model();
        let rules = Rules::new(&obs_m, &Config::default());
        let ob = Obstacles::new(&obs_m, &rules, &|_| false, true);
        let pads = pad_sites(&ob);
        let mut routes = Routes::new();
        let via = |x: f64| NewVia { xy: (x, 10.0), d: 0.6, drill: 0.3, layers: None };
        routes.insert("SIG1".into(), NetRoute { segs: vec![Seg { layer: "F.Cu".into(), a: (0.0, 1.0), b: (1.0, 1.0), w: 0.2 }], vias: vec![via(10.4), via(11.2)] });
        let sel2: HashSet<String> = ["SIG1".to_string()].into_iter().collect();
        let mt = route_metrics(&obs_m, &|_| false, &sel2, &routes, 0, 0, &pads, 1);
        assert_eq!(mt["via_violations"], 1.0);
    }
}

#[cfg(test)]
mod aco_tests {
    use super::*;
    use crate::config::Config;
    use crate::obstacles::{tests::syn_model, Obstacles};

    #[test]
    fn ant_colony_connects_without_fallback() {
        let m = syn_model();
        let rules = Rules::new(&m, &Config::default());
        let obs = Obstacles::new(&m, &rules, &|_| false, true);
        let layers = m.layer_names();
        let nets = vec!["SIG1".to_string()];
        let o = RouteOpts { aco: true, aco_ants: 24, seed: 3, ..Default::default() };
        let mut r = Router::new(&m, &rules, &obs, &nets, &layers, &o, m.outline_bbox);
        assert!(r.route_net("SIG1"), "ants failed to connect SIG1");
        assert!(r.aco_hits >= 1);
        assert_eq!(r.aco_fallbacks, 0);
        // the grown path is a real connection: its last cell is a target of the second component
        let p = &r.paths["SIG1"][0];
        assert!(p.len() >= 2);
        let (routes, bad) = r.legal(&obs, &rules, &nets);
        assert!(routes.contains_key("SIG1"), "not legal: {bad:?}");
    }
}

#[cfg(test)]
mod legalizer_tests {
    use super::*;
    use crate::config::Config;
    use crate::obstacles::{tests::syn_model, Obstacles};

    fn pairs(v: &[(&str, &str)]) -> Vec<(String, String)> {
        v.iter().map(|(a, b)| (a.to_string(), b.to_string())).collect()
    }

    #[test]
    fn mis_keeps_two_where_drop_all_keeps_none() {
        // A-B and B-C conflict: the greedy drop removes the middle net and keeps A and C
        let conf: BTreeSet<String> = ["A", "B", "C"].iter().map(|s| s.to_string()).collect();
        let dropped = greedy_drop(&pairs(&[("A", "B"), ("B", "C")]), &|_| 1);
        let kept_mis: Vec<&String> = conf.iter().filter(|n| !dropped.contains(*n)).collect();
        assert_eq!(dropped.iter().cloned().collect::<Vec<_>>(), vec!["B".to_string()]);
        assert_eq!(kept_mis.len(), 2);
        // drop-all keeps only nets outside the conflict set, so none of A, B, C
        let kept_drop_all = conf.iter().filter(|n| !conf.contains(*n)).count();
        assert_eq!(kept_drop_all, 0);
    }

    #[test]
    fn greedy_drop_prefers_fewer_connections_on_ties() {
        // A and B have the same degree; A has 3 connections, B has 1: B goes first
        let cost = |n: &str| if n == "A" { 3 } else { 1 };
        let dropped = greedy_drop(&pairs(&[("A", "B")]), &cost);
        assert_eq!(dropped.iter().cloned().collect::<Vec<_>>(), vec!["B".to_string()]);
    }

    #[test]
    fn greedy_drop_leaves_no_edge() {
        // a triangle plus a pendant edge: after the drop no two kept nets share an edge
        let e = pairs(&[("A", "B"), ("B", "C"), ("A", "C"), ("C", "D")]);
        let dropped = greedy_drop(&e, &|_| 1);
        for (a, b) in &e {
            assert!(dropped.contains(a) || dropped.contains(b), "edge {a}-{b} survives");
        }
    }

    #[test]
    fn conflict_edges_follow_the_kernel_on_a_synthetic_board() {
        let m = syn_model();
        let rules = Rules::new(&m, &Config::default());
        let obs = Obstacles::new(&m, &rules, &|_| false, true);
        let layers = m.layer_names();
        let nets = vec!["SIG1".to_string()];
        let mut r = Router::new(&m, &rules, &obs, &nets, &layers, &RouteOpts::default(), m.outline_bbox);
        // three nets on F.Cu cells in a row: A at f0, B one cell right, C two cells right
        let (y, x) = r.g.cell_of(10.0, 10.0);
        let li0 = r.g.layers.iter().position(|x| x == "F.Cu").unwrap();
        let f0 = r.g.flat(li0, y as usize, x as usize);
        let cells = [f0, r.g.flat(li0, y as usize, x as usize + 1), r.g.flat(li0, y as usize, x as usize + 2)];
        let names = ["A", "B", "C"];
        r.nets = names.iter().map(|s| s.to_string()).collect();
        for (n, &f) in names.iter().zip(cells.iter()) {
            r.routed.insert(n.to_string(), true);
            r.cells.insert(n.to_string(), vec![f]);
            r.vias.insert(n.to_string(), vec![]);
            r.commit(n, 1);
        }
        let conf: BTreeSet<String> = names.iter().map(|s| s.to_string()).collect();
        let edges = conflict_edges(&r, &conf);
        let has = |a: &str, b: &str| edges.contains(&(a.to_string(), b.to_string()));
        // adjacent cells conflict (kernel reaches one cell); cells two apart are the test of the kernel radius
        assert!(r.kt.contains(&(0, 1)), "kernel must reach the neighbouring cell: {:?}", r.kt);
        assert!(has("A", "B") && has("B", "C"), "edges {edges:?}");
        // the kernel is the 3x3 neighbourhood: A and C (two cells apart) do not conflict, so the graph is a path
        assert!(!r.kt.contains(&(0, 2)), "kernel {:?}", r.kt);
        assert!(!has("A", "C"), "edges {edges:?}");
        let dropped = greedy_drop(&edges.iter().cloned().collect::<Vec<_>>(), &|_| 1);
        assert_eq!(dropped.iter().cloned().collect::<Vec<_>>(), vec!["B".to_string()]);
        assert_eq!(names.len() - dropped.len(), 2, "mis keeps two of the three");
    }
}

#[cfg(test)]
mod blocker_tests {
    use super::*;
    use crate::config::Config;

    /// one copper layer (no vias), 30x30. Net A: pads (5,15) and (25,15). Net F: pads (13,1) and (17,1), joined by an
    /// existing U-shaped track down to y = 29.4 that walls A off. With `pad_wall`, F's copper is instead one tall pad
    /// (x 14.5..15.5 over the whole board height) plus a second pad, and has no track.
    fn wall_model(pad_wall: bool) -> Model {
        let pad = |num: &str, net: &str, x: f64, y: f64, w: f64, h: f64| {
            json!({"num": num, "net": net, "x": x, "y": y, "w": w, "h": h, "layers": ["F.Cu"], "type": "smd",
                   "poly": [[x-w/2.0,y-h/2.0],[x+w/2.0,y-h/2.0],[x+w/2.0,y+h/2.0],[x-w/2.0,y+h/2.0]]})
        };
        let t = |u: &str, a: [f64; 2], b: [f64; 2]| json!({"net": "F", "layer": "F.Cu", "a": a, "b": b, "w": 0.2, "uuid": u});
        let (fpads, tracks) = if pad_wall {
            (vec![pad("1", "F", 15.0, 15.0, 1.0, 32.0), pad("2", "F", 27.0, 27.0, 1.0, 1.0)], vec![])
        } else {
            (vec![pad("1", "F", 13.0, 1.0, 1.0, 1.0), pad("2", "F", 17.0, 1.0, 1.0, 1.0)],
             vec![t("u1", [13.0, 1.0], [13.0, 29.4]), t("u2", [13.0, 29.4], [17.0, 29.4]), t("u3", [17.0, 29.4], [17.0, 1.0])])
        };
        serde_json::from_value(json!({
            "layers": [{"id":0,"name":"F.Cu"}],
            "rules": {"copper_edge":0.3,"hole_clearance":0.25,"hole_to_hole":0.25,"min_track":0.1,"min_via_d":0.4,"min_drill":0.2},
            "netclasses": {"Default":{"clearance":0.2,"track":0.2,"via_d":0.6,"via_drill":0.3}},
            "nets": {"A":{"class":"Default"},"F":{"class":"Default"}},
            "outline": [{"outer": [[0,0],[30,0],[30,30],[0,30]], "holes": []}], "outline_bbox": [0,0,30,30],
            "footprints": [{"ref":"U1","x":5,"y":15,"pads":[pad("1","A",5.0,15.0,1.0,1.0)]},
                           {"ref":"U2","x":25,"y":15,"pads":[pad("1","A",25.0,15.0,1.0,1.0)]},
                           {"ref":"U3","x":15,"y":1,"pads":fpads}],
            "tracks": tracks
        }))
        .unwrap()
    }

    fn probe(pad_wall: bool) -> (bool, Option<BTreeSet<String>>) {
        let m = wall_model(pad_wall);
        let rules = Rules::new(&m, &Config::default());
        let obs = Obstacles::new(&m, &rules, &|_| false, true);
        let layers = m.layer_names();
        let sel = vec!["A".to_string(), "F".to_string()];
        let o = RouteOpts::default();
        let mut r = Router::new(&m, &rules, &obs, &sel, &layers, &o, m.outline_bbox);
        let routed = r.route_net("A");
        let pg = pads_only_grid(&r, &rules, &obs, &sel, &layers, &o, m.outline_bbox);
        let mut pg = pg;
        (routed, r.free_copper("A", &mut pg, &obs, &rules))
    }

    #[test]
    fn free_copper_connects_when_foreign_track_freed_not_through_pad() {
        // the U track walls A off; FreeCopper frees it and names F as the net to rip
        let (routed, b) = probe(false);
        assert!(!routed, "A must be blocked by F's track");
        assert_eq!(b, Some(["F".to_string()].into_iter().collect()));
        // a foreign pad wall stays an obstacle: no FreeCopper path
        let (routed, b) = probe(true);
        assert!(!routed);
        assert_eq!(b, None);
    }

    #[test]
    fn rip_blockers_routes_blocked_net_and_reroutes_foreign_net() {
        let m = wall_model(false);
        let rules = Rules::new(&m, &Config::default());
        let sel = select_nets(&m, &RouteOpts::default());
        assert_eq!(sel, vec!["A".to_string(), "F".to_string()]);
        let layers = m.layer_names();
        let d = std::env::temp_dir().join(format!("kopt-blockers-{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&d);
        let mut run = Runner::new(&d, Some("unrouted,via_violations,vias,length"), 20.0, 60.0, 30.0, None, true).unwrap();
        let o = RouteOpts { rip: "blockers".into(), iterations: 10, ..Default::default() };
        let cfg = BlockerCfg { cap: 4, first_round_s: 5.0, round_s: 5.0, ..Default::default() };
        let make = |r: &Routes, mt: &Metrics, uu: &[String]| Edits { rip_uuids: uu.to_vec(), routes: r.clone(), metrics: mt.clone(), ..Default::default() };
        let (res, uu, log) = route_blockers(&m, &rules, &sel, &layers, &o, &mut run, &HashSet::new(), false, m.outline_bbox, &cfg, &make);
        run.close();
        assert!(res.routes.contains_key("A"), "A not routed; rounds {log:?}");
        assert!(res.routes.contains_key("F"), "F not rerouted; rounds {log:?}");
        for u in ["u1", "u2", "u3"] {
            assert!(uu.contains(&u.to_string()), "{u} not ripped: {uu:?}");
        }
        assert_eq!(run.best.as_ref().unwrap().metrics["unrouted"], 0.0);
        // the result is legal against the board with F's old copper removed
        let rip = rip_with_uuids(Box::new(|_| false), std::sync::Arc::new(uu.iter().cloned().collect()));
        let obs = Obstacles::new(&m, &rules, &*rip, true);
        assert!(check_new_copper(&obs, &res.routes, &rules).is_empty());
        assert!(conn::unrouted(&obs, &res.routes, &sel, &BTreeMap::new()).is_empty());
        let _ = std::fs::remove_dir_all(&d);
    }
}

#[cfg(test)]
mod partial_tests {
    use super::*;
    use crate::config::Config;

    /// one copper layer, 30x30. Net P: pads at (5,5), (15,5) and (25,25); the third sits in a closed box of net W's
    /// track (W: pads (22,22) and (28,28) on the box). Net Q: two pads, both free.
    fn model() -> Model {
        let pad = |num: &str, net: &str, x: f64, y: f64| json!({"num": num, "net": net, "x": x, "y": y, "w": 1.0, "h": 1.0, "layers": ["F.Cu"], "type": "smd",
            "poly": [[x-0.5,y-0.5],[x+0.5,y-0.5],[x+0.5,y+0.5],[x-0.5,y+0.5]]});
        let t = |u: &str, a: [f64; 2], b: [f64; 2]| json!({"net": "W", "layer": "F.Cu", "a": a, "b": b, "w": 0.2, "uuid": u});
        serde_json::from_value(json!({
            "layers": [{"id":0,"name":"F.Cu"}],
            "rules": {"copper_edge":0.3,"hole_clearance":0.25,"hole_to_hole":0.25,"min_track":0.1,"min_via_d":0.4,"min_drill":0.2},
            "netclasses": {"Default":{"clearance":0.2,"track":0.2,"via_d":0.6,"via_drill":0.3}},
            "nets": {"P":{"class":"Default"},"W":{"class":"Default"},"Q":{"class":"Default"}},
            "outline": [{"outer": [[0,0],[30,0],[30,30],[0,30]], "holes": []}], "outline_bbox": [0,0,30,30],
            "footprints": [{"ref":"U1","x":5,"y":5,"pads":[pad("1","P",5.0,5.0)]}, {"ref":"U2","x":15,"y":5,"pads":[pad("1","P",15.0,5.0)]},
                           {"ref":"U3","x":25,"y":25,"pads":[pad("1","P",25.0,25.0)]},
                           {"ref":"U4","x":22,"y":22,"pads":[pad("1","W",22.0,22.0), pad("2","W",28.0,28.0)]},
                           {"ref":"U5","x":5,"y":20,"pads":[pad("1","Q",5.0,20.0), pad("2","Q",12.0,20.0)]}],
            "tracks": [t("w1", [22.0, 22.0], [28.0, 22.0]), t("w2", [28.0, 22.0], [28.0, 28.0]), t("w3", [28.0, 28.0], [22.0, 28.0]), t("w4", [22.0, 28.0], [22.0, 22.0])]
        })).unwrap()
    }

    fn router(partial: bool) -> (Router, Obstacles, Rules, Model) {
        let m = model();
        let rules = Rules::new(&m, &Config::default());
        let obs = Obstacles::new(&m, &rules, &|_| false, true);
        let sel = vec!["P".to_string(), "Q".to_string()];
        let o = RouteOpts { partial, ..Default::default() };
        let r = Router::new(&m, &rules, &obs, &sel, &m.layer_names(), &o, m.outline_bbox);
        (r, obs, rules, m)
    }

    #[test]
    fn walled_terminal_is_found_without_a_search_and_partial_routes_the_rest() {
        let (mut r, _, _, _) = router(false);
        // pockets: the pad in the box is walled in, the other two are in the open area
        let pk = r.pockets("P");
        assert_eq!(pk.iter().filter(|x| **x >= 0).count(), 1, "{pk:?}");
        assert_eq!(pk.iter().filter(|x| **x == -1).count(), 2);
        assert_eq!(r.pockets("Q"), vec![-1, -1]);
        // all or nothing: P fails (as before), Q routes
        assert!(!r.route_net("P"));
        assert!(r.route_net("Q"));
        // partial: the two free pads of P are joined, one connection stays open
        let (mut r, obs, rules, _) = router(true);
        assert!(r.route_net("P"));
        assert_eq!(r.missing["P"], 1);
        assert_eq!(r.paths["P"].len(), 1);
        assert!(r.route_net("Q"));
        assert_eq!(r.missing["Q"], 0);
        let (routes, bad) = r.legal(&obs, &rules, &["P".to_string(), "Q".to_string()]);
        assert!(bad.is_empty(), "{bad:?}");
        let per = conn::unrouted(&obs, &routes, &["P".to_string(), "Q".to_string()], &BTreeMap::new());
        assert_eq!(per.get("P"), Some(&1));
        assert_eq!(per.get("Q"), None);
    }

    #[test]
    fn route_counts_the_open_connection_of_a_partial_net() {
        let m = model();
        let rules = Rules::new(&m, &Config::default());
        let obs = Obstacles::new(&m, &rules, &|_| false, true);
        let sel = vec!["P".to_string(), "Q".to_string()];
        let mk = |r: &Routes, mt: &Metrics| Edits { routes: r.clone(), metrics: mt.clone(), ..Default::default() };
        let mut res = vec![];
        for partial in [false, true] {
            let d = std::env::temp_dir().join(format!("kopt-partial-{}-{}", std::process::id(), partial));
            let _ = std::fs::remove_dir_all(&d);
            let mut run = Runner::new(&d, Some("unrouted,via_violations,vias,length"), 60.0, 60.0, 30.0, None, true).unwrap();
            let o = RouteOpts { partial, iterations: 6, ..Default::default() };
            let r = route(&m, &rules, &obs, &sel, &m.layer_names(), &o, &mut run, &|_| false, m.outline_bbox, &mk);
            run.close();
            res.push((run.best.as_ref().unwrap().metrics["unrouted"], r.routes.contains_key("P"), r.dead.clone()));
            let _ = std::fs::remove_dir_all(&d);
        }
        // without partial: P is dead, both its connections are open; with it: one
        assert_eq!(res[0], (2.0, false, vec!["P".to_string()]));
        assert_eq!(res[1], (1.0, true, vec![]));
    }
}

#[cfg(test)]
mod junction_tests {
    use super::*;

    fn seg(a: (f64, f64), b: (f64, f64)) -> Seg {
        Seg { layer: "F.Cu".into(), a, b, w: 0.254 }
    }

    #[test]
    fn a_trunk_is_split_where_a_branch_ends_on_it() {
        // trunk (0,0)-(10,10) (a diagonal), a 0.095 mm branch starting in its middle, then the rest of the branch
        let segs = vec![seg((0.0, 0.0), (10.0, 10.0)), seg((4.0, 4.0), (4.0, 4.095)), seg((4.0, 4.095), (2.0, 6.095))];
        let out = split_at_junctions(&segs);
        assert_eq!(out.len(), 4);
        assert_eq!((out[0].a, out[0].b), ((0.0, 0.0), (4.0, 4.0)));
        assert_eq!((out[1].a, out[1].b), ((4.0, 4.0), (10.0, 10.0)));
        // same copper: total length unchanged, widths kept
        let len = |v: &[Seg]| v.iter().map(|s| crate::geom::dist(s.a, s.b)).sum::<f64>();
        assert!((len(&segs) - len(&out)).abs() < 1e-9);
        assert!(out.iter().all(|s| s.w == 0.254));
        // end-to-end joints, crossings without an end point and other layers do not split anything
        let plain = vec![seg((0.0, 0.0), (5.0, 0.0)), seg((5.0, 0.0), (5.0, 5.0)), seg((2.0, -1.0), (2.0, 1.0)), Seg { layer: "B.Cu".into(), a: (3.0, 0.0), b: (3.0, 2.0), w: 0.254 }];
        assert_eq!(split_at_junctions(&plain), plain);
    }

    #[test]
    fn one_segment_split_equals_its_parts_of_the_whole_split() {
        // canon uses `split_seg_at_junctions(i, ..)` for track i: it must be exactly the parts `split_at_junctions`
        // gives that segment, in any order of the others (a grid of crossings, T junctions, a duplicate, a dot)
        let mut segs = vec![seg((0.0, 0.0), (10.0, 0.0)), seg((0.0, 0.0), (10.0, 0.0)), seg((3.0, 3.0), (3.0, 3.0))];
        for k in 0..12 {
            let x = 0.7 * k as f64;
            segs.push(seg((x, 0.0), (x + 0.3, 2.0 + 0.1 * k as f64)));
            segs.push(seg((x, -1.0), (x, 0.0)));
            segs.push(seg((0.0, x * 0.3), (10.0, x * 0.3 + 1.0)));
        }
        let mut whole = vec![];
        for i in 0..segs.len() {
            let mut one = vec![segs[i].clone()];
            one.extend(segs.iter().enumerate().filter(|(j, _)| *j != i).map(|x| x.1.clone()));
            let all = split_at_junctions(&one);
            let mine = split_seg_at_junctions(i, &segs);
            assert_eq!(all[..mine.len()], mine[..], "segment {i}");
            assert_eq!(split_seg_at_junctions(0, &one), mine);
            whole.extend(mine);
        }
        assert_eq!(whole, split_at_junctions(&segs));
    }

    #[test]
    fn tidy_splits_existing_tracks_only_at_junctions() {
        let t = |u: &str, a: [f64; 2], b: [f64; 2], net: &str| json!({"net": net, "layer": "F.Cu", "a": a, "b": b, "w": 0.254, "uuid": u});
        let m: Model = serde_json::from_value(json!({
            "layers": [{"id":0,"name":"F.Cu"}], "rules": {}, "netclasses": {"Default":{"clearance":0.2,"track":0.2,"via_d":0.6,"via_drill":0.3}},
            "nets": {"A":{"class":"Default"},"B":{"class":"Default"}}, "outline_bbox": [0,0,30,30], "footprints": [],
            "tracks": [t("trunk", [0.0, 0.0], [10.0, 10.0], "A"), t("stub", [4.0, 4.0], [4.0, 4.095], "A"), t("rest", [4.0, 4.095], [2.0, 6.095], "A"),
                       t("long", [7.0, 7.0], [7.0, 2.0], "A"), t("other", [6.0, 6.0], [6.0, 9.0], "B")]
        })).unwrap();
        let (ed, n) = tidy(&m);
        // only the trunk is split, and only at the short stub (the long branch at (7, 7) is fine for KiCad; net B's
        // track ending on it is another net)
        assert_eq!(n, 1);
        assert_eq!(ed.rip_uuids, vec!["trunk".to_string()]);
        let segs = &ed.routes["A"].segs;
        assert_eq!(segs.len(), 2);
        assert_eq!((segs[0].a, segs[0].b, segs[1].a, segs[1].b), ((0.0, 0.0), (4.0, 4.0), (4.0, 4.0), (10.0, 10.0)));
        // a second pass has nothing to do on the result
        let mut m2 = m.clone();
        m2.tracks.retain(|x| x.uuid.as_deref() != Some("trunk"));
        for (k, sg) in segs.iter().enumerate() {
            m2.tracks.push(crate::model::Track { net: "A".into(), layer: sg.layer.clone(), a: sg.a, b: sg.b, w: sg.w, locked: false, uuid: Some(format!("h{k}")), mid: None });
        }
        assert_eq!(tidy(&m2).1, 0);
    }
}

#[cfg(test)]
mod restore_tests {
    use super::*;
    use crate::config::Config;

    /// reference board: nets A and B, each two pads joined by one track. Board now: A's track is gone (ripped);
    /// in the second case a new track of net C lies across where it was.
    fn boards(blocked: bool) -> (Model, Model) {
        let pad = |num: &str, net: &str, x: f64, y: f64| json!({"num": num, "net": net, "x": x, "y": y, "w": 1.0, "h": 1.0, "layers": ["F.Cu"], "type": "smd",
            "poly": [[x-0.5,y-0.5],[x+0.5,y-0.5],[x+0.5,y+0.5],[x-0.5,y+0.5]]});
        let t = |net: &str, u: &str, a: [f64; 2], b: [f64; 2]| json!({"net": net, "layer": "F.Cu", "a": a, "b": b, "w": 0.2, "uuid": u});
        let mk = |tracks: Vec<Value>| -> Model {
            serde_json::from_value(json!({
                "layers": [{"id":0,"name":"F.Cu"}],
                "rules": {"copper_edge":0.3,"hole_clearance":0.25,"hole_to_hole":0.25,"min_track":0.1,"min_via_d":0.4,"min_drill":0.2},
                "netclasses": {"Default":{"clearance":0.2,"track":0.2,"via_d":0.6,"via_drill":0.3}},
                "nets": {"A":{"class":"Default"},"B":{"class":"Default"},"C":{"class":"Default"}},
                "outline": [{"outer": [[0,0],[30,0],[30,30],[0,30]], "holes": []}], "outline_bbox": [0,0,30,30],
                "footprints": [{"ref":"U1","x":5,"y":10,"pads":[pad("1","A",5.0,10.0), pad("2","A",25.0,10.0)]},
                               {"ref":"U2","x":5,"y":20,"pads":[pad("1","B",5.0,20.0), pad("2","B",25.0,20.0)]},
                               {"ref":"U3","x":15,"y":4,"pads":[pad("1","C",15.0,4.0), pad("2","C",15.0,16.0)]}],
                "tracks": tracks
            })).unwrap()
        };
        let m0 = mk(vec![t("A", "a1", [5.0, 10.0], [25.0, 10.0]), t("B", "b1", [5.0, 20.0], [25.0, 20.0])]);
        let mut now = vec![t("B", "b1", [5.0, 20.0], [25.0, 20.0]), t("A", "a9", [5.0, 10.0], [8.0, 10.0])];
        if blocked {
            now.push(t("C", "c1", [15.0, 4.0], [15.0, 16.0]));
        }
        (mk(now), m0)
    }

    #[test]
    fn a_ripped_net_gets_its_old_copper_back_when_it_is_still_legal() {
        let sel: Vec<String> = ["A", "B", "C"].iter().map(|s| s.to_string()).collect();
        let (m, m0) = boards(false);
        let rules = Rules::new(&m, &Config::default());
        let (ed, rep) = restore(&m, &m0, &rules, &sel);
        // A lost its connection (B did not, C never had one): its stub is ripped, its old track comes back
        assert_eq!(rep["worse_than_reference"], json!(1), "{rep}");
        assert_eq!(rep["restored"], json!(1));
        assert_eq!(ed.rip_uuids, vec!["a9".to_string()]);
        assert_eq!(ed.routes["A"].segs, vec![Seg { layer: "F.Cu".into(), a: (5.0, 10.0), b: (25.0, 10.0), w: 0.2 }]);
        assert_eq!((rep["unrouted_before"].as_u64(), rep["unrouted_after"].as_u64()), (Some(2), Some(1)));
        // with new copper of another net across the old track: left as it is
        let (m, m0) = boards(true);
        let (ed, rep) = restore(&m, &m0, &rules, &sel);
        assert_eq!(rep["restored"], json!(0), "{rep}");
        assert!(ed.rip_uuids.is_empty() && ed.routes.is_empty());
        assert_eq!(rep["nets"][0]["restored"], json!(false));
    }
}

#[cfg(test)]
mod complete_tests {
    use super::*;
    use crate::config::Config;

    /// one copper layer, 30x30: net A (11,10)-(19,10) and net B (15,5)-(15,15) cross.
    fn model() -> Model {
        let pad = |num: &str, net: &str, x: f64, y: f64| json!({"num": num, "net": net, "x": x, "y": y, "w": 1.0, "h": 1.0, "layers": ["F.Cu"], "type": "smd",
            "poly": [[x-0.5,y-0.5],[x+0.5,y-0.5],[x+0.5,y+0.5],[x-0.5,y+0.5]]});
        serde_json::from_value(json!({
            "layers": [{"id":0,"name":"F.Cu"}],
            "rules": {"copper_edge":0.3,"hole_clearance":0.25,"hole_to_hole":0.25,"min_track":0.1,"min_via_d":0.4,"min_drill":0.2},
            "netclasses": {"Default":{"clearance":0.2,"track":0.2,"via_d":0.6,"via_drill":0.3}},
            "nets": {"A":{"class":"Default"},"B":{"class":"Default"}},
            "outline": [{"outer": [[0,0],[30,0],[30,30],[0,30]], "holes": []}], "outline_bbox": [0,0,30,30],
            "footprints": [{"ref":"U1","x":11,"y":10,"pads":[pad("1","A",11.0,10.0)]}, {"ref":"U2","x":19,"y":10,"pads":[pad("1","A",19.0,10.0)]},
                           {"ref":"U3","x":15,"y":5,"pads":[pad("1","B",15.0,5.0)]}, {"ref":"U4","x":15,"y":15,"pads":[pad("1","B",15.0,15.0)]}]
        })).unwrap()
    }

    #[test]
    fn completion_routes_the_dropped_net_around_the_kept_one() {
        let m = model();
        let rules = Rules::new(&m, &Config::default());
        let obs = Obstacles::new(&m, &rules, &|_| false, true);
        let sel = vec!["A".to_string(), "B".to_string()];
        // a low present-congestion factor: B crosses A instead of going around its pad
        let o = RouteOpts { pres_fac: 0.001, ..Default::default() };
        let mut r = Router::new(&m, &rules, &obs, &sel, &m.layer_names(), &o, m.outline_bbox);
        for n in &sel {
            assert!(r.route_net(n));
            r.commit(n, 1);
            r.routed.insert(n.clone(), true);
        }
        assert!(r.conflicts_of("A").0.iter().any(|&x| x > 0) && r.conflicts_of("B").0.iter().any(|&x| x > 0), "the two straight routes must cross");
        let len_b0: usize = r.cells["B"].len();
        // the legalizer keeps A; the completion pass routes B with A's copper as a wall
        let mut kept = vec!["A".to_string()];
        let mut conf: BTreeSet<String> = sel.iter().cloned().collect();
        // (a net listed twice in the order, as a `first` list can do, is handled once)
        let dup = vec!["A".to_string(), "B".to_string(), "B".to_string()];
        assert_eq!(r.complete(&dup, &mut kept, &mut conf), 1);
        assert_eq!(kept, sel);
        assert!(!conf.contains("B"));
        assert!(r.conflicts_of("A").0.iter().all(|&x| x == 0) && r.conflicts_of("B").0.iter().all(|&x| x == 0));
        assert!(r.cells["B"].len() > len_b0, "B must take the detour around A's pad");
        let (routes, bad) = r.legal(&obs, &rules, &sel);
        assert!(bad.is_empty() && routes.len() == 2, "{bad:?}");
        assert!(conn::unrouted(&obs, &routes, &sel, &BTreeMap::new()).is_empty());
        assert!(!r.hard, "the wall mode must be switched off again");
        // a net with no way around keeps its old path and stays in conflict: wall B in with A on three sides
        let mut r2 = Router::new(&m, &rules, &obs, &sel, &m.layer_names(), &o, m.outline_bbox);
        for n in &sel {
            assert!(r2.route_net(n));
            r2.commit(n, 1);
            r2.routed.insert(n.clone(), true);
        }
        let old_b = r2.cells["B"].clone();
        // forbid B everything outside the column x 14..16 (its straight path): no detour exists
        let k = r2.g.cls_of["B"];
        for f in 0..r2.g.mask[k].len() {
            let (_, y, x) = r2.g.unflat(f);
            let (px, _) = r2.g.xy(y, x);
            if !(14.0..=16.0).contains(&px) {
                r2.forbid.entry("B".into()).or_default().insert(f);
            }
        }
        let mut kept = vec!["A".to_string()];
        let mut conf: BTreeSet<String> = sel.iter().cloned().collect();
        assert_eq!(r2.complete(&sel, &mut kept, &mut conf), 0);
        assert_eq!(kept, vec!["A".to_string()]);
        assert!(conf.contains("B") && r2.routed["B"]);
        assert_eq!(r2.cells["B"], old_b);
        assert!(r2.conflicts_of("B").0.iter().any(|&x| x > 0));
    }
}

#[cfg(test)]
mod repeat_tests {
    use super::*;
    use crate::config::Config;

    /// one copper layer, 30x30: net A (5,15)-(25,15) walled off by net F's U-shaped track (as blocker_tests), plus
    /// six short two-pad nets side by side in the upper left
    fn model() -> Model {
        let pad = |num: &str, net: &str, x: f64, y: f64| json!({"num": num, "net": net, "x": x, "y": y, "w": 1.0, "h": 1.0, "layers": ["F.Cu"], "type": "smd",
            "poly": [[x-0.5,y-0.5],[x+0.5,y-0.5],[x+0.5,y+0.5],[x-0.5,y+0.5]]});
        let t = |u: &str, a: [f64; 2], b: [f64; 2]| json!({"net": "F", "layer": "F.Cu", "a": a, "b": b, "w": 0.2, "uuid": u});
        let mut fps = vec![json!({"ref":"U1","x":5,"y":15,"pads":[pad("1","A",5.0,15.0)]}), json!({"ref":"U2","x":25,"y":15,"pads":[pad("1","A",25.0,15.0)]}),
                           json!({"ref":"U3","x":15,"y":1,"pads":[pad("1","F",13.0,1.0), pad("2","F",17.0,1.0)]})];
        let mut nets = serde_json::Map::new();
        for n in ["A", "F"] {
            nets.insert(n.into(), json!({"class": "Default"}));
        }
        for i in 0..6 {
            let n = format!("N{i}");
            nets.insert(n.clone(), json!({"class": "Default"}));
            fps.push(json!({"ref": format!("R{i}"), "x": 3.0, "y": 5.0, "pads": [pad("1", &n, 2.0 + 1.6 * i as f64, 3.0), pad("2", &n, 2.6 + 1.6 * i as f64, 9.0)]}));
        }
        serde_json::from_value(json!({
            "layers": [{"id":0,"name":"F.Cu"}],
            "rules": {"copper_edge":0.3,"hole_clearance":0.25,"hole_to_hole":0.25,"min_track":0.1,"min_via_d":0.4,"min_drill":0.2},
            "netclasses": {"Default":{"clearance":0.2,"track":0.2,"via_d":0.6,"via_drill":0.3}},
            "nets": nets, "outline": [{"outer": [[0,0],[30,0],[30,30],[0,30]], "holes": []}], "outline_bbox": [0,0,30,30],
            "footprints": fps,
            "tracks": [t("u1", [13.0, 1.0], [13.0, 29.4]), t("u2", [13.0, 29.4], [17.0, 29.4]), t("u3", [17.0, 29.4], [17.0, 1.0])]
        })).unwrap()
    }

    fn run_once(tag: &str, keep: &str, seed: u64) -> (Routes, Vec<String>, Vec<Value>, f64) {
        run_cfg(tag, keep, seed, false)
    }

    fn run_cfg(tag: &str, keep: &str, seed: u64, skip_dead: bool) -> (Routes, Vec<String>, Vec<Value>, f64) {
        let m = model();
        let rules = Rules::new(&m, &Config::default());
        let sel = select_nets(&m, &RouteOpts::default());
        let layers = m.layer_names();
        let d = std::env::temp_dir().join(format!("kopt-repeat-{}-{}", std::process::id(), tag));
        let _ = std::fs::remove_dir_all(&d);
        let mut run = Runner::new(&d, Some("unrouted,via_violations,vias,length"), 600.0, 60.0, 30.0, None, true).unwrap();
        let o = RouteOpts { rip: "blockers".into(), iterations: 12, seed, ..Default::default() };
        let cfg = BlockerCfg { cap: 4, first_round_iters: 3, round_iters: 4, keep: keep.into(), skip_dead, ..Default::default() };
        let make = |r: &Routes, mt: &Metrics, uu: &[String]| Edits { rip_uuids: uu.to_vec(), routes: r.clone(), metrics: mt.clone(), ..Default::default() };
        let (res, uu, log) = route_blockers(&m, &rules, &sel, &layers, &o, &mut run, &HashSet::new(), false, m.outline_bbox, &cfg, &make);
        run.close();
        let unr = run.best.as_ref().unwrap().metrics["unrouted"];
        let _ = std::fs::remove_dir_all(&d);
        // the per-round log without its wall-clock field
        let log: Vec<Value> = log.into_iter().map(|mut v| { v.as_object_mut().unwrap().remove("t"); v }).collect();
        (res.routes, uu, log, unr)
    }

    #[test]
    fn same_seed_same_result_with_iteration_rounds() {
        for keep in ["none", "hist", "state"] {
            let a = run_once(&format!("a{keep}"), keep, 3);
            // a second run, slowed down by a busy thread: iteration rounds do not look at the clock
            let stop = std::sync::Arc::new(std::sync::atomic::AtomicBool::new(false));
            let s2 = stop.clone();
            let h = std::thread::spawn(move || {
                let mut x = 0u64;
                while !s2.load(std::sync::atomic::Ordering::Relaxed) {
                    x = x.wrapping_mul(6364136223846793005).wrapping_add(1);
                }
                x
            });
            let b = run_once(&format!("b{keep}"), keep, 3);
            stop.store(true, std::sync::atomic::Ordering::Relaxed);
            let _ = h.join();
            assert_eq!(a.0, b.0, "keep {keep}: routes differ");
            assert_eq!(a.1, b.1, "keep {keep}: rips differ");
            assert_eq!(a.2, b.2, "keep {keep}: round logs differ");
            // the walled net is routed after F is ripped, in every mode
            assert!(a.0.contains_key("A") && a.0.contains_key("F"), "keep {keep}: {:?}", a.2);
            assert_eq!(a.3, 0.0, "keep {keep}");
            // round 0 ran its 3 iterations, no more (unless it converged earlier)
            assert_eq!(a.2[0]["round"], json!(0));
        }
    }

    #[test]
    fn skip_dead_still_routes_the_net_whose_blocker_is_ripped() {
        // A fails in round 0 (walled by F); F is on its FreeCopper path and is ripped, so A is searched again in
        // round 1 and routed. The result is the same as without the skip.
        for keep in ["none", "state"] {
            let a = run_cfg(&format!("sk{keep}"), keep, 3, true);
            let b = run_cfg(&format!("ns{keep}"), keep, 3, false);
            assert!(a.0.contains_key("A") && a.0.contains_key("F"), "keep {keep}: {:?}", a.2);
            assert_eq!(a.3, 0.0);
            assert_eq!(a.0, b.0, "keep {keep}");
        }
    }

    #[test]
    fn a_round_ends_after_its_iterations_and_state_is_adopted() {
        let m = model();
        let rules = Rules::new(&m, &Config::default());
        let sel = select_nets(&m, &RouteOpts::default());
        let layers = m.layer_names();
        let obs = Obstacles::new(&m, &rules, &|_| false, true);
        let d = std::env::temp_dir().join(format!("kopt-round-{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&d);
        let mut run = Runner::new(&d, Some("unrouted,via_violations,vias,length"), 600.0, 60.0, 30.0, None, true).unwrap();
        let o = RouteOpts { iterations: 50, round_iters: 1, pres_fac: 0.01, pres_growth: 1.0, ..Default::default() };
        let mk = |r: &Routes, mt: &Metrics| Edits { routes: r.clone(), metrics: mt.clone(), ..Default::default() };
        let res = route_adopt(&m, &rules, &obs, &sel, &layers, &o, &mut run, &|_| false, m.outline_bbox, &mk, None, true);
        let st = res.state.unwrap();
        assert!(res.reason == "round" || res.reason == "blocked" || res.reason == "converged", "{}", res.reason);
        assert!(!st.paths.is_empty());
        // a new router adopts history and paths: the adopted nets are routed and committed (occupancy as before)
        let mut r = Router::new(&m, &rules, &obs, &sel, &layers, &o, m.outline_bbox);
        r.st.hist[0] = 0.0;
        let mut st2 = st.clone();
        st2.hist[0] = 7.5;
        let skip: HashSet<String> = ["N0".to_string()].into_iter().collect();
        let n = r.adopt(&st2, &skip, true);
        assert_eq!(n, st.paths.keys().filter(|k| *k != "N0").count());
        assert_eq!(r.st.hist[0], 7.5);
        assert!(!r.routed["N0"]);
        let occ: i32 = r.st.occ_t.iter().sum();
        let cells: usize = st.cells.iter().filter(|(k, _)| *k != "N0").map(|(_, c)| c.len()).sum();
        assert_eq!(occ as usize, cells);
        // history only: nothing is routed
        let mut r2 = Router::new(&m, &rules, &obs, &sel, &layers, &o, m.outline_bbox);
        assert_eq!(r2.adopt(&st2, &HashSet::new(), false), 0);
        assert_eq!(r2.st.hist[0], 7.5);
        assert!(r2.routed.values().all(|x| !*x));
        run.close();
        let _ = std::fs::remove_dir_all(&d);
    }
}

#[cfg(test)]
pub mod region_tests {
    use super::*;
    use crate::config::Config;

    /// 20x20 board, F.Cu + B.Cu, Default class 0.3 / 0.085, via 0.889/0.635 (board minimum 0.35/0.15).
    /// U1: 5x5 balls (0.35 round, F.Cu) at 0.8 mm pitch around (10, 10); the centre ball is SIG, ball (8.4, 8.4) is GND,
    /// every other ball its own net. R1: SIG pad at (16, 10) and a GND pad at (17, 10) with a via to a GND pour on B.Cu.
    pub fn bga_model() -> Model {
        let ball = |num: String, net: String, x: f64, y: f64| {
            let poly: Vec<[f64; 2]> = (0..16).map(|k| { let a = k as f64 * std::f64::consts::TAU / 16.0; [x + 0.175 * a.cos(), y + 0.175 * a.sin()] }).collect();
            json!({"num": num, "net": net, "x": x, "y": y, "w": 0.35, "h": 0.35, "layers": ["F.Cu"], "type": "smd", "poly": poly})
        };
        let mut balls = vec![];
        let mut nets = serde_json::Map::new();
        for j in 0..5 {
            for i in 0..5 {
                let (x, y) = (8.4 + 0.8 * i as f64, 8.4 + 0.8 * j as f64);
                let net = if (i, j) == (2, 2) { "SIG".to_string() } else if (i, j) == (0, 0) { "GND".to_string() } else { format!("X{i}{j}") };
                nets.insert(net.clone(), json!({"class": "Default"}));
                balls.push(ball(format!("{i}{j}"), net, (x * 1e6f64).round() / 1e6, (y * 1e6f64).round() / 1e6));
            }
        }
        let pad = |num: &str, net: &str, x: f64, y: f64| json!({"num": num, "net": net, "x": x, "y": y, "w": 0.5, "h": 0.5, "layers": ["F.Cu"], "type": "smd",
            "poly": [[x-0.25,y-0.25],[x+0.25,y-0.25],[x+0.25,y+0.25],[x-0.25,y+0.25]]});
        serde_json::from_value(json!({
            "layers": [{"id":0,"name":"F.Cu"},{"id":2,"name":"B.Cu"}],
            "rules": {"copper_edge":0.3,"hole_clearance":0.2,"hole_to_hole":0.1,"min_clearance":0.0,"min_track":0.05,"min_via_d":0.35,"min_drill":0.15},
            "netclasses": {"Default":{"clearance":0.085,"track":0.3,"via_d":0.889,"via_drill":0.635}},
            "nets": nets, "outline": [{"outer": [[0,0],[20,0],[20,20],[0,20]], "holes": []}], "outline_bbox": [0,0,20,20],
            "footprints": [{"ref":"U1","x":10,"y":10,"side":"F","bbox":[8.2,8.2,11.8,11.8],"pads":balls},
                           {"ref":"R1","x":16.5,"y":10,"side":"F","bbox":[15.7,9.7,17.3,10.3],"pads":[pad("1","SIG",16.0,10.0), pad("2","GND",17.0,10.0)]}],
            "tracks": [{"net":"GND","layer":"F.Cu","a":[17.0,10.0],"b":[17.0,12.0],"w":0.254,"uuid":"g1"}],
            "vias": [{"net":"GND","x":17.0,"y":12.0,"d":0.889,"drill":0.635,"type":"through","top":"F.Cu","bot":"B.Cu","uuid":"gv"}],
            "zones": [{"net":"GND","layers":["B.Cu"],"name":"G","outline":[{"outer":[[0,0],[20,0],[20,20],[0,20]]}],
                       "fills": {"B.Cu": [{"outer": [[0.5,0.5],[19.5,0.5],[19.5,19.5],[0.5,19.5]], "holes": []}]}}]
        })).unwrap()
    }

    pub fn bga_cfg() -> Config {
        toml::from_str("[[rules.region]]\nname = \"bga-fanout\"\nfootprints = \"U1\"\nmargin = 1.0\nwidth = 0.076\nvia = [0.35, 0.15]\nvip = true\n").unwrap()
    }

    fn router(m: &Model, cfg: &Config, layers: &[&str]) -> (Router, Obstacles, Rules) {
        let rules = Rules::new(m, cfg);
        let obs = Obstacles::new(m, &rules, &|_| false, true);
        let layers: Vec<String> = layers.iter().map(|s| s.to_string()).collect();
        let o = RouteOpts { pitch: Some(0.05), ..Default::default() };
        let r = Router::new(m, &rules, &obs, &["SIG".to_string()], &layers, &o, m.outline_bbox);
        (r, obs, rules)
    }

    #[test]
    fn net_between_balls_routes_only_with_the_region() {
        let m = bga_model();
        // class rules: a 0.3 track needs 0.47 mm, the channel between two balls is 0.45 mm: no route
        let (mut r0, _, _) = router(&m, &Config::default(), &["F.Cu"]);
        assert!(!r0.route_net("SIG"), "the class width must not pass between the balls");
        // region rules: narrow inside U1 + 1 mm, class width outside, split at the border, exact-legal
        let (mut r, obs, rules) = router(&m, &bga_cfg(), &["F.Cu"]);
        assert!(r.route_net("SIG"), "the region width must pass between the balls");
        let (routes, bad) = r.legal(&obs, &rules, &["SIG".to_string()]);
        assert!(bad.is_empty(), "{bad:?}");
        let rt = &routes["SIG"];
        assert!(check_new_copper(&obs, &routes, &rules).is_empty());
        let border = 11.8 + 1.0;
        let narrow: Vec<&Seg> = rt.segs.iter().filter(|s| (s.w - 0.076).abs() < 1e-9).collect();
        let wide: Vec<&Seg> = rt.segs.iter().filter(|s| (s.w - 0.3).abs() < 1e-9).collect();
        assert_eq!(narrow.len() + wide.len(), rt.segs.len());
        assert!(!narrow.is_empty() && !wide.is_empty(), "{:?}", rt.segs);
        // every narrow segment lies inside the region; wide copper reaches at most one cell into it
        for s in &narrow {
            assert!(s.a.0 <= border + 1e-9 && s.b.0 <= border + 1e-9, "narrow outside the region: {s:?}");
        }
        for s in &wide {
            assert!(s.a.0.min(s.b.0) >= border - 0.05 - 1e-9, "wide inside the region: {s:?}");
        }
        // the neck-down: a narrow and a wide segment share an end point within one cell of the border
        let joint = narrow.iter().any(|a| wide.iter().any(|b| [a.a, a.b].iter().any(|p| (*p == b.a || *p == b.b) && (p.0 - border).abs() <= 0.05 + 1e-9)));
        assert!(joint, "no neck-down at the border: {:?}", rt.segs);
        // connected: the realised route joins both pads
        assert!(conn::unrouted(&obs, &routes, &["SIG".to_string()], &BTreeMap::new()).is_empty());
    }

    #[test]
    fn region_via_fits_a_pocket_and_adjacent_pockets_do_not_conflict() {
        let m = bga_model();
        let (r0, _, _) = router(&m, &Config::default(), &["F.Cu", "B.Cu"]);
        let (mut r, obs, rules) = router(&m, &bga_cfg(), &["F.Cu", "B.Cu"]);
        let k = r.g.cls_of["SIG"];
        let cell = |r: &Router, x: f64, y: f64| { let (cy, cx) = r.g.cell_of(x, y); cy as usize * r.g.nx + cx as usize };
        // pocket centre between four balls: the class via (0.889) is blocked, the region via (0.35/0.15) is free
        let c = cell(&r, 10.4, 10.4);
        assert_eq!(r0.g.vmask[k][cell(&r0, 10.4, 10.4)], BLOCK);
        assert_ne!(r.g.vmask[k][c], BLOCK);
        assert_eq!(r.g.via_at(k, c), (0.35, 0.15));
        assert_eq!(r.g.via_at(k, cell(&r, 15.0, 15.0)), (0.889, 0.635));
        // a layer change there realises a region-size via that is exact-legal
        let plane = r.g.ny * r.g.nx;
        r.paths.insert("SIG".into(), vec![vec![c, plane + c]]);
        let (routes, bad) = r.legal(&obs, &rules, &["SIG".to_string()]);
        assert!(bad.is_empty(), "{bad:?}");
        assert_eq!(routes["SIG"].vias, vec![NewVia { xy: (10.4, 10.4), d: 0.35, drill: 0.15, layers: None }]);
        // two nets with vias in adjacent pockets (0.8 mm apart): no conflict with the region kernels,
        // a conflict with the global (class via) kernel
        let c2 = cell(&r, 11.2, 10.4);
        for (rr, expect) in [(&mut r, false)] {
            rr.nets = vec!["SIG".into(), "N2".into()];
            for (n, cc) in [("SIG", c), ("N2", c2)] {
                rr.g.cls_of.insert(n.to_string(), k);
                rr.routed.insert(n.to_string(), true);
                rr.cells.insert(n.to_string(), vec![]);
                rr.vias.insert(n.to_string(), vec![cc]);
                rr.commit(n, 1);
            }
            let (_, vc) = rr.conflicts_of("SIG");
            assert_eq!(vc[0] > 0, expect);
            let conf: BTreeSet<String> = ["SIG".to_string(), "N2".to_string()].into_iter().collect();
            assert_eq!(!conflict_edges(rr, &conf).is_empty(), expect);
        }
        let ks = KSel::plain(&r.kt, &r.kvt, &r.kvv);
        let (_, vc) = r.st.net_conflicts(&[], &[c], &ks);
        assert!(vc[0] > 0, "the global via-via kernel must reach the next pocket");
    }

    #[test]
    fn narrow_and_wide_copper_see_each_other() {
        // region border at x = 12.8. Net A: one narrow cell three cells inside it; net B: one wide cell one cell outside,
        // 0.2 mm apart: inside the global kernel (0.385 mm), outside the region kernel (0.161 mm).
        let m = bga_model();
        let (mut r, _, _) = router(&m, &bga_cfg(), &["F.Cu"]);
        let k = r.g.cls_of["SIG"];
        let cell = |r: &Router, x: f64, y: f64| { let (cy, cx) = r.g.cell_of(x, y); r.g.flat(0, cy as usize, cx as usize) };
        let (fa, fb) = (cell(&r, 12.65, 12.0), cell(&r, 12.85, 12.0));
        assert!(r.g.narrow(k, fa) && !r.g.narrow(k, fb));
        assert!(!r.kr.as_ref().unwrap().0.contains(&(0, 4)) && r.kt.contains(&(0, 4)));
        r.nets = vec!["A".into(), "B".into()];
        for (n, f) in [("A", fa), ("B", fb)] {
            r.g.cls_of.insert(n.to_string(), k);
            r.routed.insert(n.to_string(), true);
            r.cells.insert(n.to_string(), vec![f]);
            r.vias.insert(n.to_string(), vec![]);
            r.commit(n, 1);
        }
        // both nets detect the conflict, and the edge is found from either side
        assert!(r.conflicts_of("A").0[0] > 0, "the narrow cell must see the wide one");
        assert!(r.conflicts_of("B").0[0] > 0, "the wide cell must see the narrow one");
        for only in ["A", "B"] {
            let conf: BTreeSet<String> = [only.to_string()].into_iter().collect();
            assert_eq!(conflict_edges(&r, &conf).len(), 1, "edge from {only}");
        }
        // pressure: the narrow cell's own (region) kernel does not reach B's cell, the extra field for wide
        // searchers does; B's global kernel reaches A's cell
        r.commit("B", -1);
        assert_eq!(r.st.press_t[fb], 0);
        assert!(r.st.press_xt[fb] > 0);
        r.commit("B", 1);
        r.commit("A", -1);
        assert!(r.st.press_t[fa] > 0);
        // two narrow cells at that distance do not conflict
        let fc = cell(&r, 12.45, 12.0);
        r.cells.insert("A".into(), vec![fc]);
        r.cells.insert("B".into(), vec![fa]);
        r.commit("B", -1);
        r.commit("A", 1);
        r.commit("B", 1);
        assert!(r.g.narrow(k, fc));
        assert_eq!(r.conflicts_of("A").0[0], 0);
        assert_eq!(r.conflicts_of("B").0[0], 0);
    }
}
