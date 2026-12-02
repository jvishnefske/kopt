//! Placement shove (`kopt-rs place`, DESIGN-AUTOROUTER section 14).
//!
//! Works on the routed board as it is (no explode): every change is checked exactly and kept only when legal.
//!  1. Plane groups: per zone net, KiCad-like connectivity of its pad components and its filled zone pieces
//!     (a via, a through-hole pad or a track end inside a fill piece on that layer joins them). Pads outside the
//!     group with the most pads are unconnected in KiCad (the router never routes zone nets).
//!  2. Fan-out: per unconnected group, one through via next to one of its SMD pads with a straight stub on the
//!     pad layer. The via must be exact-legal against all copper, holes, the edge and keepouts, inside a fill piece
//!     of the main group (with a margin), not in or within VIA_IN_PAD_MM of any other pad (one via per pad), and keep
//!     `thermal_keep` from through-hole pads of other zone nets (their spokes on the plane layers).
//!  3. Shove: where no via fits and the pad belongs to a movable footprint, the footprint is translated by small
//!     steps (smallest first, up to `max_move`). Copper attached to its pads moves with it (track ends on a pad
//!     follow the pad, vias in a pad move rigidly with the tracks ending on them). Neighbours whose courtyard it
//!     hits are pushed by the minimum translation of the courtyard boxes (position-based rigid-body separation;
//!     fixed footprints never move, so a hit on one rejects the step). A step is kept only when all courtyards are
//!     apart, every moved pad / dragged track / moved via is exact-legal, no moved footprint goes past `max_move`,
//!     no signal pad of a moved footprint gets more than `max_stretch` further from its nearest same-net pad, and
//!     the fan-out via then fits.
//! Output: an Edits file (moves, copper_moves, rip_uuids for stretched tracks, routes for new and re-drawn copper)
//! and a JSON report.

use regex::Regex;
use serde_json::{json, Value};
use std::collections::{BTreeMap, BTreeSet, HashMap, HashSet};

use crate::geom::{dist, snap, Shape, P};
use crate::model::{Model, PolyH, Track, Via};
use crate::obstacles::{pad_items, Item, Kind, NetRoute, NewVia, Obstacles, Routes, Seg};
use crate::route::conn::{self, Dsu};
use crate::route::diagnose::Mode;
use crate::route::general::{CopperMove, Edits, Move, RouteOpts, Router, VIA_IN_PAD_MM};
use crate::rules::Rules;

#[derive(Clone, Debug)]
pub struct PlaceOpts {
    /// footprints that may move (regex on the reference); locked, bottom-side and through-hole footprints never do
    pub movable: String,
    /// footprints that never move (regex), on top of the above
    pub freeze: Option<String>,
    /// largest translation of any moved footprint, mm
    pub max_move: f64,
    /// largest growth of the distance from a moved footprint's signal pad to its nearest same-net pad, mm
    pub max_stretch: f64,
    pub fanout: bool,
    pub shove: bool,
    /// search reach of a fan-out via beyond the closest legal ring, mm
    pub fanout_reach: f64,
    /// only pads of these footprints get fan-out vias (regex); None = all
    pub fanout_refs: Option<String>,
    /// footprints with more pads than this get no fan-out (0 = no limit)
    pub fanout_max_pads: usize,
    /// edge distance from a new via to a through-hole pad of another zone net, mm
    pub thermal_keep: f64,
    /// shove step, mm
    pub step: f64,
    /// pads (REF.num) never fanned out (gate feedback)
    pub skip_pads: HashSet<String>,
    /// when no via fits: join the pad to plane-connected copper of its net within this distance by one straight
    /// track (0 = off)
    pub join_reach: f64,
    /// fan-out v2 (DESIGN-AUTOROUTER section 15): candidate sites per group + min-cost assignment, region via /
    /// width for pads inside a config region, maze stubs, via in pad
    pub assign: bool,
    /// longest maze stub, mm (0 = no maze stubs)
    pub maze_cap: f64,
    /// smaller vias (d, drill) tried outside the regions after the class via, in this order
    pub fanout_vias: Vec<(f64, f64)>,
    /// via in pad outside the regions: footprints whose pads may take one (regex; None = never) and its size
    pub vip_refs: Option<String>,
    pub vip_via: (f64, f64),
    /// candidate sites kept per pad and via size
    pub cands_per_pad: usize,
    /// fan-out with rip (section 15, step 3): a group whose only site is under foreign signal copper may rip up to
    /// this many signal nets (all their tracks and vias; the router re-routes them). 0 = off
    pub rip_fanout: usize,
    /// fan-out with rip: only nets with at most this many pads may be ripped (0 = no limit): a rail with many pads
    /// costs more connections than the one the group gains
    pub rip_max_pads: usize,
    /// which pads fan-out v2 looks at: "all", "outside" (not in a config region), "region"
    pub scope: String,
    /// inside a region only a via in the pad is tried (no pocket or channel is taken from the signal escape)
    pub region_vip_only: bool,
}

impl Default for PlaceOpts {
    fn default() -> Self {
        PlaceOpts {
            movable: r"^(C|R|L|FB|D|TP)\d+$".into(),
            freeze: None,
            max_move: 1.0,
            max_stretch: 1.0,
            fanout: true,
            shove: true,
            fanout_reach: 1.0,
            fanout_refs: None,
            fanout_max_pads: 0,
            thermal_keep: 0.5,
            step: 0.1,
            skip_pads: HashSet::new(),
            join_reach: 0.0,
            assign: false,
            maze_cap: 0.0,
            fanout_vias: vec![],
            vip_refs: None,
            vip_via: (0.4, 0.2),
            cands_per_pad: 6,
            rip_fanout: 0,
            rip_max_pads: 0,
            scope: "all".into(),
            region_vip_only: false,
        }
    }
}

// ------------------------------------------------------------------------------------------- plane groups
/// One filled zone polygon of a zone net.
#[derive(Clone, Debug)]
pub struct Piece {
    pub layer: usize,
    pub poly: PolyH,
    pub bbox: (f64, f64, f64, f64),
}

/// KiCad-like connectivity of one zone net: pad components of its copper, joined through fill pieces.
#[derive(Clone, Debug)]
pub struct PlaneNet {
    pub net: String,
    pub pieces: Vec<Piece>,
    /// pad keys (REF.num) per copper component that contains a pad
    pub comps: Vec<Vec<String>>,
    /// (pad key, pad centre) per component: a footprint can have several pads with one number
    pub cpads: Vec<Vec<(String, P)>>,
    /// group id per component
    pub group: Vec<usize>,
    /// group id per piece
    pub piece_group: Vec<usize>,
    /// the plane: group of the largest fill piece
    pub main: usize,
    /// (index into `obs.items`, component) of every copper item of the net (pads, tracks, vias)
    pub item_comp: Vec<(usize, usize)>,
}

impl PlaneNet {
    /// missing connections KiCad reports for this net (distinct groups among pad components - 1)
    pub fn unrouted(&self) -> usize {
        let g: BTreeSet<usize> = self.group.iter().cloned().collect();
        g.len().saturating_sub(1)
    }
    /// fill pieces of the main group
    pub fn main_pieces(&self) -> Vec<&Piece> {
        self.pieces.iter().enumerate().filter(|(i, _)| self.piece_group[*i] == self.main).map(|x| x.1).collect()
    }
}

fn poly_bbox(p: &PolyH) -> (f64, f64, f64, f64) {
    Shape::Line(p.outer.clone()).bbox()
}

pub fn in_piece(pc: &Piece, p: P) -> bool {
    let b = pc.bbox;
    if p.0 < b.0 || p.0 > b.2 || p.1 < b.1 || p.1 > b.3 {
        return false;
    }
    crate::geom::point_in_poly(p, &pc.poly.outer) && !pc.poly.holes.iter().any(|h| crate::geom::point_in_poly(p, h))
}

/// distance from p to the boundary (outer ring and holes) of a piece
fn piece_edge_dist(pc: &Piece, p: P, cap: f64) -> f64 {
    let mut best = f64::INFINITY;
    let ring = |v: &Vec<P>, best: &mut f64| {
        let n = v.len();
        for i in 0..n {
            let (a, b) = (v[i], v[(i + 1) % n]);
            // cheap box reject
            if (a.0.min(b.0) - p.0) > cap || (p.0 - a.0.max(b.0)) > cap || (a.1.min(b.1) - p.1) > cap || (p.1 - a.1.max(b.1)) > cap {
                continue;
            }
            *best = best.min(crate::geom::pseg(p, a, b));
        }
    };
    ring(&pc.poly.outer, &mut best);
    for h in &pc.poly.holes {
        ring(h, &mut best);
    }
    best
}

fn pad_key(it: &Item) -> String {
    format!("{}.{}", it.refd, it.tag.clone().unwrap_or_default())
}

/// Plane groups of every zone net of `m` (items from `obs`, which must hold tracks and vias).
pub fn plane_nets(m: &Model, obs: &Obstacles) -> Vec<PlaneNet> {
    let mut out = vec![];
    for net in m.zone_nets() {
        let mut pieces = vec![];
        for z in m.zones.iter().filter(|z| z.net == net) {
            for (lname, polys) in &z.fills {
                let Some(li) = obs.layer_index(lname) else { continue };
                for p in polys {
                    if p.outer.len() >= 3 {
                        pieces.push(Piece { layer: li, bbox: poly_bbox(p), poly: p.clone() });
                    }
                }
            }
        }
        let item_ix: Vec<usize> = (0..obs.items.len()).filter(|&i| obs.items[i].net == net && obs.items[i].refd != "zone").collect();
        let items: Vec<&Item> = item_ix.iter().map(|&i| &obs.items[i]).collect();
        let comps = conn::components(&items);
        let item_comp: Vec<(usize, usize)> = comps.iter().enumerate().flat_map(|(ci, c)| c.iter().map(move |&k| (k, ci))).map(|(k, ci)| (item_ix[k], ci)).collect();
        let nc = comps.len();
        let mut d = Dsu::new(nc + pieces.len());
        for (ci, comp) in comps.iter().enumerate() {
            for &i in comp {
                let it = items[i];
                let Some(l) = it.layer else { continue };
                let pts: Vec<P> = match (&it.kind, &it.shape) {
                    (Kind::Via, Shape::Point(p)) => vec![*p],
                    (Kind::Pad, s) => vec![s.centroid()],
                    (Kind::Track, Shape::Line(v)) => vec![v[0], *v.last().unwrap()],
                    (Kind::Track, Shape::Point(p)) => vec![*p],
                    (Kind::New, s) => vec![s.centroid()],
                    _ => vec![],
                };
                for (pi, pc) in pieces.iter().enumerate() {
                    if pc.layer == l && pts.iter().any(|&p| in_piece(pc, p)) {
                        d.union(ci, nc + pi);
                    }
                }
            }
        }
        let group: Vec<usize> = (0..nc).map(|i| d.find(i)).collect();
        let piece_group: Vec<usize> = (0..pieces.len()).map(|i| d.find(nc + i)).collect();
        let mut size: HashMap<usize, usize> = HashMap::new();
        let keys: Vec<Vec<String>> = comps
            .iter()
            .map(|c| {
                let s: BTreeSet<String> = c.iter().filter(|&&i| items[i].kind == Kind::Pad).map(|&i| pad_key(items[i])).collect();
                s.into_iter().collect()
            })
            .collect();
        for (ci, g) in group.iter().enumerate() {
            *size.entry(*g).or_default() += keys[ci].len();
        }
        let cpads: Vec<Vec<(String, P)>> = comps
            .iter()
            .map(|c| {
                let mut v: Vec<(String, P)> = vec![];
                for &i in c.iter().filter(|&&i| items[i].kind == Kind::Pad) {
                    let e = (pad_key(items[i]), items[i].shape.centroid());
                    if !v.iter().any(|x| x.0 == e.0 && dist(x.1, e.1) < 1e-6) {
                        v.push(e);
                    }
                }
                v
            })
            .collect();
        // main group: the group of the largest fill piece (the plane); without fills, the group with most pads
        let area = |pc: &Piece| (pc.bbox.2 - pc.bbox.0) * (pc.bbox.3 - pc.bbox.1);
        let main = match (0..pieces.len()).max_by(|&a, &b| area(&pieces[a]).partial_cmp(&area(&pieces[b])).unwrap()) {
            Some(pi) => piece_group[pi],
            None => size.iter().max_by(|a, b| a.1.cmp(b.1).then(b.0.cmp(a.0))).map(|x| *x.0).unwrap_or(0),
        };
        out.push(PlaneNet { net, pieces, comps: keys, cpads, group, piece_group, main, item_comp });
    }
    out
}

// ------------------------------------------------------------------------------------------- fan-out
/// A pad as the placement step sees it.
#[derive(Clone, Debug)]
struct PadRef {
    fi: usize,
    pi: usize,
}

fn pad_shape(m: &Model, pr: &PadRef, layers: &[String]) -> Vec<Item> {
    let f = &m.footprints[pr.fi];
    pad_items(f, &f.pads[pr.pi], layers)
}

/// Via size and stub width of one fan-out attempt.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct FanSpec {
    pub d: f64,
    pub dr: f64,
    pub w: f64,
}

impl FanSpec {
    /// net-class via and width
    pub fn class(rules: &Rules, net: &str) -> FanSpec {
        let (d, dr) = rules.via(net);
        FanSpec { d, dr, w: rules.width(net) }
    }
    /// region via and width at a point (the class values outside every region)
    pub fn at(rules: &Rules, net: &str, x: f64, y: f64, layer: Option<&str>) -> FanSpec {
        let (d, dr) = rules.via_at(net, x, y);
        FanSpec { d, dr, w: rules.width_at(net, x, y, layer) }
    }
}

/// Every check of a plane fan-out via of `pr`'s net at `xy` except its stub: exact-legal on all layers (copper,
/// holes, edge, keepouts), inside a main fill piece with a via-radius margin, `thermal_keep` from through-hole pads
/// of other zone nets, and not attributed to another same-net pad. `in_pad`: the via sits in its own pad
/// (via-in-pad), else it keeps the clearance to it.
#[allow(clippy::too_many_arguments)]
fn via_site_ok(m: &Model, obs: &Obstacles, rules: &Rules, pr: &PadRef, own: &Item, xy: P, sp: FanSpec, pieces: &[&Piece], o: &PlaceOpts, zone_nets: &BTreeSet<String>, in_pad: bool) -> bool {
    let f = &m.footprints[pr.fi];
    let p = &f.pads[pr.pi];
    let net = p.net.as_str();
    let (vd, vdr) = (sp.d, sp.dr);
    let clr = rules.clearance(Some(net), None);
    let vs = Shape::Point(xy);
    if !in_pad && own.shape.distance(&vs) - own.r - vd / 2.0 < clr {
        return false;
    }
    for l in 0..obs.layers.len() {
        for it in obs.copper_conflicts(&vs, vd / 2.0 + VIA_IN_PAD_MM + clr.max(o.thermal_keep), "", l, rules, Some(0.0), false) {
            if it.kind != Kind::Pad || (it.refd == f.reference && it.tag.as_deref() == Some(p.num.as_str())) {
                continue;
            }
            let gap = it.shape.distance(&vs) - it.r - vd / 2.0;
            let need = if it.net == net { (VIA_IN_PAD_MM - vd / 2.0 + 0.01).max(clr) } else { clr };
            if gap < need {
                return false;
            }
            if o.thermal_keep > 0.0 && it.net != net && zone_nets.contains(&it.net) && is_pth(m, it) && gap < o.thermal_keep {
                return false;
            }
        }
    }
    let all: Vec<usize> = (0..obs.layers.len()).collect();
    obs.check_via(xy, vd, vdr, net, &all, rules).0 && pieces.iter().any(|pc| in_piece(pc, xy) && piece_edge_dist(pc, xy, vd) >= vd / 2.0)
}

/// The pad's copper item on its (first) copper layer and that layer's name.
fn own_item(m: &Model, obs: &Obstacles, pr: &PadRef) -> Option<(Item, String)> {
    let p = &m.footprints[pr.fi].pads[pr.pi];
    if p.drill > 0.0 || p.layers.is_empty() {
        return None;
    }
    let own = pad_shape(m, pr, &obs.layers).into_iter().find(|it| it.layer.is_some())?;
    let lname = obs.layers[own.layer?].clone();
    Some((own, lname))
}

/// A fan-out via for `pr` on model `m` with obstacles `obs`: (stub, via) or None. `sp`: via size and stub width.
#[allow(clippy::too_many_arguments)]
fn find_fanout(m: &Model, obs: &Obstacles, rules: &Rules, pr: &PadRef, pieces: &[&Piece], o: &PlaceOpts, zone_nets: &BTreeSet<String>, sp: FanSpec) -> Option<(Seg, NewVia)> {
    let f = &m.footprints[pr.fi];
    let p = &f.pads[pr.pi];
    if pieces.is_empty() {
        return None;
    }
    let net = p.net.as_str();
    let (own, lname) = own_item(m, obs, pr)?;
    let (vd, vdr, w) = (sp.d, sp.dr, sp.w);
    let clr = rules.clearance(Some(net), None);
    let c = (p.x, p.y);
    let r0 = p.w.min(p.h) / 2.0;
    let r1 = p.w.max(p.h) / 2.0 * std::f64::consts::SQRT_2 + vd / 2.0 + clr + VIA_IN_PAD_MM + o.fanout_reach;
    let mut r = r0;
    while r <= r1 + 1e-9 {
        for k in 0..32 {
            let a = k as f64 * std::f64::consts::TAU / 32.0;
            let xy = (snap(c.0 + r * a.cos()), snap(c.1 + r * a.sin()));
            if !via_site_ok(m, obs, rules, pr, &own, xy, sp, pieces, o, zone_nets, false) {
                continue;
            }
            if !obs.check_track(c, xy, w, net, &lname, rules).0 {
                continue;
            }
            return Some((Seg { layer: lname, a: c, b: xy, w }, NewVia { xy, d: vd, drill: vdr, layers: None }));
        }
        r += 0.025;
    }
    None
}

/// Up to `max` fan-out candidates (stub, via) of `pr`, shortest stub first, their vias at least 0.25 mm apart.
#[allow(clippy::too_many_arguments)]
fn fanout_cands(m: &Model, obs: &Obstacles, rules: &Rules, pr: &PadRef, pieces: &[&Piece], o: &PlaceOpts, zone_nets: &BTreeSet<String>, sp: FanSpec, max: usize) -> Vec<(Seg, NewVia)> {
    let f = &m.footprints[pr.fi];
    let p = &f.pads[pr.pi];
    let mut out: Vec<(Seg, NewVia)> = vec![];
    if pieces.is_empty() {
        return out;
    }
    let net = p.net.as_str();
    let Some((own, lname)) = own_item(m, obs, pr) else { return out };
    let clr = rules.clearance(Some(net), None);
    let c = (p.x, p.y);
    let r0 = p.w.min(p.h) / 2.0;
    let r1 = p.w.max(p.h) / 2.0 * std::f64::consts::SQRT_2 + sp.d / 2.0 + clr + VIA_IN_PAD_MM + o.fanout_reach;
    let mut r = r0;
    while r <= r1 + 1e-9 && out.len() < max {
        for k in 0..32 {
            let a = k as f64 * std::f64::consts::TAU / 32.0;
            let xy = (snap(c.0 + r * a.cos()), snap(c.1 + r * a.sin()));
            if out.iter().any(|(_, v)| dist(v.xy, xy) < 0.25) {
                continue;
            }
            if !via_site_ok(m, obs, rules, pr, &own, xy, sp, pieces, o, zone_nets, false) || !obs.check_track(c, xy, sp.w, net, &lname, rules).0 {
                continue;
            }
            out.push((Seg { layer: lname.clone(), a: c, b: xy, w: sp.w }, NewVia { xy, d: sp.d, drill: sp.dr, layers: None }));
            if out.len() >= max {
                break;
            }
        }
        r += 0.025;
    }
    out
}

/// One way to connect a plane group: new segments and (unless it joins existing same-net copper) a via.
#[derive(Clone, Debug)]
pub struct FanCand {
    pub pad: String,
    pub pr_fi: usize,
    pub pr_pi: usize,
    /// "stub" | "maze" | "join" | "vip"
    pub how: &'static str,
    /// "region" | "class" | "via<d>" | "vip"
    pub spec: String,
    pub segs: Vec<Seg>,
    pub via: Option<NewVia>,
    /// preference: lower first (stub length in mm plus a penalty per method and via size)
    pub cost: f64,
}

/// Min-cost assignment of groups to slots (each slot serves one group): `edges` = (group, slot, cost). Successive
/// shortest augmenting paths (Bellman-Ford on the residual graph): the largest number of groups first, then the
/// lowest total cost. Returns the slot of each assigned group.
pub fn assign_min_cost(n_groups: usize, n_slots: usize, edges: &[(usize, usize, i64)]) -> Vec<Option<usize>> {
    // nodes: 0 = source, 1..=G groups, G+1..=G+S slots, G+S+1 = sink
    let (g0, s0, t) = (1, 1 + n_groups, 1 + n_groups + n_slots);
    let n = t + 1;
    #[derive(Clone)]
    struct E {
        to: usize,
        cap: i32,
        cost: i64,
    }
    let mut es: Vec<E> = vec![];
    let mut adj: Vec<Vec<usize>> = vec![vec![]; n];
    let add = |es: &mut Vec<E>, adj: &mut Vec<Vec<usize>>, a: usize, b: usize, cost: i64| {
        adj[a].push(es.len());
        es.push(E { to: b, cap: 1, cost });
        adj[b].push(es.len());
        es.push(E { to: a, cap: 0, cost: -cost });
    };
    for g in 0..n_groups {
        add(&mut es, &mut adj, 0, g0 + g, 0);
    }
    for s in 0..n_slots {
        add(&mut es, &mut adj, s0 + s, t, 0);
    }
    let mut best: BTreeMap<(usize, usize), i64> = BTreeMap::new();
    for &(g, s, c) in edges {
        let e = best.entry((g, s)).or_insert(c);
        *e = (*e).min(c);
    }
    let first_gs = es.len();
    let keys: Vec<(usize, usize)> = best.keys().cloned().collect();
    for (&(g, s), &c) in &best {
        add(&mut es, &mut adj, g0 + g, s0 + s, c);
    }
    loop {
        let mut d = vec![i64::MAX; n];
        let mut pe = vec![usize::MAX; n];
        d[0] = 0;
        for _ in 0..n {
            let mut ch = false;
            for u in 0..n {
                if d[u] == i64::MAX {
                    continue;
                }
                for &ei in &adj[u] {
                    let e = &es[ei];
                    if e.cap > 0 && d[u] + e.cost < d[e.to] {
                        d[e.to] = d[u] + e.cost;
                        pe[e.to] = ei;
                        ch = true;
                    }
                }
            }
            if !ch {
                break;
            }
        }
        if d[t] == i64::MAX {
            break;
        }
        let mut v = t;
        while v != 0 {
            let ei = pe[v];
            es[ei].cap -= 1;
            es[ei ^ 1].cap += 1;
            v = es[ei ^ 1].to;
        }
    }
    let mut out = vec![None; n_groups];
    for (i, &(g, s)) in keys.iter().enumerate() {
        if es[first_gs + 2 * i].cap == 0 {
            out[g] = Some(s);
        }
    }
    out
}

/// Via-in-pad for `pr`: a via whose copper lies inside the pad (centre first, then points of a 0.05 mm lattice at
/// least a via radius inside the pad outline, nearest the centre first). Needs a filled and capped via in production.
#[allow(clippy::too_many_arguments)]
fn find_vip(m: &Model, obs: &Obstacles, rules: &Rules, pr: &PadRef, pieces: &[&Piece], o: &PlaceOpts, zone_nets: &BTreeSet<String>, sp: FanSpec) -> Option<NewVia> {
    let p = &m.footprints[pr.fi].pads[pr.pi];
    if pieces.is_empty() {
        return None;
    }
    let (own, _) = own_item(m, obs, pr)?;
    let c = (p.x, p.y);
    let mut cands: Vec<(f64, P)> = vec![(0.0, c)];
    let (x0, y0, x1, y1) = own.shape.bbox();
    let (x0, y0, x1, y1) = (x0 - own.r, y0 - own.r, x1 + own.r, y1 + own.r);
    let inner = |q: P| -> f64 {
        // distance from q to the pad outline when q is inside the pad copper (else negative)
        match &own.shape {
            Shape::Poly(v, _) => {
                if !crate::geom::point_in_poly(q, v) {
                    return -1.0;
                }
                (0..v.len()).map(|i| crate::geom::pseg(q, v[i], v[(i + 1) % v.len()])).fold(f64::INFINITY, f64::min)
            }
            s => own.r - s.distance(&Shape::Point(q)),
        }
    };
    let st = 0.05;
    let (nx, ny) = (((x1 - x0) / st) as i64, ((y1 - y0) / st) as i64);
    for j in 0..=ny {
        for i in 0..=nx {
            let q = (snap(x0 + i as f64 * st), snap(y0 + j as f64 * st));
            if inner(q) >= sp.d / 2.0 - 1e-6 {
                cands.push((dist(q, c), q));
            }
        }
    }
    cands.sort_by(|a, b| a.0.partial_cmp(&b.0).unwrap());
    for (_, xy) in cands {
        if via_site_ok(m, obs, rules, pr, &own, xy, sp, pieces, o, zone_nets, true) {
            return Some(NewVia { xy, d: sp.d, drill: sp.dr, layers: None });
        }
    }
    None
}

/// Maze stub for `pr`: shortest path on the pad layer (grid search on a window around the pad, one-net masks as the
/// router builds them, pitch <= 0.05 mm) from the pad to the first cell where a fan-out via fits, or to
/// plane-connected copper of the same net (`anchors`: (layer index, point)); at most `cap` mm long. The path is
/// realised as merged 0/45/90 segments of width `sp.w` and exact-checked. Returns (segments, via or None for a join).
#[allow(clippy::too_many_arguments)]
fn find_maze(m: &Model, obs: &Obstacles, rules: &Rules, pr: &PadRef, pieces: &[&Piece], o: &PlaceOpts, zone_nets: &BTreeSet<String>, sp: FanSpec, anchors: &[(usize, P)], cap: f64) -> Option<(Vec<Seg>, Option<NewVia>)> {
    use crate::route::grid::Grid;
    let p = &m.footprints[pr.fi].pads[pr.pi];
    if pieces.is_empty() && anchors.is_empty() {
        return None;
    }
    let net = p.net.clone();
    let (own, lname) = own_item(m, obs, pr)?;
    let li = obs.layer_index(&lname)?;
    // one-net rules: the net gets the stub width and via of `sp` as its class, no regions (sp already has them)
    let mut r2 = rules.clone();
    r2.regions.clear();
    let base = rules.clearance(Some(&net), None);
    r2.classes.insert("__fanout".into(), crate::model::NetClass { clearance: Some(base), track: Some(sp.w), via_d: Some(sp.d), via_drill: Some(sp.dr), dp_width: None, dp_gap: None });
    r2.net_class.insert(net.clone(), "__fanout".into());
    let ob = m.outline_bbox;
    let mg = cap + 1.0;
    let bbox = [(p.x - mg).max(ob[0]), (p.y - mg).max(ob[1]), (p.x + mg).min(ob[2]), (p.y + mg).min(ob[3])];
    let pitch = 0.05f64.min((sp.w + base) / 2.0);
    let g = Grid::new(bbox, &r2, obs, std::slice::from_ref(&net), std::slice::from_ref(&lname), Some(pitch));
    let mask = &g.mask[0];
    let usable = |f: usize| mask[f] == crate::route::grid::FREE || mask[f] == 0;
    let c = (p.x, p.y);
    let mut start: Vec<usize> = g.copper_cells(&own, 0).into_iter().filter(|&f| usable(f)).collect();
    if start.is_empty() {
        // the pad is narrower than a cell or inside foreign clearance: the nearest usable cell within 0.3 mm
        let (cy, cx) = g.cell_of(c.0, c.1);
        let rr = (0.3 / g.p).ceil() as i64;
        let mut best: Option<(f64, usize)> = None;
        for dy in -rr..=rr {
            for dx in -rr..=rr {
                let (y, x) = (cy + dy, cx + dx);
                if y < 0 || x < 0 || y as usize >= g.ny || x as usize >= g.nx {
                    continue;
                }
                let f = g.flat(0, y as usize, x as usize);
                let d = dist(g.xy(y as usize, x as usize), c);
                if usable(f) && d <= 0.3 && best.map(|b| d < b.0).unwrap_or(true) {
                    best = Some((d, f));
                }
            }
        }
        start.extend(best.map(|b| b.1));
    }
    if start.is_empty() {
        return None;
    }
    let anc: HashSet<usize> = anchors
        .iter()
        .filter(|(l, q)| *l == li && dist(*q, c) > 1e-6)
        .filter_map(|(_, q)| {
            let (y, x) = g.cell_of(q.0, q.1);
            (y >= 0 && x >= 0 && (y as usize) < g.ny && (x as usize) < g.nx && dist(g.xy(y as usize, x as usize), *q) <= g.p).then(|| g.flat(0, y as usize, x as usize))
        })
        .collect();
    let n = g.ny * g.nx;
    let mut dd = vec![f64::INFINITY; n];
    let mut prev = vec![usize::MAX; n];
    #[derive(PartialEq)]
    struct Nd(f64, usize);
    impl Eq for Nd {}
    impl Ord for Nd {
        fn cmp(&self, o: &Self) -> std::cmp::Ordering {
            o.0.partial_cmp(&self.0).unwrap_or(std::cmp::Ordering::Equal).then_with(|| o.1.cmp(&self.1))
        }
    }
    impl PartialOrd for Nd {
        fn partial_cmp(&self, o: &Self) -> Option<std::cmp::Ordering> {
            Some(self.cmp(o))
        }
    }
    let mut heap = std::collections::BinaryHeap::new();
    for &f in &start {
        let (_, y, x) = g.unflat(f);
        let d0 = dist(g.xy(y, x), c);
        dd[f] = d0;
        heap.push(Nd(d0, f));
    }
    let mut tries = 0;
    while let Some(Nd(d, u)) = heap.pop() {
        if d > dd[u] + 1e-12 {
            continue;
        }
        if d > cap {
            break;
        }
        let (_, y, x) = g.unflat(u);
        let xy = g.xy(y, x);
        let join = anc.contains(&u);
        let via = !join && !pieces.is_empty() && g.vmask[0][y * g.nx + x] != crate::route::grid::BLOCK && via_site_ok(m, obs, rules, pr, &own, xy, sp, pieces, o, zone_nets, false);
        if join || via {
            // realise: pad centre, the cells back to the start, merged; exact check of every segment
            let mut pts = vec![xy];
            let mut q = u;
            while prev[q] != usize::MAX {
                q = prev[q];
                let (_, yy, xx) = g.unflat(q);
                pts.push(g.xy(yy, xx));
            }
            if *pts.last().unwrap() != c {
                pts.push(c);
            }
            pts.reverse();
            let pts = crate::geom::merge_collinear(&pts);
            let segs: Vec<Seg> = pts.windows(2).filter(|w| dist(w[0], w[1]) > 1e-9).map(|w| Seg { layer: lname.clone(), a: w[0], b: w[1], w: sp.w }).collect();
            if !segs.is_empty() && segs.iter().all(|s| obs.check_track(s.a, s.b, s.w, &net, &lname, rules).0) {
                return Some((segs, via.then(|| NewVia { xy, d: sp.d, drill: sp.dr, layers: None })));
            }
            tries += 1;
            if tries > 40 {
                return None;
            }
        }
        let (yi, xi) = (y as i64, x as i64);
        for (dy, dx) in [(0i64, 1i64), (0, -1), (1, 0), (-1, 0), (1, 1), (1, -1), (-1, 1), (-1, -1)] {
            let (yy, xx) = (yi + dy, xi + dx);
            if yy < 0 || xx < 0 || yy as usize >= g.ny || xx as usize >= g.nx {
                continue;
            }
            let v = g.flat(0, yy as usize, xx as usize);
            if !usable(v) {
                continue;
            }
            if dy != 0 && dx != 0 && (!usable(g.flat(0, yy as usize, x)) || !usable(g.flat(0, y, xx as usize))) {
                continue;
            }
            let nd = d + g.p * if dy != 0 && dx != 0 { std::f64::consts::SQRT_2 } else { 1.0 };
            if nd < dd[v] - 1e-12 {
                dd[v] = nd;
                prev[v] = u;
                heap.push(Nd(nd, v));
            }
        }
    }
    None
}

/// Foreign nets whose existing tracks / vias the new copper (segments on `layer`, via) violates on `obs`.
fn foreign_hits(obs: &Obstacles, rules: &Rules, net: &str, segs: &[Seg], via: Option<&NewVia>) -> BTreeSet<String> {
    let mut out = BTreeSet::new();
    for s in segs {
        if let Some(l) = obs.layer_index(&s.layer) {
            for it in obs.copper_conflicts(&Shape::seg(s.a, s.b), s.w / 2.0, net, l, rules, None, false) {
                out.insert(it.net.clone());
            }
        }
    }
    if let Some(v) = via {
        let all: Vec<usize> = (0..obs.layers.len()).collect();
        let sh = Shape::Point(v.xy);
        for &l in &all {
            for it in obs.copper_conflicts(&sh, v.d / 2.0, net, l, rules, None, false) {
                out.insert(it.net.clone());
            }
        }
        for it in obs.hole_conflicts(v.xy, v.drill / 2.0, net, &all) {
            out.insert(it.net.clone());
        }
    }
    out
}

/// Plane-connected copper of a zone net that a pad may join with a straight track: pads of the main group
/// (layer, centre) and vias whose centre is inside a main fill piece.
fn anchors(m: &Model, obs: &Obstacles, pn: &PlaneNet) -> Vec<(usize, P)> {
    let main_pads: HashSet<&String> = pn.comps.iter().enumerate().filter(|(i, _)| pn.group[*i] == pn.main).flat_map(|(_, ks)| ks.iter()).collect();
    let pieces = pn.main_pieces();
    let mut out = vec![];
    for f in &m.footprints {
        for p in &f.pads {
            if p.net == pn.net && main_pads.contains(&format!("{}.{}", f.reference, p.num)) {
                for l in &p.layers {
                    if let Some(li) = obs.layer_index(l) {
                        out.push((li, (p.x, p.y)));
                    }
                }
            }
        }
    }
    for v in &m.vias {
        if v.net == pn.net && pieces.iter().any(|pc| in_piece(pc, (v.x, v.y))) {
            for li in crate::obstacles::via_layers(&obs.layers, &v.top, &v.bot) {
                out.push((li, (v.x, v.y)));
            }
        }
    }
    out
}

/// Join `pr` to plane-connected copper of its net with one straight exact-legal track on the pad layer (no via):
/// the nearest anchor within `reach` first.
fn find_join(m: &Model, obs: &Obstacles, rules: &Rules, pr: &PadRef, anchors: &[(usize, P)], reach: f64) -> Option<Seg> {
    let f = &m.footprints[pr.fi];
    let p = &f.pads[pr.pi];
    if p.drill > 0.0 || p.layers.is_empty() {
        return None;
    }
    let li = obs.layer_index(&p.layers[0])?;
    let c = (p.x, p.y);
    let w = rules.width(&p.net);
    let mut cand: Vec<(f64, P)> = anchors.iter().filter(|(l, q)| *l == li && dist(*q, c) > 1e-6 && dist(*q, c) <= reach).map(|(_, q)| (dist(*q, c), *q)).collect();
    cand.sort_by(|a, b| a.0.partial_cmp(&b.0).unwrap());
    for (_, q) in cand {
        if obs.check_track(c, q, w, &p.net, &p.layers[0], rules).0 {
            return Some(Seg { layer: p.layers[0].clone(), a: c, b: q, w });
        }
    }
    None
}

fn is_pth(m: &Model, it: &Item) -> bool {
    m.footprints.iter().find(|f| f.reference == it.refd).and_then(|f| f.pads.iter().find(|p| Some(&p.num) == it.tag.as_ref())).map(|p| p.drill > 0.0).unwrap_or(false)
}

/// Obstacles without the existing tracks and vias of `sel` nets (pads, zone-net and no-net copper stay): what a
/// fan-out could use if it may rip foreign signal copper.
pub fn free_obstacles(obs: &Obstacles, sel: &HashSet<String>) -> Obstacles {
    let mut op = obs.clone();
    op.items.retain(|it| !(sel.contains(&it.net) && it.refd != "zone" && (matches!(it.kind, Kind::Track | Kind::Via) || (it.kind == Kind::Hole && it.refd.is_empty()))));
    op.build();
    op
}

/// Step-0 measurement (DESIGN-AUTOROUTER section 15): for every plane group that KiCad reports unconnected, which
/// fan-out method would connect it, each judged alone on the board as it is (no interaction between groups).
/// `rules_r` holds the config regions; `alts`: smaller vias tried outside the regions; `region_alt`: the safer via
/// tried inside them. Nothing is changed.
pub fn fanout_report(m: &Model, rules_r: &Rules, o: &PlaceOpts, alts: &[(f64, f64)], region_alt: (f64, f64), sel: &[String], maze_cap: f64) -> Value {
    let obs = Obstacles::new(m, rules_r, &|_| false, true);
    let selset: HashSet<String> = sel.iter().cloned().collect();
    let free = free_obstacles(&obs, &selset);
    let zone_nets = m.zone_nets();
    let pns = plane_nets(m, &obs);
    let mut groups: Vec<Value> = vec![];
    let mut zone_unrouted: BTreeMap<String, usize> = BTreeMap::new();
    for pn in &pns {
        zone_unrouted.insert(pn.net.clone(), pn.unrouted());
        let pieces_owned: Vec<Piece> = pn.main_pieces().into_iter().cloned().collect();
        let pieces: Vec<&Piece> = pieces_owned.iter().collect();
        let anc = anchors(m, &obs, pn);
        let mut seen: BTreeSet<usize> = BTreeSet::new();
        for (ci, _) in pn.comps.iter().enumerate() {
            let g = pn.group[ci];
            if g == pn.main || !seen.insert(g) {
                continue;
            }
            let keys: Vec<String> = pn.comps.iter().enumerate().filter(|(cj, _)| pn.group[*cj] == g).flat_map(|(_, ks)| ks.iter().cloned()).collect();
            let mut prs: Vec<(usize, String, PadRef)> = keys
                .iter()
                .filter_map(|k| {
                    let (r, n) = k.rsplit_once('.')?;
                    let fi = m.footprints.iter().position(|f| f.reference == r)?;
                    let pi = m.footprints[fi].pads.iter().position(|p| p.num == n)?;
                    Some((m.footprints[fi].pads.len(), k.clone(), PadRef { fi, pi }))
                })
                .collect();
            prs.sort_by(|a, b| a.0.cmp(&b.0).then(a.1.cmp(&b.1)));
            let mut meth: BTreeMap<String, Value> = BTreeMap::new();
            let mut in_region = false;
            let mut smd = false;
            let mut top = false;
            for (_, key, pr) in &prs {
                let f = &m.footprints[pr.fi];
                let p = &f.pads[pr.pi];
                if p.drill > 0.0 || p.layers.is_empty() {
                    continue;
                }
                smd = true;
                top |= f.side == "F";
                let lname = p.layers[0].as_str();
                let reg = rules_r.region_at(&pn.net, p.x, p.y, None);
                let mut specs: Vec<(String, FanSpec, bool)> = vec![];
                if let Some(rg) = reg {
                    in_region = true;
                    let sp = FanSpec::at(rules_r, &pn.net, p.x, p.y, Some(lname));
                    specs.push(("region".into(), sp, rg.vip));
                    specs.push(("region_alt".into(), FanSpec { d: region_alt.0, dr: region_alt.1, w: sp.w }, rg.vip));
                } else {
                    let cl = FanSpec::class(rules_r, &pn.net);
                    specs.push(("class".into(), cl, false));
                    for (d, dr) in alts {
                        specs.push((format!("via{}", d), FanSpec { d: *d, dr: *dr, w: cl.w }, true));
                    }
                }
                for (name, sp, vip) in &specs {
                    if !meth.contains_key(&format!("stub_{name}")) {
                        if let Some((seg, via)) = find_fanout(m, &obs, rules_r, pr, &pieces, o, &zone_nets, *sp) {
                            meth.insert(format!("stub_{name}"), json!({"pad": key, "via": [via.xy.0, via.xy.1], "len": dist(seg.a, seg.b)}));
                        }
                    }
                    if !meth.contains_key(&format!("maze_{name}")) {
                        if let Some((segs, via)) = find_maze(m, &obs, rules_r, pr, &pieces, o, &zone_nets, *sp, &anc, maze_cap) {
                            let len: f64 = segs.iter().map(|s| dist(s.a, s.b)).sum();
                            meth.insert(format!("maze_{name}"), json!({"pad": key, "join": via.is_none(), "len": (len * 1e3).round() / 1e3, "segs": segs.len()}));
                        }
                    }
                    if *vip && !meth.contains_key(&format!("vip_{name}")) {
                        if let Some(via) = find_vip(m, &obs, rules_r, pr, &pieces, o, &zone_nets, *sp) {
                            meth.insert(format!("vip_{name}"), json!({"pad": key, "via": [via.xy.0, via.xy.1]}));
                        }
                    }
                    // with foreign signal copper ripped: the same finders on the freed obstacles, then the nets hit
                    if !meth.contains_key(&format!("rip_{name}")) {
                        let mut found: Option<(Vec<Seg>, Option<NewVia>, &str)> = None;
                        if let Some((seg, via)) = find_fanout(m, &free, rules_r, pr, &pieces, o, &zone_nets, *sp) {
                            found = Some((vec![seg], Some(via), "stub"));
                        } else if let Some((segs, via)) = find_maze(m, &free, rules_r, pr, &pieces, o, &zone_nets, *sp, &anc, maze_cap) {
                            found = Some((segs, via, "maze"));
                        } else if *vip {
                            if let Some(via) = find_vip(m, &free, rules_r, pr, &pieces, o, &zone_nets, *sp) {
                                found = Some((vec![], Some(via), "vip"));
                            }
                        }
                        if let Some((segs, via, how)) = found {
                            let nets = foreign_hits(&obs, rules_r, &pn.net, &segs, via.as_ref());
                            meth.insert(format!("rip_{name}"), json!({"pad": key, "how": how, "nets": nets}));
                        }
                    }
                }
            }
            let refs: BTreeSet<String> = keys.iter().filter_map(|k| k.rsplit_once('.').map(|x| x.0.to_string())).collect();
            groups.push(json!({"net": pn.net, "pads": keys, "refs": refs, "in_region": in_region, "smd": smd, "top": top, "methods": meth}));
        }
    }
    // independent counts and cascades (first method that works, in the order a fan-out would try them)
    let has = |g: &Value, k: &str| g["methods"].get(k).is_some();
    let rip_n = |g: &Value, k: &str| g["methods"].get(k).and_then(|x| x["nets"].as_array()).map(|a| a.len());
    let mut indep: BTreeMap<String, usize> = BTreeMap::new();
    for g in &groups {
        for k in g["methods"].as_object().unwrap().keys() {
            *indep.entry(k.clone()).or_default() += 1;
        }
    }
    let cascade = |region: &[&str], outside: &[&str]| -> BTreeMap<String, usize> {
        let mut c: BTreeMap<String, usize> = BTreeMap::new();
        for g in &groups {
            let order = if g["in_region"] == json!(true) { region } else { outside };
            let mut hit = "none".to_string();
            for k in order {
                if k.starts_with("rip_") {
                    match rip_n(g, k) {
                        Some(0) => continue, // a rip method with nothing to rip is one of the non-rip methods
                        Some(n) => {
                            hit = format!("{}:{}", k, if n >= 3 { "3+".to_string() } else { n.to_string() });
                            break;
                        }
                        None => continue,
                    }
                }
                if has(g, k) {
                    hit = k.to_string();
                    break;
                }
            }
            let side = if g["in_region"] == json!(true) { "region" } else { "outside" };
            *c.entry(format!("{side}/{hit}")).or_default() += 1;
        }
        c
    };
    let alt_names: Vec<String> = alts.iter().map(|(d, _)| format!("via{}", d)).collect();
    let mut small: Vec<String> = vec!["stub_class".into(), "maze_class".into()];
    for a in &alt_names {
        small.push(format!("stub_{a}"));
        small.push(format!("maze_{a}"));
    }
    for a in &alt_names {
        small.push(format!("vip_{a}"));
    }
    if let Some(a) = alt_names.last() {
        small.push(format!("rip_{a}"));
    }
    let small_ref: Vec<&str> = small.iter().map(|s| s.as_str()).collect();
    let mut vip_first: Vec<String> = vec!["stub_class".into(), "maze_class".into()];
    if let Some(a) = alt_names.last() {
        vip_first.push(format!("vip_{a}"));
    }
    vip_first.push("rip_class".into());
    let vip_ref: Vec<&str> = vip_first.iter().map(|s| s.as_str()).collect();
    let by_kind = {
        let mut c: BTreeMap<String, usize> = BTreeMap::new();
        for g in &groups {
            let refs: Vec<&str> = g["refs"].as_array().unwrap().iter().filter_map(|x| x.as_str()).collect();
            let k = if g["in_region"] == json!(true) {
                "region (U1/U2)".to_string()
            } else if g["smd"] != json!(true) {
                "through-hole only".to_string()
            } else {
                refs.first().map(|r| r.trim_end_matches(|c: char| c.is_ascii_digit()).to_string()).unwrap_or_default()
            };
            *c.entry(k).or_default() += 1;
        }
        c
    };
    json!({
        "zone_unrouted": zone_unrouted,
        "groups_total": groups.len(),
        "groups_by_kind": by_kind,
        "independent": indep,
        "cascade_plan": cascade(&["stub_region", "maze_region", "vip_region", "rip_region"], &vip_ref),
        "cascade_small_via": cascade(&["stub_region", "maze_region", "vip_region", "rip_region"], &small_ref),
        "cascade_region_alt": cascade(&["stub_region_alt", "maze_region_alt", "vip_region_alt", "rip_region_alt"], &small_ref),
        "maze_cap_mm": maze_cap,
        "groups": groups,
    })
}

// ------------------------------------------------------------------------------------------- rigid moves
/// A footprint's courtyard (polygons) or its bbox when it has none.
fn courtyard(m: &Model, fi: usize) -> Vec<Vec<P>> {
    let f = &m.footprints[fi];
    if f.courtyard.is_empty() {
        let b = f.bbox;
        return vec![vec![(b[0], b[1]), (b[2], b[1]), (b[2], b[3]), (b[0], b[3])]];
    }
    f.courtyard.iter().map(|c| c.outer.clone()).collect()
}

fn cy_box(cy: &[Vec<P>]) -> [f64; 4] {
    let mut b = [f64::INFINITY, f64::INFINITY, f64::NEG_INFINITY, f64::NEG_INFINITY];
    for r in cy {
        for p in r {
            b[0] = b[0].min(p.0);
            b[1] = b[1].min(p.1);
            b[2] = b[2].max(p.0);
            b[3] = b[3].max(p.1);
        }
    }
    b
}

/// true when two courtyards (sets of polygons) share area or touch
pub fn courtyards_overlap(a: &[Vec<P>], b: &[Vec<P>]) -> bool {
    let (ba, bb) = (cy_box(a), cy_box(b));
    if ba[2] < bb[0] || bb[2] < ba[0] || ba[3] < bb[1] || bb[3] < ba[1] {
        return false;
    }
    for pa in a {
        for pb in b {
            if Shape::Poly(pa.clone(), vec![]).distance(&Shape::Poly(pb.clone(), vec![])) <= 1e-6 {
                return true;
            }
        }
    }
    false
}

fn shift(p: P, d: P) -> P {
    (snap(p.0 + d.0), snap(p.1 + d.1))
}

/// Translate footprint fi of m by d (pads, courtyard, bbox, own rule areas).
fn translate_fp(m: &mut Model, fi: usize, d: P) {
    let f = &mut m.footprints[fi];
    f.x = snap(f.x + d.0);
    f.y = snap(f.y + d.1);
    for p in f.pads.iter_mut() {
        p.x = snap(p.x + d.0);
        p.y = snap(p.y + d.1);
        if let Some(poly) = p.poly.as_mut() {
            for q in poly.iter_mut() {
                *q = shift(*q, d);
            }
        }
    }
    for c in f.courtyard.iter_mut() {
        for q in c.outer.iter_mut() {
            *q = shift(*q, d);
        }
    }
    f.bbox = [f.bbox[0] + d.0, f.bbox[1] + d.1, f.bbox[2] + d.0, f.bbox[3] + d.1];
}

/// Copper attached to footprint fi: track ends inside a same-net pad on the track's layer, vias inside a same-net
/// pad, and track ends on those vias. Returns (track index, end 0=a 1=b) and via indices.
fn attached(m: &Model, fi: usize, by_net_t: &HashMap<String, Vec<usize>>, by_net_v: &HashMap<String, Vec<usize>>) -> (Vec<(usize, u8)>, Vec<usize>) {
    let f = &m.footprints[fi];
    let names = m.layer_names();
    let mut ends: BTreeSet<(usize, u8)> = BTreeSet::new();
    let mut vias: BTreeSet<usize> = BTreeSet::new();
    for p in &f.pads {
        if p.net.is_empty() {
            continue;
        }
        let its = pad_items(f, p, &names);
        let on = |pt: P, layer: Option<&str>| {
            its.iter().any(|it| match (it.layer, layer) {
                (Some(l), Some(ln)) => names[l] == ln && it.shape.distance(&Shape::Point(pt)) <= it.r + 1e-4,
                (Some(_), None) => it.shape.distance(&Shape::Point(pt)) <= it.r + 1e-4,
                _ => false,
            })
        };
        for &vi in by_net_v.get(&p.net).into_iter().flatten() {
            let v = &m.vias[vi];
            if !v.locked && on((v.x, v.y), None) {
                vias.insert(vi);
            }
        }
        for &ti in by_net_t.get(&p.net).into_iter().flatten() {
            let t = &m.tracks[ti];
            if t.locked {
                continue;
            }
            if on(t.a, Some(&t.layer)) {
                ends.insert((ti, 0));
            }
            if on(t.b, Some(&t.layer)) {
                ends.insert((ti, 1));
            }
        }
    }
    for &vi in &vias {
        let v = &m.vias[vi];
        for &ti in by_net_t.get(&v.net).into_iter().flatten() {
            let t = &m.tracks[ti];
            if t.locked {
                continue;
            }
            if dist(t.a, (v.x, v.y)) <= v.d / 2.0 + 1e-4 {
                ends.insert((ti, 0));
            }
            if dist(t.b, (v.x, v.y)) <= v.d / 2.0 + 1e-4 {
                ends.insert((ti, 1));
            }
        }
    }
    (ends.into_iter().collect(), vias.into_iter().collect())
}

/// What a candidate state changed relative to the current model.
#[derive(Clone, Debug, Default)]
struct Touched {
    fps: Vec<usize>,
    tracks: Vec<usize>,
    vias: Vec<usize>,
}

pub struct Placer<'a> {
    pub m0: Model,
    pub m: Model,
    pub rules: &'a Rules,
    pub o: PlaceOpts,
    pub obs: Obstacles,
    movable: Vec<bool>,
    by_net_t: HashMap<String, Vec<usize>>,
    by_net_v: HashMap<String, Vec<usize>>,
    zone_nets: BTreeSet<String>,
    pub log: Vec<Value>,
    /// accumulated displacement per footprint (from m0)
    pub disp: BTreeMap<usize, P>,
    /// signal nets whose copper the fan-out with rip may remove (the router's selected nets)
    pub rippable: HashSet<String>,
    /// nets ripped by the fan-out with rip, in order
    pub ripped: Vec<String>,
}

impl<'a> Placer<'a> {
    pub fn new(m0: &Model, rules: &'a Rules, o: PlaceOpts) -> anyhow::Result<Placer<'a>> {
        let re = Regex::new(&o.movable)?;
        let fr = match &o.freeze {
            Some(p) => Some(Regex::new(p)?),
            None => None,
        };
        let movable = m0
            .footprints
            .iter()
            .map(|f| re.is_match(&f.reference) && !fr.as_ref().map(|r| r.is_match(&f.reference)).unwrap_or(false) && !f.locked && f.side == "F" && f.pads.iter().all(|p| p.drill <= 0.0))
            .collect();
        let obs = Obstacles::new(m0, rules, &|_| false, true);
        let mut p = Placer { m0: m0.clone(), m: m0.clone(), rules, o, obs, movable, by_net_t: HashMap::new(), by_net_v: HashMap::new(), zone_nets: m0.zone_nets(), log: vec![], disp: BTreeMap::new(),
            rippable: crate::route::general::select_nets(m0, &RouteOpts::default()).into_iter().collect(), ripped: vec![] };
        p.reindex();
        Ok(p)
    }

    fn reindex(&mut self) {
        self.by_net_t.clear();
        self.by_net_v.clear();
        for (i, t) in self.m.tracks.iter().enumerate() {
            self.by_net_t.entry(t.net.clone()).or_default().push(i);
        }
        for (i, v) in self.m.vias.iter().enumerate() {
            self.by_net_v.entry(v.net.clone()).or_default().push(i);
        }
    }

    pub fn is_movable(&self, fi: usize) -> bool {
        self.movable[fi]
    }

    /// Settle: footprint `fi` displaced by `d` (on top of its current place); same-side neighbours whose courtyard
    /// box it hits are pushed by the minimum translation, repeatedly. None when a fixed footprint is hit, a pushed
    /// footprint would go past max_move, or it does not settle.
    fn settle(&self, fi: usize, d: P) -> Option<BTreeMap<usize, P>> {
        let side = self.m.footprints[fi].side.clone();
        let cys: Vec<Vec<Vec<P>>> = (0..self.m.footprints.len()).map(|i| courtyard(&self.m, i)).collect();
        let boxes: Vec<[f64; 4]> = cys.iter().map(|c| cy_box(c)).collect();
        let mut disp: BTreeMap<usize, P> = BTreeMap::new();
        disp.insert(fi, d);
        let total = |i: usize, extra: P| {
            let a = self.disp.get(&i).copied().unwrap_or((0.0, 0.0));
            ((a.0 + extra.0).powi(2) + (a.1 + extra.1).powi(2)).sqrt()
        };
        for _ in 0..30 {
            let mut changed = false;
            let moved: Vec<(usize, P)> = disp.iter().map(|(k, v)| (*k, *v)).collect();
            for (i, di) in moved {
                let bi = [boxes[i][0] + di.0, boxes[i][1] + di.1, boxes[i][2] + di.0, boxes[i][3] + di.1];
                let shifted_i: Vec<Vec<P>> = cys[i].iter().map(|r| r.iter().map(|p| (p.0 + di.0, p.1 + di.1)).collect()).collect();
                for j in 0..self.m.footprints.len() {
                    if j == i || self.m.footprints[j].side != side {
                        continue;
                    }
                    let dj = disp.get(&j).copied().unwrap_or((0.0, 0.0));
                    let bj = [boxes[j][0] + dj.0, boxes[j][1] + dj.1, boxes[j][2] + dj.0, boxes[j][3] + dj.1];
                    if bi[2] < bj[0] || bj[2] < bi[0] || bi[3] < bj[1] || bj[3] < bi[1] {
                        continue;
                    }
                    let shifted_j: Vec<Vec<P>> = cys[j].iter().map(|r| r.iter().map(|p| (p.0 + dj.0, p.1 + dj.1)).collect()).collect();
                    if !courtyards_overlap(&shifted_i, &shifted_j) {
                        continue;
                    }
                    if !self.movable[j] || j == fi {
                        return None;
                    }
                    // push j out of i along the smaller box overlap (+ 0.01 mm)
                    let ox = bi[2].min(bj[2]) - bi[0].max(bj[0]);
                    let oy = bi[3].min(bj[3]) - bi[1].max(bj[1]);
                    let (cxi, cyi) = ((bi[0] + bi[2]) / 2.0, (bi[1] + bi[3]) / 2.0);
                    let (cxj, cyj) = ((bj[0] + bj[2]) / 2.0, (bj[1] + bj[3]) / 2.0);
                    let v = if ox < oy { (if cxj >= cxi { ox + 0.01 } else { -ox - 0.01 }, 0.0) } else { (0.0, if cyj >= cyi { oy + 0.01 } else { -oy - 0.01 }) };
                    let nd = (snap(dj.0 + v.0), snap(dj.1 + v.1));
                    if total(j, nd) > self.o.max_move + 1e-9 {
                        return None;
                    }
                    disp.insert(j, nd);
                    changed = true;
                }
            }
            if !changed {
                return Some(disp);
            }
        }
        None
    }

    /// The model with `disp` applied (footprints and their attached copper), and what changed.
    fn candidate(&self, disp: &BTreeMap<usize, P>) -> Option<(Model, Touched)> {
        let mut m = self.m.clone();
        let mut t = Touched::default();
        let mut end_d: HashMap<(usize, u8), P> = HashMap::new();
        let mut via_d: HashMap<usize, P> = HashMap::new();
        for (&fi, &d) in disp {
            let (ends, vias) = attached(&self.m, fi, &self.by_net_t, &self.by_net_v);
            for e in ends {
                end_d.insert(e, d);
            }
            for v in vias {
                via_d.insert(v, d);
            }
            translate_fp(&mut m, fi, d);
            t.fps.push(fi);
        }
        let mut tt: BTreeSet<usize> = BTreeSet::new();
        for (&(ti, e), &d) in &end_d {
            let tr = &mut m.tracks[ti];
            if tr.mid.is_some() {
                // an arc moves only rigidly (both ends by the same vector)
                let other = end_d.get(&(ti, 1 - e)).copied();
                if other != Some(d) {
                    return None;
                }
            }
            if e == 0 {
                tr.a = shift(tr.a, d);
            } else {
                tr.b = shift(tr.b, d);
            }
            tt.insert(ti);
        }
        for &ti in &tt {
            let tr = &mut m.tracks[ti];
            if tr.mid.is_some() {
                let d = end_d[&(ti, 0)];
                tr.mid = tr.mid.map(|q| shift(q, d));
            }
        }
        for (&vi, &d) in &via_d {
            let v = &mut m.vias[vi];
            let p = shift((v.x, v.y), d);
            v.x = p.0;
            v.y = p.1;
            t.vias.push(vi);
        }
        t.tracks = tt.into_iter().collect();
        Some((m, t))
    }

    /// Exact legality of a candidate state: courtyards, edge, keepouts, copper of everything that moved, max move,
    /// pin stretch. `obs` must be built from `m`.
    fn legal(&self, m: &Model, obs: &Obstacles, t: &Touched, disp: &BTreeMap<usize, P>) -> Result<(), String> {
        let names = m.layer_names();
        for (&fi, &d) in disp {
            let a = self.disp.get(&fi).copied().unwrap_or((0.0, 0.0));
            if ((a.0 + d.0).powi(2) + (a.1 + d.1).powi(2)).sqrt() > self.o.max_move + 1e-9 {
                return Err(format!("max_move {}", m.footprints[fi].reference));
            }
        }
        for &fi in &t.fps {
            let f = &m.footprints[fi];
            let cy = courtyard(m, fi);
            for (j, g) in m.footprints.iter().enumerate() {
                if j != fi && g.side == f.side && courtyards_overlap(&cy, &courtyard(m, j)) {
                    return Err(format!("courtyard {} {}", f.reference, g.reference));
                }
            }
            for r in &cy {
                let s = Shape::Poly(r.clone(), vec![]);
                if !obs.edge_ok(&s, 0.0) {
                    return Err(format!("courtyard edge {}", f.reference));
                }
                if !obs.keepout_ok(&s, 0.0, Some(if f.side == "B" { "B.Cu" } else { "F.Cu" }), "footprint") {
                    return Err(format!("keepout {}", f.reference));
                }
            }
            for p in &f.pads {
                for it in pad_items(f, p, &names) {
                    let Some(l) = it.layer else { continue };
                    if !obs.copper_conflicts(&it.shape, it.r, &it.net, l, self.rules, None, true).is_empty() {
                        return Err(format!("pad {}.{}", f.reference, p.num));
                    }
                    if !obs.edge_ok(&it.shape, it.r) || !obs.keepout_ok(&it.shape, it.r, Some(&names[l]), "pad") {
                        return Err(format!("pad edge {}.{}", f.reference, p.num));
                    }
                }
            }
            // signal pads stay near their nets
            let f0 = &self.m0.footprints[fi];
            for (pi, p) in f.pads.iter().enumerate() {
                if p.net.is_empty() || self.zone_nets.contains(&p.net) {
                    continue;
                }
                let near = |mm: &Model, q: P| {
                    mm.footprints.iter().enumerate().filter(|(j, _)| *j != fi).flat_map(|(_, g)| g.pads.iter()).filter(|x| x.net == p.net).map(|x| dist((x.x, x.y), q)).fold(f64::INFINITY, f64::min)
                };
                let (d0, d1) = (near(&self.m0, (f0.pads[pi].x, f0.pads[pi].y)), near(m, (p.x, p.y)));
                if d0.is_finite() && d1 > d0 + self.o.max_stretch + 1e-9 {
                    return Err(format!("stretch {}.{} {:.2}->{:.2}", f.reference, p.num, d0, d1));
                }
            }
        }
        let all: Vec<usize> = (0..obs.layers.len()).collect();
        for &ti in &t.tracks {
            let tr = &m.tracks[ti];
            let s = crate::obstacles::track_shape(tr);
            let Some(l) = obs.layer_index(&tr.layer) else { continue };
            if !obs.copper_conflicts(&s, tr.w / 2.0, &tr.net, l, self.rules, None, true).is_empty() || !obs.edge_ok(&s, tr.w / 2.0) || !obs.keepout_ok(&s, tr.w / 2.0, Some(&tr.layer), "track") {
                return Err(format!("track {}", tr.uuid.clone().unwrap_or_default()));
            }
        }
        for &vi in &t.vias {
            let v = &m.vias[vi];
            let ls = crate::obstacles::via_layers(&obs.layers, &v.top, &v.bot);
            let _ = &all;
            if !obs.check_via((v.x, v.y), v.d, v.drill, &v.net, &ls, self.rules).0 {
                return Err(format!("via {}", v.uuid.clone().unwrap_or_default()));
            }
        }
        Ok(())
    }

    fn commit(&mut self, m: Model, obs: Obstacles, disp: &BTreeMap<usize, P>) {
        for (&fi, &d) in disp {
            let a = self.disp.entry(fi).or_insert((0.0, 0.0));
            *a = (snap(a.0 + d.0), snap(a.1 + d.1));
        }
        self.m = m;
        self.obs = obs;
        self.reindex();
    }

    fn add_fanout(m: &mut Model, net: &str, seg: &Seg, via: &NewVia) {
        let top = m.layers[0].name.clone();
        let bot = m.layers.last().unwrap().name.clone();
        m.tracks.push(Track { net: net.into(), layer: seg.layer.clone(), a: seg.a, b: seg.b, w: seg.w, locked: false, uuid: None, mid: None });
        m.vias.push(Via { net: net.into(), x: via.xy.0, y: via.xy.1, d: via.d, drill: via.drill, kind: "through".into(), top, bot, locked: false, uuid: None });
    }

    /// The pad with key REF.num whose centre is `c` (a footprint can have several pads with one number).
    fn pad_at(&self, key: &str, c: P) -> Option<PadRef> {
        let (r, n) = key.rsplit_once('.')?;
        let fi = self.m.footprints.iter().position(|f| f.reference == r)?;
        let pads = &self.m.footprints[fi].pads;
        let pi = (0..pads.len()).filter(|&i| pads[i].num == n).min_by(|&a, &b| dist((pads[a].x, pads[a].y), c).partial_cmp(&dist((pads[b].x, pads[b].y), c)).unwrap())?;
        Some(PadRef { fi, pi })
    }

    /// Candidate pads of plane group `g` of `pn` (every component of the group): (pads of the footprint, key, pad),
    /// smallest footprint first; `skip_pads`, `fanout_refs` and `fanout_max_pads` applied.
    fn group_pads(&self, pn: &PlaneNet, g: usize, fr: &Option<Regex>) -> Vec<(usize, String, PadRef)> {
        let mut prs: Vec<(usize, String, PadRef)> = vec![];
        for (cj, ks) in pn.cpads.iter().enumerate() {
            if pn.group[cj] != g {
                continue;
            }
            for (k, c) in ks {
                if self.o.skip_pads.contains(k) {
                    continue;
                }
                if let Some(pr) = self.pad_at(k, *c) {
                    let f = &self.m.footprints[pr.fi];
                    if fr.as_ref().map(|r| !r.is_match(&f.reference)).unwrap_or(false) {
                        continue;
                    }
                    if self.o.fanout_max_pads > 0 && f.pads.len() > self.o.fanout_max_pads {
                        continue;
                    }
                    prs.push((f.pads.len(), k.clone(), pr));
                }
            }
        }
        prs.sort_by(|a, b| a.0.cmp(&b.0).then(a.1.cmp(&b.1)).then(a.2.pi.cmp(&b.2.pi)));
        prs
    }

    /// Fan-out candidates of one group on the board as it is now, per pad: in a config region the region via /
    /// width (straight stubs, a maze stub when no straight one fits, a via in the pad when the region allows it);
    /// outside the class via, then the smaller `fanout_vias`, then a via in the pad for `vip_refs` footprints.
    fn group_cands(&self, obs: &Obstacles, pn: &PlaneNet, pieces: &[&Piece], anc: &[(usize, P)], prs: &[(usize, String, PadRef)], vip_re: &Option<Regex>) -> Vec<FanCand> {
        let mut out: Vec<FanCand> = vec![];
        let (m, rules, o) = (&self.m, self.rules, &self.o);
        let len = |segs: &[Seg]| segs.iter().map(|s| dist(s.a, s.b)).sum::<f64>();
        for (_, key, pr) in prs {
            let f = &m.footprints[pr.fi];
            let p = &f.pads[pr.pi];
            if p.drill > 0.0 || p.layers.is_empty() {
                continue;
            }
            let reg = rules.region_at(&pn.net, p.x, p.y, None);
            if (o.scope == "outside" && reg.is_some()) || (o.scope == "region" && reg.is_none()) {
                continue;
            }
            // (name, spec, base cost)
            let mut specs: Vec<(String, FanSpec, f64)> = vec![];
            match reg {
                Some(_) => specs.push(("region".into(), FanSpec::at(rules, &pn.net, p.x, p.y, Some(p.layers[0].as_str())), 0.0)),
                None => {
                    let cl = FanSpec::class(rules, &pn.net);
                    specs.push(("class".into(), cl, 0.0));
                    for (i, (d, dr)) in o.fanout_vias.iter().enumerate() {
                        if *d < cl.d - 1e-9 {
                            specs.push((format!("via{}", d), FanSpec { d: *d, dr: *dr, w: cl.w }, 2.0 * (i + 1) as f64));
                        }
                    }
                }
            }
            let mk = |how: &'static str, spec: &str, segs: Vec<Seg>, via: Option<NewVia>, cost: f64| FanCand { pad: key.clone(), pr_fi: pr.fi, pr_pi: pr.pi, how, spec: spec.to_string(), segs, via, cost };
            for (name, sp, base) in &specs {
                if reg.is_some() && o.region_vip_only {
                    break;
                }
                let stubs = fanout_cands(m, obs, rules, pr, pieces, o, &self.zone_nets, *sp, o.cands_per_pad.max(1));
                let none = stubs.is_empty();
                for (seg, via) in stubs {
                    let c = base + dist(seg.a, seg.b);
                    out.push(mk("stub", name, vec![seg], Some(via), c));
                }
                if none && o.maze_cap > 0.0 {
                    if let Some((segs, via)) = find_maze(m, obs, rules, pr, pieces, o, &self.zone_nets, *sp, anc, o.maze_cap) {
                        let c = base + 1.0 + len(&segs);
                        out.push(mk(if via.is_some() { "maze" } else { "join" }, name, segs, via, c));
                    }
                }
            }
            match reg {
                Some(rg) if rg.vip => {
                    let sp = specs[0].1;
                    if let Some(via) = find_vip(m, obs, rules, pr, pieces, o, &self.zone_nets, sp) {
                        out.push(mk("vip", "region", vec![], Some(via), 5.0));
                    }
                }
                None if f.side == "F" && vip_re.as_ref().map(|r| r.is_match(&f.reference)).unwrap_or(false) => {
                    let sp = FanSpec { d: o.vip_via.0, dr: o.vip_via.1, w: rules.width(&pn.net) };
                    if let Some(via) = find_vip(m, obs, rules, pr, pieces, o, &self.zone_nets, sp) {
                        out.push(mk("vip", "vip", vec![], Some(via), 20.0));
                    }
                }
                _ => {}
            }
        }
        out
    }

    /// Fan-out with rip (step 3): for the groups the assignment left, the same candidates on the board without the
    /// signal nets' tracks and vias; the candidate that hits the fewest foreign nets (at most `rip_fanout`) wins,
    /// those nets lose all their unlocked tracks and vias, the fan-out copper is placed. One group per pass, the
    /// cheapest first, until no group has such a candidate. The router then routes the ripped nets again.
    fn rip_rounds(&mut self, stats: &mut BTreeMap<String, usize>) -> anyhow::Result<()> {
        let fr = match &self.o.fanout_refs {
            Some(p) => Some(Regex::new(p)?),
            None => None,
        };
        let vip_re = match &self.o.vip_refs {
            Some(p) => Some(Regex::new(p)?),
            None => None,
        };
        let mut tried: HashSet<String> = HashSet::new();
        let pads = self.m.pad_counts();
        for _ in 0..200 {
            let free = free_obstacles(&self.obs, &self.rippable);
            let pns = plane_nets(&self.m, &self.obs);
            let mut best: Option<(usize, f64, String, FanCand, BTreeSet<String>, Vec<Piece>)> = None;
            for pn in &pns {
                let pieces_owned: Vec<Piece> = pn.main_pieces().into_iter().cloned().collect();
                let pieces: Vec<&Piece> = pieces_owned.iter().collect();
                let anc = anchors(&self.m, &self.obs, pn);
                let mut seen: BTreeSet<usize> = BTreeSet::new();
                for ci in 0..pn.cpads.len() {
                    let g = pn.group[ci];
                    if g == pn.main || !seen.insert(g) {
                        continue;
                    }
                    let prs = self.group_pads(pn, g, &fr);
                    for c in self.group_cands(&free, pn, &pieces, &anc, &prs, &vip_re) {
                        let nets = foreign_hits(&self.obs, self.rules, &pn.net, &c.segs, c.via.as_ref());
                        if nets.is_empty() || nets.len() > self.o.rip_fanout || !nets.iter().all(|n| self.rippable.contains(n)) {
                            continue;
                        }
                        if self.o.rip_max_pads > 0 && nets.iter().any(|n| pads.get(n).copied().unwrap_or(0) > self.o.rip_max_pads) {
                            continue;
                        }
                        let key = format!("{}|{}|{:?}", c.pad, c.how, c.via.as_ref().map(|v| v.xy));
                        if tried.contains(&key) {
                            continue;
                        }
                        // locked copper cannot be ripped
                        if self.m.tracks.iter().any(|t| t.locked && nets.contains(&t.net)) || self.m.vias.iter().any(|v| v.locked && nets.contains(&v.net)) {
                            continue;
                        }
                        let better = match &best {
                            Some(b) => (nets.len(), c.cost) < (b.0, b.1),
                            None => true,
                        };
                        if better {
                            best = Some((nets.len(), c.cost, pn.net.clone(), c, nets, pieces_owned.clone()));
                        }
                    }
                }
            }
            let Some((_, _, net, c, nets, pieces_owned)) = best else { break };
            tried.insert(format!("{}|{}|{:?}", c.pad, c.how, c.via.as_ref().map(|v| v.xy)));
            let mut m = self.m.clone();
            let (nt0, nv0) = (m.tracks.len(), m.vias.len());
            m.tracks.retain(|t| !nets.contains(&t.net));
            m.vias.retain(|v| !nets.contains(&v.net));
            let (rt, rv) = (nt0 - m.tracks.len(), nv0 - m.vias.len());
            let top = m.layers[0].name.clone();
            let bot = m.layers.last().unwrap().name.clone();
            for sg in &c.segs {
                m.tracks.push(Track { net: net.clone(), layer: sg.layer.clone(), a: sg.a, b: sg.b, w: sg.w, locked: false, uuid: None, mid: None });
            }
            let obs = Obstacles::new(&m, self.rules, &|_| false, true);
            // exact re-check on the board without the ripped nets
            let pr = PadRef { fi: c.pr_fi, pi: c.pr_pi };
            let pieces: Vec<&Piece> = pieces_owned.iter().collect();
            // (the new segments are in `obs` already; they are of the same net, so they do not count against themselves)
            let mut ok = c.segs.iter().all(|s| obs.check_track(s.a, s.b, s.w, &net, &s.layer, self.rules).0);
            if ok {
                if let (Some(v), Some((own, _))) = (c.via.as_ref(), own_item(&m, &obs, &pr)) {
                    ok = via_site_ok(&m, &obs, self.rules, &pr, &own, v.xy, FanSpec { d: v.d, dr: v.drill, w: 0.0 }, &pieces, &self.o, &self.zone_nets, c.how == "vip");
                }
            }
            if !ok {
                *stats.entry("v3_recheck_failed".into()).or_default() += 1;
                continue;
            }
            if let Some(v) = &c.via {
                m.vias.push(Via { net: net.clone(), x: v.xy.0, y: v.xy.1, d: v.d, drill: v.drill, kind: "through".into(), top, bot, locked: false, uuid: None });
            }
            let obs = Obstacles::new(&m, self.rules, &|_| false, true);
            self.commit(m, obs, &BTreeMap::new());
            self.log.push(json!({"event": "fanout_rip", "pad": c.pad, "net": net, "how": c.how, "spec": c.spec, "via": c.via.as_ref().map(|v| [v.xy.0, v.xy.1, v.d, v.drill]), "ripped_nets": nets, "ripped_tracks": rt, "ripped_vias": rv}));
            *stats.entry(format!("v3_rip_{}", nets.len())).or_default() += 1;
            self.ripped.extend(nets.into_iter());
        }
        Ok(())
    }

    /// Fan-out v2: rounds of (candidates per unconnected group, min-cost assignment of groups to via slots, exact
    /// re-check and commit) until a round connects nothing. A slot is a cluster of candidate vias that cannot coexist
    /// (closer than their clearance), so two groups never get the same spot in one round; a group that finds its
    /// spot taken sees the new copper in the next round and may join a same-net via placed there.
    fn assign_rounds(&mut self, stats: &mut BTreeMap<String, usize>) -> anyhow::Result<()> {
        let fr = match &self.o.fanout_refs {
            Some(p) => Some(Regex::new(p)?),
            None => None,
        };
        let vip_re = match &self.o.vip_refs {
            Some(p) => Some(Regex::new(p)?),
            None => None,
        };
        for round in 0..12 {
            let pns = plane_nets(&self.m, &self.obs);
            let mut groups: Vec<(String, Vec<FanCand>, Vec<Piece>)> = vec![];
            for pn in &pns {
                let pieces_owned: Vec<Piece> = pn.main_pieces().into_iter().cloned().collect();
                let pieces: Vec<&Piece> = pieces_owned.iter().collect();
                let anc = anchors(&self.m, &self.obs, pn);
                let mut seen: BTreeSet<usize> = BTreeSet::new();
                for ci in 0..pn.cpads.len() {
                    let g = pn.group[ci];
                    if g == pn.main || !seen.insert(g) {
                        continue;
                    }
                    let prs = self.group_pads(pn, g, &fr);
                    let cands = self.group_cands(&self.obs, pn, &pieces, &anc, &prs, &vip_re);
                    if !cands.is_empty() {
                        groups.push((pn.net.clone(), cands, pieces_owned.clone()));
                    }
                }
            }
            if groups.is_empty() {
                break;
            }
            // slots: clusters of candidate vias that exclude each other; a join (no via) has a slot of its own
            let mut sites: Vec<(usize, usize)> = vec![];
            for (gi, (_, cs, _)) in groups.iter().enumerate() {
                for ci in 0..cs.len() {
                    sites.push((gi, ci));
                }
            }
            let mut d = Dsu::new(sites.len());
            let hc = self.rules.hole_clearance;
            for a in 0..sites.len() {
                let (ga, ca) = sites[a];
                let Some(va) = groups[ga].1[ca].via.as_ref() else { continue };
                for b in a + 1..sites.len() {
                    let (gb, cb) = sites[b];
                    let Some(vb) = groups[gb].1[cb].via.as_ref() else { continue };
                    let dd = dist(va.xy, vb.xy);
                    if dd > 2.0 {
                        continue;
                    }
                    let thr = if groups[ga].0 == groups[gb].0 {
                        (va.drill + vb.drill) / 2.0 + self.rules.hole_to_hole
                    } else {
                        ((va.d + vb.d) / 2.0 + self.rules.clr(&groups[ga].0, &groups[gb].0)).max(va.d / 2.0 + vb.drill / 2.0 + hc).max(vb.d / 2.0 + va.drill / 2.0 + hc)
                    };
                    if dd < thr {
                        d.union(a, b);
                    }
                }
            }
            let mut slot_of: HashMap<usize, usize> = HashMap::new();
            let mut edges: Vec<(usize, usize, i64)> = vec![];
            let mut site_slot: Vec<usize> = vec![0; sites.len()];
            for a in 0..sites.len() {
                let root = d.find(a);
                let n = slot_of.len();
                let sl = *slot_of.entry(root).or_insert(n);
                site_slot[a] = sl;
                edges.push((sites[a].0, sl, (groups[sites[a].0].1[sites[a].1].cost * 1e4).round() as i64));
            }
            let asg = assign_min_cost(groups.len(), slot_of.len(), &edges);
            // the cheapest candidate of each assigned group in its slot, cheapest group first
            let mut todo: Vec<(f64, usize, usize)> = vec![];
            for (gi, sl) in asg.iter().enumerate() {
                let Some(sl) = sl else { continue };
                let best = (0..sites.len()).filter(|&a| sites[a].0 == gi && site_slot[a] == *sl).min_by(|&a, &b| groups[gi].1[sites[a].1].cost.partial_cmp(&groups[gi].1[sites[b].1].cost).unwrap());
                if let Some(a) = best {
                    todo.push((groups[gi].1[sites[a].1].cost, gi, sites[a].1));
                }
            }
            todo.sort_by(|a, b| a.0.partial_cmp(&b.0).unwrap().then(a.1.cmp(&b.1)));
            let mut done = 0;
            for (_, gi, ci) in todo {
                let (net, cands, pieces_owned) = &groups[gi];
                let c = &cands[ci];
                let pieces: Vec<&Piece> = pieces_owned.iter().collect();
                let pr = PadRef { fi: c.pr_fi, pi: c.pr_pi };
                // exact re-check on the board with this round's earlier commits
                let mut ok = c.segs.iter().all(|s| self.obs.check_track(s.a, s.b, s.w, net, &s.layer, self.rules).0);
                if ok {
                    if let (Some(v), Some((own, _))) = (c.via.as_ref(), own_item(&self.m, &self.obs, &pr)) {
                        ok = via_site_ok(&self.m, &self.obs, self.rules, &pr, &own, v.xy, FanSpec { d: v.d, dr: v.drill, w: 0.0 }, &pieces, &self.o, &self.zone_nets, c.how == "vip");
                    }
                }
                if !ok {
                    *stats.entry("v2_recheck_failed".into()).or_default() += 1;
                    continue;
                }
                let mut m = self.m.clone();
                let top = m.layers[0].name.clone();
                let bot = m.layers.last().unwrap().name.clone();
                for sg in &c.segs {
                    m.tracks.push(Track { net: net.clone(), layer: sg.layer.clone(), a: sg.a, b: sg.b, w: sg.w, locked: false, uuid: None, mid: None });
                }
                if let Some(v) = &c.via {
                    m.vias.push(Via { net: net.clone(), x: v.xy.0, y: v.xy.1, d: v.d, drill: v.drill, kind: "through".into(), top, bot, locked: false, uuid: None });
                }
                let obs = Obstacles::new(&m, self.rules, &|_| false, true);
                self.commit(m, obs, &BTreeMap::new());
                let l: f64 = c.segs.iter().map(|s| dist(s.a, s.b)).sum();
                self.log.push(json!({"event": "fanout_v2", "round": round, "pad": c.pad, "net": net, "how": c.how, "spec": c.spec, "via": c.via.as_ref().map(|v| [v.xy.0, v.xy.1, v.d, v.drill]), "len_mm": (l * 1e4).round() / 1e4, "segs": c.segs.len()}));
                *stats.entry(format!("v2_{}_{}", c.how, c.spec)).or_default() += 1;
                done += 1;
            }
            self.log.push(json!({"event": "assign_round", "round": round, "groups_with_candidates": groups.len(), "slots": slot_of.len(), "assigned": asg.iter().filter(|x| x.is_some()).count(), "committed": done}));
            if done == 0 {
                break;
            }
        }
        Ok(())
    }

    /// Fan-out (and shove) pass over every unconnected plane group. Returns per-net (before, after) unrouted.
    pub fn run(&mut self) -> anyhow::Result<Value> {
        let fr = match &self.o.fanout_refs {
            Some(p) => Some(Regex::new(p)?),
            None => None,
        };
        let pn0 = plane_nets(&self.m, &self.obs);
        let before: BTreeMap<String, usize> = pn0.iter().map(|p| (p.net.clone(), p.unrouted())).collect();
        let mut stats: BTreeMap<String, usize> = BTreeMap::new();
        let mut moved_for: Vec<Value> = vec![];
        if self.o.assign && self.o.fanout {
            self.assign_rounds(&mut stats)?;
            if self.o.rip_fanout > 0 {
                self.rip_rounds(&mut stats)?;
                // a ripped net may have opened ordinary sites for other groups
                self.assign_rounds(&mut stats)?;
            }
        }
        for pass in 0..2 {
            // a scoped v2 run leaves the other pads alone: the first-fit passes know no scope
            if self.o.assign && self.o.scope != "all" {
                continue;
            }
            if pass == 0 && !self.o.fanout {
                continue;
            }
            if pass == 1 && !self.o.shove {
                continue;
            }
            let pns = plane_nets(&self.m, &self.obs);
            for pn in &pns {
                let pieces_owned: Vec<Piece> = pn.main_pieces().into_iter().cloned().collect();
                let mut done_groups: HashSet<usize> = HashSet::new();
                let mut anc: Option<Vec<(usize, P)>> = None;
                for (ci, keys) in pn.comps.iter().enumerate() {
                    let g = pn.group[ci];
                    if g == pn.main || done_groups.contains(&g) {
                        continue;
                    }
                    let pieces: Vec<&Piece> = pieces_owned.iter().collect();
                    let prs = self.group_pads(pn, g, &fr);
                    let _ = keys;
                    let mut ok = false;
                    if self.o.join_reach > 0.0 && anc.is_none() {
                        anc = Some(anchors(&self.m, &self.obs, pn));
                    }
                    {
                        for (_, k, pr) in &prs {
                            if let Some((seg, via)) = find_fanout(&self.m, &self.obs, self.rules, pr, &pieces, &self.o, &self.zone_nets, FanSpec::class(self.rules, &pn.net)) {
                                let mut m = self.m.clone();
                                Self::add_fanout(&mut m, &pn.net, &seg, &via);
                                let obs = Obstacles::new(&m, self.rules, &|_| false, true);
                                self.commit(m, obs, &BTreeMap::new());
                                self.log.push(json!({"event": "fanout", "pad": k, "net": pn.net, "via": [via.xy.0, via.xy.1], "stub_mm": (dist(seg.a, seg.b) * 1e4).round() / 1e4}));
                                *stats.entry("fanout".into()).or_default() += 1;
                                if let Some(a) = anc.as_mut() {
                                    let li = self.obs.layer_index(&seg.layer).unwrap_or(0);
                                    a.push((li, seg.a));
                                    for l in 0..self.obs.layers.len() {
                                        a.push((l, via.xy));
                                    }
                                }
                                ok = true;
                                break;
                            }
                        }
                        if !ok && self.o.join_reach > 0.0 {
                            for (_, k, pr) in &prs {
                                if let Some(seg) = find_join(&self.m, &self.obs, self.rules, pr, anc.as_deref().unwrap_or(&[]), self.o.join_reach) {
                                    let mut m = self.m.clone();
                                    m.tracks.push(Track { net: pn.net.clone(), layer: seg.layer.clone(), a: seg.a, b: seg.b, w: seg.w, locked: false, uuid: None, mid: None });
                                    let obs = Obstacles::new(&m, self.rules, &|_| false, true);
                                    self.commit(m, obs, &BTreeMap::new());
                                    self.log.push(json!({"event": "join", "pad": k, "net": pn.net, "to": [seg.b.0, seg.b.1], "len_mm": (dist(seg.a, seg.b) * 1e4).round() / 1e4}));
                                    *stats.entry("join".into()).or_default() += 1;
                                    if let Some(a) = anc.as_mut() {
                                        a.push((self.obs.layer_index(&seg.layer).unwrap_or(0), seg.a));
                                    }
                                    ok = true;
                                    break;
                                }
                            }
                        }
                    }
                    let mut why: BTreeMap<String, usize> = BTreeMap::new();
                    if !ok && pass == 1 {
                        'pads: for (_, k, pr) in &prs {
                            if !self.movable[pr.fi] {
                                *why.entry("fixed".into()).or_default() += 1;
                                continue;
                            }
                            for (d, _) in self.steps() {
                                let Some(disp) = self.settle(pr.fi, d) else {
                                    *why.entry("settle".into()).or_default() += 1;
                                    continue;
                                };
                                let Some((m, t)) = self.candidate(&disp) else {
                                    *why.entry("arc".into()).or_default() += 1;
                                    continue;
                                };
                                let obs = Obstacles::new(&m, self.rules, &|_| false, true);
                                if let Err(e) = self.legal(&m, &obs, &t, &disp) {
                                    *why.entry(e.split(' ').next().unwrap_or("?").to_string()).or_default() += 1;
                                    continue;
                                }
                                if let Some((seg, via)) = find_fanout(&m, &obs, self.rules, pr, &pieces, &self.o, &self.zone_nets, FanSpec::class(self.rules, &pn.net)) {
                                    let mut m2 = m;
                                    Self::add_fanout(&mut m2, &pn.net, &seg, &via);
                                    let obs2 = Obstacles::new(&m2, self.rules, &|_| false, true);
                                    let refs: Vec<Value> = disp.iter().map(|(fi, d)| json!({"ref": self.m.footprints[*fi].reference, "d": [d.0, d.1]})).collect();
                                    self.commit(m2, obs2, &disp);
                                    self.log.push(json!({"event": "shove_fanout", "pad": k, "net": pn.net, "moved": refs, "via": [via.xy.0, via.xy.1]}));
                                    moved_for.push(json!({"pad": k, "moved": disp.len()}));
                                    *stats.entry("shove_fanout".into()).or_default() += 1;
                                    ok = true;
                                    break 'pads;
                                }
                                *why.entry("no_via".into()).or_default() += 1;
                            }
                        }
                    }
                    done_groups.insert(g);
                    if !ok && (pass == 1 || !self.o.shove) {
                        *stats.entry("no_fanout".into()).or_default() += 1;
                        self.log.push(json!({"event": "no_fanout", "net": pn.net, "pads": prs.iter().map(|x| x.1.clone()).collect::<Vec<_>>(), "shove_rejects": why}));
                    }
                }
            }
        }
        let pn1 = plane_nets(&self.m, &self.obs);
        let after: BTreeMap<String, usize> = pn1.iter().map(|p| (p.net.clone(), p.unrouted())).collect();
        Ok(json!({"zone_unrouted_before": before, "zone_unrouted_after": after, "stats": stats,
                  "moved_footprints": self.disp.iter().map(|(fi, d)| json!({"ref": self.m0.footprints[*fi].reference, "dx": d.0, "dy": d.1, "mm": ((d.0*d.0+d.1*d.1).sqrt()*1e4).round()/1e4})).collect::<Vec<_>>()}))
    }

    /// Static connectability of signal net `n` on model `m`: a one-net router on a window around its pads (the
    /// masks a full run starts from, at pitch `pitch`) connects all its components (window search, then full window).
    /// None when the net is already connected (no missing component).
    fn net_ok(m: &Model, obs: &Obstacles, rules: &Rules, n: &str, layers: &[String], ro: &RouteOpts) -> Option<bool> {
        let mut b = [f64::INFINITY, f64::INFINITY, f64::NEG_INFINITY, f64::NEG_INFINITY];
        for f in &m.footprints {
            for p in f.pads.iter().filter(|p| p.net == n) {
                b = [b[0].min(p.x), b[1].min(p.y), b[2].max(p.x), b[3].max(p.y)];
            }
        }
        if !b[0].is_finite() {
            return None;
        }
        let mg = 3.0;
        let ob = m.outline_bbox;
        let bbox = [(b[0] - mg).max(ob[0]), (b[1] - mg).max(ob[1]), (b[2] + mg).min(ob[2]), (b[3] + mg).min(ob[3])];
        let nets = vec![n.to_string()];
        let mut r = Router::new(m, rules, obs, &nets, layers, ro, bbox);
        if r.ncomp0.get(n).copied().unwrap_or(0) == 0 {
            return None;
        }
        if r.unreachable.iter().any(|x| x == n) {
            return Some(false);
        }
        Some(r.probe(n, Mode::AsRouted, true))
    }

    /// FreeMovable probe: connect `n` on a window grid built without the pads of movable footprints, realise the
    /// path and return the movable footprints whose pads it violates (exact check), the ones a shove could clear.
    fn movable_blockers(&self, n: &str, layers: &[String], ro: &RouteOpts) -> Vec<usize> {
        let mut b = [f64::INFINITY, f64::INFINITY, f64::NEG_INFINITY, f64::NEG_INFINITY];
        for f in &self.m.footprints {
            for p in f.pads.iter().filter(|p| p.net == n) {
                b = [b[0].min(p.x), b[1].min(p.y), b[2].max(p.x), b[3].max(p.y)];
            }
        }
        if !b[0].is_finite() {
            return vec![];
        }
        let ob = self.m.outline_bbox;
        let bbox = [(b[0] - 3.0).max(ob[0]), (b[1] - 3.0).max(ob[1]), (b[2] + 3.0).min(ob[2]), (b[3] + 3.0).min(ob[3])];
        let nets = vec![n.to_string()];
        let mut r = Router::new(&self.m, self.rules, &self.obs, &nets, layers, ro, bbox);
        if r.ncomp0.get(n).copied().unwrap_or(0) == 0 || r.unreachable.iter().any(|x| x == n) {
            return vec![];
        }
        let mov: HashSet<&str> = self.m.footprints.iter().enumerate().filter(|(i, _)| self.movable[*i]).map(|(_, f)| f.reference.as_str()).collect();
        let mut op = self.obs.clone();
        op.items.retain(|it| !(matches!(it.kind, Kind::Pad | Kind::Hole) && mov.contains(it.refd.as_str()) && it.net != n));
        op.build();
        let mut g = crate::route::grid::Grid::new(bbox, self.rules, &op, &nets, layers, ro.pitch);
        if !self.rules.via_type_ok("through") {
            for vm in g.vmask.iter_mut() {
                vm.iter_mut().for_each(|v| *v = crate::route::grid::BLOCK);
            }
        }
        let k = r.g.cls_of[n];
        std::mem::swap(&mut r.g.mask[k], &mut g.mask[k]);
        std::mem::swap(&mut r.g.vmask[k], &mut g.vmask[k]);
        let paths = r.connect_paths(n, true);
        let Some(paths) = paths else { return vec![] };
        r.paths.insert(n.to_string(), paths);
        let route = r.realise(n);
        let mut out: BTreeSet<usize> = BTreeSet::new();
        let mut note = |it: &Item| {
            if it.kind == Kind::Pad && mov.contains(it.refd.as_str()) {
                if let Some(i) = self.m.footprints.iter().position(|f| f.reference == it.refd) {
                    out.insert(i);
                }
            }
        };
        for sg in &route.segs {
            let Some(l) = self.obs.layer_index(&sg.layer) else { continue };
            for it in self.obs.copper_conflicts(&Shape::seg(sg.a, sg.b), sg.w / 2.0, n, l, self.rules, None, false) {
                note(it);
            }
        }
        for v in &route.vias {
            for l in 0..self.obs.layers.len() {
                for it in self.obs.copper_conflicts(&Shape::Point(v.xy), v.d / 2.0, n, l, self.rules, None, false) {
                    note(it);
                }
            }
        }
        out.into_iter().collect()
    }

    /// Signal-net shove: for every selected net that does not connect on the static masks, try small moves of the
    /// movable footprints that hold one of its pads or block its FreeMovable path (movable_blockers), smallest first.
    /// A move is kept when it is legal (as for the fan-out shove) and the number of statically connectable nets among
    /// the not-yet-connected nets near the moved footprints goes up (none lost).
    pub fn signal_shove(&mut self, sel: &[String], layers: &[String], ro: &RouteOpts, budget_s: f64) -> Value {
        let t0 = std::time::Instant::now();
        let mut status: BTreeMap<String, bool> = BTreeMap::new();
        for n in sel {
            if let Some(ok) = Self::net_ok(&self.m, &self.obs, self.rules, n, layers, ro) {
                status.insert(n.clone(), ok);
            }
        }
        let failed0: Vec<String> = status.iter().filter(|x| !*x.1).map(|x| x.0.clone()).collect();
        let mut gained: Vec<Value> = vec![];
        let mut tried = 0usize;
        let pad_box = |m: &Model, n: &str| {
            let mut b = [f64::INFINITY, f64::INFINITY, f64::NEG_INFINITY, f64::NEG_INFINITY];
            for f in &m.footprints {
                for p in f.pads.iter().filter(|p| p.net == n) {
                    b = [b[0].min(p.x), b[1].min(p.y), b[2].max(p.x), b[3].max(p.y)];
                }
            }
            b
        };
        for n in &failed0 {
            if t0.elapsed().as_secs_f64() > budget_s {
                break;
            }
            if status.get(n) == Some(&true) {
                continue;
            }
            // candidates: movable footprints with a pad on n, then movable E5 pad blockers of n
            let mut cands: Vec<usize> = (0..self.m.footprints.len()).filter(|&i| self.movable[i] && self.m.footprints[i].pads.iter().any(|p| p.net == *n)).collect();
            for fi in self.movable_blockers(n, layers, ro) {
                if !cands.contains(&fi) {
                    cands.push(fi);
                }
            }
            'fps: for fi in cands {
                for (d, _) in self.steps() {
                    if t0.elapsed().as_secs_f64() > budget_s {
                        break 'fps;
                    }
                    let Some(disp) = self.settle(fi, d) else { continue };
                    let Some((m, t)) = self.candidate(&disp) else { continue };
                    let obs = Obstacles::new(&m, self.rules, &|_| false, true);
                    if self.legal(&m, &obs, &t, &disp).is_err() {
                        continue;
                    }
                    tried += 1;
                    // nets near the moved footprints that are not connected yet
                    let mut zb = [f64::INFINITY, f64::INFINITY, f64::NEG_INFINITY, f64::NEG_INFINITY];
                    for &j in disp.keys() {
                        let bb = m.footprints[j].bbox;
                        zb = [zb[0].min(bb[0]), zb[1].min(bb[1]), zb[2].max(bb[2]), zb[3].max(bb[3])];
                    }
                    let near: Vec<String> = status
                        .keys()
                        .filter(|k| {
                            let b = pad_box(&m, k);
                            !(b[2] + 3.0 < zb[0] || zb[2] + 3.0 < b[0] || b[3] + 3.0 < zb[1] || zb[3] + 3.0 < b[1])
                        })
                        .cloned()
                        .collect();
                    if !near.contains(n) {
                        continue;
                    }
                    let mut new_status: BTreeMap<String, bool> = BTreeMap::new();
                    let mut lost = false;
                    for k in &near {
                        let ok = Self::net_ok(&m, &obs, self.rules, k, layers, ro).unwrap_or(true);
                        if status[k] && !ok {
                            lost = true;
                            break;
                        }
                        new_status.insert(k.clone(), ok);
                    }
                    if lost || !new_status[n] {
                        continue;
                    }
                    let up: Vec<String> = new_status.iter().filter(|(k, v)| **v && !status[*k]).map(|x| x.0.clone()).collect();
                    let refs: Vec<Value> = disp.iter().map(|(j, d)| json!({"ref": self.m.footprints[*j].reference, "d": [d.0, d.1]})).collect();
                    self.log.push(json!({"event": "signal_shove", "net": n, "moved": refs, "connectable": up}));
                    gained.push(json!({"net": n, "connectable": up.len()}));
                    for (k, v) in new_status {
                        status.insert(k, v);
                    }
                    self.commit(m, obs, &disp);
                    break 'fps;
                }
            }
        }
        let failed1 = status.values().filter(|v| !**v).count();
        json!({"static_failed_before": failed0.len(), "static_failed_after": failed1, "moves_accepted": gained.len(), "candidates_checked": tried,
               "time_s": (t0.elapsed().as_secs_f64() * 100.0).round() / 100.0, "accepted": gained})
    }

    /// shove displacements, smallest first: 8 directions x step..max_move
    fn steps(&self) -> Vec<(P, f64)> {
        let mut v = vec![];
        let n = (self.o.max_move / self.o.step).floor() as usize;
        for k in 1..=n {
            let r = k as f64 * self.o.step;
            for a in 0..8 {
                let t = a as f64 * std::f64::consts::FRAC_PI_4;
                v.push(((snap(r * t.cos()), snap(r * t.sin())), r));
            }
        }
        v
    }

    /// Edits that turn m0 into the current model.
    pub fn edits(&self) -> Edits {
        let mut ed = Edits { engine: "kopt-rs place".into(), rip_mode: "none".into(), ..Default::default() };
        for (fi, f) in self.m.footprints.iter().enumerate() {
            let f0 = &self.m0.footprints[fi];
            if (f.x, f.y) != (f0.x, f0.y) {
                ed.moves.push(Move { reference: f.reference.clone(), x: f.x, y: f.y, rot: f.rot, side: f.side.clone() });
            }
        }
        let t0: HashMap<&str, &Track> = self.m0.tracks.iter().filter_map(|t| t.uuid.as_deref().map(|u| (u, t))).collect();
        let v0: HashMap<&str, &Via> = self.m0.vias.iter().filter_map(|v| v.uuid.as_deref().map(|u| (u, v))).collect();
        let mut routes = Routes::new();
        for t in &self.m.tracks {
            match t.uuid.as_deref().and_then(|u| t0.get(u).map(|x| (u, x))) {
                Some((u, o)) => {
                    if t.a == o.a && t.b == o.b {
                        continue;
                    }
                    let (da, db) = ((snap(t.a.0 - o.a.0), snap(t.a.1 - o.a.1)), (snap(t.b.0 - o.b.0), snap(t.b.1 - o.b.1)));
                    if da == db {
                        ed.copper_moves.push(CopperMove { uuid: u.into(), dx: da.0, dy: da.1 });
                    } else {
                        ed.rip_uuids.push(u.into());
                        routes.entry(t.net.clone()).or_insert_with(NetRoute::default).segs.push(Seg { layer: t.layer.clone(), a: t.a, b: t.b, w: t.w });
                    }
                }
                None => routes.entry(t.net.clone()).or_insert_with(NetRoute::default).segs.push(Seg { layer: t.layer.clone(), a: t.a, b: t.b, w: t.w }),
            }
        }
        for v in &self.m.vias {
            match v.uuid.as_deref().and_then(|u| v0.get(u).map(|x| (u, x))) {
                Some((u, o)) => {
                    if (v.x, v.y) != (o.x, o.y) {
                        ed.copper_moves.push(CopperMove { uuid: u.into(), dx: snap(v.x - o.x), dy: snap(v.y - o.y) });
                    }
                }
                None => routes.entry(v.net.clone()).or_insert_with(NetRoute::default).vias.push(NewVia { xy: (v.x, v.y), d: v.d, drill: v.drill, layers: None }),
            }
        }
        // copper of m0 that is gone (fan-out with rip): removed by uuid
        let have_t: HashSet<&str> = self.m.tracks.iter().filter_map(|t| t.uuid.as_deref()).collect();
        let have_v: HashSet<&str> = self.m.vias.iter().filter_map(|v| v.uuid.as_deref()).collect();
        for t in &self.m0.tracks {
            if let Some(u) = t.uuid.as_deref() {
                if !have_t.contains(u) {
                    ed.rip_uuids.push(u.into());
                }
            }
        }
        for v in &self.m0.vias {
            if let Some(u) = v.uuid.as_deref() {
                if !have_v.contains(u) {
                    ed.rip_uuids.push(u.into());
                }
            }
        }
        ed.routes = routes;
        ed
    }
}

/// Signal-net shove settings (`place --signal`): the router's layers and options for the static probes.
#[derive(Clone, Debug)]
pub struct SignalOpts {
    pub layers: Vec<String>,
    pub route: RouteOpts,
    pub budget_s: f64,
}

/// `kopt-rs place`: run and write edits + report.
pub fn run(m: &Model, rules: &Rules, o: PlaceOpts) -> anyhow::Result<(Edits, Value, Model)> {
    run_with(m, rules, o, None)
}

pub fn run_with(m: &Model, rules: &Rules, o: PlaceOpts, sig: Option<&SignalOpts>) -> anyhow::Result<(Edits, Value, Model)> {
    let t0 = std::time::Instant::now();
    let mut p = Placer::new(m, rules, o)?;
    let mut rep = json!({});
    if let Some(so) = sig {
        // signal shove first: its moves are judged on the board as it is; the fan-out then works around them
        let mut ro = so.route.clone();
        if ro.pitch.is_none() {
            let sel = crate::route::general::select_nets(m, &so.route);
            let full = Router::new(m, rules, &p.obs, &sel, &so.layers, &so.route, m.outline_bbox);
            ro.pitch = Some(full.g.p);
        }
        let sel = crate::route::general::select_nets(m, &so.route);
        rep["signal"] = p.signal_shove(&sel, &so.layers, &ro, so.budget_s);
    }
    let r2 = p.run()?;
    for (k, v) in r2.as_object().unwrap() {
        rep[k] = v.clone();
    }
    let ed = p.edits();
    rep["log"] = json!(p.log);
    rep["ripped_nets"] = json!(p.ripped);
    rep["edits"] = json!({"moves": ed.moves.len(), "copper_moves": ed.copper_moves.len(), "rip_uuids": ed.rip_uuids.len(),
                          "new_vias": ed.routes.values().map(|r| r.vias.len()).sum::<usize>(), "segs": ed.routes.values().map(|r| r.segs.len()).sum::<usize>()});
    rep["time_s"] = json!((t0.elapsed().as_secs_f64() * 100.0).round() / 100.0);
    Ok((ed, rep, p.m))
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::config::Config;

    fn pad(num: &str, net: &str, x: f64, y: f64) -> Value {
        json!({"num": num, "net": net, "x": x, "y": y, "w": 0.6, "h": 0.6, "layers": ["F.Cu"], "type": "smd",
               "poly": [[x-0.3,y-0.3],[x+0.3,y-0.3],[x+0.3,y+0.3],[x-0.3,y+0.3]]})
    }
    fn fp(r: &str, x: f64, y: f64, pads: Vec<Value>) -> Value {
        json!({"ref": r, "x": x, "y": y, "side": "F", "pads": pads,
               "courtyard": [{"outer": [[x-1.0,y-0.5],[x+1.0,y-0.5],[x+1.0,y+0.5],[x-1.0,y+0.5]]}], "bbox": [x-1.0,y-0.5,x+1.0,y+0.5]})
    }
    /// 20x20 board, 2 layers, GND plane on B.Cu filled everywhere except `hole` (a rectangle with no fill)
    fn board(fps: Vec<Value>, tracks: Vec<Value>, hole: Option<[f64; 4]>) -> Model {
        let holes: Vec<Value> = hole.into_iter().map(|h| json!([[h[0],h[1]],[h[2],h[1]],[h[2],h[3]],[h[0],h[3]]])).collect();
        serde_json::from_value(json!({
            "layers": [{"id":0,"name":"F.Cu"},{"id":2,"name":"B.Cu"}],
            "rules": {"copper_edge":0.3,"hole_clearance":0.2,"hole_to_hole":0.2,"min_clearance":0.0,"min_track":0.1,"min_via_d":0.4,"min_drill":0.2},
            "netclasses": {"Default":{"clearance":0.15,"track":0.2,"via_d":0.4,"via_drill":0.2}},
            "nets": {"GND":{"class":"Default"},"SIG":{"class":"Default"},"WALL":{"class":"Default"}},
            "outline": [{"outer": [[0,0],[20,0],[20,20],[0,20]], "holes": []}],
            "outline_bbox": [0,0,20,20],
            "footprints": fps,
            "tracks": tracks,
            "zones": [{"net":"GND","layers":["B.Cu"],"name":"G","outline":[{"outer":[[0,0],[20,0],[20,20],[0,20]]}],
                       "fills": {"B.Cu": [{"outer": [[0.5,0.5],[19.5,0.5],[19.5,19.5],[0.5,19.5]], "holes": holes}]}}]
        })).unwrap()
    }
    fn rules(m: &Model) -> Rules {
        Rules::new(m, &Config::default())
    }

    #[test]
    fn plane_groups_count_unconnected_pads() {
        // a THT-free board: two GND SMD pads, no vias -> neither touches the plane; two groups -> 1 unrouted
        let m = board(vec![fp("C1", 5.0, 5.0, vec![pad("1", "GND", 4.5, 5.0), pad("2", "SIG", 5.5, 5.0)]), fp("C2", 10.0, 5.0, vec![pad("1", "GND", 9.5, 5.0), pad("2", "SIG", 10.5, 5.0)])], vec![], None);
        let r = rules(&m);
        let obs = Obstacles::new(&m, &r, &|_| false, true);
        let pn = plane_nets(&m, &obs);
        assert_eq!(pn.len(), 1);
        assert_eq!(pn[0].unrouted(), 1, "{:?}", pn[0]);
    }

    #[test]
    fn fanout_connects_every_group_legally() {
        let m = board(vec![fp("C1", 5.0, 5.0, vec![pad("1", "GND", 4.5, 5.0), pad("2", "SIG", 5.5, 5.0)]), fp("C2", 10.0, 5.0, vec![pad("1", "GND", 9.5, 5.0), pad("2", "SIG", 10.5, 5.0)])], vec![], None);
        let r = rules(&m);
        let (ed, rep, m2) = run(&m, &r, PlaceOpts::default()).unwrap();
        assert_eq!(rep["zone_unrouted_after"]["GND"], json!(0), "{rep}");
        assert_eq!(ed.routes["GND"].vias.len(), 2);
        assert!(ed.moves.is_empty());
        // the new copper is exact-legal against the board
        let obs = Obstacles::new(&m, &r, &|_| false, true);
        assert!(crate::obstacles::check_new_copper(&obs, &ed.routes, &r).is_empty());
        // and the router's own connectivity agrees (plane on B.Cu)
        let obs2 = Obstacles::new(&m2, &r, &|_| false, true);
        let pn = plane_nets(&m2, &obs2);
        assert_eq!(pn[0].unrouted(), 0);
    }

    #[test]
    fn fanout_needs_fill_under_the_via() {
        // no fill anywhere near C1 (big hole in the plane): no via, the group stays unconnected
        let m = board(vec![fp("C1", 5.0, 5.0, vec![pad("1", "GND", 4.5, 5.0), pad("2", "SIG", 5.5, 5.0)]), fp("C2", 15.0, 15.0, vec![pad("1", "GND", 14.5, 15.0), pad("2", "SIG", 15.5, 15.0)])], vec![], Some([1.0, 1.0, 9.0, 9.0]));
        let r = rules(&m);
        let mut o = PlaceOpts::default();
        o.shove = false;
        let (ed, rep, _) = run(&m, &r, o).unwrap();
        // C2 joins the plane, C1 has no fill within reach and stays apart: still 2 groups
        assert_eq!(rep["zone_unrouted_after"]["GND"], json!(1), "{rep}");
        let n_vias: usize = ed.routes.get("GND").map(|r| r.vias.len()).unwrap_or(0);
        assert_eq!(n_vias, 1);
        assert!(ed.routes["GND"].vias.iter().all(|v| !(v.xy.0 < 9.0 && v.xy.1 < 9.0)));
    }

    #[test]
    fn shove_moves_a_walled_passive_and_drags_its_track() {
        // C1 (GND pad at 9.5, SIG pad at 10.5) sits in a box of WALL tracks on B.Cu (x = 8.6, y = 4.2 / 5.8).
        // The box is on both layers. A via (d 0.4) needs 0.45 from a wall centre line, 0.35 from its own pad and 0.35 from the SIG pad, and the
        // SIG track on F.Cu (y = 5) runs right: no via fits. Moving C1 right by >= 0.2 opens a spot left of the GND
        // pad; the SIG track's end must follow the pad.
        let wall = |a: (f64, f64), b: (f64, f64), l: &str| json!({"net": "WALL", "layer": l, "a": [a.0, a.1], "b": [b.0, b.1], "w": 0.2, "uuid": format!("w{}{}{}", a.0, a.1, l)});
        let mut tracks = vec![json!({"net": "SIG", "layer": "F.Cu", "a": [10.5, 5.0], "b": [16.5, 5.0], "w": 0.2, "uuid": "sig1"})];
        for l in ["F.Cu", "B.Cu"] {
            tracks.push(wall((8.6, 4.2), (8.6, 5.8), l));
            tracks.push(wall((8.6, 4.2), (13.0, 4.2), l));
            tracks.push(wall((8.6, 5.8), (13.0, 5.8), l));
        }
        let fps = vec![fp("C1", 10.0, 5.0, vec![pad("1", "GND", 9.5, 5.0), pad("2", "SIG", 10.5, 5.0)]), fp("R9", 17.0, 5.0, vec![pad("1", "SIG", 16.5, 5.0), pad("2", "X", 17.5, 5.0)]),
                       fp("C5", 3.0, 15.0, vec![pad("1", "GND", 2.5, 15.0), pad("2", "Y", 3.5, 15.0)])];
        let m = board(fps, tracks, None);
        let r = rules(&m);
        let mut o = PlaceOpts::default();
        o.fanout_reach = 0.6;
        let mut o2 = o.clone();
        o2.shove = false;
        let (ed0, rep0, _) = run(&m, &r, o2).unwrap();
        // without shove only C5 gets a via; C1 stays apart
        assert_eq!(ed0.routes["GND"].vias.len(), 1, "{rep0}");
        assert_eq!(rep0["zone_unrouted_after"]["GND"], json!(1));
        let mut p = Placer::new(&m, &r, o).unwrap();
        let rep = p.run().unwrap();
        let ed = p.edits();
        assert_eq!(rep["zone_unrouted_after"]["GND"], json!(0), "{rep}");
        assert_eq!(rep["stats"]["shove_fanout"], json!(1));
        assert_eq!(ed.moves.len(), 1);
        assert_eq!(ed.moves[0].reference, "C1");
        let c1 = &p.m.footprints[0];
        let dx = c1.x - 10.0;
        assert!(dx > 0.15 && dx <= 0.4 + 1e-9 && c1.y == 5.0, "dx {dx}");
        // dragged: the SIG track's start follows the pad, the far end stays on R9
        let t = p.m.tracks.iter().find(|t| t.uuid.as_deref() == Some("sig1")).unwrap();
        assert_eq!(t.a, (c1.pads[1].x, c1.pads[1].y));
        assert_eq!(t.b, (16.5, 5.0));
        assert!(ed.rip_uuids.contains(&"sig1".to_string()));
        // the result is exact-legal: new and redrawn copper against the moved board without the ripped track
        let keep: HashSet<String> = ed.rip_uuids.iter().cloned().collect();
        let mut mm = p.m0.clone();
        mm.tracks.retain(|t| t.uuid.as_ref().map(|u| !keep.contains(u)).unwrap_or(true));
        translate_fp(&mut mm, 0, (dx, 0.0));
        let obs = Obstacles::new(&mm, &r, &|_| false, true);
        let bad = crate::obstacles::check_new_copper(&obs, &ed.routes, &r);
        assert!(bad.is_empty(), "{bad:?}");
    }

    #[test]
    fn settle_pushes_movable_neighbour_and_stops_at_fixed() {
        // C1 and C2 side by side (courtyards 2 mm wide, 0.2 mm apart); pushing C1 right by 0.5 pushes C2 by ~0.3
        let fps = vec![fp("C1", 5.0, 5.0, vec![pad("1", "SIG", 4.5, 5.0)]), fp("C2", 7.2, 5.0, vec![pad("1", "SIG", 6.7, 5.0)]), fp("U1", 12.0, 5.0, vec![pad("1", "X", 12.0, 5.0)])];
        let m = board(fps, vec![], None);
        let r = rules(&m);
        let p = Placer::new(&m, &r, PlaceOpts::default()).unwrap();
        assert!(p.is_movable(0) && p.is_movable(1) && !p.is_movable(2));
        let d = p.settle(0, (0.5, 0.0)).unwrap();
        let d2 = d[&1];
        assert!(d2.0 > 0.29 && d2.0 < 0.33 && d2.1 == 0.0, "{:?}", d);
        let (m2, _) = p.candidate(&d).unwrap();
        assert!(!courtyards_overlap(&courtyard(&m2, 0), &courtyard(&m2, 1)));
        // C2 pushed into the fixed U1: rejected
        let p2 = {
            let fps = vec![fp("C1", 5.0, 5.0, vec![pad("1", "SIG", 4.5, 5.0)]), fp("C2", 7.2, 5.0, vec![pad("1", "SIG", 6.7, 5.0)]), fp("U1", 9.4, 5.0, vec![pad("1", "X", 9.4, 5.0)])];
            let m = board(fps, vec![], None);
            let r2 = rules(&m);
            let p = Placer::new(&m, &r2, PlaceOpts::default()).unwrap();
            p.settle(0, (0.5, 0.0)).is_none()
        };
        assert!(p2);
    }

    #[test]
    fn join_reaches_plane_connected_neighbour_when_no_via_fits() {
        // no fill around C1 (hole x 0.5..6.2): no via within reach; C2's GND pad has a via in the fill -> one
        // straight F.Cu track from C1.1 to C2.1 joins C1 to the plane
        let c1 = json!({"ref": "C1", "x": 5.0, "y": 5.0, "side": "F", "pads": [pad("1", "GND", 5.0, 4.5), pad("2", "SIG", 5.0, 5.5)],
                        "courtyard": [{"outer": [[4.5,3.9],[5.5,3.9],[5.5,6.1],[4.5,6.1]]}], "bbox": [4.5,3.9,5.5,6.1]});
        let c2 = fp("C2", 7.5, 5.0, vec![pad("1", "GND", 7.0, 5.0), pad("2", "Y", 8.0, 5.0)]);
        let m = {
            let mut m = board(vec![c1, c2], vec![json!({"net": "GND", "layer": "F.Cu", "a": [7.0, 5.0], "b": [7.0, 6.0], "w": 0.2, "uuid": "t1"})], Some([0.6, 0.6, 6.2, 9.0]));
            m.vias.push(Via { net: "GND".into(), x: 7.0, y: 6.0, d: 0.4, drill: 0.2, kind: "through".into(), top: "F.Cu".into(), bot: "B.Cu".into(), locked: false, uuid: Some("v1".into()) });
            m
        };
        let r = rules(&m);
        let mut o = PlaceOpts::default();
        o.fanout_reach = 0.2;
        o.shove = false;
        let (ed0, rep0, _) = run(&m, &r, o.clone()).unwrap();
        assert_eq!(rep0["zone_unrouted_before"]["GND"], json!(1), "{rep0}");
        assert_eq!(rep0["zone_unrouted_after"]["GND"], json!(1), "no via fits: {rep0}");
        assert!(ed0.routes.get("GND").map(|x| x.vias.is_empty()).unwrap_or(true));
        o.join_reach = 3.0;
        let (ed, rep, _) = run(&m, &r, o).unwrap();
        assert_eq!(rep["zone_unrouted_after"]["GND"], json!(0), "{rep}");
        assert_eq!(rep["stats"]["join"], json!(1));
        let g = &ed.routes["GND"];
        assert!(g.vias.is_empty() && g.segs.len() == 1);
        assert_eq!((g.segs[0].a, g.segs[0].b), ((5.0, 4.5), (7.0, 5.0)));
        let obs = Obstacles::new(&m, &r, &|_| false, true);
        assert!(crate::obstacles::check_new_copper(&obs, &ed.routes, &r).is_empty());
    }

    #[test]
    fn signal_shove_opens_a_gap_blocked_by_a_passive() {
        // one routing layer (F.Cu). SIG runs R1.2 (5,5) -> R9.1 (15,5); a WALL across x = 10 leaves a gap
        // (y 3.62..6.38) that C3 two X pads (10, 4.5) / (10, 5.5) close: channels 0.48 / 0.4 / 0.48 mm edge to edge, a SIG
        // track needs 2 x 0.15 + 0.2 = 0.5. Moving C3 by 0.3 mm opens a 0.78 mm channel. R1/R9 moves cannot help.
        let wall = |a: (f64, f64), b: (f64, f64)| json!({"net": "WALL", "layer": "F.Cu", "a": [a.0, a.1], "b": [b.0, b.1], "w": 0.2, "uuid": format!("w{}", a.1)});
        let c3 = json!({"ref": "C3", "x": 10.0, "y": 5.0, "side": "F", "pads": [pad("1", "X1", 10.0, 4.5), pad("2", "X2", 10.0, 5.5)],
                        "courtyard": [{"outer": [[9.6,4.1],[10.4,4.1],[10.4,5.9],[9.6,5.9]]}], "bbox": [9.6,4.1,10.4,5.9]});
        let fps = vec![fp("R1", 4.5, 5.0, vec![pad("1", "A", 4.0, 5.0), pad("2", "SIG", 5.0, 5.0)]), fp("R9", 15.5, 5.0, vec![pad("1", "SIG", 15.0, 5.0), pad("2", "B", 16.0, 5.0)]), c3];
        let m = board(fps, vec![wall((10.0, 0.5), (10.0, 3.62)), wall((10.0, 6.38), (10.0, 19.5))], None);
        let r = rules(&m);
        let so = SignalOpts { layers: vec!["F.Cu".into()], route: RouteOpts { layers: Some("F.Cu".into()), ..Default::default() }, budget_s: 60.0 };
        let mut o = PlaceOpts::default();
        o.fanout = false;
        o.shove = false;
        let (ed, rep, m2) = run_with(&m, &r, o, Some(&so)).unwrap();
        assert_eq!(rep["signal"]["static_failed_before"], json!(1), "{rep}");
        assert_eq!(rep["signal"]["static_failed_after"], json!(0), "{rep}");
        assert_eq!(ed.moves.len(), 1, "{:?}", ed.moves);
        assert_eq!(ed.moves[0].reference, "C3");
        let c = &m2.footprints[2];
        // any small move that widens one channel (a straight or diagonal step of <= 0.3 mm)
        let mv = ((c.x - 10.0).powi(2) + (c.y - 5.0).powi(2)).sqrt();
        assert!((c.y - 5.0).abs() > 0.09 && mv < 0.31, "C3 at {} {}", c.x, c.y);
        let obs = Obstacles::new(&m2, &r, &|_| false, true);
        assert_eq!(Placer::net_ok(&m2, &obs, &r, "SIG", &so.layers, &RouteOpts { pitch: None, ..so.route.clone() }), Some(true));
    }

    #[test]
    fn min_cost_assignment_prefers_more_groups_then_lower_cost() {
        // group 0 can use slot 0 (5) or slot 1 (6); group 1 only slot 0: both are served, group 0 moves to slot 1
        assert_eq!(assign_min_cost(2, 2, &[(0, 0, 5), (0, 1, 6), (1, 0, 1)]), vec![Some(1), Some(0)]);
        // alone, group 0 takes its cheaper slot; a group without an edge stays unassigned
        assert_eq!(assign_min_cost(2, 2, &[(0, 0, 5), (0, 1, 6)]), vec![Some(0), None]);
        // two groups, one slot: one of them
        let a = assign_min_cost(2, 1, &[(0, 0, 3), (1, 0, 2)]);
        assert_eq!(a, vec![None, Some(0)]);
    }

    fn pad_s(num: &str, net: &str, x: f64, y: f64, h: f64) -> Value {
        json!({"num": num, "net": net, "x": x, "y": y, "w": 2.0 * h, "h": 2.0 * h, "layers": ["F.Cu"], "type": "smd",
               "poly": [[x-h,y-h],[x+h,y-h],[x+h,y+h],[x-h,y+h]]})
    }

    #[test]
    fn maze_stub_reaches_a_site_a_straight_stub_cannot() {
        // C1.1 (GND, 0.3 mm pad at 5,5) sits at the closed end of an L-shaped corridor of WALL tracks on both layers
        // (0.8 mm between centre lines: a 0.2 track passes, a 0.4 via needs 0.9): right to x = 7, then down to y = 8.
        // No straight stub leaves it; the maze stub follows the corridor to the first via site past its end.
        let wall = |a: (f64, f64), b: (f64, f64), l: &str| json!({"net": "WALL", "layer": l, "a": [a.0, a.1], "b": [b.0, b.1], "w": 0.2, "uuid": format!("w{}{}{}{}", a.0, a.1, b.1, l)});
        let mut tracks = vec![];
        for l in ["F.Cu", "B.Cu"] {
            tracks.push(wall((4.0, 4.6), (7.4, 4.6), l));
            tracks.push(wall((4.0, 4.6), (4.0, 5.4), l));
            tracks.push(wall((4.0, 5.4), (6.6, 5.4), l));
            tracks.push(wall((6.6, 5.4), (6.6, 8.0), l));
            tracks.push(wall((7.4, 4.6), (7.4, 8.0), l));
        }
        let c1 = json!({"ref": "C1", "x": 5.0, "y": 5.0, "side": "F", "pads": [pad_s("1", "GND", 5.0, 5.0, 0.15)], "bbox": [4.8, 4.8, 5.2, 5.2]});
        let fps = vec![c1, fp("C5", 15.0, 15.0, vec![pad("1", "GND", 14.5, 15.0), pad("2", "Y", 15.5, 15.0)])];
        let m = board(fps, tracks, None);
        let r = rules(&m);
        let mut o = PlaceOpts { assign: true, shove: false, maze_cap: 7.0, ..Default::default() };
        let (ed, rep, m2) = run(&m, &r, o.clone()).unwrap();
        assert_eq!(rep["zone_unrouted_before"]["GND"], json!(1), "{rep}");
        assert_eq!(rep["zone_unrouted_after"]["GND"], json!(0), "{rep}");
        assert_eq!(rep["stats"]["v2_maze_class"], json!(1), "{rep}");
        assert_eq!(rep["stats"]["v2_stub_class"], json!(1), "{rep}");
        let g = &ed.routes["GND"];
        assert_eq!(g.vias.len(), 2);
        // the maze stub: pad -> right to x = 7 -> down past the wall ends (y = 8); at least two segments,
        // 5 .. 7 mm long, exact-legal
        let maze: Vec<&Seg> = g.segs.iter().filter(|s| s.a.0 < 8.0 && s.b.0 < 8.0).collect();
        let len: f64 = maze.iter().map(|s| dist(s.a, s.b)).sum();
        assert!(maze.len() >= 2 && len > 5.0 && len <= 7.0, "{maze:?} {len}");
        let v = g.vias.iter().find(|v| v.xy.0 < 8.0).unwrap();
        assert!(v.xy.1 > 8.2 && (v.xy.0 - 7.0).abs() < 0.4, "{v:?}");
        let obs = Obstacles::new(&m, &r, &|_| false, true);
        assert!(crate::obstacles::check_new_copper(&obs, &ed.routes, &r).is_empty());
        let obs2 = Obstacles::new(&m2, &r, &|_| false, true);
        assert_eq!(plane_nets(&m2, &obs2)[0].unrouted(), 0);
        // the length cap holds: with 3 mm the walled pad stays unconnected
        o.maze_cap = 3.0;
        let (_, rep3, _) = run(&m, &r, o).unwrap();
        assert_eq!(rep3["zone_unrouted_after"]["GND"], json!(1), "{rep3}");
        assert!(rep3["stats"].get("v2_maze_class").is_none());
    }

    #[test]
    fn via_in_pad_in_a_region_when_no_pocket_is_free() {
        use crate::route::general::region_tests::{bga_cfg, bga_model};
        // the GND ball (8.4, 8.4) inside a ring of foreign track on both layers (0.45 mm from its centre): no via
        // fits between ball and ring, no stub can cross it. The region allows via in pad: a 0.35/0.15 via in the ball.
        let mut m = bga_model();
        m.nets.insert("WALL".into(), Default::default());
        let (c, h) = (8.4, 0.45);
        for l in ["F.Cu", "B.Cu"] {
            for (a, b) in [((c - h, c - h), (c + h, c - h)), ((c + h, c - h), (c + h, c + h)), ((c + h, c + h), (c - h, c + h)), ((c - h, c + h), (c - h, c - h))] {
                m.tracks.push(Track { net: "WALL".into(), layer: l.into(), a, b, w: 0.1, locked: false, uuid: Some(format!("w{}{}{}", a.0, a.1, l)), mid: None });
            }
        }
        let r = Rules::new(&m, &bga_cfg());
        let o = PlaceOpts { assign: true, shove: false, maze_cap: 2.0, ..Default::default() };
        let (ed, rep, m2) = run(&m, &r, o.clone()).unwrap();
        assert_eq!(rep["zone_unrouted_before"]["GND"], json!(1), "{rep}");
        assert_eq!(rep["zone_unrouted_after"]["GND"], json!(0), "{rep}");
        assert_eq!(rep["stats"]["v2_vip_region"], json!(1), "{rep}");
        let g = &ed.routes["GND"];
        assert!(g.segs.is_empty());
        assert_eq!(g.vias, vec![NewVia { xy: (8.4, 8.4), d: 0.35, drill: 0.15, layers: None }]);
        let obs = Obstacles::new(&m, &r, &|_| false, true);
        assert!(crate::obstacles::check_new_copper(&obs, &ed.routes, &r).is_empty());
        let obs2 = Obstacles::new(&m2, &r, &|_| false, true);
        assert_eq!(plane_nets(&m2, &obs2)[0].unrouted(), 0);
        // without the ring a pocket is free: straight stub with the region via and the region width, no via in pad
        let m0 = bga_model();
        let (ed0, rep0, _) = run(&m0, &r, o.clone()).unwrap();
        assert_eq!(rep0["stats"]["v2_stub_region"], json!(1), "{rep0}");
        let g0 = &ed0.routes["GND"];
        assert_eq!((g0.vias[0].d, g0.vias[0].drill, g0.segs[0].w), (0.35, 0.15, 0.076));
        // a region without `vip`: the ringed ball stays unconnected
        let mut cfg = bga_cfg();
        cfg.rules.region[0].vip = false;
        let r2 = Rules::new(&m, &cfg);
        let (_, rep2, _) = run(&m, &r2, o).unwrap();
        assert_eq!(rep2["zone_unrouted_after"]["GND"], json!(1), "{rep2}");
        // the class rules alone (no region): the 0.889 via fits in no pocket, only outside the ball field
        let r3 = Rules::new(&m0, &Config::default());
        let (ed3, _, _) = run(&m0, &r3, PlaceOpts { assign: true, shove: false, ..Default::default() }).unwrap();
        for v in &ed3.routes["GND"].vias {
            assert_eq!(v.d, 0.889);
            assert!(v.xy.0 < 8.2 || v.xy.1 < 8.2, "{v:?}");
        }
    }

    #[test]
    fn scope_and_region_vip_only_limit_what_the_fanout_takes() {
        use crate::route::general::region_tests::{bga_cfg, bga_model};
        let m = bga_model();
        let r = Rules::new(&m, &bga_cfg());
        let base = PlaceOpts { assign: true, shove: false, ..Default::default() };
        // region-vip-only: the free pocket is left to the signal escape, the via goes into the ball
        let (ed, rep, _) = run(&m, &r, PlaceOpts { region_vip_only: true, ..base.clone() }).unwrap();
        assert_eq!(rep["stats"]["v2_vip_region"], json!(1), "{rep}");
        assert_eq!(ed.routes["GND"].vias[0].xy, (8.4, 8.4));
        assert!(ed.routes["GND"].segs.is_empty());
        // scope outside: the ball in the region is not touched; scope region: it is
        let (ed, rep, _) = run(&m, &r, PlaceOpts { scope: "outside".into(), ..base.clone() }).unwrap();
        assert!(ed.routes.is_empty(), "{rep}");
        let (ed, _, _) = run(&m, &r, PlaceOpts { scope: "region".into(), ..base }).unwrap();
        assert_eq!(ed.routes["GND"].vias.len(), 1);
    }

    /// three layers; GND fill on B.Cu x 3.3..6.3, VCC fill on In1.Cu x 5.7..6.3 (both y 4.7..5.3).
    /// C1.1 (GND) at (5, 5), C2.1 (VCC) at (7, 5): the only VCC sites are x 5.9..6.1, GND also has sites on the left.
    fn two_plane_board() -> Model {
        serde_json::from_value(json!({
            "layers": [{"id":0,"name":"F.Cu"},{"id":1,"name":"In1.Cu"},{"id":2,"name":"B.Cu"}],
            "rules": {"copper_edge":0.3,"hole_clearance":0.2,"hole_to_hole":0.2,"min_clearance":0.0,"min_track":0.1,"min_via_d":0.4,"min_drill":0.2},
            "netclasses": {"Default":{"clearance":0.15,"track":0.2,"via_d":0.4,"via_drill":0.2}},
            "nets": {"GND":{"class":"Default"},"VCC":{"class":"Default"}},
            "outline": [{"outer": [[0,0],[20,0],[20,20],[0,20]], "holes": []}],
            "outline_bbox": [0,0,20,20],
            "footprints": [fp("C1", 5.0, 5.0, vec![pad("1", "GND", 5.0, 5.0)]), fp("C2", 7.0, 5.0, vec![pad("1", "VCC", 7.0, 5.0)])],
            "zones": [{"net":"GND","layers":["B.Cu"],"name":"G","fills": {"B.Cu": [{"outer": [[3.3,4.7],[6.3,4.7],[6.3,5.3],[3.3,5.3]], "holes": []}]}},
                      {"net":"VCC","layers":["In1.Cu"],"name":"V","fills": {"In1.Cu": [{"outer": [[5.7,4.7],[6.3,4.7],[6.3,5.3],[5.7,5.3]], "holes": []}]}}]
        })).unwrap()
    }

    #[test]
    fn assignment_connects_both_where_first_fit_blocks_one() {
        let m = two_plane_board();
        let r = rules(&m);
        // first fit: GND takes the nearest site (5.65, 5); every VCC site is then inside its clearance
        let (ed1, rep1, _) = run(&m, &r, PlaceOpts { shove: false, ..Default::default() }).unwrap();
        assert_eq!(rep1["stats"]["fanout"], json!(1), "{rep1}");
        assert_eq!(rep1["stats"]["no_fanout"], json!(1), "{rep1}");
        assert_eq!(ed1.routes["GND"].vias[0].xy, (5.65, 5.0));
        assert!(ed1.routes.get("VCC").is_none());
        // assignment: the two nets' sites on the right form one slot; GND moves to its left slot
        let (ed, rep, _) = run(&m, &r, PlaceOpts { assign: true, shove: false, ..Default::default() }).unwrap();
        assert_eq!(rep["stats"]["v2_stub_class"], json!(2), "{rep}");
        assert!(rep["stats"].get("no_fanout").is_none(), "{rep}");
        let (g, v) = (ed.routes["GND"].vias[0].xy, ed.routes["VCC"].vias[0].xy);
        assert!(g.0 < 4.4 && v.0 >= 5.9 - 1e-9 && v.0 <= 6.1 + 1e-9, "GND {g:?} VCC {v:?}");
        let obs = Obstacles::new(&m, &r, &|_| false, true);
        assert!(crate::obstacles::check_new_copper(&obs, &ed.routes, &r).is_empty());
    }

    #[test]
    fn fanout_with_rip_takes_a_site_under_foreign_signal_copper() {
        // C1.1 (GND, 0.3 mm pad at 5,5) is boxed in by net SIG's track on both layers (R1.1 -> around the pad -> R2.1):
        // no stub, maze or via in pad. With `rip_fanout = 1` SIG is ripped (its 10 tracks by uuid), the via is placed;
        // SIG is then unconnected and left to the router. C5.1 gets an ordinary via.
        let t = |a: (f64, f64), b: (f64, f64), l: &str, i: usize| json!({"net": "SIG", "layer": l, "a": [a.0, a.1], "b": [b.0, b.1], "w": 0.2, "uuid": format!("s{l}{i}")});
        let mut tracks = vec![];
        for l in ["F.Cu", "B.Cu"] {
            let pts = [(2.0, 4.6), (5.4, 4.6), (5.4, 5.4), (4.6, 5.4), (4.6, 4.6)];
            for (i, w) in pts.windows(2).enumerate() {
                tracks.push(t(w[0], w[1], l, i));
            }
            tracks.push(t((5.4, 5.0), (8.0, 5.0), l, 9));
        }
        let c1 = json!({"ref": "C1", "x": 5.0, "y": 5.0, "side": "F", "pads": [pad_s("1", "GND", 5.0, 5.0, 0.15)], "bbox": [4.8, 4.8, 5.2, 5.2]});
        let fps = vec![c1, fp("R1", 2.0, 4.6, vec![pad_s("1", "SIG", 2.0, 4.6, 0.15)]), fp("R2", 8.0, 5.0, vec![pad_s("1", "SIG", 8.0, 5.0, 0.15)]),
                       fp("C5", 15.0, 15.0, vec![pad("1", "GND", 14.5, 15.0), pad("2", "Y", 15.5, 15.0)])];
        let m = board(fps, tracks, None);
        let r = rules(&m);
        let o = PlaceOpts { assign: true, shove: false, maze_cap: 3.0, vip_refs: Some("^C\\d+$".into()), vip_via: (0.4, 0.2), ..Default::default() };
        let (ed0, rep0, _) = run(&m, &r, o.clone()).unwrap();
        assert_eq!(rep0["zone_unrouted_after"]["GND"], json!(1), "{rep0}");
        assert!(ed0.rip_uuids.is_empty());
        // SIG has two pads: a limit of one pad per ripped net leaves it alone
        let (ed1, rep1, _) = run(&m, &r, PlaceOpts { rip_fanout: 1, rip_max_pads: 1, ..o.clone() }).unwrap();
        assert_eq!(rep1["zone_unrouted_after"]["GND"], json!(1), "{rep1}");
        assert!(ed1.rip_uuids.is_empty());
        let (ed, rep, m2) = run(&m, &r, PlaceOpts { rip_fanout: 1, rip_max_pads: 2, ..o }).unwrap();
        assert_eq!(rep["zone_unrouted_after"]["GND"], json!(0), "{rep}");
        assert_eq!(rep["stats"]["v3_rip_1"], json!(1), "{rep}");
        assert_eq!(rep["ripped_nets"], json!(["SIG"]));
        assert_eq!(ed.rip_uuids.len(), 10, "{:?}", ed.rip_uuids);
        assert!(m2.tracks.iter().all(|t| t.net != "SIG"));
        // the new copper is exact-legal on the board without the ripped net
        let mut mm = m.clone();
        mm.tracks.retain(|t| t.net != "SIG");
        let obs = Obstacles::new(&mm, &r, &|_| false, true);
        assert!(crate::obstacles::check_new_copper(&obs, &ed.routes, &r).is_empty());
        assert_eq!(ed.routes["GND"].vias.len(), 2);
    }

    #[test]
    fn pads_with_one_number_are_all_tried() {
        // J1 has two pads "SH" (GND) 5 mm apart: each is its own plane group and each gets a via (the lookup by
        // number alone only ever tried the first)
        let j1 = json!({"ref": "J1", "x": 5.0, "y": 7.5, "side": "F", "pads": [pad("SH", "GND", 5.0, 5.0), pad("SH", "GND", 5.0, 10.0)], "bbox": [4.5, 4.5, 5.5, 10.5]});
        let m = board(vec![j1, fp("C5", 15.0, 15.0, vec![pad("1", "GND", 14.5, 15.0), pad("2", "Y", 15.5, 15.0)])], vec![], None);
        let r = rules(&m);
        for assign in [false, true] {
            let (ed, rep, _) = run(&m, &r, PlaceOpts { assign, shove: false, ..Default::default() }).unwrap();
            assert_eq!(rep["zone_unrouted_before"]["GND"], json!(2), "{rep}");
            assert_eq!(rep["zone_unrouted_after"]["GND"], json!(0), "assign {assign}: {rep}");
            assert_eq!(ed.routes["GND"].vias.len(), 3);
        }
    }

    #[test]
    fn courtyard_overlap_exact() {
        let a = vec![vec![(0.0, 0.0), (1.0, 0.0), (1.0, 1.0), (0.0, 1.0)]];
        let b = vec![vec![(1.01, 0.0), (2.0, 0.0), (2.0, 1.0), (1.01, 1.0)]];
        let c = vec![vec![(0.5, 0.5), (2.0, 0.5), (2.0, 2.0), (0.5, 2.0)]];
        let inner = vec![vec![(0.2, 0.2), (0.4, 0.2), (0.4, 0.4), (0.2, 0.4)]];
        assert!(!courtyards_overlap(&a, &b));
        assert!(courtyards_overlap(&a, &c));
        assert!(courtyards_overlap(&a, &inner));
    }
}
