//! IR `FillSafe`: where new zone-net copper can land in its net's plane **as the fill will be after KiCad's
//! refill**, from the last-known fills of the model (the zoo never refills).
//!
//! The stored fills are stale near copper that came after the last refill (ripped tracks leave holes, new tracks and
//! vias of other nets are not knocked out yet). The test does not trust them near copper:
//!
//! * `inside(net, layer, p)`: `p` lies in a fill piece of the net's **main group** (`place::PlaneNet`: the group of
//!   its largest piece) on that layer — crossing parity per piece against an R-tree of the pieces' boundary edges;
//! * `edge_dist(net, layer, p)`: distance from `p` to the nearest boundary edge of those pieces;
//! * `land(...)`: a disc of radius `r` at `p` lands when, on some fill layer, it is inside, at least `r + t` from
//!   the stored edge, and every foreign copper item of the obstacle model (pads, tracks, vias, holes; the fill keeps
//!   its clearance from all of them after the refill) is at least `r + t` plus the zone / net clearance away. `t` is
//!   the minimum width of fill that KiCad keeps (the board's minimum track width: the model carries no zone
//!   minimum thickness). The caller adds its own new copper to the test (`extra`).
//! * `probe(...)`: the landing is not enclosed: one of 8 rays from `p` stays in the fill and at least `t / 2` from
//!   foreign copper (knock-outs grown by the clearance) for a few via pitches.
//!
//! Built once per board (cached), cost: one unit per boundary edge (charged by `ctx.ir`).

use std::collections::BTreeMap;

use rstar::primitives::{GeomWithData, Line};
use rstar::{PointDistance, RTree, AABB};

use crate::geom::{Shape, P};
use crate::obstacles::Obstacles;
use crate::place::{self, PlaneNet};
use crate::rules::Rules;
use crate::zoo::ir::obstacles::ObsParams;
use crate::zoo::{Board, Ctx, Ir};

type Edge = GeomWithData<Line<[f64; 2]>, u32>;
type BBox = (f64, f64, f64, f64);

/// The main-group fill of one net on one layer.
pub struct LayerFill {
    /// obstacle-model layer index
    pub layer: usize,
    edges: RTree<Edge>,
    /// bounding box of the pieces (x0, y0, x1, y1)
    pub bbox: (f64, f64, f64, f64),
    /// the zone clearance of the net's zones on this layer (largest; 0 when none is set)
    pub zone_clr: f64,
}

pub struct NetFill {
    pub plane: PlaneNet,
    pub layers: Vec<LayerFill>,
}

#[derive(Clone, Debug, Default, PartialEq)]
pub struct FillSafeParams {}

pub struct FillSafe {
    pub nets: BTreeMap<String, NetFill>,
    /// boundary edges indexed
    pub work: u64,
    /// fill holes treated as filled (stale: nothing on the board explains them)
    pub stale_holes: u64,
    /// pad-bearing non-main groups' fills, built on first use ([`FillSafe::others`])
    others: std::sync::OnceLock<Others>,
}

/// No copper item of any net (pads of the zone's own net included: thermal gaps), no hole, board edge or keep-out
/// lies in or within `clr` of hole ring `h` on `layer`.
/// Nor does another zone's fill or this net's zone outline (cut-outs) come within `2 clr` of it.
fn stale_hole(m: &crate::model::Model, net: &str, obs: &Obstacles, rules: &Rules, layer: usize, h: &[P], clr: f64) -> bool {
    let s = Shape::Poly(h.to_vec(), vec![]);
    let c = clr + 1e-3;
    let hb = s.bbox();
    let lname = &obs.layers[layer];
    let near = |q: &crate::model::PolyH, reach: f64| {
        let qb = Shape::Line(q.outer.clone()).bbox();
        !(qb.0 > hb.2 + reach || qb.2 < hb.0 - reach || qb.1 > hb.3 + reach || qb.3 < hb.1 - reach)
    };
    for z in m.zones.iter().filter(|z| z.layers.iter().any(|x| x == lname) || z.fills.contains_key(lname)) {
        if z.net != net || z.teardrop {
            for q in z.fills.get(lname).into_iter().flatten().filter(|q| q.outer.len() >= 3 && near(q, 2.0 * c)) {
                if Shape::Poly(q.outer.clone(), q.holes.clone()).distance(&s) < 2.0 * c {
                    return false;
                }
            }
            // an unfilled zone of another net may take the place after the refill
            if z.fills.get(lname).map(|v| v.is_empty()).unwrap_or(true) && z.net != net {
                for q in z.outline.iter().filter(|q| q.outer.len() >= 3 && near(q, 2.0 * c)) {
                    if Shape::Poly(q.outer.clone(), q.holes.clone()).distance(&s) < 2.0 * c {
                        return false;
                    }
                }
            }
        } else {
            for q in z.outline.iter().filter(|q| near(q, 2.0 * c)) {
                let mut rings = vec![q.outer.clone()];
                rings.extend(q.holes.iter().cloned());
                for r in rings.into_iter().filter(|r| r.len() >= 3) {
                    let mut l = r.clone();
                    l.push(r[0]);
                    if Shape::Line(l).distance(&s) < 2.0 * c {
                        return false;
                    }
                }
            }
        }
    }
    if !obs.copper_conflicts(&s, 0.0, "", layer, rules, Some(c), true).is_empty() {
        return false;
    }
    if !obs.edge_ok(&s, c) {
        return false;
    }
    obs.keepout_ok(&s, c, Some(&obs.layers[layer]), "track") && obs.keepout_ok(&s, c, Some(&obs.layers[layer]), "via")
}

/// Groups of `pn` other than its main group that hold a pad component and a fill piece, ascending: where a pad
/// component may land on a split plane (P1c-2; a pad-less island is none: joining it closes nothing and KiCad's
/// island removal may delete it).
pub fn other_groups(pn: &PlaneNet) -> Vec<usize> {
    let pads: std::collections::BTreeSet<usize> = pn.group.iter().copied().collect();
    let gs: std::collections::BTreeSet<usize> = pn.piece_group.iter().copied().filter(|g| *g != pn.main && pads.contains(g)).collect();
    gs.into_iter().collect()
}

/// `p` lies inside a piece of `lf`: crossing parity per piece along the ray to +x.
fn inside_lf(lf: &LayerFill, p: P) -> bool {
    let b = lf.bbox;
    if p.0 < b.0 || p.0 > b.2 || p.1 < b.1 || p.1 > b.3 {
        return false;
    }
    let env = AABB::from_corners([p.0, p.1], [b.2 + 1.0, p.1]);
    let mut odd: BTreeMap<u32, bool> = BTreeMap::new();
    for e in lf.edges.locate_in_envelope_intersecting(&env) {
        let (a, c) = (e.geom().from, e.geom().to);
        if (a[1] > p.1) != (c[1] > p.1) {
            let x = (c[0] - a[0]) * (p.1 - a[1]) / (c[1] - a[1]) + a[0];
            if p.0 < x {
                let v = odd.entry(e.data).or_insert(false);
                *v = !*v;
            }
        }
    }
    odd.values().any(|&v| v)
}

/// Distance from `p` to the nearest boundary edge of `lf`.
fn edge_dist_lf(lf: &LayerFill, p: P) -> f64 {
    lf.edges.nearest_neighbor(&[p.0, p.1]).map(|e| e.distance_2(&[p.0, p.1]).sqrt()).unwrap_or(f64::INFINITY)
}

impl Ir for FillSafe {
    type Params = FillSafeParams;
    fn build(b: &Board, ctx: &Ctx, _p: &FillSafeParams) -> FillSafe {
        let obs = ctx.ir::<Obstacles>(b, &ObsParams::default());
        FillSafe::new(b.model(), &obs, &ctx.rules(b))
    }
}

/// Fill layers of the pieces of `pn` that `pick` selects (by piece index), with the stale-hole treatment of the
/// module doc: (layers, edge work, stale holes).
fn layer_fills(m: &crate::model::Model, obs: &Obstacles, rules: &Rules, pn: &PlaneNet, pick: &dyn Fn(usize) -> bool) -> (Vec<LayerFill>, u64, u64) {
    let mut work = 0u64;
    let mut stale = 0u64;
    let mut per: BTreeMap<usize, (Vec<Edge>, BBox)> = BTreeMap::new();
    for (pi, pc) in pn.pieces.iter().enumerate() {
        if !pick(pi) {
            continue;
        }
        let e = per.entry(pc.layer).or_insert_with(|| (vec![], (f64::INFINITY, f64::INFINITY, f64::NEG_INFINITY, f64::NEG_INFINITY)));
        let bb = &mut e.1;
        bb.0 = bb.0.min(pc.bbox.0);
        bb.1 = bb.1.min(pc.bbox.1);
        bb.2 = bb.2.max(pc.bbox.2);
        bb.3 = bb.3.max(pc.bbox.3);
        let mut ring = |r: &Vec<P>| {
            let n = r.len();
            for i in 0..n {
                let (a, c) = (r[i], r[(i + 1) % n]);
                if a != c {
                    e.0.push(GeomWithData::new(Line::new([a.0, a.1], [c.0, c.1]), pi as u32));
                }
            }
        };
        ring(&pc.poly.outer);
        let zc = m.zones.iter().filter(|z| z.net == pn.net && !z.teardrop).filter_map(|z| z.clearance).fold(rules.clr(&pn.net, ""), f64::max);
        for h in &pc.poly.holes {
            // a stale hole (nothing in it or within the zone clearance of it explains it: copper that has
            // been ripped since the last fill) is fill after the refill
            work += 1;
            if h.len() >= 3 && stale_hole(m, &pn.net, obs, rules, pc.layer, h, zc) {
                stale += 1;
                continue;
            }
            ring(h);
        }
    }
    let layers: Vec<LayerFill> = per
        .into_iter()
        .map(|(l, (edges, bbox))| {
            work += edges.len() as u64;
            let lname = &obs.layers[l];
            let zone_clr = m.zones.iter().filter(|z| z.net == pn.net && !z.teardrop && z.layers.iter().any(|x| x == lname)).filter_map(|z| z.clearance).fold(0.0, f64::max);
            LayerFill { layer: l, edges: RTree::bulk_load(edges), bbox, zone_clr }
        })
        .collect();
    (layers, work, stale)
}

/// The fill of one pad-bearing group of a net other than its main group (split planes, P1c-2).
pub struct GroupFill {
    /// `PlaneNet` group id
    pub group: usize,
    pub layers: Vec<LayerFill>,
}

/// The lazily built index of [`FillSafe::others`]: per net, its pad-bearing non-main groups' fills.
pub struct Others {
    pub nets: BTreeMap<String, Vec<GroupFill>>,
    /// boundary edges indexed (the caller charges it once per run: [`FillSafe::others_charge`])
    pub work: u64,
}

impl FillSafe {
    pub fn new(m: &crate::model::Model, obs: &Obstacles, rules: &Rules) -> FillSafe {
        let mut nets = BTreeMap::new();
        let mut work = 0u64;
        let mut stale = 0u64;
        for pn in place::plane_nets(m, obs) {
            let (layers, w, st) = layer_fills(m, obs, rules, &pn, &|pi| pn.piece_group[pi] == pn.main);
            work += w;
            stale += st;
            nets.insert(pn.net.clone(), NetFill { plane: pn, layers });
        }
        FillSafe { nets, work, stale_holes: stale, others: std::sync::OnceLock::new() }
    }

    /// Groups of `net` other than its main group that hold a pad component and a fill piece (split-plane landing
    /// targets; a pad-less island is none: joining it closes nothing and KiCad may remove it), ascending.
    pub fn other_groups(&self, net: &str) -> Vec<usize> {
        self.nets.get(net).map(|nf| other_groups(&nf.plane)).unwrap_or_default()
    }

    /// The index of every net's [`FillSafe::other_groups`] fills, built on first use (the IR is shared: the
    /// result is a pure function of the board, so who builds it first does not matter; charge it with
    /// [`FillSafe::others_charge`]).
    pub fn others(&self, m: &crate::model::Model, obs: &Obstacles, rules: &Rules) -> &Others {
        self.others.get_or_init(|| {
            let mut nets = BTreeMap::new();
            let mut work = 0u64;
            for (n, nf) in &self.nets {
                let mut v = vec![];
                for g in self.other_groups(n) {
                    let pn = &nf.plane;
                    let (layers, w, _) = layer_fills(m, obs, rules, pn, &|pi| pn.piece_group[pi] == g);
                    work += w;
                    v.push(GroupFill { group: g, layers });
                }
                if !v.is_empty() {
                    nets.insert(n.clone(), v);
                }
            }
            Others { nets, work }
        })
    }

    /// Charge the `others` index once per run and board (as `Ctx::ir` charges an IR build).
    pub fn others_charge(&self, b: &Board, ctx: &Ctx) {
        let w = self.others(b.model(), &ctx.ir::<Obstacles>(b, &ObsParams::default()), &ctx.rules(b)).work;
        ctx.budget.charge_once(&format!("ir FillSafe.others {}", b.hex()), w.max(1));
    }

    /// A disc of radius `r` at `p` lands (as [`FillSafe::land`]) in a fill piece of a pad-bearing group of `net`
    /// other than its main group and other than the groups `skip` rejects: the first (group ascending, layer
    /// ascending) such (layer, group). Needs the `others` index ([`FillSafe::others`]).
    #[allow(clippy::too_many_arguments)]
    pub fn land_any(&self, obs: &Obstacles, rules: &Rules, net: &str, p: P, r: f64, t: f64, layers: Option<&[usize]>, skip: &dyn Fn(usize) -> bool, extra: &dyn Fn(usize, P, f64) -> bool) -> Option<(usize, usize)> {
        let gs = self.others.get()?.nets.get(net)?;
        for gf in gs.iter().filter(|g| !skip(g.group)) {
            for lf in &gf.layers {
                if layers.map(|ls| !ls.contains(&lf.layer)).unwrap_or(false) {
                    continue;
                }
                if !inside_lf(lf, p) || edge_dist_lf(lf, p) < r + t {
                    continue;
                }
                if self.knocked(obs, rules, net, lf, p, r + t) || extra(lf.layer, p, r + t) {
                    continue;
                }
                return Some((lf.layer, gf.group));
            }
        }
        None
    }

    /// `p` lies in a fill piece of group `group` of `net` on `layer` (main group or an `others` group).
    pub fn inside_any(&self, net: &str, layer: usize, p: P) -> Option<usize> {
        let nf = self.nets.get(net)?;
        if self.inside(net, layer, p) {
            return Some(nf.plane.main);
        }
        let gs = self.others.get()?.nets.get(net)?;
        gs.iter().find(|g| g.layers.iter().any(|lf| lf.layer == layer && inside_lf(lf, p))).map(|g| g.group)
    }

    /// [`FillSafe::probe`] on the fill of `group` (an `others` group) of `net`.
    #[allow(clippy::too_many_arguments)]
    pub fn probe_group(&self, obs: &Obstacles, rules: &Rules, net: &str, group: usize, layer: usize, p: P, r: f64, t: f64, reach: f64, extra: &dyn Fn(usize, P, f64) -> bool) -> (bool, u64) {
        let lf = self.others.get().and_then(|o| o.nets.get(net)).and_then(|gs| gs.iter().find(|g| g.group == group)).and_then(|g| g.layers.iter().find(|lf| lf.layer == layer));
        match lf {
            Some(lf) => self.probe_lf(obs, rules, net, lf, layer, p, r, t, reach, extra),
            None => (false, 0),
        }
    }

    fn layer(&self, net: &str, layer: usize) -> Option<&LayerFill> {
        self.nets.get(net)?.layers.iter().find(|lf| lf.layer == layer)
    }

    /// Obstacle layers on which `net` has main-group fill.
    pub fn fill_layers(&self, net: &str) -> Vec<usize> {
        self.nets.get(net).map(|n| n.layers.iter().map(|l| l.layer).collect()).unwrap_or_default()
    }

    /// `p` lies inside a main-group fill piece of `net` on `layer`.
    pub fn inside(&self, net: &str, layer: usize, p: P) -> bool {
        self.layer(net, layer).map(|lf| inside_lf(lf, p)).unwrap_or(false)
    }

    /// Distance from `p` to the nearest boundary edge of `net`'s main fill on `layer` (infinite: no fill there).
    pub fn edge_dist(&self, net: &str, layer: usize, p: P) -> f64 {
        self.layer(net, layer).map(|lf| edge_dist_lf(lf, p)).unwrap_or(f64::INFINITY)
    }

    /// The segment a-b crosses a boundary edge of `net`'s main fill on `layer`.
    fn crosses(&self, lf: &LayerFill, a: P, b: P) -> bool {
        let env = AABB::from_corners([a.0.min(b.0), a.1.min(b.1)], [a.0.max(b.0), a.1.max(b.1)]);
        lf.edges.locate_in_envelope_intersecting(&env).any(|e| {
            let (p, q) = (e.geom().from, e.geom().to);
            crate::geom::segs_cross(a, b, (p[0], p[1]), (q[0], q[1]))
        })
    }

    /// Foreign copper of the obstacle model keeps the refilled zone out of the disc (p, r) on `layer`.
    fn knocked(&self, obs: &Obstacles, rules: &Rules, net: &str, lf: &LayerFill, p: P, r: f64) -> bool {
        // the zone's own clearance on top of the net-class one: grow the disc
        let extra = (lf.zone_clr - rules.clr(net, "")).max(0.0);
        !obs.copper_conflicts(&Shape::Point(p), r + extra, net, lf.layer, rules, None, true).is_empty()
    }

    /// A disc of radius `r` at `p` lands in `net`'s main fill after the refill on one of `layers` (None: any fill
    /// layer): the first such layer. `t`: minimum fill width; `extra(layer, p, r)`: the caller's own new copper keeps
    /// the zone out of disc (p, r) on that layer. Cost: a few R-tree queries per layer.
    #[allow(clippy::too_many_arguments)]
    pub fn land(&self, obs: &Obstacles, rules: &Rules, net: &str, p: P, r: f64, t: f64, layers: Option<&[usize]>, extra: &dyn Fn(usize, P, f64) -> bool) -> Option<usize> {
        let nf = self.nets.get(net)?;
        for lf in &nf.layers {
            if let Some(ls) = layers {
                if !ls.contains(&lf.layer) {
                    continue;
                }
            }
            if !self.inside(net, lf.layer, p) || self.edge_dist(net, lf.layer, p) < r + t {
                continue;
            }
            if self.knocked(obs, rules, net, lf, p, r + t) || extra(lf.layer, p, r + t) {
                continue;
            }
            return Some(lf.layer);
        }
        None
    }

    /// The landing at `p` (radius `r`) on `layer` is not enclosed by knock-outs: one of 8 rays reaches `reach` from
    /// `p` inside the fill and at least `t / 2` from foreign copper (see the module doc). Returns (ok, samples).
    #[allow(clippy::too_many_arguments)]
    pub fn probe(&self, obs: &Obstacles, rules: &Rules, net: &str, layer: usize, p: P, r: f64, t: f64, reach: f64, extra: &dyn Fn(usize, P, f64) -> bool) -> (bool, u64) {
        let Some(lf) = self.layer(net, layer) else { return (false, 0) };
        self.probe_lf(obs, rules, net, lf, layer, p, r, t, reach, extra)
    }

    #[allow(clippy::too_many_arguments)]
    fn probe_lf(&self, obs: &Obstacles, rules: &Rules, net: &str, lf: &LayerFill, layer: usize, p: P, r: f64, t: f64, reach: f64, extra: &dyn Fn(usize, P, f64) -> bool) -> (bool, u64) {
        let h = (t / 2.0).max(reach / 64.0).max(1e-3);
        let mut work = 0u64;
        for k in 0..8 {
            let a = k as f64 * std::f64::consts::TAU / 8.0;
            let (dx, dy) = (a.cos(), a.sin());
            let mut prev = p;
            let mut s = r;
            let mut ok = true;
            while s <= reach {
                let q = (p.0 + dx * s, p.1 + dy * s);
                work += 1;
                if self.crosses(lf, prev, q) || self.knocked(obs, rules, net, lf, q, t / 2.0) || extra(layer, q, t / 2.0) {
                    ok = false;
                    break;
                }
                prev = q;
                s += h;
            }
            if ok {
                return (true, work);
            }
        }
        (false, work)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::zoo::fixtures;

    #[test]
    fn inside_edge_and_knockouts() {
        let b = Board::new(fixtures::ball_field());
        let ctx = Ctx::plain(0);
        let fs = ctx.ir::<FillSafe>(&b, &FillSafeParams::default());
        let rules = ctx.rules(&b);
        let obs = ctx.ir::<Obstacles>(&b, &ObsParams::default());
        let bl = obs.layer_index("B.Cu").unwrap();
        assert_eq!(fs.fill_layers("GND"), vec![bl]);
        assert!(fs.inside("GND", bl, (5.0, 5.0)));
        assert!(!fs.inside("GND", bl, (0.2, 5.0)));
        assert!(!fs.inside("GND", obs.layer_index("F.Cu").unwrap(), (5.0, 5.0)));
        assert!((fs.edge_dist("GND", bl, (5.0, 5.0)) - 4.5).abs() < 1e-9);
        let none = |_: usize, _: P, _: f64| false;
        assert_eq!(fs.land(&obs, &rules, "GND", (5.0, 5.0), 0.3, 0.1, None, &none), Some(bl));
        // near the stored edge: no landing
        assert_eq!(fs.land(&obs, &rules, "GND", (0.7, 5.0), 0.3, 0.1, None, &none), None);
        // new copper of the caller next to it: no landing, and the probe sees the enclosure
        let wall = |_: usize, q: P, r: f64| crate::geom::dist(q, (5.0, 5.0)) < 0.9 + r && crate::geom::dist(q, (5.0, 5.0)) > 0.6 - r;
        assert!(fs.probe(&obs, &rules, "GND", bl, (5.0, 5.0), 0.3, 0.1, 2.0, &none).0);
        assert!(!fs.probe(&obs, &rules, "GND", bl, (5.0, 5.0), 0.3, 0.1, 2.0, &wall).0);
    }

    #[test]
    fn others_index_and_land_any() {
        let ctx = Ctx::plain(0);
        let none = |_: usize, _: P, _: f64| false;
        let b = Board::new(fixtures::split_plane(true));
        let fs = ctx.ir::<FillSafe>(&b, &FillSafeParams::default());
        let rules = ctx.rules(&b);
        let obs = ctx.ir::<Obstacles>(&b, &ObsParams::default());
        let bl = obs.layer_index("B.Cu").unwrap();
        let pn = &fs.nets["GND"].plane;
        // the main index is unchanged: the left piece only
        assert!(fs.inside("GND", bl, (5.0, 20.0)) && !fs.inside("GND", bl, (32.0, 8.0)));
        assert_eq!(fs.land(&obs, &rules, "GND", (32.0, 8.0), 0.3, 0.1, None, &none), None);
        // one other pad-bearing group (pad C's): not built until asked
        let others = fs.other_groups("GND");
        assert_eq!(others.len(), 1);
        assert_ne!(others[0], pn.main);
        assert_eq!(fs.land_any(&obs, &rules, "GND", (32.0, 8.0), 0.3, 0.1, None, &|_| false, &none), None, "index not built yet");
        let o = fs.others(b.model(), &obs, &rules);
        assert!(o.work > 0);
        assert_eq!(fs.land_any(&obs, &rules, "GND", (32.0, 8.0), 0.3, 0.1, None, &|_| false, &none), Some((bl, others[0])));
        assert_eq!(fs.inside_any("GND", bl, (32.0, 8.0)), Some(others[0]));
        assert_eq!(fs.inside_any("GND", bl, (5.0, 20.0)), Some(pn.main));
        // skipped group, near the edge of the small piece: no landing
        assert_eq!(fs.land_any(&obs, &rules, "GND", (32.0, 8.0), 0.3, 0.1, None, &|g| g == others[0], &none), None);
        assert_eq!(fs.land_any(&obs, &rules, "GND", (24.2, 8.0), 0.3, 0.1, None, &|_| false, &none), None);
        assert!(fs.probe_group(&obs, &rules, "GND", others[0], bl, (32.0, 8.0), 0.3, 0.1, 2.0, &none).0);
        // a pad-less island is no target
        let b2 = Board::new(fixtures::split_plane(false));
        let fs2 = ctx.ir::<FillSafe>(&b2, &FillSafeParams::default());
        assert!(fs2.other_groups("GND").is_empty());
    }
}
