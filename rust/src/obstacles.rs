//! ONE obstacle model (port of kopt/obstacles.py).
//!
//! Every copper item is (base shape, radius): a track is its centreline + w/2, a via or round pad a point +
//! d/2, a polygon pad its exact (ERROR_OUTSIDE) polygon + 0. Clearance is exact:
//!     distance(a.base, b.base) - a.r - b.r >= clearance(a.net, b.net)
//! Holes are separate items checked with hole clearance (vs copper) and hole-to-hole (vs holes).

use rstar::{primitives::GeomWithData, primitives::Rectangle, RTree, AABB};
use serde::{Deserialize, Serialize};
use std::collections::BTreeMap;

use crate::geom::{Shape, P};
use crate::model::{Footprint, Model, Pad, RuleArea, Track, Via};
use crate::rules::Rules;

pub const TOL: f64 = 1e-6;

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub enum Kind {
    Pad,
    Track,
    Via,
    Hole,
    New,
}

/// layer index into Obstacles::layers, or None = all copper layers (holes)
pub type Lay = Option<usize>;

#[derive(Clone, Debug)]
pub struct Item {
    pub shape: Shape,
    pub r: f64,
    pub net: String,
    pub layer: Lay,
    pub kind: Kind,
    pub refd: String,
    pub tag: Option<String>,
    /// zone fills: the zone's own clearance, applied on top of the net-class clearance (0/None = none)
    pub clr: Option<f64>,
}

type Entry = GeomWithData<Rectangle<[f64; 2]>, usize>;

fn rect_of(s: &Shape, r: f64) -> Rectangle<[f64; 2]> {
    let (x0, y0, x1, y1) = s.bbox();
    Rectangle::from_corners([x0 - r, y0 - r], [x1 + r, y1 + r])
}

pub fn arc_pts(a: P, m: P, b: P, n: usize) -> Vec<P> {
    let (ax, ay) = a;
    let (bx, by) = b;
    let (mx, my) = m;
    let d = 2.0 * (ax * (my - by) + mx * (by - ay) + bx * (ay - my));
    if d.abs() < 1e-12 {
        return vec![a, b];
    }
    let ux = ((ax * ax + ay * ay) * (my - by) + (mx * mx + my * my) * (by - ay) + (bx * bx + by * by) * (ay - my)) / d;
    let uy = ((ax * ax + ay * ay) * (bx - mx) + (mx * mx + my * my) * (ax - bx) + (bx * bx + by * by) * (mx - ax)) / d;
    let r = ((ax - ux).powi(2) + (ay - uy).powi(2)).sqrt();
    let t0 = (ay - uy).atan2(ax - ux);
    let tm = (my - uy).atan2(mx - ux);
    let t1 = (by - uy).atan2(bx - ux);
    let tau = std::f64::consts::TAU;
    let norm = |t: f64| (t - t0).rem_euclid(tau);
    let mut sweep = norm(t1);
    if norm(tm) > sweep {
        sweep -= tau;
    }
    (0..=n).map(|k| (ux + r * (t0 + sweep * k as f64 / n as f64).cos(), uy + r * (t0 + sweep * k as f64 / n as f64).sin())).collect()
}

pub fn track_shape(t: &Track) -> Shape {
    match t.mid {
        Some(m) => Shape::Line(arc_pts(t.a, m, t.b, 16)),
        None => Shape::seg(t.a, t.b),
    }
}

pub fn pad_items(fp: &Footprint, p: &Pad, layers: &[String]) -> Vec<Item> {
    let mut out = vec![];
    if let Some(per) = p.polys.as_ref().filter(|m| !m.is_empty()) {
        // several outlines / per-layer shapes: every outline is an item (a layer without an entry: `poly`)
        for l in &p.layers {
            let Some(li) = layers.iter().position(|x| x == l) else { continue };
            match per.get(l) {
                Some(os) if os.iter().any(|o| o.len() >= 3) => {
                    for o in os.iter().filter(|o| o.len() >= 3) {
                        out.push(Item { shape: Shape::Poly(o.clone(), vec![]), r: 0.0, net: p.net.clone(), layer: Some(li), kind: Kind::Pad, refd: fp.reference.clone(), clr: p.clearance, tag: Some(p.num.clone()) });
                    }
                }
                _ => {
                    let (shape, r) = match &p.poly {
                        Some(poly) if poly.len() >= 3 => (Shape::Poly(poly.clone(), vec![]), 0.0),
                        _ => (Shape::Point((p.x, p.y)), p.w.max(p.h) / 2.0),
                    };
                    out.push(Item { shape, r, net: p.net.clone(), layer: Some(li), kind: Kind::Pad, refd: fp.reference.clone(), clr: p.clearance, tag: Some(p.num.clone()) });
                }
            }
        }
    } else if !p.layers.is_empty() {
        let (shape, r) = match &p.poly {
            Some(poly) if poly.len() >= 3 => (Shape::Poly(poly.clone(), vec![]), 0.0),
            _ => (Shape::Point((p.x, p.y)), p.w.max(p.h) / 2.0),
        };
        for l in &p.layers {
            if let Some(li) = layers.iter().position(|x| x == l) {
                out.push(Item { shape: shape.clone(), r, net: p.net.clone(), layer: Some(li), kind: Kind::Pad, refd: fp.reference.clone(), clr: p.clearance, tag: Some(p.num.clone()) });
            }
        }
    }
    if p.drill > 0.0 {
        out.push(Item {
            shape: Shape::Point((p.x, p.y)),
            r: p.drill.max(p.drill_y) / 2.0,
            net: p.net.clone(),
            layer: None,
            kind: Kind::Hole,
            refd: fp.reference.clone(),
            tag: Some(p.num.clone()),
            clr: p.clearance,
        });
    }
    out
}

/// One obstacle per filled zone polygon and copper layer (r = 0: the polygon is the copper). The zone's own net
/// sees no conflict (the same-net skip in `copper_conflicts`), every other net does.
pub fn zone_fill_items(m: &Model, layers: &[String]) -> Vec<Item> {
    zone_items(m, layers, &|_| true)
}

/// Fill items of the teardrop zones only (`Zone::teardrop`): copper of their net's tracks. `keep(net)`: whether
/// the teardrops of that net stay (their tracks are not ripped).
pub fn teardrop_items(m: &Model, layers: &[String], keep: &dyn Fn(&str) -> bool) -> Vec<Item> {
    zone_items(m, layers, &|z: &crate::model::Zone| z.teardrop && keep(&z.net))
}

/// Separator of the nets in the tag of a net-tie graphic item (`refd == "nettie"`).
pub const NET_TIE_SEP: char = '\u{1f}';

/// Copper graphics (`Model::copper`) as obstacles: `refd` "graphic", or "nettie" (tag: the tied nets joined by
/// `NET_TIE_SEP`; the tied nets may touch it, `copper_conflicts`). They join nothing (`conn::components`).
pub fn copper_items(m: &Model, layers: &[String]) -> Vec<Item> {
    let mut out = vec![];
    for c in &m.copper {
        let Some(li) = layers.iter().position(|x| *x == c.layer) else { continue };
        if c.poly.len() < 3 {
            continue;
        }
        let tie = !c.net_tie.is_empty();
        let item = |shape: Shape| Item {
            shape,
            r: 0.0,
            net: c.net.clone(),
            layer: Some(li),
            kind: Kind::Track,
            refd: if tie { "nettie".into() } else { "graphic".into() },
            tag: if tie { Some(c.net_tie.join(&NET_TIE_SEP.to_string())) } else { None },
            clr: None,
        };
        match big_poly_pieces(&c.poly) {
            Some(pieces) => out.extend(pieces.iter().map(|p| {
                let mut it = item(if p.0.len() >= 3 { Shape::Poly(p.0.clone(), p.1.clone()) } else { Shape::Line(p.0.clone()) });
                if !tie {
                    it.tag = Some(PIECE_TAG.into());
                }
                it
            })),
            None => out.push(item(Shape::Poly(c.poly.clone(), vec![]))),
        }
    }
    out
}

/// `Item::tag` of the pieces of a split copper graphic (`big_poly_pieces`; a net-tie graphic keeps its tie tag).
pub const PIECE_TAG: &str = "\u{1f}piece";

/// Is `it` a piece of a split big copper polygon (`big_poly_pieces`)?
#[inline]
pub fn is_piece(it: &Item) -> bool {
    it.refd == "graphic" && it.tag.as_deref() == Some(PIECE_TAG)
}

/// Pieces of a copper polygon above `geom::BIG_POLY` vertices (`geom::split_poly`): one item each, so that a
/// clearance query, a grid cell or the scorer meets only the pieces near it instead of all vertices of a
/// board-sized graphic (mch2022-badge: 43 756 vertices over the whole outline). A ring that is not simple
/// (self-intersecting, which `split_poly` refuses) is first resolved into simple polygons with holes by an even-odd
/// union (`i_overlay`, the same even-odd rule as `geom::point_in_poly`; its integer snapping moves vertices by
/// < 1e-7 mm on a 150 mm board) and those are split. None for smaller polygons (they stay one exact item) and
/// when the pieces fail the containment check. Memoised by content: obstacles are rebuilt often.
pub fn big_poly_pieces(poly: &[P]) -> Option<std::sync::Arc<Vec<crate::geom::PolyRings>>> {
    use std::sync::{Arc, Mutex};
    type Memo = Vec<(Arc<Vec<P>>, Option<Arc<Vec<crate::geom::PolyRings>>>)>;
    static MEMO: Mutex<Memo> = Mutex::new(Vec::new());
    if poly.len() <= crate::geom::BIG_POLY {
        return None;
    }
    if let Ok(m) = MEMO.lock() {
        if let Some((_, v)) = m.iter().find(|(k, _)| k.as_slice() == poly) {
            return v.clone();
        }
    }
    let v = crate::geom::split_poly(poly, crate::geom::POLY_PIECE)
        .or_else(|| {
            use i_overlay::core::{fill_rule::FillRule, overlay_rule::OverlayRule};
            use i_overlay::float::overlay::FloatOverlay;
            let subj: Vec<Vec<[f64; 2]>> = vec![poly.iter().map(|p| [p.0, p.1]).collect()];
            let clip: Vec<Vec<[f64; 2]>> = vec![];
            let shapes = FloatOverlay::with_subj_and_clip(&subj, &clip).overlay(OverlayRule::Subject, FillRule::EvenOdd);
            let pgs: Vec<crate::geom::PolyRings> = shapes
                .into_iter()
                .filter(|sh| !sh.is_empty())
                .map(|sh| {
                    let mut rs = sh.into_iter().map(|r| r.into_iter().map(|q| (q[0], q[1])).collect::<Vec<P>>());
                    let o = rs.next().unwrap_or_default();
                    (o, rs.collect())
                })
                .collect();
            if pgs.is_empty() {
                return None;
            }
            crate::geom::split_polys(&pgs, crate::geom::POLY_PIECE, &|p| crate::geom::point_in_poly(p, poly))
        })
        .map(Arc::new);
    if let Ok(mut m) = MEMO.lock() {
        if !m.iter().any(|(k, _)| k.as_slice() == poly) {
            if m.len() >= 32 {
                m.remove(0);
            }
            m.push((Arc::new(poly.to_vec()), v.clone()));
        }
    }
    v
}

/// `net` may touch item `it` without a clearance: its own net, or a net tied by a net-tie graphic.
#[inline]
pub fn same_copper(it: &Item, net: &str) -> bool {
    !net.is_empty() && (it.net == net || (it.refd == "nettie" && it.tag.as_deref().map(|t| t.split(NET_TIE_SEP).any(|x| x == net)).unwrap_or(false)))
}

pub fn zone_items(m: &Model, layers: &[String], pick: &dyn Fn(&crate::model::Zone) -> bool) -> Vec<Item> {
    let mut out = vec![];
    for z in m.zones.iter().filter(|z| pick(z)) {
        for (lname, polys) in &z.fills {
            let Some(li) = layers.iter().position(|x| x == lname) else { continue };
            for p in polys {
                if p.outer.len() < 3 {
                    continue;
                }
                out.push(Item {
                    shape: Shape::Poly(p.outer.clone(), p.holes.clone()),
                    r: 0.0,
                    net: z.net.clone(),
                    layer: Some(li),
                    kind: Kind::Track,
                    refd: "zone".into(),
                    tag: Some(z.name.clone()),
                    clr: z.clearance,
                });
            }
        }
    }
    out
}

/// Thermal spokes of through-hole pads on the fill layers of their net's zones (DESIGN-AUTOROUTER section 15,
/// step 5): one obstacle per live spoke, a segment from the pad centre past the thermal gap, as wide as the spoke.
/// Foreign copper then keeps the zone clearance from the spoke, so the fill cannot lose it (`starved_thermal`).
/// A spoke is live when its outer end lies in a filled polygon of the zone on that layer. Needs the thermal fields
/// of the model (`zones[].thermal_width`, `pads[].spoke_angle`); models without them give no items.
pub fn spoke_items(m: &Model, layers: &[String]) -> Vec<Item> {
    let mut out = vec![];
    for z in &m.zones {
        let (Some(tw), Some(tg)) = (z.thermal_width, z.thermal_gap) else { continue };
        if tw <= 0.0 || z.net.is_empty() || z.teardrop {
            continue;
        }
        for fp in &m.footprints {
            for p in fp.pads.iter().filter(|p| p.drill > 0.0 && p.net == z.net) {
                let conn = match p.zone_conn {
                    Some(c) if c >= 0 => c,
                    _ => z.pad_connection.unwrap_or(1),
                };
                if conn != 1 && conn != 3 {
                    continue;
                }
                let Some(ang) = p.spoke_angle else { continue };
                let len = p.w.max(p.h) / 2.0 + tg + tw;
                for (lname, polys) in &z.fills {
                    let Some(li) = layers.iter().position(|x| x == lname) else { continue };
                    if !p.layers.iter().any(|x| x == lname) {
                        continue;
                    }
                    for k in 0..4 {
                        // KiCad: spoke direction = pad orientation + spoke angle + k * 90 deg, counter-clockwise, y down
                        let a = (p.rot + ang + 90.0 * k as f64).to_radians();
                        let end = (p.x + len * a.cos(), p.y - len * a.sin());
                        let live = polys.iter().any(|q| crate::geom::point_in_poly(end, &q.outer) && !q.holes.iter().any(|h| crate::geom::point_in_poly(end, h)));
                        if !live {
                            continue;
                        }
                        out.push(Item { shape: Shape::seg((p.x, p.y), end), r: tw / 2.0, net: z.net.clone(), layer: Some(li), kind: Kind::Track, refd: "spoke".into(), tag: Some(format!("{}.{}", fp.reference, p.num)), clr: z.clearance });
                    }
                }
            }
        }
    }
    out
}

pub enum RipItem<'a> {
    Track(&'a Track),
    Via(&'a Via),
}

#[derive(Clone)]
pub struct Obstacles {
    pub layers: Vec<String>,
    pub items: Vec<Item>,
    trees: Vec<RTree<Entry>>,
    holes: RTree<Entry>,
    pub edge: Vec<Shape>,
    pub inside: Vec<Shape>,
    /// the solid areas of the model's `edge_items` (Margin graphics): no copper inside them. Their rings are in
    /// `edge` too (closed `Shape::Line`s, like the outline's), for the copper-to-edge distance.
    pub edge_solid: Vec<Shape>,
    pub keepouts: Vec<(Vec<Shape>, RuleArea)>,
    pub max_r: f64,
    pub max_clr: f64,
    pub copper_edge: f64,
    pub hole_clearance: f64,
    pub hole_to_hole: f64,
    /// Extra tolerance (mm) of the clearance checks on top of `TOL` (0 by default: routers check exactly). The
    /// arena's guard checks the *written* copper (coordinates truncated to whole nm by `apply::iu`, as pcbnew's
    /// `FromMM`) with `GUARD_SLACK`, so that a router's exactly-legal candidate is not dropped for the nanometre
    /// it lost in writing; KiCad DRC itself accepts clearances up to 0.5 um short.
    pub slack: f64,
}

/// `Obstacles::slack` of the arena guard: truncation moves each written coordinate by at most 1 nm, so two items
/// get at most 2 sqrt(2) nm closer; KiCad 10 DRC accepts a clearance up to 500 nm short (measured with
/// `kicad-cli pcb drc`: a 500 nm deficit passes, 501 nm is a violation).
pub const GUARD_SLACK: f64 = 4e-6;

impl Obstacles {
    pub fn new(m: &Model, rules: &Rules, rip: &dyn Fn(RipItem) -> bool, include_tracks: bool) -> Obstacles {
        Self::with_fills(m, rules, rip, include_tracks, false)
    }

    /// `fills`: also treat the filled zone polygons (model `zones[].fills`) as copper of their own net. A foreign
    /// track or via must then keep the zone clearance (docs/design/DESIGN-AUTOROUTER.md section 9).
    pub fn with_fills(m: &Model, rules: &Rules, rip: &dyn Fn(RipItem) -> bool, include_tracks: bool, fills: bool) -> Obstacles {
        let layers = m.layer_names();
        let mut items = vec![];
        for fp in &m.footprints {
            for p in &fp.pads {
                items.extend(pad_items(fp, p, &layers));
            }
        }
        if fills {
            items.extend(zone_fill_items(m, &layers));
        } else if include_tracks {
            // teardrops go with their net's tracks: kept unless the rip predicate takes that net's (unlocked) tracks
            let keep = |n: &str| !rip(RipItem::Track(&Track { net: n.to_string(), ..Default::default() }));
            items.extend(teardrop_items(m, &layers, &keep));
        }
        items.extend(copper_items(m, &layers));
        items.extend(spoke_items(m, &layers));
        if include_tracks {
            for t in &m.tracks {
                if rip(RipItem::Track(t)) {
                    continue;
                }
                if let Some(li) = layers.iter().position(|x| *x == t.layer) {
                    items.push(Item { shape: track_shape(t), r: t.w / 2.0, net: t.net.clone(), layer: Some(li), kind: Kind::Track, refd: String::new(), clr: None, tag: t.uuid.clone() });
                }
            }
            for v in &m.vias {
                if rip(RipItem::Via(v)) {
                    continue;
                }
                for li in via_layers(&layers, &v.top, &v.bot) {
                    items.push(Item { shape: Shape::Point((v.x, v.y)), r: v.d / 2.0, net: v.net.clone(), layer: Some(li), kind: Kind::Via, refd: String::new(), clr: None, tag: v.uuid.clone() });
                }
                items.push(Item { shape: Shape::Point((v.x, v.y)), r: v.drill / 2.0, net: v.net.clone(), layer: None, kind: Kind::Hole, refd: String::new(), clr: None, tag: v.uuid.clone() });
            }
        }
        let mut edge = vec![];
        let mut inside = vec![];
        for o in &m.outline {
            let mut ring = o.outer.clone();
            ring.push(o.outer[0]);
            edge.push(Shape::Line(ring));
            for h in &o.holes {
                let mut r = h.clone();
                r.push(h[0]);
                edge.push(Shape::Line(r));
            }
            inside.push(Shape::Poly(o.outer.clone(), o.holes.clone()));
        }
        let mut edge_solid = vec![];
        for o in m.edge_items.iter().filter(|o| o.outer.len() >= 3) {
            for r in std::iter::once(&o.outer).chain(o.holes.iter()) {
                let mut ring = r.clone();
                ring.push(r[0]);
                edge.push(Shape::Line(ring));
            }
            edge_solid.push(Shape::Poly(o.outer.clone(), o.holes.clone()));
        }
        let keepouts = m
            .rule_areas
            .iter()
            .map(|ra| (ra.outline.iter().map(|o| Shape::Poly(o.outer.clone(), o.holes.clone())).collect(), ra.clone()))
            .collect();
        let mut ob = Obstacles {
            layers,
            items,
            trees: vec![],
            holes: RTree::new(),
            edge,
            inside,
            edge_solid,
            keepouts,
            max_r: 0.0,
            max_clr: 0.0,
            copper_edge: rules.copper_edge,
            hole_clearance: rules.hole_clearance,
            hole_to_hole: rules.hole_to_hole,
            slack: 0.0,
        };
        ob.max_clr = rules.max_clearance_all().max(rules.hole_clearance).max(rules.hole_to_hole).max(rules.copper_edge);
        ob.build();
        ob
    }

    pub fn build(&mut self) {
        let mut per: Vec<Vec<Entry>> = vec![vec![]; self.layers.len()];
        let mut hs = vec![];
        let mut mr: f64 = 0.0;
        for (i, it) in self.items.iter().enumerate() {
            mr = mr.max(it.r);
            // item clearance overrides (zones, pads) must be inside every query's reach
            self.max_clr = self.max_clr.max(it.clr.unwrap_or(0.0));
            let e = GeomWithData::new(rect_of(&it.shape, 0.0), i);
            match (it.kind, it.layer) {
                (Kind::Hole, _) => hs.push(e),
                (_, Some(l)) => per[l].push(e),
                (_, None) => {}
            }
        }
        self.trees = per.into_iter().map(RTree::bulk_load).collect();
        self.holes = RTree::bulk_load(hs);
        self.max_r = mr;
    }

    pub fn add(&mut self, items: Vec<Item>) {
        self.items.extend(items);
        self.build();
    }

    pub fn layer_index(&self, name: &str) -> Option<usize> {
        self.layers.iter().position(|l| l == name)
    }

    fn near<'a>(&'a self, tree: &'a RTree<Entry>, s: &Shape, reach: f64) -> impl Iterator<Item = &'a Item> + 'a {
        let (x0, y0, x1, y1) = s.bbox();
        let env = AABB::from_corners([x0 - reach, y0 - reach], [x1 + reach, y1 + reach]);
        tree.locate_in_envelope_intersecting(&env).map(move |e| &self.items[e.data])
    }

    /// Items violating clearance against new copper (shape, r, net) on layer `l`.
    pub fn copper_conflicts(&self, s: &Shape, r: f64, net: &str, l: usize, rules: &Rules, clearance: Option<f64>, first: bool) -> Vec<&Item> {
        let mut bad = vec![];
        let reach = r + self.max_r + self.max_clr + TOL;
        for it in self.near(&self.trees[l], s, reach) {
            if same_copper(it, net) {
                continue;
            }
            let c = clearance.unwrap_or_else(|| rules.clr(net, &it.net)).max(it.clr.unwrap_or(0.0));
            if s.distance(&it.shape) - r - it.r < c - TOL - self.slack {
                bad.push(it);
                if first {
                    return bad;
                }
            }
        }
        for it in self.near(&self.holes, s, reach) {
            if !net.is_empty() && it.net == net {
                continue;
            }
            if s.distance(&it.shape) - r - it.r < self.hole_clearance.max(it.clr.unwrap_or(0.0)) - TOL - self.slack {
                bad.push(it);
                if first {
                    return bad;
                }
            }
        }
        bad
    }

    /// New hole vs other copper (hole clearance) and other holes (hole-to-hole).
    pub fn hole_conflicts(&self, c: P, drill_r: f64, net: &str, layers: &[usize]) -> Vec<&Item> {
        let mut bad = vec![];
        let pt = Shape::Point(c);
        let reach = drill_r + self.max_r + self.max_clr + TOL;
        for &l in layers {
            for it in self.near(&self.trees[l], &pt, reach) {
                if same_copper(it, net) {
                    continue;
                }
                if pt.distance(&it.shape) - drill_r - it.r < self.hole_clearance.max(it.clr.unwrap_or(0.0)) - TOL - self.slack {
                    bad.push(it);
                }
            }
        }
        for it in self.near(&self.holes, &pt, reach) {
            // hole-to-hole holds between holes of one net as well (KiCad DRC `hole_to_hole`; section 15, E20);
            // only a hole at the very same spot (the item itself) is exempt
            if it.tag.is_some() && it.net == net && pt.distance(&it.shape) < TOL {
                continue;
            }
            if pt.distance(&it.shape) - drill_r - it.r < self.hole_to_hole - TOL - self.slack {
                bad.push(it);
            }
        }
        bad
    }

    fn inside_pt(&self, p: P) -> bool {
        self.inside.is_empty() || self.inside.iter().any(|s| s.contains(p) || s.distance(&Shape::Point(p)) <= TOL)
    }

    pub fn edge_ok(&self, s: &Shape, r: f64) -> bool {
        if self.edge.is_empty() {
            return true;
        }
        let pts: Vec<P> = match s {
            Shape::Point(p) => vec![*p],
            Shape::Line(v) | Shape::Poly(v, _) => v.clone(),
        };
        if !pts.iter().all(|p| self.inside_pt(*p)) {
            return false;
        }
        // inside a Margin shape: KiCad's distance to it is 0 (a shape crossing its boundary is caught below)
        if self.edge_solid.iter().any(|g| pts.iter().any(|p| g.contains(*p))) {
            return false;
        }
        let d = self.edge.iter().map(|e| e.distance(s)).fold(f64::INFINITY, f64::min);
        d - r >= self.copper_edge - TOL - self.slack
    }

    /// kind: "track" | "via" | "pad" | "footprint"
    pub fn keepout_ok(&self, s: &Shape, r: f64, layer: Option<&str>, kind: &str) -> bool {
        for (gs, ra) in &self.keepouts {
            if let Some(l) = layer {
                if !ra.layers.iter().any(|x| x == l) {
                    continue;
                }
            }
            let flag = match kind {
                "track" => ra.no_tracks,
                "via" => ra.no_vias,
                "pad" => ra.no_pads,
                _ => ra.no_footprints,
            };
            if flag && gs.iter().any(|g| s.distance(g) - r < TOL) {
                return false;
            }
        }
        true
    }

    pub fn check_track(&self, a: P, b: P, w: f64, net: &str, layer: &str, rules: &Rules) -> (bool, Vec<&Item>) {
        let s = Shape::seg(a, b);
        let l = match self.layer_index(layer) {
            Some(l) => l,
            None => return (false, vec![]),
        };
        let bad = self.copper_conflicts(&s, w / 2.0, net, l, rules, rules.clr_override(net, &[a, b], Some(layer)), false);
        let ok = bad.is_empty() && self.edge_ok(&s, w / 2.0) && self.keepout_ok(&s, w / 2.0, Some(layer), "track");
        (ok, bad)
    }

    pub fn check_via(&self, xy: P, d: f64, drill: f64, net: &str, layers: &[usize], rules: &Rules) -> (bool, Vec<&Item>) {
        let s = Shape::Point(xy);
        let mut bad = vec![];
        let c = rules.clr_override(net, &[xy], None);
        for &l in layers {
            bad.extend(self.copper_conflicts(&s, d / 2.0, net, l, rules, c, false));
        }
        bad.extend(self.hole_conflicts(xy, drill / 2.0, net, layers));
        // annular ring (KiCad `annular_width`): a via whose pad is too small for its drill is illegal anywhere
        let ok = bad.is_empty()
            && (d - drill) / 2.0 >= rules.min_annular - TOL - self.slack
            && self.edge_ok(&s, d / 2.0)
            && layers.iter().all(|&l| self.keepout_ok(&s, d / 2.0, Some(&self.layers[l]), "via"));
        (ok, bad)
    }
}

pub fn via_layers(layers: &[String], top: &str, bot: &str) -> Vec<usize> {
    match (layers.iter().position(|l| l == top), layers.iter().position(|l| l == bot)) {
        (Some(a), Some(b)) => (a.min(b)..=a.max(b)).collect(),
        _ => (0..layers.len()).collect(),
    }
}

// ------------------------------------------------------------------------------------------- new copper
#[derive(Clone, Debug, Serialize, Deserialize, PartialEq)]
pub struct Seg {
    pub layer: String,
    pub a: P,
    pub b: P,
    pub w: f64,
}

#[derive(Clone, Debug, Serialize, Deserialize, PartialEq)]
pub struct NewVia {
    pub xy: P,
    pub d: f64,
    pub drill: f64,
    #[serde(default)]
    pub layers: Option<Vec<String>>,
}

#[derive(Clone, Debug, Default, Serialize, Deserialize, PartialEq)]
pub struct NetRoute {
    pub segs: Vec<Seg>,
    pub vias: Vec<NewVia>,
}

pub type Routes = BTreeMap<String, NetRoute>;

#[derive(Clone, Debug, Serialize, Deserialize, PartialEq)]
pub enum Reason {
    Fixed { layer: String, a: P, b: P, hits: Vec<String> },
    FixedVia { xy: P, hits: Vec<String> },
    New { layer: String, other: String },
    NewHole { other: String },
    H2H { other: String },
    /// net has more vias attributed to pad `pad` (key refd:num) than --max-vias-per-pad allows
    PadVias { pad: String, vias: Vec<P> },
}

fn hits(v: &[&Item]) -> Vec<String> {
    v.iter().take(3).map(|i| format!("{:?}:{}:{}", i.kind, i.net, i.refd)).collect()
}

/// Exact clearance check of new copper against fixed copper and each other. {net: reasons} of violators.
pub fn check_new_copper(obs: &Obstacles, routes: &Routes, rules: &Rules) -> BTreeMap<String, Vec<Reason>> {
    let mut bad: BTreeMap<String, Vec<Reason>> = BTreeMap::new();
    let all: Vec<usize> = (0..obs.layers.len()).collect();
    for (net, r) in routes {
        for s in &r.segs {
            let (ok, why) = obs.check_track(s.a, s.b, s.w, net, &s.layer, rules);
            if !ok {
                bad.entry(net.clone()).or_default().push(Reason::Fixed { layer: s.layer.clone(), a: s.a, b: s.b, hits: hits(&why) });
            }
        }
        for v in &r.vias {
            let ls: Vec<usize> = match &v.layers {
                Some(l) => l.iter().filter_map(|x| obs.layer_index(x)).collect(),
                None => all.clone(),
            };
            let (ok, why) = obs.check_via(v.xy, v.d, v.drill, net, &ls, rules);
            if !ok {
                bad.entry(net.clone()).or_default().push(Reason::FixedVia { xy: v.xy, hits: hits(&why) });
            }
        }
    }
    // new vs new
    let mut items: Vec<Item> = vec![];
    for (net, r) in routes {
        for s in &r.segs {
            if let Some(l) = obs.layer_index(&s.layer) {
                items.push(Item { shape: Shape::seg(s.a, s.b), r: s.w / 2.0, net: net.clone(), layer: Some(l), kind: Kind::New, refd: "new".into(), clr: None, tag: None });
            }
        }
        for v in &r.vias {
            let ls: Vec<usize> = match &v.layers {
                Some(l) => l.iter().filter_map(|x| obs.layer_index(x)).collect(),
                None => all.clone(),
            };
            for l in ls {
                items.push(Item { shape: Shape::Point(v.xy), r: v.d / 2.0, net: net.clone(), layer: Some(l), kind: Kind::New, refd: "newvia".into(), clr: None, tag: None });
            }
            items.push(Item { shape: Shape::Point(v.xy), r: v.drill / 2.0, net: net.clone(), layer: None, kind: Kind::Hole, refd: "newvia".into(), clr: None, tag: None });
        }
    }
    if items.is_empty() {
        return bad;
    }
    let maxr = items.iter().map(|i| i.r).fold(0.0, f64::max);
    let nets: Vec<String> = routes.keys().cloned().collect();
    let maxc = rules.max_clearance(nets.iter());
    for l in 0..obs.layers.len() {
        let ks: Vec<usize> = (0..items.len()).filter(|&k| items[k].layer == Some(l)).collect();
        if ks.is_empty() {
            continue;
        }
        let tree = RTree::bulk_load(ks.iter().map(|&k| GeomWithData::new(rect_of(&items[k].shape, 0.0), k)).collect::<Vec<_>>());
        let reach = 2.0 * maxr + maxc + TOL;
        for &k in &ks {
            let a = &items[k];
            let (x0, y0, x1, y1) = a.shape.bbox();
            let env = AABB::from_corners([x0 - reach, y0 - reach], [x1 + reach, y1 + reach]);
            for e in tree.locate_in_envelope_intersecting(&env) {
                let j = e.data;
                if j <= k {
                    continue;
                }
                let b = &items[j];
                if a.net == b.net {
                    continue;
                }
                if a.shape.distance(&b.shape) - a.r - b.r < rules.clr(&a.net, &b.net) - TOL - obs.slack {
                    bad.entry(a.net.clone()).or_default().push(Reason::New { layer: obs.layers[l].clone(), other: b.net.clone() });
                    bad.entry(b.net.clone()).or_default().push(Reason::New { layer: obs.layers[l].clone(), other: a.net.clone() });
                }
            }
        }
    }
    let holes: Vec<usize> = (0..items.len()).filter(|&k| items[k].kind == Kind::Hole).collect();
    if !holes.is_empty() {
        let htree = RTree::bulk_load(holes.iter().map(|&k| GeomWithData::new(rect_of(&items[k].shape, 0.0), k)).collect::<Vec<_>>());
        let reach = 2.0 * maxr + rules.hole_clearance.max(rules.hole_to_hole) + TOL;
        for (k, it) in items.iter().enumerate() {
            let (x0, y0, x1, y1) = it.shape.bbox();
            let env = AABB::from_corners([x0 - reach, y0 - reach], [x1 + reach, y1 + reach]);
            for e in htree.locate_in_envelope_intersecting(&env) {
                let h = &items[e.data];
                if it.kind == Kind::Hole {
                    // hole vs hole: DRC hole_to_hole applies to same-net holes too; the same via is exempt
                    if e.data <= k || (h.net == it.net && h.shape.distance(&it.shape) < TOL) {
                        continue;
                    }
                    if h.shape.distance(&it.shape) - h.r - it.r < rules.hole_to_hole - TOL - obs.slack {
                        bad.entry(h.net.clone()).or_default().push(Reason::H2H { other: it.net.clone() });
                        bad.entry(it.net.clone()).or_default().push(Reason::H2H { other: h.net.clone() });
                    }
                } else {
                    if h.net == it.net {
                        continue;
                    }
                    if h.shape.distance(&it.shape) - h.r - it.r < rules.hole_clearance - TOL - obs.slack {
                        bad.entry(h.net.clone()).or_default().push(Reason::NewHole { other: it.net.clone() });
                        bad.entry(it.net.clone()).or_default().push(Reason::NewHole { other: h.net.clone() });
                    }
                }
            }
        }
    }
    bad
}

#[cfg(test)]
pub mod tests {
    use super::*;
    use crate::config::Config;

    /// synthetic model: 30x30 board, two 0603-like pads on SIG1 and GND, a FAST class
    pub fn syn_model() -> Model {
        let pad = |num: &str, net: &str, x: f64, y: f64| {
            serde_json::json!({"num": num, "net": net, "x": x, "y": y, "w": 0.8, "h": 0.95, "layers": ["F.Cu"], "type": "smd",
                "poly": [[x-0.4,y-0.475],[x+0.4,y-0.475],[x+0.4,y+0.475],[x-0.4,y+0.475]]})
        };
        let j = serde_json::json!({
            "layers": [{"id":0,"name":"F.Cu"},{"id":2,"name":"B.Cu"}],
            "rules": {"copper_edge":0.3,"hole_clearance":0.25,"hole_to_hole":0.25,"min_clearance":0.0,"min_track":0.1,"min_via_d":0.4,"min_drill":0.2},
            "netclasses": {"Default":{"clearance":0.2,"track":0.2,"via_d":0.6,"via_drill":0.3},
                           "FAST":{"clearance":0.15,"track":0.15,"via_d":0.6,"via_drill":0.3}},
            "nets": {"SIG1":{"class":"Default"},"GND":{"class":"Default"},"FAST_A":{"class":"FAST"}},
            "outline": [{"outer": [[0,0],[30,0],[30,30],[0,30]], "holes": []}],
            "outline_bbox": [0,0,30,30],
            "footprints": [{"ref":"R1","x":10,"y":10,"pads":[pad("1","GND",9.175,10.0), pad("2","SIG1",10.825,10.0)]},
                           {"ref":"R2","x":20,"y":10,"pads":[pad("1","SIG1",19.175,10.0), pad("2","FAST_A",20.825,10.0)]}]
        });
        serde_json::from_value(j).unwrap()
    }

    #[test]
    fn obstacles_exact() {
        let m = syn_model();
        let r = Rules::new(&m, &Config::default());
        let ob = Obstacles::new(&m, &r, &|_| false, true);
        let (px, py) = (10.825, 10.0);
        assert!(ob.check_track((px, py), (px + 3.0, py), 0.2, "SIG1", "F.Cu", &r).0);
        let (ok, bad) = ob.check_track((px, py - 2.0), (px, py + 2.0), 0.2, "GND", "F.Cu", &r);
        assert!(!ok && bad.iter().any(|b| b.net == "SIG1"));
        // exact boundary: pad edge + 0.2 clearance + 0.1 half width
        let xe = px + 0.4;
        assert!(ob.check_track((xe + 0.3 + 1e-4, py - 1.), (xe + 0.3 + 1e-4, py + 1.), 0.2, "GND", "F.Cu", &r).0);
        assert!(!ob.check_track((xe + 0.29, py - 1.), (xe + 0.29, py + 1.), 0.2, "GND", "F.Cu", &r).0);
        // copper to edge 0.3
        assert!(!ob.check_track((0.2, 5.), (0.2, 6.), 0.2, "GND", "F.Cu", &r).0);
        assert!(ob.check_track((0.45, 5.), (0.45, 6.), 0.2, "GND", "F.Cu", &r).0);
    }

    /// Margin graphics (`edge_items`) as board edges, as KiCad DRC has them (copper_edge 0.3 here): a 0.2 mm wide
    /// stroke at x = 15 (polygon 14.9..15.1 x 2..28), a filled square 20..24 x 20..24 and an unfilled rectangle
    /// outline (ring 2..8 x 20..26 minus 2.1..7.9 x 20.1..25.9)
    pub fn syn_margin() -> Model {
        let mut m = syn_model();
        let sq = |x0: f64, y0: f64, x1: f64, y1: f64| vec![(x0, y0), (x1, y0), (x1, y1), (x0, y1)];
        m.edge_items = vec![
            crate::model::PolyH { outer: sq(14.9, 2.0, 15.1, 28.0), holes: vec![] },
            crate::model::PolyH { outer: sq(20.0, 20.0, 24.0, 24.0), holes: vec![] },
            crate::model::PolyH { outer: sq(2.0, 20.0, 8.0, 26.0), holes: vec![sq(2.1, 20.1, 7.9, 25.9)] },
        ];
        m
    }

    #[test]
    fn margin_items_are_board_edges() {
        let m = syn_margin();
        let r = Rules::new(&m, &Config::default());
        let ob = Obstacles::new(&m, &r, &|_| false, true);
        let plain = Obstacles::new(&syn_model(), &r, &|_| false, true);
        // crossing the stroke: illegal; legal without the Margin item
        assert!(!ob.check_track((14.0, 5.0), (16.0, 5.0), 0.2, "GND", "F.Cu", &r).0);
        assert!(plain.check_track((14.0, 5.0), (16.0, 5.0), 0.2, "GND", "F.Cu", &r).0);
        // parallel to it: stroke edge 15.1 + 0.3 + 0.1 half width = 15.5 is the limit (on every layer)
        assert!(ob.check_track((15.5 + 1e-4, 5.0), (15.5 + 1e-4, 8.0), 0.2, "GND", "B.Cu", &r).0);
        assert!(!ob.check_track((15.49, 5.0), (15.49, 8.0), 0.2, "GND", "B.Cu", &r).0);
        // beyond the stroke's end (y 2): a track below it passes
        assert!(ob.check_track((14.0, 1.4), (16.0, 1.4), 0.2, "GND", "F.Cu", &r).0);
        // filled square: a via deep inside it is illegal (its boundary is 2 mm away), one outside it legal
        assert!(!ob.check_via((22.0, 22.0), 0.6, 0.3, "GND", &[0, 1], &r).0);
        assert!(plain.check_via((22.0, 22.0), 0.6, 0.3, "GND", &[0, 1], &r).0);
        assert!(ob.check_via((22.0, 25.0), 0.6, 0.3, "GND", &[0, 1], &r).0);
        assert!(!ob.check_via((22.0, 24.5), 0.6, 0.3, "GND", &[0, 1], &r).0);
        // unfilled rectangle: inside its hole is free, its outline is an edge
        assert!(ob.check_via((5.0, 23.0), 0.6, 0.3, "GND", &[0, 1], &r).0);
        assert!(!ob.check_via((2.5, 23.0), 0.6, 0.3, "GND", &[0, 1], &r).0);
        // the guard (check_new_copper) rejects new copper across the Margin line
        let mut routes = Routes::new();
        routes.insert("GND".into(), NetRoute { segs: vec![Seg { layer: "F.Cu".into(), a: (14.0, 5.0), b: (16.0, 5.0), w: 0.2 }], vias: vec![] });
        assert!(!check_new_copper(&ob, &routes, &r).is_empty());
        assert!(check_new_copper(&plain, &routes, &r).is_empty());
    }

    /// GND pour on F.Cu, x 5..8, y 2..4, with a 0.5 mm zone clearance override (net-class rule is 0.2)
    fn syn_with_fill() -> Model {
        let mut m = syn_model();
        m.zones = serde_json::from_value(serde_json::json!([{
            "net": "GND", "layers": ["F.Cu"], "name": "GNDZ",
            "fills": {"F.Cu": [{"outer": [[5.0, 2.0], [8.0, 2.0], [8.0, 4.0], [5.0, 4.0]], "holes": []}]},
            "clearance": 0.5
        }])).unwrap();
        m
    }

    #[test]
    fn zone_fill_is_obstacle_for_foreign_nets_only() {
        let m = syn_with_fill();
        let r = Rules::new(&m, &Config::default());
        // a SIG1 track through the pour is rejected, a GND track on the pour is accepted
        let with = Obstacles::with_fills(&m, &r, &|_| false, true, true);
        assert!(!with.check_track((6.0, 1.0), (6.0, 5.0), 0.2, "SIG1", "F.Cu", &r).0);
        assert!(with.check_track((6.0, 1.0), (6.0, 5.0), 0.2, "GND", "F.Cu", &r).0);
        // without the obstacle mode (the default, `--zone-fills ignore`) the same track is accepted
        let without = Obstacles::new(&m, &r, &|_| false, true);
        assert!(without.check_track((6.0, 1.0), (6.0, 5.0), 0.2, "SIG1", "F.Cu", &r).0);
        // the pour is on F.Cu only
        assert!(with.check_track((6.0, 1.0), (6.0, 5.0), 0.2, "SIG1", "B.Cu", &r).0);
    }

    #[test]
    fn zone_clearance_overrides_net_class() {
        let m = syn_with_fill();
        let r = Rules::new(&m, &Config::default());
        let ob = Obstacles::with_fills(&m, &r, &|_| false, true, true);
        // track centre 0.4 right of the pour edge: gap 0.3 (after half width 0.1) -- ok for the 0.2 net class,
        // too close for the 0.5 zone clearance
        assert!(!ob.check_track((8.4, 2.5), (8.4, 3.5), 0.2, "SIG1", "F.Cu", &r).0);
        // 0.8 away: gap 0.7 >= 0.5
        assert!(ob.check_track((8.8, 2.5), (8.8, 3.5), 0.2, "SIG1", "F.Cu", &r).0);
        // a via of a foreign net too close to the pour is rejected as well
        let (ok, _) = ob.check_via((8.4, 3.0), 0.6, 0.3, "SIG1", &[0, 1], &r);
        assert!(!ok);
    }

    #[test]
    fn via_annular_ring_checked() {
        let mut m = syn_model();
        m.rules.insert("min_annular".into(), 0.2);
        let r = Rules::new(&m, &Config::default());
        let ob = Obstacles::new(&m, &r, &|_| false, true);
        // free spot: a 0.6 / 0.3 via (ring 0.15) is below min_annular 0.2, a 0.7 / 0.3 one is legal
        assert!(!ob.check_via((5.0, 20.0), 0.6, 0.3, "SIG1", &[0, 1], &r).0);
        assert!(ob.check_via((5.0, 20.0), 0.7, 0.3, "SIG1", &[0, 1], &r).0);
        let (d, dr) = r.via("SIG1");
        assert!(ob.check_via((5.0, 20.0), d, dr, "SIG1", &[0, 1], &r).0);
        // the guard path drops the short-ring via
        let mut routes = Routes::new();
        routes.insert("SIG1".into(), NetRoute { segs: vec![], vias: vec![NewVia { xy: (5.0, 20.0), d: 0.6, drill: 0.3, layers: None }] });
        assert!(check_new_copper(&ob, &routes, &r).contains_key("SIG1"));
        // Rules::via keeps the 0.6 pad and shrinks the drill to 0.2 (= min_drill): legal
        assert!(d == 0.6 && (dr - 0.2).abs() < 1e-9, "{d} {dr}");
        let v = &mut routes.get_mut("SIG1").unwrap().vias[0];
        (v.d, v.drill) = (d, dr);
        assert!(check_new_copper(&ob, &routes, &r).is_empty());
    }

    #[test]
    fn thermal_spokes_of_zone_pads_are_obstacles() {
        // J1.1: GND through-hole pad (1.6 mm, drill 0.8) at (15, 20); GND pour on B.Cu around it (x 10..20, y 15..25),
        // thermal gap 0.3, spoke width 0.4, spokes at 0/90/180/270. A SIG1 track on B.Cu crossing the right spoke
        // 1.2 mm from the pad centre is rejected; the same track on F.Cu, or a diagonal one between two spokes, is not.
        let mut m = syn_model();
        m.footprints.push(serde_json::from_value(serde_json::json!({"ref": "J1", "x": 15.0, "y": 20.0, "pads": [
            {"num": "1", "net": "GND", "x": 15.0, "y": 20.0, "w": 1.6, "h": 1.6, "layers": ["F.Cu", "B.Cu"], "type": "pth", "drill": 0.8, "spoke_angle": 90.0, "zone_conn": -1}]})).unwrap());
        m.zones = serde_json::from_value(serde_json::json!([{
            "net": "GND", "layers": ["B.Cu"], "name": "GNDZ", "thermal_gap": 0.3, "thermal_width": 0.4, "pad_connection": 1,
            "fills": {"B.Cu": [{"outer": [[10.0, 15.0], [20.0, 15.0], [20.0, 25.0], [10.0, 25.0]], "holes": [[[12.9, 19.0], [13.6, 19.0], [13.6, 21.0], [12.9, 21.0]]]}]}
        }])).unwrap();
        let r = Rules::new(&m, &Config::default());
        let ob = Obstacles::new(&m, &r, &|_| false, true);
        // the left spoke ends at x = 15 - 1.5 = 13.5, inside the hole of the fill: dead, so three spokes
        let spokes: Vec<&Item> = ob.items.iter().filter(|i| i.refd == "spoke").collect();
        assert_eq!(spokes.len(), 3, "{spokes:?}");
        assert!(spokes.iter().all(|i| i.net == "GND" && i.layer == Some(1) && (i.r - 0.2).abs() < 1e-9));
        assert!(!ob.check_track((16.2, 19.0), (16.2, 21.0), 0.2, "SIG1", "B.Cu", &r).0, "a track across the right spoke must be rejected");
        assert!(ob.check_track((16.2, 19.0), (16.2, 21.0), 0.2, "SIG1", "F.Cu", &r).0, "no spoke on F.Cu");
        assert!(ob.check_track((16.3, 18.0), (17.3, 19.0), 0.2, "SIG1", "B.Cu", &r).0, "between two spokes");
        // across the dead left spoke: free
        assert!(ob.check_track((13.3, 19.2), (13.3, 20.8), 0.2, "SIG1", "B.Cu", &r).0);
        // the zone's own net is not blocked by its spokes; a foreign via on a spoke is
        assert!(ob.check_track((16.2, 19.0), (16.2, 21.0), 0.2, "GND", "B.Cu", &r).0);
        assert!(!ob.check_via((16.3, 20.0), 0.6, 0.3, "SIG1", &[0, 1], &r).0);
        // a pad with a solid zone connection has no spokes; a model without the thermal fields has none either
        m.footprints.last_mut().unwrap().pads[0].zone_conn = Some(2);
        assert!(spoke_items(&m, &m.layer_names()).is_empty());
        m.footprints.last_mut().unwrap().pads[0].zone_conn = Some(-1);
        m.zones[0].thermal_width = None;
        assert!(spoke_items(&m, &m.layer_names()).is_empty());
    }

    /// The `make_graphic_stress.py` band: a serpentine strip `inset` inside the bbox, outer wave forward, inner
    /// wave back; its inner wave overlaps itself at the four corners (a ring that is not simple).
    fn stress_band(n: usize, (x0, y0, x1, y1): (f64, f64, f64, f64)) -> Vec<P> {
        let per = 2.0 * (x1 - x0) + 2.0 * (y1 - y0);
        let at = |t: f64| -> (P, P) {
            if t < x1 - x0 { return ((x0 + t, y0), (0.0, 1.0)); }
            let t = t - (x1 - x0);
            if t < y1 - y0 { return ((x1, y0 + t), (-1.0, 0.0)); }
            let t = t - (y1 - y0);
            if t < x1 - x0 { return ((x1 - t, y1), (0.0, -1.0)); }
            let t = t - (x1 - x0);
            ((x0, y1 - t), (1.0, 0.0))
        };
        let (mut o, mut inn) = (vec![], vec![]);
        let k = n / 2;
        for i in 0..k {
            let t = per * i as f64 / k as f64;
            let ((px, py), (nx, ny)) = at(t);
            let s = 0.1 * (std::f64::consts::TAU * t / 0.4).sin() + 0.1;
            let r6 = |v: f64| (v * 1e6).round() / 1e6;
            o.push((r6(px + nx * s), r6(py + ny * s)));
            inn.push((r6(px + nx * (s + 0.15)), r6(py + ny * (s + 0.15))));
        }
        inn.reverse();
        o.extend(inn);
        o
    }

    /// A board-sized copper graphic above BIG_POLY vertices becomes many small piece items with the clearance
    /// verdicts of the whole polygon: random tracks and vias near the band, inside it and far from it get the same
    /// conflict answer as against the unsplit polygon (also for the self-intersecting stress band).
    #[test]
    fn big_copper_graphic_is_split_exactly() {
        let mut m = syn_model();
        let band = stress_band(8000, (0.6, 0.6, 29.4, 29.4));
        m.copper = vec![crate::model::CopperShape { net: String::new(), layer: "F.Cu".into(), poly: band.clone(), reference: "N2".into(), net_tie: vec![] }];
        let r = Rules::new(&m, &Config::default());
        let ob = Obstacles::new(&m, &r, &|_| false, true);
        let pieces: Vec<&Item> = ob.items.iter().filter(|i| i.refd == "graphic").collect();
        assert!(pieces.len() > 50 && pieces.iter().all(|i| is_piece(i)), "{} pieces", pieces.len());
        let biggest = pieces.iter().map(|i| match &i.shape { Shape::Poly(o, h) => o.len() + h.iter().map(|x| x.len()).sum::<usize>(), Shape::Line(v) => v.len(), _ => 1 }).max().unwrap();
        assert!(biggest <= 3 * crate::geom::POLY_PIECE, "biggest piece {biggest}");
        let whole = Shape::Poly(band.clone(), vec![]);
        let mut rng = 0x1234_5678_9abc_def1u64;
        let mut rnd = || { rng ^= rng << 13; rng ^= rng >> 7; rng ^= rng << 17; (rng >> 11) as f64 / (1u64 << 53) as f64 };
        let mut hits = 0;
        for q in 0..3000 {
            let v = band[(rnd() * band.len() as f64) as usize % band.len()];
            let (x, y) = if q % 4 == 0 { (1.0 + 28.0 * rnd(), 1.0 + 28.0 * rnd()) } else { (v.0 + 1.0 * (rnd() - 0.5), v.1 + 1.0 * (rnd() - 0.5)) };
            let th = rnd() * std::f64::consts::TAU;
            let l = 0.5 * rnd();
            let (a, b) = ((x, y), (x + l * th.cos(), y + l * th.sin()));
            let s = Shape::seg(a, b);
            let want = whole.distance(&s);
            let got = pieces.iter().map(|i| i.shape.distance(&s)).fold(f64::INFINITY, f64::min);
            assert!((want - got).abs() < 1e-6, "query {q}: {want} vs {got}");
            let want_bad = want - 0.1 < 0.2 - TOL;
            let bad = ob.copper_conflicts(&s, 0.1, "SIG1", 0, &r, None, false).iter().any(|i| i.refd == "graphic");
            if (want - 0.3).abs() > 1e-5 {
                assert_eq!(bad, want_bad, "query {q}: distance {want}");
            }
            hits += bad as usize;
        }
        assert!(hits > 300, "{hits} conflicts");
        // small graphics stay one exact item
        let mut m2 = syn_model();
        m2.copper = vec![crate::model::CopperShape { net: String::new(), layer: "F.Cu".into(), poly: stress_band(1000, (0.6, 0.6, 29.4, 29.4)), reference: "N2".into(), net_tie: vec![] }];
        let ob2 = Obstacles::new(&m2, &r, &|_| false, true);
        let g: Vec<&Item> = ob2.items.iter().filter(|i| i.refd == "graphic").collect();
        assert!(g.len() == 1 && g[0].tag.is_none() && matches!(&g[0].shape, Shape::Poly(o, _) if o.len() == 1000));
    }

    #[test]
    fn hole_to_hole_holds_within_one_net() {
        // an existing SIG1 via at (15, 10): a new SIG1 via 0.4 mm away (holes 0.3: gap 0.1 < 0.25) is rejected,
        // one 0.6 mm away is accepted; copper of the same net never conflicts
        let mut m = syn_model();
        m.vias.push(crate::model::Via { net: "SIG1".into(), x: 15.0, y: 10.0, d: 0.6, drill: 0.3, kind: "through".into(), top: "F.Cu".into(), bot: "B.Cu".into(), locked: false, uuid: Some("v1".into()) });
        let r = Rules::new(&m, &Config::default());
        let ob = Obstacles::new(&m, &r, &|_| false, true);
        assert!(!ob.check_via((15.4, 10.0), 0.6, 0.3, "SIG1", &[0, 1], &r).0);
        assert!(ob.check_via((15.6, 10.0), 0.6, 0.3, "SIG1", &[0, 1], &r).0);
    }

    #[test]
    fn new_copper_checks() {
        let m = syn_model();
        let r = Rules::new(&m, &Config::default());
        let ob = Obstacles::new(&m, &r, &|_| false, true);
        let mut routes = Routes::new();
        routes.insert("SIG1".into(), NetRoute { segs: vec![Seg { layer: "F.Cu".into(), a: (10.825, 10.0), b: (19.175, 10.0), w: 0.2 }], vias: vec![] });
        assert!(check_new_copper(&ob, &routes, &r).is_empty());
        // a parallel GND track 0.35 away (needs 0.2 + 0.2 = 0.4): net-net violation
        routes.insert("GND".into(), NetRoute { segs: vec![Seg { layer: "F.Cu".into(), a: (12.0, 10.35), b: (18.0, 10.35), w: 0.2 }], vias: vec![] });
        let bad = check_new_copper(&ob, &routes, &r);
        assert!(bad.contains_key("GND") && bad.contains_key("SIG1"));
        // two vias of different nets too close: hole-to-hole and copper
        let mut v = Routes::new();
        v.insert("A".into(), NetRoute { segs: vec![], vias: vec![NewVia { xy: (5., 20.), d: 0.6, drill: 0.3, layers: None }] });
        v.insert("B".into(), NetRoute { segs: vec![], vias: vec![NewVia { xy: (5.5, 20.), d: 0.6, drill: 0.3, layers: None }] });
        let bad = check_new_copper(&ob, &v, &r);
        assert!(bad["A"].iter().any(|x| matches!(x, Reason::H2H { .. })));
    }
}
