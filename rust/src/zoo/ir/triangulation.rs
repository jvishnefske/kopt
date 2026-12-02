//! IR: per routing layer a constrained Delaunay triangulation (CDT) of the board's obstacle features: the
//! substrate of rubber-band sketches / topological routing (Dai, Dayan, Staepelaere; TopoR-like routers).
//!
//! * **Vertices** (per layer, sorted by their nm-snapped coordinates, so the numbering never depends on hash
//!   order): pad centres and polygon corners, round pad / via centres, existing track end points and bends (arcs
//!   as sampled by the obstacle model), holes (on every layer), board outline vertices, vertices of track
//!   keepouts on that layer, and through-via candidate sites (below). One vertex can carry several features
//!   (`Vert::feats`).
//! * **Constraint edges**: polygon pad sides, existing track segments, outline and keepout rings. A constraint
//!   that would cross an earlier one (overlapping copper) is skipped and counted (`LayerTri::skipped`).
//! * **Triangles** are CCW (`cross > 0` in board coordinates); `tri.e[k]` is the edge from `v[k]` to
//!   `v[(k+1)%3]`. `outside`: centroid off the board; `owner`: centroid inside copper of one net (that net may
//!   pass), of several nets or a track keepout (`Blocked`).
//! * **Capacity** of an edge: how many tracks of the board's default width `w` and clearance `c` cross it. From
//!   each end the free part of the edge starts where the end's features are cleared (`Edge::off`, exact
//!   distances to the feature shapes: clearance + w/2, copper-to-edge at the outline, hole clearance at holes;
//!   a free via site needs (w + c)/2); capacity = floor((len - off0 - off1) / (w + c)) + 1, 0 when the free part
//!   is empty or both ends belong to one feature (a pad side, a track).
//! * **Dual graph**: triangles as nodes, shared edges as arcs (`LayerTri::neighbors`, `dual_path`);
//!   **point location** `LayerTri::locate` (deterministic: lowest triangle index containing the point).
//! * **Through-via sites** (`Triangulation::sites`): triangle centroids and edge midpoints of free triangles of
//!   every layer, plus pad centres (via in pad, usable by the pad's net only: `site_net`), kept where the
//!   default via (`rules.via("")`) passes `Obstacles::check_via` on all copper layers, thinned greedily to one
//!   per via diameter (pad sites first, then by margin). They are vertices of every layer's triangulation
//!   (`site_vert[layer][site]`). None when the board's rules do not allow through vias.
//!
//! Approximations: capacity is measured along the edge (an oblique crossing needs more than its share), and only
//! the edge's two end features count (copper bulging into the middle of a long edge is not seen). Routers must
//! check realised copper exactly (`check_new_copper`).

use std::cmp::Reverse;
use std::collections::{BTreeMap, BTreeSet, BinaryHeap, HashMap};

use rayon::prelude::*;
use rstar::{primitives::GeomWithData, primitives::Rectangle, RTree, AABB};
use spade::{ConstrainedDelaunayTriangulation, Point2, Triangulation as _};

use crate::geom::{dist, Shape, P};
use crate::obstacles::{Kind as ItemKind, Obstacles};
use crate::rules::Rules;
use crate::zoo::ir::obstacles::ObsParams;
use crate::zoo::{Board, Ctx, Ir};

pub const NONE: usize = usize::MAX;

#[derive(Clone, Debug, PartialEq)]
pub struct TriParams {
    /// routing layers (copper layer names), in order
    pub layers: Vec<String>,
    pub obs: ObsParams,
    /// add through-via candidate sites as vertices
    pub via_sites: bool,
}

impl TriParams {
    pub fn new(layers: Vec<String>) -> TriParams {
        TriParams {
            layers,
            obs: ObsParams::default(),
            via_sites: true,
        }
    }
}

/// What a vertex stands for.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord)]
pub enum Feat {
    /// `Obstacles::items[i]` (pad, track, via, spoke, or a hole: on every layer)
    Item(usize),
    /// vertex `k` of outline ring `ring` (`Obstacles::edge[ring]`)
    Edge { ring: usize, k: usize },
    /// a vertex of polygon `poly` of track keepout `area` (`Obstacles::keepouts[area]`)
    Keepout { area: usize, poly: usize },
    /// through-via candidate `Triangulation::sites[i]`
    Site(usize),
}

#[derive(Clone, Debug)]
pub struct Vert {
    pub p: P,
    pub feats: Vec<Feat>,
}

impl Vert {
    pub fn site(&self) -> Option<usize> {
        self.feats.iter().find_map(|f| {
            if let Feat::Site(s) = f {
                Some(*s)
            } else {
                None
            }
        })
    }
    pub fn items(&self) -> impl Iterator<Item = usize> + '_ {
        self.feats.iter().filter_map(|f| {
            if let Feat::Item(i) = f {
                Some(*i)
            } else {
                None
            }
        })
    }
}

#[derive(Clone, Debug)]
pub struct Edge {
    /// end vertices, `v[0] < v[1]`
    pub v: [usize; 2],
    /// the triangles on both sides (`NONE` on the hull)
    pub tri: [usize; 2],
    pub constraint: bool,
    pub len: f64,
    /// distance along the edge from `v[k]` where a default track centre clears `v[k]`'s features (inf: never)
    pub off: [f64; 2],
    /// tracks of the default width + clearance that fit across the edge
    pub cap: u32,
}

impl Edge {
    /// the end of this edge that is not `v` (NONE when `v` is not an end)
    pub fn other(&self, v: usize) -> usize {
        if self.v[0] == v {
            self.v[1]
        } else if self.v[1] == v {
            self.v[0]
        } else {
            NONE
        }
    }
    pub fn across(&self, t: usize) -> usize {
        if self.tri[0] == t {
            self.tri[1]
        } else {
            self.tri[0]
        }
    }
}

#[derive(Clone, Debug, PartialEq, Eq)]
pub enum Owner {
    Free,
    /// inside copper of this net
    Net(String),
    /// inside copper of several nets, or in a track keepout
    Blocked,
}

#[derive(Clone, Debug)]
pub struct Tri {
    /// CCW vertices
    pub v: [usize; 3],
    /// `e[k]` joins `v[k]` and `v[(k+1)%3]`
    pub e: [usize; 3],
    pub outside: bool,
    pub owner: Owner,
}

type TriEntry = GeomWithData<Rectangle<[f64; 2]>, usize>;

pub struct LayerTri {
    pub layer: String,
    /// index of the layer in `Obstacles::layers`
    pub li: usize,
    pub verts: Vec<Vert>,
    pub edges: Vec<Edge>,
    pub tris: Vec<Tri>,
    /// triangles around each vertex (ascending)
    pub vert_tris: Vec<Vec<usize>>,
    /// constraint edges not added because they cross an earlier constraint
    pub skipped: usize,
    tree: RTree<TriEntry>,
}

pub fn cross(o: P, a: P, b: P) -> f64 {
    (a.0 - o.0) * (b.1 - o.1) - (a.1 - o.1) * (b.0 - o.0)
}

fn key(p: P) -> (i64, i64) {
    ((p.0 * 1e6).round() as i64, (p.1 * 1e6).round() as i64)
}

impl LayerTri {
    pub fn centroid(&self, t: usize) -> P {
        let v = self.tris[t].v.map(|i| self.verts[i].p);
        (
            (v[0].0 + v[1].0 + v[2].0) / 3.0,
            (v[0].1 + v[1].1 + v[2].1) / 3.0,
        )
    }

    pub fn area(&self, t: usize) -> f64 {
        let v = self.tris[t].v.map(|i| self.verts[i].p);
        cross(v[0], v[1], v[2]) / 2.0
    }

    /// The triangle containing `p` (on an edge or vertex: the lowest index of those touching it).
    pub fn locate(&self, p: P) -> Option<usize> {
        let mut best = NONE;
        for e in self
            .tree
            .locate_in_envelope_intersecting(&AABB::from_point([p.0, p.1]))
        {
            let t = e.data;
            let v = self.tris[t].v.map(|i| self.verts[i].p);
            let tol = -1e-12 * (1.0 + dist(v[0], v[1]) + dist(v[1], v[2]));
            if cross(v[0], v[1], p) >= tol
                && cross(v[1], v[2], p) >= tol
                && cross(v[2], v[0], p) >= tol
                && t < best
            {
                best = t;
            }
        }
        (best != NONE).then_some(best)
    }

    /// Dual-graph arcs of triangle `t`: (edge, neighbouring triangle) for each inner edge.
    pub fn neighbors(&self, t: usize) -> impl Iterator<Item = (usize, usize)> + '_ {
        self.tris[t].e.iter().filter_map(move |&e| {
            let o = self.edges[e].across(t);
            (o != NONE).then_some((e, o))
        })
    }

    /// May a track of `net` (None: a net of its own) occupy triangle `t`?
    pub fn passable(&self, t: usize, net: Option<&str>) -> bool {
        let tr = &self.tris[t];
        !tr.outside
            && match &tr.owner {
                Owner::Free => true,
                Owner::Net(n) => Some(n.as_str()) == net,
                Owner::Blocked => false,
            }
    }

    /// Shortest triangle sequence (by centroid distance; deterministic) from the triangle of `a` to the triangle
    /// of `b` through passable triangles and edges of capacity >= `min_cap`.
    pub fn dual_path(&self, a: P, b: P, net: Option<&str>, min_cap: u32) -> Option<Vec<usize>> {
        let (s, g) = (self.locate(a)?, self.locate(b)?);
        if !self.passable(s, net) || !self.passable(g, net) {
            return None;
        }
        let mut d = vec![f64::INFINITY; self.tris.len()];
        let mut prev = vec![NONE; self.tris.len()];
        let mut heap = BinaryHeap::new();
        d[s] = 0.0;
        heap.push(Reverse((0u64, s)));
        while let Some(Reverse((_, t))) = heap.pop() {
            if t == g {
                let mut p = vec![g];
                while prev[*p.last().unwrap()] != NONE {
                    p.push(prev[*p.last().unwrap()]);
                }
                p.reverse();
                return Some(p);
            }
            let ct = self.centroid(t);
            for (e, o) in self.neighbors(t) {
                if self.edges[e].cap < min_cap || !self.passable(o, net) {
                    continue;
                }
                let nd = d[t] + dist(ct, self.centroid(o));
                if nd < d[o] {
                    d[o] = nd;
                    prev[o] = t;
                    heap.push(Reverse(((nd * 1e6) as u64, o)));
                }
            }
        }
        None
    }

    /// Local index k of vertex `v` in triangle `t` (NONE if absent).
    pub fn local_v(&self, t: usize, v: usize) -> usize {
        self.tris[t].v.iter().position(|&x| x == v).unwrap_or(NONE)
    }

    /// Local index k of edge `e` in triangle `t` (NONE if absent).
    pub fn local_e(&self, t: usize, e: usize) -> usize {
        self.tris[t].e.iter().position(|&x| x == e).unwrap_or(NONE)
    }

    /// Point at distance `s` along edge `e` from `v[0]`.
    pub fn at(&self, e: usize, s: f64) -> P {
        let ed = &self.edges[e];
        let (a, b) = (self.verts[ed.v[0]].p, self.verts[ed.v[1]].p);
        let t = if ed.len > 0.0 { s / ed.len } else { 0.0 };
        (a.0 + t * (b.0 - a.0), a.1 + t * (b.1 - a.1))
    }
}

/// Capacity of a free length `free` for tracks of width `w` at clearance `c`.
pub fn capacity(free: f64, w: f64, c: f64) -> u32 {
    if !free.is_finite() || free < -1e-9 || w + c <= 0.0 {
        0
    } else {
        ((free.max(0.0) / (w + c) + 1e-9).floor() as u64 + 1).min(u32::MAX as u64) as u32
    }
}

pub struct Triangulation {
    pub layers: Vec<LayerTri>,
    /// default track width and clearance the capacities are measured for
    pub width: f64,
    pub clearance: f64,
    /// default via (diameter, drill)
    pub via: (f64, f64),
    /// through-via candidate sites
    pub sites: Vec<P>,
    /// `Some(net)`: a via-in-pad site only that net may use
    pub site_net: Vec<Option<String>>,
    /// vertex of site s in layer l: `site_vert[l][s]`
    pub site_vert: Vec<Vec<usize>>,
}

impl Triangulation {
    pub fn layer(&self, name: &str) -> Option<&LayerTri> {
        self.layers.iter().find(|l| l.layer == name)
    }
}

/// Feature sets of one layer: vertices (by nm key) and constraint edges.
struct Feats {
    pts: BTreeMap<(i64, i64), (P, Vec<Feat>)>,
    cons: BTreeSet<((i64, i64), (i64, i64))>,
}

impl Feats {
    fn add(&mut self, p: P, f: Feat) -> (i64, i64) {
        let k = key(p);
        let e = self.pts.entry(k).or_insert((p, vec![]));
        if !e.1.contains(&f) {
            e.1.push(f);
        }
        k
    }
    fn con(&mut self, a: (i64, i64), b: (i64, i64)) {
        if a != b {
            self.cons.insert((a.min(b), a.max(b)));
        }
    }
    fn ring(&mut self, pts: &[P], f: impl Fn(usize) -> Feat, closed: bool) {
        let ks: Vec<(i64, i64)> = pts
            .iter()
            .enumerate()
            .map(|(i, &p)| self.add(p, f(i)))
            .collect();
        for w in ks.windows(2) {
            self.con(w[0], w[1]);
        }
        if closed && ks.len() > 2 {
            self.con(ks[ks.len() - 1], ks[0]);
        }
    }
}

fn layer_feats(obs: &Obstacles, li: usize) -> Feats {
    let mut f = Feats {
        pts: BTreeMap::new(),
        cons: BTreeSet::new(),
    };
    for (i, it) in obs.items.iter().enumerate() {
        let on = it.kind == ItemKind::Hole || it.layer == Some(li);
        if !on {
            continue;
        }
        match &it.shape {
            Shape::Point(p) => {
                f.add(*p, Feat::Item(i));
            }
            Shape::Line(v) => f.ring(v, |_| Feat::Item(i), false),
            Shape::Poly(outer, holes) => {
                f.ring(outer, |_| Feat::Item(i), true);
                for h in holes {
                    f.ring(h, |_| Feat::Item(i), true);
                }
                let c = it.shape.centroid();
                if it.shape.contains(c) {
                    f.add(c, Feat::Item(i));
                }
            }
        }
    }
    for (ring, e) in obs.edge.iter().enumerate() {
        if let Shape::Line(v) = e {
            // closed ring with the first point repeated at the end
            let n = if v.len() > 1 && v[0] == v[v.len() - 1] {
                v.len() - 1
            } else {
                v.len()
            };
            f.ring(&v[..n], |k| Feat::Edge { ring, k }, true);
        }
    }
    let lname = &obs.layers[li];
    for (area, (gs, ra)) in obs.keepouts.iter().enumerate() {
        if !ra.no_tracks || !(ra.layers.is_empty() || ra.layers.iter().any(|x| x == lname)) {
            continue;
        }
        for (poly, g) in gs.iter().enumerate() {
            if let Shape::Poly(outer, holes) = g {
                f.ring(outer, |_| Feat::Keepout { area, poly }, true);
                for h in holes {
                    f.ring(h, |_| Feat::Keepout { area, poly }, true);
                }
            }
        }
    }
    f
}

/// The CDT of one feature set: (verts, tris CCW, constraint pairs, skipped constraints). Deterministic: vertices in
/// key order, constraints in key order, triangles sorted by their vertex triple.
fn cdt(f: &Feats) -> (Vec<Vert>, Vec<[usize; 3]>, BTreeSet<(usize, usize)>, usize) {
    let verts: Vec<Vert> = f
        .pts
        .values()
        .map(|(p, fs)| Vert {
            p: *p,
            feats: fs.clone(),
        })
        .collect();
    let idx: HashMap<(i64, i64), usize> = f.pts.keys().enumerate().map(|(i, k)| (*k, i)).collect();
    if verts.len() < 3 {
        return (verts, vec![], BTreeSet::new(), 0);
    }
    let pts: Vec<Point2<f64>> = verts.iter().map(|v| Point2::new(v.p.0, v.p.1)).collect();
    let Ok(mut t) = ConstrainedDelaunayTriangulation::<Point2<f64>>::bulk_load(pts) else {
        return (verts, vec![], BTreeSet::new(), 0);
    };
    // handle -> my index (by position) and back
    let mut mine = vec![NONE; t.num_vertices()];
    let mut handle = vec![None; verts.len()];
    for v in t.vertices() {
        let p = v.position();
        if let Some(&i) = idx.get(&key((p.x, p.y))) {
            mine[v.fix().index()] = i;
            handle[i] = Some(v.fix());
        }
    }
    let mut skipped = 0;
    for (a, b) in &f.cons {
        let (Some(&ia), Some(&ib)) = (idx.get(a), idx.get(b)) else {
            continue;
        };
        let (Some(ha), Some(hb)) = (handle[ia], handle[ib]) else {
            continue;
        };
        if t.try_add_constraint(ha, hb).is_empty() {
            skipped += 1;
        }
    }
    let mut cons = BTreeSet::new();
    for e in t.undirected_edges() {
        if t.is_constraint_edge(e.fix()) {
            let [a, b] = e.vertices().map(|v| mine[v.fix().index()]);
            if a != NONE && b != NONE {
                cons.insert((a.min(b), a.max(b)));
            }
        }
    }
    let mut tris: Vec<[usize; 3]> = vec![];
    for fc in t.inner_faces() {
        let mut v = fc.vertices().map(|h| mine[h.fix().index()]);
        if v.contains(&NONE) {
            continue;
        }
        // canonical: smallest vertex first, CCW
        let (a, b, c) = (verts[v[0]].p, verts[v[1]].p, verts[v[2]].p);
        let cr = cross(a, b, c);
        if cr == 0.0 {
            continue;
        }
        if cr < 0.0 {
            v.swap(1, 2);
        }
        let m = (0..3).min_by_key(|&k| v[k]).unwrap();
        tris.push([v[m], v[(m + 1) % 3], v[(m + 2) % 3]]);
    }
    tris.sort();
    (verts, tris, cons, skipped)
}

fn owner_of(obs: &Obstacles, li: usize, tree: &RTree<TriEntry>, c: P) -> Owner {
    let mut nets: BTreeSet<&str> = BTreeSet::new();
    let pt = Shape::Point(c);
    for e in tree.locate_in_envelope_intersecting(&AABB::from_point([c.0, c.1])) {
        let it = &obs.items[e.data];
        let inside = match &it.shape {
            Shape::Poly(..) => it.shape.contains(c),
            s => s.distance(&pt) < it.r - 1e-9,
        };
        if inside {
            nets.insert(it.net.as_str());
        }
    }
    let lname = &obs.layers[li];
    for (gs, ra) in &obs.keepouts {
        if ra.no_tracks
            && (ra.layers.is_empty() || ra.layers.iter().any(|x| x == lname))
            && gs.iter().any(|g| g.contains(c))
        {
            return Owner::Blocked;
        }
    }
    match nets.len() {
        0 => Owner::Free,
        1 if !nets.iter().next().unwrap().is_empty() => {
            Owner::Net(nets.iter().next().unwrap().to_string())
        }
        _ => Owner::Blocked,
    }
}

struct Need<'a> {
    obs: &'a Obstacles,
    rules: &'a Rules,
    w: f64,
    c: f64,
}

impl Need<'_> {
    /// Along-edge distance from `a` (towards `b`) where a track centre of width w clears feature `f` at `a`.
    fn off(&self, f: Feat, a: P, b: P, len: f64) -> f64 {
        let o = self.obs;
        let (shape, r, need): (Shape, f64, f64) = match f {
            Feat::Site(_) => return (self.w + self.c) / 2.0,
            Feat::Item(i) => {
                let it = &o.items[i];
                let need = if it.kind == ItemKind::Hole {
                    o.hole_clearance
                } else {
                    self.rules
                        .clearance(Some(""), Some(it.net.as_str()))
                        .max(it.clr.unwrap_or(0.0))
                };
                if let Shape::Point(p) = it.shape {
                    if dist(p, a) < 1e-9 {
                        return need + it.r + self.w / 2.0;
                    }
                }
                (it.shape.clone(), it.r, need + self.w / 2.0)
            }
            Feat::Edge { ring, k } => {
                let Shape::Line(v) = &o.edge[ring] else {
                    return 0.0;
                };
                let n = if v.len() > 1 && v[0] == v[v.len() - 1] {
                    v.len() - 1
                } else {
                    v.len()
                };
                let loc = vec![v[(k + n - 1) % n], v[k], v[(k + 1) % n]];
                (Shape::Line(loc), 0.0, o.copper_edge + self.w / 2.0)
            }
            Feat::Keepout { area, poly } => {
                (o.keepouts[area].0[poly].clone(), 0.0, self.w / 2.0 + 1e-6)
            }
        };
        let gap = |s: f64| {
            let t = if len > 0.0 { s / len } else { 0.0 };
            shape.distance(&Shape::Point((
                a.0 + t * (b.0 - a.0),
                a.1 + t * (b.1 - a.1),
            ))) - r
                - need
        };
        if gap(0.0) >= 0.0 {
            return 0.0;
        }
        if gap(len) < 0.0 {
            return f64::INFINITY;
        }
        let (mut lo, mut hi) = (0.0, len);
        for _ in 0..30 {
            let m = 0.5 * (lo + hi);
            if gap(m) >= 0.0 {
                hi = m;
            } else {
                lo = m;
            }
            if hi - lo < 1e-7 {
                break;
            }
        }
        hi
    }
}

/// Build one layer (without capacities when `caps` is false: the first pass for the via sites).
fn build_layer(
    obs: &Obstacles,
    rules: &Rules,
    li: usize,
    sites: &[P],
    site_net: &[Option<String>],
    w: f64,
    c: f64,
    caps: bool,
) -> LayerTri {
    let mut f = layer_feats(obs, li);
    for (s, &p) in sites.iter().enumerate() {
        let _ = &site_net[s];
        f.add(p, Feat::Site(s));
    }
    let (verts, raw, cons, skipped) = cdt(&f);
    // edges in the order they are met in the sorted triangles
    let mut emap: BTreeMap<(usize, usize), usize> = BTreeMap::new();
    let mut edges: Vec<Edge> = vec![];
    let mut tris: Vec<Tri> = vec![];
    for (ti, v) in raw.iter().enumerate() {
        let mut es = [NONE; 3];
        for k in 0..3 {
            let (a, b) = (v[k], v[(k + 1) % 3]);
            let kk = (a.min(b), a.max(b));
            let ei = *emap.entry(kk).or_insert_with(|| {
                edges.push(Edge {
                    v: [kk.0, kk.1],
                    tri: [NONE, NONE],
                    constraint: cons.contains(&kk),
                    len: dist(verts[kk.0].p, verts[kk.1].p),
                    off: [0.0, 0.0],
                    cap: 0,
                });
                edges.len() - 1
            });
            let ed = &mut edges[ei];
            if ed.tri[0] == NONE {
                ed.tri[0] = ti;
            } else {
                ed.tri[1] = ti;
            }
            es[k] = ei;
        }
        tris.push(Tri {
            v: *v,
            e: es,
            outside: false,
            owner: Owner::Free,
        });
    }
    let mut vert_tris = vec![vec![]; verts.len()];
    for (ti, t) in tris.iter().enumerate() {
        for &v in &t.v {
            vert_tris[v].push(ti);
        }
    }
    // classification
    let items_tree: RTree<TriEntry> = RTree::bulk_load(
        obs.items
            .iter()
            .enumerate()
            .filter(|(_, it)| it.layer == Some(li) && it.kind != ItemKind::Hole)
            .map(|(i, it)| {
                let (x0, y0, x1, y1) = it.shape.bbox();
                GeomWithData::new(
                    Rectangle::from_corners([x0 - it.r, y0 - it.r], [x1 + it.r, y1 + it.r]),
                    i,
                )
            })
            .collect(),
    );
    let cls: Vec<(bool, Owner)> = tris
        .par_iter()
        .map(|t| {
            let v = t.v.map(|i| verts[i].p);
            let c = (
                (v[0].0 + v[1].0 + v[2].0) / 3.0,
                (v[0].1 + v[1].1 + v[2].1) / 3.0,
            );
            let outside = !obs.inside.is_empty() && !obs.inside.iter().any(|s| s.contains(c));
            (outside, owner_of(obs, li, &items_tree, c))
        })
        .collect();
    for (t, (o, w)) in tris.iter_mut().zip(cls) {
        t.outside = o;
        t.owner = w;
    }
    if caps {
        let need = Need { obs, rules, w, c };
        let offs: Vec<([f64; 2], u32)> = edges
            .par_iter()
            .map(|e| {
                let (a, b) = (&verts[e.v[0]], &verts[e.v[1]]);
                if a.items().any(|i| b.items().any(|j| j == i)) {
                    return ([f64::INFINITY; 2], 0);
                }
                let mut off = [0.0f64; 2];
                for (k, (x, y)) in [(a, b), (b, a)].into_iter().enumerate() {
                    for &ft in &x.feats {
                        off[k] = off[k].max(need.off(ft, x.p, y.p, e.len));
                    }
                }
                (off, capacity(e.len - off[0] - off[1], w, c))
            })
            .collect();
        for (e, (off, cap)) in edges.iter_mut().zip(offs) {
            e.off = off;
            e.cap = cap;
        }
    }
    let tree = RTree::bulk_load(
        tris.iter()
            .enumerate()
            .map(|(i, t)| {
                let v = t.v.map(|k| verts[k].p);
                let (x0, x1) = (
                    v[0].0.min(v[1].0).min(v[2].0),
                    v[0].0.max(v[1].0).max(v[2].0),
                );
                let (y0, y1) = (
                    v[0].1.min(v[1].1).min(v[2].1),
                    v[0].1.max(v[1].1).max(v[2].1),
                );
                GeomWithData::new(
                    Rectangle::from_corners([x0 - 1e-9, y0 - 1e-9], [x1 + 1e-9, y1 + 1e-9]),
                    i,
                )
            })
            .collect(),
    );
    LayerTri {
        layer: obs.layers[li].clone(),
        li,
        verts,
        edges,
        tris,
        vert_tris,
        skipped,
        tree,
    }
}

/// Through-via candidates from a first triangulation pass (see the module documentation).
fn via_sites(
    obs: &Obstacles,
    rules: &Rules,
    pass1: &[LayerTri],
    via: (f64, f64),
    w: f64,
    c: f64,
) -> (Vec<P>, Vec<Option<String>>) {
    let all: Vec<usize> = (0..obs.layers.len()).collect();
    let (d, drill) = via;
    // via in pad: pad centres (pad items with a net), usable by the pad's net
    let mut pads: BTreeMap<(i64, i64), (P, String)> = BTreeMap::new();
    for it in &obs.items {
        if it.kind == ItemKind::Pad && !it.net.is_empty() {
            let p = match &it.shape {
                Shape::Point(p) => *p,
                s => {
                    let c = s.centroid();
                    if !s.contains(c) {
                        continue;
                    }
                    c
                }
            };
            pads.entry(key(p)).or_insert((p, it.net.clone()));
        }
    }
    let mut cand: BTreeSet<(i64, i64)> = BTreeSet::new();
    for lt in pass1 {
        for (t, tr) in lt.tris.iter().enumerate() {
            if tr.outside || tr.owner != Owner::Free {
                continue;
            }
            cand.insert(key(lt.centroid(t)));
        }
        for e in &lt.edges {
            if e.constraint
                || e.tri.contains(&NONE)
                || e.tri
                    .iter()
                    .any(|&t| lt.tris[t].outside || lt.tris[t].owner != Owner::Free)
            {
                continue;
            }
            let (a, b) = (lt.verts[e.v[0]].p, lt.verts[e.v[1]].p);
            cand.insert(key(((a.0 + b.0) / 2.0, (a.1 + b.1) / 2.0)));
        }
    }
    let cand: Vec<(i64, i64)> = cand.into_iter().filter(|k| !pads.contains_key(k)).collect();
    let pad_ok: Vec<((i64, i64), P, String)> = pads
        .into_iter()
        .collect::<Vec<_>>()
        .par_iter()
        .filter(|(_, (p, n))| obs.check_via(*p, d, drill, n, &all, rules).0)
        .map(|(k, (p, n))| (*k, *p, n.clone()))
        .collect();
    let scored: Vec<(u8, (i64, i64), P)> = cand
        .par_iter()
        .filter_map(|k| {
            let p = (k.0 as f64 / 1e6, k.1 as f64 / 1e6);
            if !obs.check_via(p, d, drill, "", &all, rules).0 {
                return None;
            }
            let q = if obs
                .check_via(p, d + 2.0 * (w + c), drill, "", &all, rules)
                .0
            {
                2
            } else if obs.check_via(p, d + (w + c), drill, "", &all, rules).0 {
                1
            } else {
                0
            };
            Some((q, *k, p))
        })
        .collect();
    let mut order: Vec<&(u8, (i64, i64), P)> = scored.iter().collect();
    order.sort_by(|a, b| b.0.cmp(&a.0).then(a.1.cmp(&b.1)));
    // greedy thinning: no two sites closer than the via diameter (plus hole-to-hole)
    let s = d.max(drill + obs.hole_to_hole).max(1e-3);
    let mut grid: BTreeMap<(i64, i64), Vec<P>> = BTreeMap::new();
    let cell = |p: P| ((p.0 / s).floor() as i64, (p.1 / s).floor() as i64);
    let mut sites = vec![];
    let mut nets = vec![];
    let mut take =
        |p: P, net: Option<String>, force: bool, grid: &mut BTreeMap<(i64, i64), Vec<P>>| {
            let (cx, cy) = cell(p);
            if !force {
                for dx in -1..=1 {
                    for dy in -1..=1 {
                        if let Some(v) = grid.get(&(cx + dx, cy + dy)) {
                            if v.iter().any(|&q| dist(p, q) < s) {
                                return;
                            }
                        }
                    }
                }
            }
            grid.entry((cx, cy)).or_default().push(p);
            sites.push(p);
            nets.push(net);
        };
    for (_, p, n) in &pad_ok {
        take(*p, Some(n.clone()), true, &mut grid);
    }
    for (_, _, p) in order {
        take(*p, None, false, &mut grid);
    }
    (sites, nets)
}

impl Triangulation {
    pub fn build_from(obs: &Obstacles, rules: &Rules, p: &TriParams) -> Triangulation {
        let w = rules.width("");
        // the default class clearance ("" is a net of the default class; `clr("", "")` would be unnamed copper)
        let c = rules.clearance(Some(""), Some(""));
        let via = rules.via("");
        let lis: Vec<usize> = p.layers.iter().filter_map(|l| obs.layer_index(l)).collect();
        let (sites, site_net) = if p.via_sites && rules.via_type_ok("through") && !lis.is_empty() {
            let pass1: Vec<LayerTri> = lis
                .par_iter()
                .map(|&li| build_layer(obs, rules, li, &[], &[], w, c, false))
                .collect();
            via_sites(obs, rules, &pass1, via, w, c)
        } else {
            (vec![], vec![])
        };
        let layers: Vec<LayerTri> = lis
            .par_iter()
            .map(|&li| build_layer(obs, rules, li, &sites, &site_net, w, c, true))
            .collect();
        let site_vert = layers
            .iter()
            .map(|lt| {
                let mut v = vec![NONE; sites.len()];
                for (i, vt) in lt.verts.iter().enumerate() {
                    for f in &vt.feats {
                        if let Feat::Site(s) = f {
                            v[*s] = i;
                        }
                    }
                }
                v
            })
            .collect();
        Triangulation {
            layers,
            width: w,
            clearance: c,
            via,
            sites,
            site_net,
            site_vert,
        }
    }
}

impl Ir for Triangulation {
    type Params = TriParams;
    fn build(b: &Board, ctx: &Ctx, p: &TriParams) -> Triangulation {
        let rules = ctx.rules(b);
        let obs = ctx.ir::<Obstacles>(b, &p.obs);
        Triangulation::build_from(&obs, &rules, p)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::zoo::fixtures;
    use serde_json::json;

    fn tri_of(m: crate::model::Model, sites: bool) -> (Board, std::sync::Arc<Triangulation>) {
        let ctx = Ctx::plain(0);
        let b = Board::new(m);
        let layers = crate::zoo::derive::routing_layers(b.model());
        let t = ctx.ir::<Triangulation>(
            &b,
            &TriParams {
                layers,
                obs: ObsParams::default(),
                via_sites: sites,
            },
        );
        (b, t)
    }

    #[test]
    fn covers_the_board() {
        let (_, t) = tri_of(fixtures::crossing(), true);
        assert_eq!(t.layers.len(), 2);
        for lt in &t.layers {
            let inside: f64 = (0..lt.tris.len())
                .filter(|&i| !lt.tris[i].outside)
                .map(|i| lt.area(i))
                .sum();
            let total: f64 = (0..lt.tris.len()).map(|i| lt.area(i)).sum();
            let size = 16.0 + 8.0 * 3.0;
            assert!((inside - size * size).abs() < 1e-6, "{inside}");
            assert!(
                (total - size * size).abs() < 1e-6,
                "convex board: hull = board"
            );
            assert!(lt.tris.iter().all(|tr| lt.area_of(tr) > 0.0));
            // every inner edge has two triangles, hull edges one
            assert!(lt.edges.iter().all(|e| e.tri[0] != NONE));
            // point location everywhere on the board
            for (x, y) in [(0.1, 0.1), (20.0, 20.0), (39.9, 0.05), (13.3, 27.1)] {
                let tr = lt.locate((x, y)).expect("located");
                let v = lt.tris[tr].v.map(|i| lt.verts[i].p);
                assert!(
                    cross(v[0], v[1], (x, y)) >= -1e-9
                        && cross(v[1], v[2], (x, y)) >= -1e-9
                        && cross(v[2], v[0], (x, y)) >= -1e-9
                );
            }
            assert!(lt.locate((-1.0, 5.0)).is_none());
        }
        assert!(!t.sites.is_empty());
        for l in 0..t.layers.len() {
            assert!(t.site_vert[l].iter().all(|&v| v != NONE));
        }
    }

    impl LayerTri {
        fn area_of(&self, t: &Tri) -> f64 {
            let v = t.v.map(|i| self.verts[i].p);
            cross(v[0], v[1], v[2])
        }
        fn edge_between(&self, a: P, b: P) -> Option<&Edge> {
            let ia = self.verts.iter().position(|v| dist(v.p, a) < 1e-9)?;
            let ib = self.verts.iter().position(|v| dist(v.p, b) < 1e-9)?;
            self.edges.iter().find(|e| e.v == [ia.min(ib), ia.max(ib)])
        }
    }

    #[test]
    fn constraint_edges_present() {
        let mut m = fixtures::two_nets();
        // a track with a bend, and the outline
        m.tracks = serde_json::from_value(json!([
            {"net": "SIG1", "layer": "F.Cu", "a": [10.825, 10.0], "b": [14.0, 13.0], "w": 0.2, "uuid": "t1"},
            {"net": "SIG1", "layer": "F.Cu", "a": [14.0, 13.0], "b": [18.0, 13.0], "w": 0.2, "uuid": "t2"}
        ]))
        .unwrap();
        let (_, t) = tri_of(m, false);
        let f = t.layer("F.Cu").unwrap();
        for (a, b) in [
            ((14.0, 13.0), (18.0, 13.0)),
            ((0.0, 0.0), (30.0, 0.0)),
            ((30.0, 30.0), (0.0, 30.0)),
        ] {
            let e = f
                .edge_between(a, b)
                .unwrap_or_else(|| panic!("edge {a:?}-{b:?} missing"));
            assert!(e.constraint);
        }
        // a pad side of R1 pad 2 (x 10.425..11.225, y 9.525..10.475)
        let e = f
            .edge_between((10.425, 9.525), (11.225, 9.525))
            .expect("pad side");
        assert!(e.constraint);
        assert_eq!(e.cap, 0);
        // the track's own segment cannot be crossed
        assert_eq!(f.edge_between((14.0, 13.0), (18.0, 13.0)).unwrap().cap, 0);
        // the inside of the SIG1 pad is owned by SIG1
        let tr = f.locate((10.825, 10.0)).unwrap();
        assert_eq!(f.tris[tr].owner, Owner::Net("SIG1".into()));
        assert!(f.passable(tr, Some("SIG1")) && !f.passable(tr, Some("GND")));
        // the first track segment starts inside the pad: it crosses the pad's sides and is skipped as a constraint
        assert_eq!(f.skipped, 1);
        // the B.Cu layer has no track: its segment is not a vertex there
        let b = t.layer("B.Cu").unwrap();
        assert!(b.edge_between((14.0, 13.0), (18.0, 13.0)).is_none());
    }

    #[test]
    fn capacity_between_two_round_pads() {
        // two round pads (point items, d = 0.6) 3 mm apart on a 2-layer board: w 0.2, clearance 0.2
        let mut m = fixtures::two_nets();
        m.footprints = serde_json::from_value(json!([
            {"ref": "A", "x": 10.0, "y": 10.0, "side": "F", "bbox": [9.0, 9.0, 11.0, 11.0],
             "pads": [{"num": "1", "net": "GND", "x": 10.0, "y": 10.0, "w": 0.6, "h": 0.6, "layers": ["F.Cu"], "type": "smd"}]},
            {"ref": "B", "x": 13.0, "y": 10.0, "side": "F", "bbox": [12.0, 9.0, 14.0, 11.0],
             "pads": [{"num": "1", "net": "SIG1", "x": 13.0, "y": 10.0, "w": 0.6, "h": 0.6, "layers": ["F.Cu"], "type": "smd"}]}
        ]))
        .unwrap();
        let (_, t) = tri_of(m, false);
        let f = t.layer("F.Cu").unwrap();
        let e = f
            .edge_between((10.0, 10.0), (13.0, 10.0))
            .expect("Delaunay edge between the pads");
        // off = r + clr + w/2 = 0.3 + 0.2 + 0.1 = 0.6 at each end; free = 3 - 1.2 = 1.8; pitch 0.4 -> 4 + 1 = 5
        assert!(
            (e.off[0] - 0.6).abs() < 1e-9 && (e.off[1] - 0.6).abs() < 1e-9,
            "{:?}",
            e.off
        );
        assert_eq!(e.cap, 5);
        assert_eq!(capacity(1.8, 0.2, 0.2), 5);
        assert_eq!(capacity(-0.1, 0.2, 0.2), 0);
        assert_eq!(capacity(0.0, 0.2, 0.2), 1);
    }

    #[test]
    fn dual_path_between_free_points() {
        let (_, t) = tri_of(fixtures::crossing(), true);
        let f = t.layer("F.Cu").unwrap();
        let p = f
            .dual_path((1.0, 1.0), (39.0, 39.0), None, 1)
            .expect("path");
        assert_eq!(p[0], f.locate((1.0, 1.0)).unwrap());
        assert_eq!(*p.last().unwrap(), f.locate((39.0, 39.0)).unwrap());
        for w in p.windows(2) {
            assert!(f
                .neighbors(w[0])
                .any(|(e, o)| o == w[1] && f.edges[e].cap >= 1));
        }
        // a pad interior is not reachable for another net
        let pad = (6.0 + 0.825, 10.0);
        // (pad sides have capacity 0 for everyone: own-net entry is the router's business, min_cap 0)
        assert!(f.dual_path((1.0, 1.0), pad, Some("V0"), 0).is_none());
        assert!(f.dual_path((1.0, 1.0), pad, Some("H0"), 1).is_none());
        assert!(f.dual_path((1.0, 1.0), pad, Some("H0"), 0).is_some());
    }

    #[test]
    fn deterministic_numbering() {
        // same board, items in another order: same vertices (sorted), triangles and edges
        let m1 = fixtures::ball_field();
        let mut m2 = m1.clone();
        m2.footprints.reverse();
        for f in m2.footprints.iter_mut() {
            f.pads.reverse();
        }
        let ctx = Ctx::plain(0);
        let rules = ctx.rules(&Board::new(m1.clone()));
        let o1 = Obstacles::new(&m1, &rules, &|_| false, true);
        let o2 = Obstacles::new(&m2, &rules, &|_| false, true);
        let p = TriParams::new(vec!["F.Cu".into(), "B.Cu".into()]);
        let pool = |n| {
            rayon::ThreadPoolBuilder::new()
                .num_threads(n)
                .build()
                .unwrap()
        };
        let t1 = pool(1).install(|| Triangulation::build_from(&o1, &rules, &p));
        let t2 = pool(4).install(|| Triangulation::build_from(&o2, &rules, &p));
        assert_eq!(t1.sites, t2.sites);
        for (a, b) in t1.layers.iter().zip(&t2.layers) {
            let pa: Vec<P> = a.verts.iter().map(|v| v.p).collect();
            let pb: Vec<P> = b.verts.iter().map(|v| v.p).collect();
            assert_eq!(pa, pb);
            assert_eq!(
                a.tris.iter().map(|t| t.v).collect::<Vec<_>>(),
                b.tris.iter().map(|t| t.v).collect::<Vec<_>>()
            );
            assert_eq!(
                a.edges.iter().map(|e| (e.v, e.cap)).collect::<Vec<_>>(),
                b.edges.iter().map(|e| (e.v, e.cap)).collect::<Vec<_>>()
            );
        }
        // via-in-pad sites exist for the centre balls (they have nets)
        assert!(t1.site_net.iter().any(|n| n.as_deref() == Some("S11")));
    }
}
