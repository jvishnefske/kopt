//! The shared length model: the shortest connected routed path between two pads of a net (`kopt check length`,
//! `kopt tune`). Port of the `Router` of the checklist pytest (`minimal/tests/test_ddr_length.py`) and the series
//! walk of `test_rgmii_length.py`, on the board model of the KiCad helper's extract.
//!
//! Per net, a graph of
//! * track ends (one node per layer and end point, rounded to 1 um) joined by the track (its arc length for arcs);
//! * copper overlap on one layer as KiCad's connectivity sees it: a track end lying on the middle of another
//!   straight track (closer than the larger half width) splits that track there (a T junction), one lying near
//!   its end joins that end (a tiny gap, bridged). This is why a trombone corner that comes too close to the net's
//!   own copper is a shortcut (lesson E65): the model, like KiCad, connects through it;
//! * via barrels: one node per copper layer of the via span, consecutive layers joined by the stackup distance
//!   between their copper mid-planes (`Layer::z` + half the foil thickness); a track end within the via pad
//!   joins the via on its layer;
//! * pads: a track end (or via) in a pad of the net joins the pad at no cost ([`PadHit`]): `inside` = the end
//!   point lies in the pad outline (pcbnew `HitTest`, what the pytest dump does), `overlap` = the track's copper
//!   overlaps the pad (KiCad's connectivity), `auto` (default) = `inside`, and `overlap` only for a pad that
//!   nothing of the net lies inside: a track ending 0.17 mm off the centre of a 0.35 mm ball is connected (lesson
//!   E69: two RGMII ends were "open" for the pytest while KiCad called them routed), while a dogbone stub that
//!   reaches into its ball is still measured from its end there.
//!
//! The length of a path is the sum of its track pieces and via barrels; it starts and ends at the pads (the
//! distance from a pad centre to where the track ends inside it is not counted, nor pad-to-die lengths). Track
//! length of the net that is not on the path (T branches, stubs, termination legs) is reported as `stub`.
//! [`LengthModel::branches`] walks from a pad to every far-end pad of a net and through series resistors
//! (`A --R-- B` measured end to end, the resistor body not counted).
use regex::Regex;
use serde::Serialize;
use std::cell::RefCell;
use std::cmp::Ordering;
use std::collections::{BTreeMap, BTreeSet, BinaryHeap, HashMap};
use std::rc::Rc;

use crate::config::net_match;
use crate::geom::{dist, point_in_poly, pseg, P};
use crate::model::{Model, Pad, Track};

/// mm per mil
pub const MIL: f64 = 0.0254;

/// A pad of the model: footprint index, pad index.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, PartialOrd, Ord)]
pub struct PadId {
    pub fp: usize,
    pub pad: usize,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
enum Node {
    /// layer index, x and y in um
    Pt(usize, i64, i64),
    Pad(PadId),
    /// via index (model.vias), layer index
    Via(usize, usize),
}

/// What an edge of the net graph is made of.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum EdgeKind {
    /// a whole track (model.tracks index)
    Track(usize),
    /// part of a track (T junction / end overlap)
    Part(usize),
    /// via barrel (model.vias index)
    Barrel(usize),
    /// a connection of no length (track end in a pad, track end in a via pad)
    Join,
}

#[derive(Clone, Debug)]
struct Edge {
    to: usize,
    w: f64,
    kind: EdgeKind,
}

/// The graph of one net.
#[derive(Clone, Debug, Default)]
pub struct NetGraph {
    nodes: Vec<Node>,
    idx: HashMap<Node, usize>,
    adj: Vec<Vec<Edge>>,
    /// total track length of the net
    pub total: f64,
}

impl NetGraph {
    fn node(&mut self, n: Node) -> usize {
        if let Some(&i) = self.idx.get(&n) {
            return i;
        }
        self.nodes.push(n);
        self.adj.push(vec![]);
        self.idx.insert(n, self.nodes.len() - 1);
        self.nodes.len() - 1
    }
    fn edge(&mut self, a: Node, b: Node, w: f64, kind: EdgeKind) {
        let (i, j) = (self.node(a), self.node(b));
        self.adj[i].push(Edge { to: j, w, kind });
        self.adj[j].push(Edge { to: i, w, kind });
    }
}

/// A measured path between two pads of one net.
#[derive(Clone, Debug, Default, Serialize)]
pub struct PathLen {
    /// mm: track pieces + via barrels
    pub length: f64,
    /// mm of `length` in via barrels
    pub barrel: f64,
    /// model.tracks indices wholly on the path, in path order
    pub tracks: Vec<usize>,
    /// model.vias indices the path goes through
    pub vias: Vec<usize>,
    /// track length on the path per layer
    pub per_layer: BTreeMap<String, f64>,
}

/// Arc length of the circular arc a -> m -> b (the chord when the points are collinear).
pub fn arc_length(a: P, m: P, b: P) -> f64 {
    let (ax, ay) = a;
    let (bx, by) = b;
    let (mx, my) = m;
    let d = 2.0 * (ax * (my - by) + mx * (by - ay) + bx * (ay - my));
    if d.abs() < 1e-12 {
        return dist(a, b);
    }
    let ux = ((ax * ax + ay * ay) * (my - by) + (mx * mx + my * my) * (by - ay) + (bx * bx + by * by) * (ay - my)) / d;
    let uy = ((ax * ax + ay * ay) * (bx - mx) + (mx * mx + my * my) * (ax - bx) + (bx * bx + by * by) * (mx - ax)) / d;
    let r = (ax - ux).hypot(ay - uy);
    let ang = |p: P| (p.1 - uy).atan2(p.0 - ux);
    let (t0, tm, t1) = (ang(a), ang(m), ang(b));
    let norm = |x: f64| x.rem_euclid(std::f64::consts::TAU);
    // sweep from a to b through m
    let s_ab = norm(t1 - t0);
    let s_am = norm(tm - t0);
    let sweep = if s_am <= s_ab { s_ab } else { std::f64::consts::TAU - s_ab };
    r * sweep
}

/// Length of a track (arc length for arcs).
pub fn track_length(t: &Track) -> f64 {
    match t.mid {
        Some(m) => arc_length(t.a, m, t.b),
        None => dist(t.a, t.b),
    }
}

/// Distance from `p` to the segment a-b and the parameter t in [0, 1] of the closest point.
fn seg_dist(p: P, a: P, b: P) -> (f64, f64) {
    let (dx, dy) = (b.0 - a.0, b.1 - a.1);
    let l2 = dx * dx + dy * dy;
    let t = if l2 == 0.0 { 0.0 } else { (((p.0 - a.0) * dx + (p.1 - a.1) * dy) / l2).clamp(0.0, 1.0) };
    ((p.0 - (a.0 + t * dx)).hypot(p.1 - (a.1 + t * dy)), t)
}

fn um(v: f64) -> i64 {
    (v * 1000.0).round() as i64
}

/// The pad outline on `layer` (several for multi-shape pads); a w x h rectangle when the model has none.
pub fn pad_outlines(p: &Pad, layer: &str) -> Vec<Vec<P>> {
    if let Some(os) = p.polys.as_ref().and_then(|m| m.get(layer)) {
        let v: Vec<Vec<P>> = os.iter().filter(|o| o.len() >= 3).cloned().collect();
        if !v.is_empty() {
            return v;
        }
    }
    if let Some(poly) = p.poly.as_ref().filter(|q| q.len() >= 3) {
        return vec![poly.clone()];
    }
    let (c, s) = (p.rot.to_radians().cos(), p.rot.to_radians().sin());
    let (hw, hh) = (p.w / 2.0, p.h / 2.0);
    vec![[(-hw, -hh), (hw, -hh), (hw, hh), (-hw, hh)].iter().map(|&(x, y)| (p.x + x * c + y * s, p.y - x * s + y * c)).collect()]
}

/// A point closer than this to a pad outline is not inside it: pcbnew's `HitTest` tests the ERROR_INSIDE outline
/// (arcs approximated up to KiCad's 5 um max error inside the copper), the model's outlines are ERROR_OUTSIDE.
/// A track end 0.174 mm off the centre of a 0.35 mm ball is outside for both (lesson E69).
pub const EDGE: f64 = 0.005;

/// Does copper at `q` of radius `grow` touch the pad on `layer` (grow 0: q inside the outline)?
pub fn pad_hit(p: &Pad, layer: &str, q: P, grow: f64) -> bool {
    if !p.layers.iter().any(|l| l == layer) {
        return false;
    }
    pad_outlines(p, layer).iter().any(|o| {
        let edge = (0..o.len()).map(|i| pseg(q, o[i], o[(i + 1) % o.len()])).fold(f64::INFINITY, f64::min);
        (point_in_poly(q, o) && edge > EDGE) || (grow > 0.0 && edge < grow)
    })
}

/// When a track end (or a via) joins a pad.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum PadHit {
    /// the end point lies inside the pad outline (pcbnew `HitTest`; the checklist pytest)
    Inside,
    /// the track's copper overlaps the pad (KiCad's connectivity)
    Overlap,
    /// `Inside`, and `Overlap` for a pad that nothing of the net lies inside (lesson E69: a track ending 0.174 mm
    /// off a 0.35 mm ball is connected, while a dogbone that reaches into its ball is measured from its end there)
    Auto,
}

impl PadHit {
    pub fn parse(s: &str) -> anyhow::Result<PadHit> {
        Ok(match s {
            "inside" => PadHit::Inside,
            "overlap" => PadHit::Overlap,
            "auto" => PadHit::Auto,
            _ => anyhow::bail!("pad_hit {s:?}: auto | inside | overlap"),
        })
    }
}

/// Options of the model.
#[derive(Clone, Debug)]
pub struct Opts {
    pub pad_hit: PadHit,
}
impl Default for Opts {
    fn default() -> Self {
        Opts { pad_hit: PadHit::Auto }
    }
}

/// The length model of one board.
pub struct LengthModel<'a> {
    pub m: &'a Model,
    pub opts: Opts,
    zmid: Vec<f64>,
    layer_ix: HashMap<&'a str, usize>,
    net_tracks: HashMap<&'a str, Vec<usize>>,
    net_vias: HashMap<&'a str, Vec<usize>>,
    net_pads: HashMap<&'a str, Vec<PadId>>,
    cache: RefCell<HashMap<String, Rc<NetGraph>>>,
}

#[derive(PartialEq)]
struct Q(f64, f64, usize);
impl Eq for Q {}
impl PartialOrd for Q {
    fn partial_cmp(&self, o: &Self) -> Option<Ordering> {
        Some(self.cmp(o))
    }
}
impl Ord for Q {
    fn cmp(&self, o: &Self) -> Ordering {
        // min-heap on distance
        o.0.total_cmp(&self.0).then(o.2.cmp(&self.2))
    }
}

impl<'a> LengthModel<'a> {
    pub fn new(m: &'a Model, opts: Opts) -> LengthModel<'a> {
        let mut layer_ix = HashMap::new();
        for (i, l) in m.layers.iter().enumerate() {
            layer_ix.insert(l.name.as_str(), i);
            layer_ix.entry(l.user.as_str()).or_insert(i);
        }
        let zmid = m.layers.iter().map(|l| l.z.unwrap_or(0.0) + m.copper_thickness.get(&l.name).copied().unwrap_or(0.0) / 2.0).collect();
        let mut net_tracks: HashMap<&str, Vec<usize>> = HashMap::new();
        for (i, t) in m.tracks.iter().enumerate() {
            net_tracks.entry(t.net.as_str()).or_default().push(i);
        }
        let mut net_vias: HashMap<&str, Vec<usize>> = HashMap::new();
        for (i, v) in m.vias.iter().enumerate() {
            net_vias.entry(v.net.as_str()).or_default().push(i);
        }
        let mut net_pads: HashMap<&str, Vec<PadId>> = HashMap::new();
        for (fi, f) in m.footprints.iter().enumerate() {
            for (pi, p) in f.pads.iter().enumerate() {
                if !p.net.is_empty() {
                    net_pads.entry(p.net.as_str()).or_default().push(PadId { fp: fi, pad: pi });
                }
            }
        }
        LengthModel { m, opts, zmid, layer_ix, net_tracks, net_vias, net_pads, cache: RefCell::new(HashMap::new()) }
    }

    /// Copper mid-plane depth of every layer (mm below the top), in layer order.
    pub fn zmid(&self) -> &[f64] {
        &self.zmid
    }

    pub fn pad(&self, id: PadId) -> &'a Pad {
        &self.m.footprints[id.fp].pads[id.pad]
    }

    /// `REF.NUM`
    pub fn pad_name(&self, id: PadId) -> String {
        format!("{}.{}", self.m.footprints[id.fp].reference, self.pad(id).num)
    }

    /// The pad `REF.NUM`.
    pub fn find_pad(&self, name: &str) -> Option<PadId> {
        let (r, n) = name.split_once('.')?;
        let fi = self.m.footprints.iter().position(|f| f.reference == r)?;
        let pi = self.m.footprints[fi].pads.iter().position(|p| p.num == n)?;
        Some(PadId { fp: fi, pad: pi })
    }

    /// Pads of a net.
    pub fn pads_of(&self, net: &str) -> &[PadId] {
        self.net_pads.get(net).map(|v| v.as_slice()).unwrap_or(&[])
    }

    /// Total track length of a net.
    pub fn total(&self, net: &str) -> f64 {
        self.graph(net).total
    }

    /// The graph of `net` (built once).
    pub fn graph(&self, net: &str) -> Rc<NetGraph> {
        if let Some(g) = self.cache.borrow().get(net) {
            return g.clone();
        }
        let g = Rc::new(self.build(net));
        self.cache.borrow_mut().insert(net.to_string(), g.clone());
        g
    }

    fn build(&self, net: &str) -> NetGraph {
        let m = self.m;
        let mut g = NetGraph::default();
        let tracks: Vec<usize> = self.net_tracks.get(net).cloned().unwrap_or_default();
        let pads: Vec<PadId> = self.pads_of(net).to_vec();
        let lix = |l: &str| self.layer_ix.get(l).copied();
        let pt = |l: usize, p: P| Node::Pt(l, um(p.0), um(p.1));
        // pad joins: (pad, node) by the end point inside, then by overlap where the mode allows it
        let mut inside: Vec<(PadId, Node)> = vec![];
        let mut over: Vec<(PadId, Node)> = vec![];
        for &ti in &tracks {
            let t = &m.tracks[ti];
            let Some(l) = lix(&t.layer) else { continue };
            let len = track_length(t);
            g.total += len;
            g.edge(pt(l, t.a), pt(l, t.b), len, EdgeKind::Track(ti));
            for q in [t.a, t.b] {
                for &pid in &pads {
                    if pad_hit(self.pad(pid), &t.layer, q, 0.0) {
                        inside.push((pid, pt(l, q)));
                    } else if self.opts.pad_hit != PadHit::Inside && pad_hit(self.pad(pid), &t.layer, q, t.w / 2.0) {
                        over.push((pid, pt(l, q)));
                    }
                }
            }
        }
        // copper overlap on one layer: T junctions and bridged end gaps (straight host tracks only, as the pytest)
        for &i in &tracks {
            let t = &m.tracks[i];
            if t.mid.is_some() {
                continue;
            }
            let Some(l) = lix(&t.layer) else { continue };
            let ln = dist(t.a, t.b);
            for &j in &tracks {
                let u = &m.tracks[j];
                if j == i || u.layer != t.layer {
                    continue;
                }
                // touching copper (an end exactly half a width off the other's centre line) is connected, as KiCad
                let reach = t.w.max(u.w) / 2.0 + 1e-6;
                for q in [u.a, u.b] {
                    let (d, s) = seg_dist(q, t.a, t.b);
                    if d >= reach {
                        continue;
                    }
                    if s * ln <= 1e-3 {
                        g.edge(pt(l, q), pt(l, t.a), dist(q, t.a), EdgeKind::Part(i));
                    } else if s * ln >= ln - 1e-3 {
                        g.edge(pt(l, q), pt(l, t.b), dist(q, t.b), EdgeKind::Part(i));
                    } else {
                        g.edge(pt(l, q), pt(l, t.a), s * ln, EdgeKind::Part(i));
                        g.edge(pt(l, q), pt(l, t.b), (1.0 - s) * ln, EdgeKind::Part(i));
                    }
                }
            }
        }
        // vias: a node per span layer, barrels between consecutive layers
        for &vi in self.net_vias.get(net).map(|v| v.as_slice()).unwrap_or(&[]) {
            let v = &m.vias[vi];
            let (Some(a), Some(b)) = (lix(&v.top), lix(&v.bot)) else { continue };
            let span: Vec<usize> = (a.min(b)..=a.max(b)).collect();
            for w in span.windows(2) {
                g.edge(Node::Via(vi, w[0]), Node::Via(vi, w[1]), (self.zmid[w[1]] - self.zmid[w[0]]).abs(), EdgeKind::Barrel(vi));
            }
            for &ti in &tracks {
                let t = &m.tracks[ti];
                let Some(l) = lix(&t.layer) else { continue };
                if !span.contains(&l) {
                    continue;
                }
                for q in [t.a, t.b] {
                    if dist(q, (v.x, v.y)) <= v.d / 2.0 + 1e-3 {
                        g.edge(pt(l, q), Node::Via(vi, l), 0.0, EdgeKind::Join);
                    }
                }
            }
            for &pid in &pads {
                let p = self.pad(pid);
                let at = |grow: f64| span.iter().any(|&l| pad_hit(p, &m.layers[l].name, (v.x, v.y), grow));
                let list = if at(0.0) {
                    &mut inside
                } else if self.opts.pad_hit != PadHit::Inside && at(v.d / 2.0) {
                    &mut over
                } else {
                    continue;
                };
                for pl in &p.layers {
                    if let Some(l) = lix(pl).filter(|l| span.contains(l)) {
                        list.push((pid, Node::Via(vi, l)));
                    }
                }
            }
        }
        let has_inside: BTreeSet<PadId> = inside.iter().map(|x| x.0).collect();
        for (pid, n) in inside {
            g.edge(n, Node::Pad(pid), 0.0, EdgeKind::Join);
        }
        for (pid, n) in over {
            if self.opts.pad_hit == PadHit::Overlap || !has_inside.contains(&pid) {
                g.edge(n, Node::Pad(pid), 0.0, EdgeKind::Join);
            }
        }
        g
    }

    /// The shortest path from pad `src` to pad `dst` on `net`; None when they are not connected by the routing.
    pub fn path(&self, net: &str, src: PadId, dst: PadId) -> Option<PathLen> {
        let g = self.graph(net);
        let s = *g.idx.get(&Node::Pad(src))?;
        let t = *g.idx.get(&Node::Pad(dst))?;
        let n = g.nodes.len();
        let mut d = vec![f64::INFINITY; n];
        let mut prev: Vec<Option<(usize, EdgeKind, f64)>> = vec![None; n];
        let mut h = BinaryHeap::new();
        d[s] = 0.0;
        h.push(Q(0.0, 0.0, s));
        while let Some(Q(du, _, u)) = h.pop() {
            if u == t {
                break;
            }
            if du > d[u] {
                continue;
            }
            for e in &g.adj[u] {
                let nd = du + e.w;
                if nd < d[e.to] {
                    d[e.to] = nd;
                    prev[e.to] = Some((u, e.kind, e.w));
                    h.push(Q(nd, 0.0, e.to));
                }
            }
        }
        if !d[t].is_finite() {
            return None;
        }
        let mut r = PathLen { length: d[t], ..Default::default() };
        let mut u = t;
        let mut tr = vec![];
        let mut vs = BTreeSet::new();
        while let Some((p, kind, w)) = prev[u] {
            match kind {
                EdgeKind::Track(i) | EdgeKind::Part(i) => {
                    if kind == EdgeKind::Track(i) {
                        tr.push(i);
                    }
                    *r.per_layer.entry(self.m.tracks[i].layer.clone()).or_insert(0.0) += w;
                }
                EdgeKind::Barrel(v) => {
                    r.barrel += w;
                    vs.insert(v);
                }
                EdgeKind::Join => {}
            }
            u = p;
        }
        tr.reverse();
        r.tracks = tr;
        r.vias = vs.into_iter().collect();
        Some(r)
    }

    /// Every far-end pad reached from `entry` on `net`: directly (a pad of a `to` footprint on the net), else
    /// through the first series part that leads to one (recursively). Each branch lists its segments.
    pub fn branches(&self, net: &str, entry: PadId, e: &Ends) -> Vec<Branch> {
        self.walk(net, entry, e, &mut BTreeSet::new())
    }

    fn walk(&self, net: &str, entry: PadId, e: &Ends, seen: &mut BTreeSet<String>) -> Vec<Branch> {
        let m = self.m;
        let populated = |pid: PadId| !m.footprints[pid.fp].attrs.dnp;
        let refd = |pid: PadId| m.footprints[pid.fp].reference.as_str();
        let targets: Vec<PadId> = self.pads_of(net).iter().copied().filter(|&p| p.fp != entry.fp && populated(p) && e.to.is_match(refd(p)) && !e.from.is_match(refd(p))).collect();
        if !targets.is_empty() {
            return targets.into_iter().map(|t| Branch { to: self.pad_name(t), to_ref: refd(t).to_string(), segs: vec![self.seg(net, entry, t)] }).collect();
        }
        seen.insert(net.to_string());
        for &rp in self.pads_of(net) {
            let f = &m.footprints[rp.fp];
            if rp.fp == entry.fp || !populated(rp) || f.pads.len() != 2 || !e.series.is_match(&f.reference) {
                continue;
            }
            match parse_value(&f.value) {
                Some(v) if v <= e.series_max => {}
                _ => continue,
            }
            let op = PadId { fp: rp.fp, pad: 1 - rp.pad };
            let onet = &f.pads[op.pad].net;
            if onet.is_empty() || onet.starts_with("unconnected-") || seen.contains(onet) || net_match(e.power, onet) {
                continue;
            }
            let sub = self.walk(onet, op, e, seen);
            if sub.is_empty() {
                continue;
            }
            let first = self.seg(net, entry, rp);
            return sub
                .into_iter()
                .map(|mut b| {
                    b.segs.insert(0, first.clone());
                    b
                })
                .collect();
        }
        vec![]
    }

    fn seg(&self, net: &str, a: PadId, b: PadId) -> Seg {
        let p = self.path(net, a, b);
        let total = self.total(net);
        Seg {
            net: net.to_string(),
            from: self.pad_name(a),
            to: self.pad_name(b),
            length: p.as_ref().map(|p| p.length),
            barrel: p.as_ref().map(|p| p.barrel).unwrap_or(0.0),
            stub: p.as_ref().map(|p| (total - (p.length - p.barrel)).max(0.0)).unwrap_or(total),
            path: p,
        }
    }
}

/// Which footprints end a measurement and which parts are walked through.
pub struct Ends<'r> {
    pub from: &'r Regex,
    pub to: &'r Regex,
    pub series: &'r Regex,
    pub series_max: f64,
    pub power: &'r Regex,
}

/// One net's piece of a branch.
#[derive(Clone, Debug, Serialize)]
pub struct Seg {
    pub net: String,
    pub from: String,
    pub to: String,
    /// None: not connected by the routing
    pub length: Option<f64>,
    pub barrel: f64,
    /// track length of the net off this path (T branches, stubs)
    pub stub: f64,
    #[serde(skip)]
    pub path: Option<PathLen>,
}

/// A measured branch: entry pad -> (series parts) -> a far-end pad.
#[derive(Clone, Debug, Serialize)]
pub struct Branch {
    pub to: String,
    pub to_ref: String,
    pub segs: Vec<Seg>,
}

impl Branch {
    /// end-to-end length (None when a segment is open)
    pub fn length(&self) -> Option<f64> {
        self.segs.iter().map(|s| s.length).sum()
    }
    pub fn barrel(&self) -> f64 {
        self.segs.iter().map(|s| s.barrel).sum()
    }
    pub fn stub(&self) -> f64 {
        self.segs.iter().map(|s| s.stub).sum()
    }
    /// the series parts walked through
    pub fn series(&self) -> Vec<String> {
        self.segs.iter().skip(1).map(|s| s.from.split('.').next().unwrap_or("").to_string()).collect()
    }
}

/// `22R` -> 22, `4k7` -> 4700, `2R2` -> 2.2, `0R` -> 0, `100` -> 100, `1M` -> 1e6; None without a leading number.
pub fn parse_value(s: &str) -> Option<f64> {
    let s = s.trim().split(['/', ',', ' ']).next().unwrap_or("");
    // compiled once: BOM checks parse a value per part
    static VALUE: std::sync::OnceLock<Option<Regex>> = std::sync::OnceLock::new();
    let re = VALUE.get_or_init(|| Regex::new(r"^(\d+(?:\.\d+)?)\s*([pnuµmkKMGRr]?)(\d*)").ok()).as_ref()?;
    let c = re.captures(s)?;
    let mut num = c[1].to_string();
    if !c[3].is_empty() && !num.contains('.') {
        num = format!("{num}.{}", &c[3]);
    }
    let mult = match &c[2] {
        "p" => 1e-12,
        "n" => 1e-9,
        "u" | "µ" => 1e-6,
        "m" => 1e-3,
        "k" | "K" => 1e3,
        "M" => 1e6,
        "G" => 1e9,
        _ => 1.0,
    };
    num.parse::<f64>().ok().map(|v| v * mult)
}

#[cfg(test)]
pub mod tests {
    use super::*;
    use crate::model::{Attrs, Footprint, Layer, Via};

    pub fn layer(name: &str, i: i64, z: f64) -> Layer {
        Layer { id: i, name: name.into(), user: name.into(), index: i, z: Some(z), kind: None, no_route: false }
    }

    /// Four copper layers: F (z 0, 0.035), In1 (0.1344), In2 (0.7019), B (0.8288, 0.035); mid-planes 0.0175,
    /// 0.14315, 0.71065, 0.8463.
    pub fn base() -> Model {
        Model {
            layers: vec![layer("F.Cu", 0, 0.0), layer("In1.Cu", 1, 0.1344), layer("In2.Cu", 2, 0.7019), layer("B.Cu", 3, 0.8288)],
            copper_thickness: [("F.Cu", 0.035), ("In1.Cu", 0.0175), ("In2.Cu", 0.0175), ("B.Cu", 0.035)].iter().map(|(k, v)| (k.to_string(), *v)).collect(),
            ..Default::default()
        }
    }

    pub fn ball(net: &str, num: &str, x: f64, y: f64, d: f64, layer: &str) -> Pad {
        let poly: Vec<P> = (0..32).map(|k| {
            let a = k as f64 * std::f64::consts::TAU / 32.0;
            (x + d / 2.0 * a.cos(), y + d / 2.0 * a.sin())
        }).collect();
        Pad { num: num.into(), net: net.into(), x, y, w: d, h: d, layers: vec![layer.into()], poly: Some(poly), ..Default::default() }
    }

    pub fn fp(r: &str, value: &str, pads: Vec<Pad>) -> Footprint {
        Footprint { reference: r.into(), value: value.into(), pads, attrs: Attrs::default(), ..Default::default() }
    }

    pub fn tr(net: &str, layer: &str, a: P, b: P, w: f64) -> Track {
        Track { net: net.into(), layer: layer.into(), a, b, w, ..Default::default() }
    }

    pub fn via(net: &str, x: f64, y: f64) -> Via {
        Via { net: net.into(), x, y, d: 0.35, drill: 0.15, kind: "through".into(), top: "F.Cu".into(), bot: "B.Cu".into(), ..Default::default() }
    }

    fn ends() -> (Regex, Regex, Regex, Regex) {
        (Regex::new("^U1$").unwrap(), Regex::new(r"^U\d+$").unwrap(), Regex::new(r"^R\d+$").unwrap(), Regex::new(r"^(?:\+.*|GND.*)$").unwrap())
    }

    fn len_u1_u2(m: &Model, net: &str, opts: Opts) -> Option<f64> {
        let lm = LengthModel::new(m, opts);
        lm.path(net, lm.find_pad("U1.1")?, lm.find_pad("U2.1")?).map(|p| p.length)
    }

    #[test]
    fn straight_with_via_barrel_between_mid_planes() {
        let mut m = base();
        m.footprints = vec![fp("U1", "", vec![ball("S", "1", 0.0, 0.0, 0.35, "F.Cu")]), fp("U2", "", vec![ball("S", "1", 10.0, 0.0, 0.35, "B.Cu")])];
        m.tracks = vec![tr("S", "F.Cu", (0.0, 0.0), (5.0, 0.0), 0.1), tr("S", "In2.Cu", (5.0, 0.0), (7.0, 0.0), 0.1), tr("S", "B.Cu", (7.0, 0.0), (10.0, 0.0), 0.1)];
        m.vias = vec![via("S", 5.0, 0.0), via("S", 7.0, 0.0)];
        let lm = LengthModel::new(&m, Opts::default());
        let p = lm.path("S", lm.find_pad("U1.1").unwrap(), lm.find_pad("U2.1").unwrap()).unwrap();
        let b1 = 0.71065 - 0.0175;
        let b2 = 0.8463 - 0.71065;
        assert!((p.barrel - (b1 + b2)).abs() < 1e-9, "{}", p.barrel);
        assert!((p.length - (10.0 + b1 + b2)).abs() < 1e-9, "{}", p.length);
        assert_eq!(p.tracks, vec![0, 1, 2]);
        assert_eq!(p.vias, vec![0, 1]);
        assert!((p.per_layer["In2.Cu"] - 2.0).abs() < 1e-12);
        assert_eq!(lm.total("S"), 10.0);
    }

    #[test]
    fn t_branch_stub_is_not_on_the_path_but_reported() {
        let mut m = base();
        m.footprints = vec![
            fp("U1", "", vec![ball("S", "1", 0.0, 0.0, 0.35, "F.Cu")]),
            fp("U2", "", vec![ball("S", "1", 10.0, 0.0, 0.35, "F.Cu")]),
            fp("R3", "100R", vec![ball("S", "1", 5.0, 4.0, 0.4, "F.Cu"), ball("T", "2", 5.0, 5.0, 0.4, "F.Cu")]),
        ];
        // a stub from the middle of the U1-U2 track to R3 (T junction on a straight track)
        m.tracks = vec![tr("S", "F.Cu", (0.0, 0.0), (10.0, 0.0), 0.1), tr("S", "F.Cu", (5.0, 0.0), (5.0, 4.0), 0.1)];
        let lm = LengthModel::new(&m, Opts::default());
        let (f, t, s, pw) = ends();
        let e = Ends { from: &f, to: &t, series: &s, series_max: 100.0, power: &pw };
        let b = lm.branches("S", lm.find_pad("U1.1").unwrap(), &e);
        assert_eq!(b.len(), 1);
        assert_eq!(b[0].to, "U2.1");
        assert!((b[0].length().unwrap() - 10.0).abs() < 1e-9);
        assert!((b[0].stub() - 4.0).abs() < 1e-9, "the stub to R3 is reported: {}", b[0].stub());
        // the T junction splits the host track: U1 -> R3 is 5 + 4
        let p = lm.path("S", lm.find_pad("U1.1").unwrap(), lm.find_pad("R3.1").unwrap()).unwrap();
        assert!((p.length - 9.0).abs() < 1e-9);
    }

    #[test]
    fn corner_t_shortcut_e65() {
        // a trombone at the U1 pad: out along x = 0 to y 2, across to x 0.5, back down to the corner B and on to U2.
        // When B comes within half a width of the outgoing leg, the model (as KiCad) connects there and the path
        // takes the shortcut, losing the trombone's length (lesson E65)
        let w = 0.1;
        let run = |bx: f64| {
            let mut m = base();
            m.footprints = vec![fp("U1", "", vec![ball("S", "1", 0.0, 0.0, 0.35, "F.Cu")]), fp("U2", "", vec![ball("S", "1", 10.0, 1.0, 0.35, "F.Cu")])];
            m.tracks = vec![
                tr("S", "F.Cu", (0.0, 0.0), (0.0, 2.0), w),
                tr("S", "F.Cu", (0.0, 2.0), (0.5, 2.0), w),
                tr("S", "F.Cu", (0.5, 2.0), (bx, 1.0), w),
                tr("S", "F.Cu", (bx, 1.0), (10.0, 1.0), w),
            ];
            let full: f64 = m.tracks.iter().map(track_length).sum();
            (len_u1_u2(&m, "S", Opts::default()).unwrap(), full)
        };
        let (l, full) = run(0.06);
        assert!((l - full).abs() < 1e-9, "corner 0.06 mm off the leg (> w/2): no junction, the whole trombone counts");
        let (l, _) = run(0.04);
        assert!((l - (1.0 + (10.0 - 0.04))).abs() < 1e-9, "corner 0.04 mm off: T junction at the leg's middle, shortcut {l}");
    }

    #[test]
    fn pad_centre_offset_e69() {
        // a 0.35 mm ball; the track ends 0.16 mm off its centre (inside), 0.174 or 0.176 mm off (E69: on / outside
        // the outline as pcbnew tests it, but the 0.1 mm copper overlaps the ball): `inside` connects only the
        // first, `overlap` (KiCad) and `auto` all three
        for (off, inside_ok) in [(0.16, true), (0.174, false), (0.176, false)] {
            let mut m = base();
            m.footprints = vec![fp("U1", "", vec![ball("S", "1", 0.0, 0.0, 0.35, "F.Cu")]), fp("U2", "", vec![ball("S", "1", 10.0, 0.0, 0.35, "F.Cu")])];
            m.tracks = vec![tr("S", "F.Cu", (off, 0.0), (10.0, 0.0), 0.1)];
            let l = len_u1_u2(&m, "S", Opts { pad_hit: PadHit::Inside });
            assert_eq!(l.is_some(), inside_ok, "{off}");
            if let Some(l) = l {
                assert!((l - (10.0 - off)).abs() < 1e-9, "length runs from the track end, not the pad centre: {l}");
            }
            for mode in [PadHit::Overlap, PadHit::Auto] {
                let l = len_u1_u2(&m, "S", Opts { pad_hit: mode }).unwrap();
                assert!((l - (10.0 - off)).abs() < 1e-9);
            }
        }
        // a dogbone: a 0.2 mm stub from the ball centre, then the track from 0.2 mm off (its end overlaps the
        // 0.35 mm ball): `auto` and `inside` measure through the stub (as the pytest), `overlap` joins the end
        let mut m = base();
        m.footprints = vec![fp("U1", "", vec![ball("S", "1", 0.0, 0.0, 0.35, "F.Cu")]), fp("U2", "", vec![ball("S", "1", 10.0, 0.0, 0.35, "F.Cu")])];
        m.tracks = vec![tr("S", "F.Cu", (0.0, 0.0), (0.2, 0.0), 0.076), tr("S", "F.Cu", (0.2, 0.0), (10.0, 0.0), 0.1)];
        assert!((len_u1_u2(&m, "S", Opts { pad_hit: PadHit::Auto }).unwrap() - 10.0).abs() < 1e-9);
        assert!((len_u1_u2(&m, "S", Opts { pad_hit: PadHit::Inside }).unwrap() - 10.0).abs() < 1e-9);
        assert!((len_u1_u2(&m, "S", Opts { pad_hit: PadHit::Overlap }).unwrap() - 9.8).abs() < 1e-9);
    }

    #[test]
    fn series_resistor_chain_end_to_end() {
        let mut m = base();
        m.footprints = vec![
            fp("U1", "", vec![ball("A", "1", 0.0, 0.0, 0.35, "F.Cu")]),
            fp("R35", "22R", vec![ball("A", "1", 5.0, 0.0, 0.5, "F.Cu"), ball("B", "2", 6.0, 0.0, 0.5, "F.Cu")]),
            fp("R9", "4k7", vec![ball("A", "1", 3.0, 2.0, 0.5, "F.Cu"), ball("+3V3", "2", 3.0, 3.0, 0.5, "F.Cu")]),
            fp("U8", "", vec![ball("B", "33", 20.0, 0.0, 0.35, "F.Cu")]),
        ];
        m.tracks = vec![
            tr("A", "F.Cu", (0.0, 0.0), (5.0, 0.0), 0.1),
            tr("A", "F.Cu", (3.0, 0.0), (3.0, 2.0), 0.1),
            tr("B", "F.Cu", (6.0, 0.0), (20.0, 0.0), 0.1),
        ];
        let lm = LengthModel::new(&m, Opts::default());
        let (f, t, s, pw) = ends();
        let e = Ends { from: &f, to: &t, series: &s, series_max: 100.0, power: &pw };
        let b = lm.branches("A", lm.find_pad("U1.1").unwrap(), &e);
        assert_eq!(b.len(), 1);
        assert_eq!(b[0].to, "U8.33");
        assert_eq!(b[0].series(), ["R35"]);
        assert!((b[0].length().unwrap() - 19.0).abs() < 1e-9, "5 + 14, resistor body not counted");
        assert!((b[0].stub() - 2.0).abs() < 1e-9, "the pull-up leg");
        // a series part above series_max is not walked through
        let e2 = Ends { series_max: 10.0, ..e };
        assert!(lm.branches("A", lm.find_pad("U1.1").unwrap(), &e2).is_empty());
    }

    #[test]
    fn arcs_and_values() {
        let a = arc_length((1.0, 0.0), (0.0, 1.0), (-1.0, 0.0));
        assert!((a - std::f64::consts::PI).abs() < 1e-12);
        let a = arc_length((1.0, 0.0), (0.0, -1.0), (-1.0, 0.0));
        assert!((a - std::f64::consts::PI).abs() < 1e-12);
        let q = arc_length((1.0, 0.0), (2f64.sqrt() / 2.0, 2f64.sqrt() / 2.0), (0.0, 1.0));
        assert!((q - std::f64::consts::FRAC_PI_2).abs() < 1e-12);
        assert_eq!(parse_value("22R"), Some(22.0));
        assert_eq!(parse_value("4k7"), Some(4700.0));
        assert_eq!(parse_value("2R2"), Some(2.2));
        assert_eq!(parse_value("0R"), Some(0.0));
        assert_eq!(parse_value("100 1%"), Some(100.0));
        assert_eq!(parse_value("DNP"), None);
    }
}

