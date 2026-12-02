//! IR: a global-routing graph of the board (tiles x routing layers).
//!
//! The board's bounding box is cut into square tiles of `tile_tracks` track pitches (track pitch = width +
//! clearance of the board's default net class; the tile edge is a whole number of cells of the probe grid, whose
//! pitch is `pitch` or the router's default, half a track pitch). A node is (routing layer, tile); edges join
//! 4-neighbour tiles on one layer, and a via resource per tile joins its layers.
//!
//! * **Edge capacity**: the number of default tracks (width + clearance) that cross the shared boundary of two
//!   tiles: free runs of the probe grid's cells on both sides of the boundary (a cell is free when the centre of a
//!   default track may lie there: `route::grid::Grid` mask of a net that owns no copper), each run of `n` cells
//!   holding `floor((n-1) p / pitch) + 1` tracks. Obstacles: pads, keepouts, the board edge (copper-to-edge), zone
//!   fills when `fills` is set. Existing tracks and vias are not subtracted from the capacity: they are the
//!   *base usage* (`GlobalGraph::base`), the capacity they take (capacity without them minus capacity with them),
//!   so a router sees `cap - usage` and a rip-up can give it back.
//! * **Via capacity** per tile: through vias of the default class packed greedily (raster order, via-to-via pitch
//!   `max(d + clearance, drill + hole_to_hole)`) on the cells where a via is legal on every layer.
//! * **Pin map** (`terms`): for every scored net, its copper components (`conn::components` over the net's
//!   items: pads plus existing tracks / vias) with the nodes each component touches and a representative node.
//! * Helpers: [`Usage`] (cheap to clone; demand / overflow accounting), [`GlobalGraph::decompose`] (RMST of the
//!   terminals, `topology::rmst`, as two-pin connections in Prim order), [`GlobalGraph::corridor`] (the cells of
//!   any `Grid` covered by a tile path, dilated by a margin in tiles).
//!
//! Why fills default to off: the zoo's detailed routers and `check_new_copper` work on the obstacle model without
//! fills (fills are reflowed by KiCad), so a capacity counting them would forbid what the detailed router may do
//! (on a board with ground-filled signal layers, those layers would look full).

use std::collections::{BTreeMap, BTreeSet};

use crate::geom::{Shape, P};
use crate::obstacles::{Item, Kind as ItemKind, Obstacles};
use crate::route::grid::{Grid, FREE};
use crate::route::{conn, topology};
use crate::zoo::ir::obstacles::ObsParams;
use crate::zoo::{derive, Board, Ctx, Ir};

/// A net name no board has: the probe class of the capacity grids (owns no copper, default class rules).
const PROBE: &str = "\u{1}global-graph-probe";

#[derive(Clone, Debug, PartialEq)]
pub struct GlobalParams {
    /// routing layers, top to bottom (empty: `derive::routing_layers` of the board)
    pub layers: Vec<String>,
    /// probe grid pitch in mm; None = the router's default (half of width + clearance)
    pub pitch: Option<f64>,
    /// tile edge in default track pitches
    pub tile_tracks: usize,
    /// count zone fills as obstacles (see the module doc)
    pub fills: bool,
}

impl Default for GlobalParams {
    fn default() -> Self {
        GlobalParams { layers: vec![], pitch: None, tile_tracks: 10, fills: false }
    }
}

/// A resource of the tile graph: a boundary edge or a tile's via capacity.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub enum Res {
    Edge(usize),
    Via(usize),
}

/// One copper component of a net.
#[derive(Clone, Debug, PartialEq)]
pub struct Terminal {
    /// nodes its copper touches (sorted)
    pub nodes: Vec<usize>,
    /// representative node (first pad's centre, first routing layer it is on)
    pub rep: usize,
    /// the representative point in mm
    pub xy: P,
}

/// Demand per resource; separate from the immutable graph so a router can clone it per trial.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Usage {
    pub edge: Vec<i32>,
    pub via: Vec<i32>,
}

impl Usage {
    pub fn zero(g: &GlobalGraph) -> Usage {
        Usage { edge: vec![0; g.cap.len()], via: vec![0; g.via_cap.len()] }
    }
    pub fn get(&self, r: Res) -> i32 {
        match r {
            Res::Edge(e) => self.edge[e],
            Res::Via(t) => self.via[t],
        }
    }
    pub fn add(&mut self, r: Res, d: i32) {
        match r {
            Res::Edge(e) => self.edge[e] += d,
            Res::Via(t) => self.via[t] += d,
        }
    }
    /// Add (`d` = +1) or remove (-1) a set of resources.
    pub fn add_all(&mut self, rs: &[Res], d: i32) {
        rs.iter().for_each(|&r| self.add(r, d));
    }
    /// Overflow of one resource: usage beyond capacity.
    pub fn over(&self, g: &GlobalGraph, r: Res) -> i32 {
        (self.get(r) - g.capacity(r)).max(0)
    }
    /// Sum of the overflow over every resource.
    pub fn total_overflow(&self, g: &GlobalGraph) -> i64 {
        let e: i64 = self.edge.iter().zip(&g.cap).map(|(u, c)| (u - c).max(0) as i64).sum();
        let v: i64 = self.via.iter().zip(&g.via_cap).map(|(u, c)| (u - c).max(0) as i64).sum();
        e + v
    }
    /// Number of overflowed resources.
    pub fn overflowed(&self, g: &GlobalGraph) -> usize {
        self.edge.iter().zip(&g.cap).filter(|(u, c)| u > c).count() + self.via.iter().zip(&g.via_cap).filter(|(u, c)| u > c).count()
    }
}

pub struct GlobalGraph {
    pub layers: Vec<String>,
    pub nl: usize,
    pub ntx: usize,
    pub nty: usize,
    /// tile edge in mm; tile (tx, ty) covers [ox + tx tile, ox + (tx+1) tile) x [oy + ty tile, ...)
    pub tile: f64,
    pub ox: f64,
    pub oy: f64,
    /// probe grid pitch and cells per tile edge
    pub p: f64,
    pub cells: usize,
    /// default track pitch (width + clearance) and via pitch in mm
    pub track_pitch: f64,
    pub via_pitch: f64,
    /// capacity per edge (index: `h_edge` / `v_edge`) and per tile (via)
    pub cap: Vec<i32>,
    pub via_cap: Vec<i32>,
    /// usage of the existing tracks and vias
    pub base: Usage,
    /// copper components per net (scored nets with at least one pad)
    pub terms: BTreeMap<String, Vec<Terminal>>,
}

fn tracks_in_run(n: usize, p: f64, pitch: f64) -> i32 {
    if n == 0 {
        0
    } else {
        ((n - 1) as f64 * p / pitch + 1e-9).floor() as i32 + 1
    }
}

/// (edge capacities, via capacities) of a probe grid.
fn capacities(gg: &GlobalGraph, g: &Grid) -> (Vec<i32>, Vec<i32>) {
    let (nx, ny, t) = (g.nx, g.ny, gg.cells);
    let free = |l: usize, y: usize, x: usize| g.mask[0][(l * ny + y) * nx + x] == FREE;
    let mut cap = vec![0; gg.n_edges()];
    for l in 0..gg.nl {
        for ty in 0..gg.nty {
            for tx in 0..gg.ntx {
                // boundary to the right: columns cx-1 | cx, rows of tile ty
                if tx + 1 < gg.ntx {
                    let cx = (tx + 1) * t;
                    let mut run = 0;
                    let mut c = 0;
                    for y in ty * t..((ty + 1) * t).min(ny) {
                        if cx < nx && free(l, y, cx - 1) && free(l, y, cx) {
                            run += 1;
                        } else {
                            c += tracks_in_run(run, g.p, gg.track_pitch);
                            run = 0;
                        }
                    }
                    c += tracks_in_run(run, g.p, gg.track_pitch);
                    cap[gg.h_edge(l, tx, ty)] = c;
                }
                if ty + 1 < gg.nty {
                    let cy = (ty + 1) * t;
                    let mut run = 0;
                    let mut c = 0;
                    for x in tx * t..((tx + 1) * t).min(nx) {
                        if cy < ny && free(l, cy - 1, x) && free(l, cy, x) {
                            run += 1;
                        } else {
                            c += tracks_in_run(run, g.p, gg.track_pitch);
                            run = 0;
                        }
                    }
                    c += tracks_in_run(run, g.p, gg.track_pitch);
                    cap[gg.v_edge(l, tx, ty)] = c;
                }
            }
        }
    }
    let s = gg.via_pitch / g.p;
    let s2 = s * s - 1e-9;
    let mut vcap = vec![0; gg.ntx * gg.nty];
    for ty in 0..gg.nty {
        for tx in 0..gg.ntx {
            let mut acc: Vec<(usize, usize)> = vec![];
            for y in ty * t..((ty + 1) * t).min(ny) {
                for x in tx * t..((tx + 1) * t).min(nx) {
                    if g.vmask[0][y * nx + x] != FREE {
                        continue;
                    }
                    if acc.iter().all(|&(ay, ax)| {
                        let (dy, dx) = (ay as f64 - y as f64, ax as f64 - x as f64);
                        dy * dy + dx * dx >= s2
                    }) {
                        acc.push((y, x));
                    }
                }
            }
            vcap[ty * gg.ntx + tx] = acc.len() as i32;
        }
    }
    (cap, vcap)
}

impl GlobalGraph {
    pub fn n_nodes(&self) -> usize {
        self.nl * self.nty * self.ntx
    }
    pub fn n_h(&self) -> usize {
        self.nl * self.nty * self.ntx.saturating_sub(1)
    }
    pub fn n_edges(&self) -> usize {
        self.n_h() + self.nl * self.nty.saturating_sub(1) * self.ntx
    }
    #[inline]
    pub fn node(&self, l: usize, tx: usize, ty: usize) -> usize {
        (l * self.nty + ty) * self.ntx + tx
    }
    /// (layer, tx, ty) of a node
    #[inline]
    pub fn unnode(&self, n: usize) -> (usize, usize, usize) {
        let tx = n % self.ntx;
        let r = n / self.ntx;
        (r / self.nty, tx, r % self.nty)
    }
    /// edge between (tx, ty) and (tx+1, ty) on layer l
    #[inline]
    pub fn h_edge(&self, l: usize, tx: usize, ty: usize) -> usize {
        (l * self.nty + ty) * (self.ntx - 1) + tx
    }
    /// edge between (tx, ty) and (tx, ty+1) on layer l
    #[inline]
    pub fn v_edge(&self, l: usize, tx: usize, ty: usize) -> usize {
        self.n_h() + (l * (self.nty - 1) + ty) * self.ntx + tx
    }
    pub fn capacity(&self, r: Res) -> i32 {
        match r {
            Res::Edge(e) => self.cap[e],
            Res::Via(t) => self.via_cap[t],
        }
    }
    /// Tile (tx, ty) of a point (clamped to the graph).
    pub fn tile_of(&self, p: P) -> (usize, usize) {
        let c = |v: f64, o: f64, n: usize| (((v - o) / self.tile).floor().max(0.0) as usize).min(n.saturating_sub(1));
        (c(p.0, self.ox, self.ntx), c(p.1, self.oy, self.nty))
    }
    /// Centre of tile (tx, ty) in mm.
    pub fn tile_centre(&self, tx: usize, ty: usize) -> P {
        (self.ox + (tx as f64 + 0.5) * self.tile, self.oy + (ty as f64 + 0.5) * self.tile)
    }
    /// Neighbours of a node with the resource used to reach them (fixed order: -x, +x, -y, +y, then other layers).
    pub fn neighbors(&self, n: usize) -> Vec<(usize, Res)> {
        let (l, tx, ty) = self.unnode(n);
        let mut v = Vec::with_capacity(4 + self.nl);
        if tx > 0 {
            v.push((self.node(l, tx - 1, ty), Res::Edge(self.h_edge(l, tx - 1, ty))));
        }
        if tx + 1 < self.ntx {
            v.push((self.node(l, tx + 1, ty), Res::Edge(self.h_edge(l, tx, ty))));
        }
        if ty > 0 {
            v.push((self.node(l, tx, ty - 1), Res::Edge(self.v_edge(l, tx, ty - 1))));
        }
        if ty + 1 < self.nty {
            v.push((self.node(l, tx, ty + 1), Res::Edge(self.v_edge(l, tx, ty))));
        }
        for l2 in 0..self.nl {
            if l2 != l {
                v.push((self.node(l2, tx, ty), Res::Via(ty * self.ntx + tx)));
            }
        }
        v
    }
    /// Resource between two adjacent nodes (None: not adjacent or equal).
    pub fn res_between(&self, a: usize, b: usize) -> Option<Res> {
        self.neighbors(a).into_iter().find(|&(m, _)| m == b).map(|(_, r)| r)
    }
    /// Distinct resources of a set of node paths (a net's tree: each resource counted once per net).
    pub fn path_res(&self, paths: &[Vec<usize>]) -> Vec<Res> {
        let mut s = BTreeSet::new();
        for p in paths {
            for w in p.windows(2) {
                if let Some(r) = self.res_between(w[0], w[1]) {
                    s.insert(r);
                }
            }
        }
        s.into_iter().collect()
    }

    /// RMST of a net's terminals (on their representative points): two-pin connections (i, j) into
    /// `terms[net]`, in Prim order (i is always already connected when j is added).
    pub fn decompose(&self, net: &str) -> Vec<(usize, usize)> {
        let Some(ts) = self.terms.get(net) else { return vec![] };
        let pts: Vec<P> = ts.iter().map(|t| t.xy).collect();
        topology::rmst(&pts).0
    }

    /// Flat cells of `g` (`(l * ny + y) * nx + x`, sorted) whose centres lie in the tiles of `nodes`, dilated by
    /// `margin` tiles in x and y; `all_layers`: on every layer of `g`, else only on the nodes' layers (by name).
    pub fn corridor(&self, g: &Grid, nodes: &[usize], margin: usize, all_layers: bool) -> Vec<usize> {
        // dilated tile set per graph layer (or one set for all layers)
        let mut sets: Vec<BTreeSet<(usize, usize)>> = vec![BTreeSet::new(); self.nl.max(1)];
        for &n in nodes {
            let (l, tx, ty) = self.unnode(n);
            let l = if all_layers { 0 } else { l };
            for y in ty.saturating_sub(margin)..=(ty + margin).min(self.nty - 1) {
                for x in tx.saturating_sub(margin)..=(tx + margin).min(self.ntx - 1) {
                    sets[l].insert((x, y));
                }
            }
        }
        let mut out = vec![];
        for (gl, name) in g.layers.iter().enumerate() {
            let set = if all_layers {
                &sets[0]
            } else {
                match self.layers.iter().position(|x| x == name) {
                    Some(l) => &sets[l],
                    None => continue,
                }
            };
            for &(tx, ty) in set {
                let rng = |o: f64, t: usize, g0: f64, n: usize| {
                    let a = o + t as f64 * self.tile;
                    let b = a + self.tile;
                    let i0 = ((a - g0) / g.p - 1e-9).ceil().max(0.0) as usize;
                    let i1 = ((((b - g0) / g.p - 1e-9).ceil() as i64) - 1).min(n as i64 - 1);
                    (i0, i1)
                };
                let (i0, i1) = rng(self.ox, tx, g.x0, g.nx);
                let (j0, j1) = rng(self.oy, ty, g.y0, g.ny);
                // edge tiles extend to the grid's border
                let i0 = if tx == 0 { 0 } else { i0 };
                let j0 = if ty == 0 { 0 } else { j0 };
                let i1 = if tx + 1 == self.ntx { g.nx as i64 - 1 } else { i1 };
                let j1 = if ty + 1 == self.nty { g.ny as i64 - 1 } else { j1 };
                if i1 < 0 || j1 < 0 {
                    continue;
                }
                for j in j0..=j1 as usize {
                    for i in i0..=i1 as usize {
                        out.push(g.flat(gl, j, i));
                    }
                }
            }
        }
        out.sort_unstable();
        out.dedup();
        out
    }

    /// Nodes touched by an item's copper on routing layer `l` (tracks sampled along their centre line).
    fn item_nodes(&self, it: &Item, l: usize, out: &mut BTreeSet<usize>) {
        let r = it.r;
        let mut add_box = |x0: f64, y0: f64, x1: f64, y1: f64| {
            let (a, b) = (self.tile_of((x0, y0)), self.tile_of((x1, y1)));
            for ty in a.1..=b.1 {
                for tx in a.0..=b.0 {
                    out.insert(self.node(l, tx, ty));
                }
            }
        };
        match &it.shape {
            Shape::Line(pts) if pts.len() >= 2 => {
                for w in pts.windows(2) {
                    let len = crate::geom::dist(w[0], w[1]);
                    let k = ((len / (self.tile / 4.0)).ceil() as usize).max(1);
                    for s in 0..=k {
                        let f = s as f64 / k as f64;
                        let (x, y) = (w[0].0 + (w[1].0 - w[0].0) * f, w[0].1 + (w[1].1 - w[0].1) * f);
                        add_box(x - r, y - r, x + r, y + r);
                    }
                }
            }
            s => {
                let (x0, y0, x1, y1) = s.bbox();
                add_box(x0 - r, y0 - r, x1 + r, y1 + r);
            }
        }
    }
}

impl Ir for GlobalGraph {
    type Params = GlobalParams;
    fn build(b: &Board, ctx: &Ctx, p: &GlobalParams) -> GlobalGraph {
        let m = b.model();
        let rules = ctx.rules(b);
        let obs_names = m.layer_names();
        let layers: Vec<String> = if p.layers.is_empty() { derive::routing_layers(m) } else { p.layers.clone() }.into_iter().filter(|l| obs_names.contains(l)).collect();
        let probe = vec![PROBE.to_string()];
        let (w, clr) = (rules.width(PROBE), rules.clearance(Some(PROBE), None));
        let (vd, vdr) = rules.via(PROBE);
        let track_pitch = (w + clr).max(1e-3);
        let via_pitch = (vd + clr).max(vdr + rules.hole_to_hole).max(1e-3);
        let mut gg = GlobalGraph { layers: layers.clone(), nl: layers.len(), ntx: 0, nty: 0, tile: 1.0, ox: 0.0, oy: 0.0, p: 0.0, cells: 1, track_pitch, via_pitch, cap: vec![], via_cap: vec![], base: Usage::default(), terms: BTreeMap::new() };
        if layers.is_empty() {
            return gg;
        }
        let bbox = m.outline_bbox;
        let stat = Obstacles::with_fills(m, &rules, &|_| false, false, p.fills);
        let gs = Grid::new(bbox, &rules, &stat, &probe, &layers, p.pitch);
        gg.p = gs.p;
        gg.cells = ((p.tile_tracks.max(1) as f64 * track_pitch / gs.p).round() as usize).max(1);
        gg.tile = gg.cells as f64 * gs.p;
        gg.ox = gs.x0 - gs.p / 2.0;
        gg.oy = gs.y0 - gs.p / 2.0;
        gg.ntx = gs.nx.div_ceil(gg.cells);
        gg.nty = gs.ny.div_ceil(gg.cells);
        let (cap, vcap) = capacities(&gg, &gs);
        drop(gs);
        let obs = ctx.ir::<Obstacles>(b, &ObsParams { fills: p.fills });
        let gc = Grid::new(bbox, &rules, &obs, &probe, &layers, p.pitch);
        let (cap2, vcap2) = capacities(&gg, &gc);
        drop(gc);
        gg.base = Usage { edge: cap.iter().zip(&cap2).map(|(a, b)| (a - b).max(0)).collect(), via: vcap.iter().zip(&vcap2).map(|(a, b)| (a - b).max(0)).collect() };
        gg.cap = cap;
        gg.via_cap = vcap;
        // pin map
        let lmap: Vec<Option<usize>> = obs_names.iter().map(|n| layers.iter().position(|x| x == n)).collect();
        let mut by_net: BTreeMap<&str, Vec<&Item>> = BTreeMap::new();
        for it in &obs.items {
            if !it.net.is_empty() {
                by_net.entry(it.net.as_str()).or_default().push(it);
            }
        }
        for net in derive::scored_nets(m) {
            let Some(items) = by_net.get(net.as_str()) else { continue };
            let mut ts = vec![];
            for comp in conn::components(items) {
                let mut nodes = BTreeSet::new();
                let mut rep = None;
                for &i in &comp {
                    let it = items[i];
                    if it.kind == ItemKind::Hole {
                        continue;
                    }
                    let Some(l) = it.layer.and_then(|ol| lmap[ol]) else { continue };
                    gg.item_nodes(it, l, &mut nodes);
                    if it.kind == ItemKind::Pad && rep.is_none() {
                        let c = it.shape.centroid();
                        let (tx, ty) = gg.tile_of(c);
                        rep = Some((gg.node(l, tx, ty), c));
                    }
                }
                if let Some((rep, xy)) = rep {
                    ts.push(Terminal { nodes: nodes.into_iter().collect(), rep, xy });
                }
            }
            if !ts.is_empty() {
                gg.terms.insert(net, ts);
            }
        }
        gg
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::model::Model;
    use serde_json::{json, Value};

    fn rect_pad(num: &str, net: &str, x0: f64, y0: f64, x1: f64, y1: f64) -> Value {
        let (x, y, w, h) = ((x0 + x1) / 2.0, (y0 + y1) / 2.0, x1 - x0, y1 - y0);
        json!({"num": num, "net": net, "x": x, "y": y, "w": w, "h": h, "layers": ["F.Cu"], "type": "smd",
               "poly": [[x0, y0], [x1, y0], [x1, y1], [x0, y1]]})
    }

    /// 20 x 20 mm, one layer, track 0.2 + clearance 0.2 (pitch 0.4, probe grid 0.2, tile 10 tracks = 4 mm).
    fn board(pads: Vec<Value>, nets: &[&str], tracks: Value) -> Model {
        let ns: serde_json::Map<String, Value> = nets.iter().map(|n| (n.to_string(), json!({"class": "Default"}))).collect();
        serde_json::from_value(json!({
            "layers": [{"id": 0, "name": "F.Cu"}],
            "rules": {"copper_edge": 0.3, "hole_clearance": 0.25, "hole_to_hole": 0.25, "min_clearance": 0.0, "min_track": 0.1, "min_via_d": 0.4, "min_drill": 0.2},
            "netclasses": {"Default": {"clearance": 0.2, "track": 0.2, "via_d": 0.6, "via_drill": 0.3}},
            "nets": ns,
            "outline": [{"outer": [[0, 0], [20, 0], [20, 20], [0, 20]], "holes": []}],
            "outline_bbox": [0, 0, 20, 20],
            "footprints": [{"ref": "U1", "x": 10.0, "y": 10.0, "side": "F", "bbox": [0, 0, 20, 20], "pads": pads}],
            "tracks": tracks, "vias": [], "zones": []
        }))
        .unwrap()
    }

    fn gg(m: Model) -> std::sync::Arc<GlobalGraph> {
        let ctx = Ctx::plain(0);
        ctx.ir::<GlobalGraph>(&Board::new(m), &GlobalParams::default())
    }

    #[test]
    fn geometry_of_the_tiles() {
        let g = gg(board(vec![], &[], json!([])));
        assert_eq!((g.nl, g.cells), (1, 20));
        assert!((g.tile - 4.0).abs() < 1e-9 && (g.ox + 0.1).abs() < 1e-9);
        assert_eq!((g.ntx, g.nty), (6, 6));
        assert_eq!(g.n_edges(), 2 * 6 * 5);
        // an open boundary away from the edge: a tile edge of 20 cells holds 10 tracks
        assert_eq!(g.cap[g.h_edge(0, 1, 1)], 10);
        assert_eq!(g.cap[g.v_edge(0, 2, 2)], 10);
        // via pitch 0.8 mm = 4 cells: a 20 x 20 cell tile packs at least 5 x 5 (greedy raster order adds a few
        // at the tile's last column), at most the area bound
        let v = g.via_cap[g.ntx + 1];
        assert!((25..=30).contains(&v), "{v}");
        assert_eq!(g.base, Usage::zero(&g));
    }

    #[test]
    fn open_channel_and_wall() {
        // tile row 1 is y in [3.9, 7.9); walls along x over x in [2, 14], gap y in (5, 7): (2 - 2 * 0.3) / 0.4 + 1 = 4
        let pads = vec![rect_pad("1", "", 2.0, 3.0, 14.0, 5.0), rect_pad("2", "", 2.0, 7.0, 14.0, 9.0), rect_pad("3", "", 10.0, 7.5, 13.0, 16.0)];
        let g = gg(board(pads, &[], json!([])));
        assert_eq!(g.cap[g.h_edge(0, 0, 1)], 4, "channel of 2 mm between the walls");
        assert_eq!(g.cap[g.h_edge(0, 1, 1)], 4);
        // pad 3 is a wall over the boundary x = 11.9 for tile rows 2 and 3 (y in [7.9, 15.9))
        assert_eq!(g.cap[g.h_edge(0, 2, 2)], 0);
        assert_eq!(g.cap[g.h_edge(0, 2, 3)], 0);
        // row 4: free from 16 + 0.33 to the edge clearance (19.6): cells 16.4 .. 19.4 = 16 cells -> 8 tracks
        assert_eq!(g.cap[g.h_edge(0, 2, 4)], 8);
        // the walls block the horizontal boundaries they span completely
        assert_eq!(g.cap[g.v_edge(0, 1, 0)], 0, "x in [3.9, 7.9) at y = 3.9: inside pad 1");
        // vias fit in the channel (centre band y in (5.5, 6.5)) but not inside pad 3
        assert!(g.via_cap[g.ntx + 1] > 0);
    }

    #[test]
    fn existing_tracks_are_base_usage_and_pins_are_mapped() {
        let pads = vec![rect_pad("1", "A", 1.5, 9.5, 2.5, 10.5), rect_pad("2", "A", 17.5, 9.5, 18.5, 10.5), rect_pad("3", "A", 9.5, 17.5, 10.5, 18.5)];
        let tracks = json!([{"net": "A", "layer": "F.Cu", "a": [2.0, 10.0], "b": [18.0, 10.0], "w": 0.2, "uuid": "t1"}]);
        let g = gg(board(pads, &["A"], tracks));
        // the track crosses every vertical tile boundary of tile row 2 (y in [7.9, 11.9)) once
        for tx in 0..4 {
            assert!(g.base.edge[g.h_edge(0, tx, 2)] >= 1, "tx {tx}");
            assert_eq!(g.base.edge[g.h_edge(0, tx, 0)], 0);
        }
        let ts = &g.terms["A"];
        assert_eq!(ts.len(), 2, "pads 1 and 2 are one component through the track");
        let first = ts.iter().find(|t| t.nodes.len() > 1).unwrap();
        assert!(first.nodes.contains(&g.node(0, 0, 2)) && first.nodes.contains(&g.node(0, 4, 2)));
        let lone = ts.iter().find(|t| t.nodes.len() == 1).unwrap();
        assert_eq!(lone.rep, g.node(0, 2, 4));
        assert_eq!(g.decompose("A").len(), 1);
    }

    #[test]
    fn corridor_contains_the_path_cells_and_is_deterministic() {
        let m = crate::zoo::fixtures::crossing();
        let b = Board::new(m);
        let ctx = Ctx::plain(0);
        let g = ctx.ir::<GlobalGraph>(&b, &GlobalParams::default());
        let ctx2 = Ctx::plain(0);
        let g2 = ctx2.ir::<GlobalGraph>(&b, &GlobalParams::default());
        assert_eq!((g.cap.clone(), g.via_cap.clone(), g.base.clone(), g.terms.clone()), (g2.cap.clone(), g2.via_cap.clone(), g2.base.clone(), g2.terms.clone()));
        let nets: Vec<String> = derive::signal_nets(b.model());
        let grid = ctx.ir::<Grid>(&b, &crate::zoo::ir::grid::GridParams { nets, layers: g.layers.clone(), pitch: None, obs: ObsParams::default() });
        let path = vec![g.node(0, 1, 1), g.node(0, 2, 1), g.node(1, 2, 1), g.node(1, 2, 2)];
        let c0 = g.corridor(&grid, &path, 0, false);
        let set: BTreeSet<usize> = c0.iter().cloned().collect();
        for &n in &path {
            let (l, tx, ty) = g.unnode(n);
            let (x, y) = g.tile_centre(tx, ty);
            let (j, i) = grid.cell_of(x, y);
            assert!(set.contains(&grid.flat(l, j as usize, i as usize)), "tile centre of node {n}");
        }
        // no cell outside the path's tiles on its layers; the margin only adds
        for &f in &c0 {
            let (l, y, x) = grid.unflat(f);
            let (tx, ty) = g.tile_of(grid.xy(y, x));
            assert!(path.contains(&g.node(l, tx, ty)));
        }
        let per_tile = (g.cells * g.cells) as usize;
        assert!(c0.len() >= 4 * per_tile - 1 && c0.len() <= 4 * per_tile + 1, "{} vs {}", c0.len(), 4 * per_tile);
        let c1 = g.corridor(&grid, &path, 1, true);
        assert!(set.iter().all(|f| c1.binary_search(f).is_ok()) && c1.len() > c0.len());
        assert_eq!(c1, g2.corridor(&grid, &path, 1, true));
    }

    #[test]
    fn usage_accounting() {
        let g = gg(board(vec![], &[], json!([])));
        let mut u = Usage::zero(&g);
        let e = Res::Edge(g.h_edge(0, 1, 1));
        for _ in 0..12 {
            u.add(e, 1);
        }
        assert_eq!(u.over(&g, e), 2);
        assert_eq!(u.total_overflow(&g), 2);
        assert_eq!(u.overflowed(&g), 1);
        let a = g.node(0, 1, 1);
        assert_eq!(g.res_between(a, g.node(0, 2, 1)), Some(e));
        assert_eq!(g.res_between(a, g.node(0, 3, 1)), None);
        let r = g.path_res(&[vec![a, g.node(0, 2, 1)], vec![g.node(0, 2, 1), a]]);
        assert_eq!(r, vec![e]);
    }
}
