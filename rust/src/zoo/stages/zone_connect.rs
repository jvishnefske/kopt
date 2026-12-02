//! `zone-connect` (Post): closes the missing connections of zone nets that are left after the plane fan-out,
//! generically, by the class of the net (`zoo::derive::net_kinds`):
//!
//! 1. **vias** (`NetKind::Plane`: the net has fill on some layer): each pad component that is not joined to the
//!    net's main fill group (`place::PlaneNet`) gets one through via whose centre lies inside a main fill piece
//!    (any layer, at least the via radius inside the piece's edge, last-known fills): a via in the pad (SMD pads),
//!    else a via on rings around the pad with a straight stub on the pad layer, nearest first. Every candidate is
//!    checked exactly (`Obstacles::check_via` / `check_track` against the board, and against the copper this stage
//!    added before);
//! 2. **tracks** (what is still open, and `NetKind::ZoneTracks` nets: no fill of the net anywhere): a Lee wavefront on
//!    the `Grid` IR from each open component to the nearest same-net copper: main-group pads / tracks / vias, cells
//!    inside a main fill piece on a routing layer, or (plane nets) a cell where a through via would land inside a
//!    main fill piece of any layer (the via is added). For ZoneTracks nets the components are joined to each other
//!    (a tree, as `greedy-lee`). Each path is checked exactly before it is kept.
//!
//! No rip-up; nothing of the input is removed. Budget: one unit per via candidate, one per search node expansion.
//! The zone fills are not refilled (as everywhere in the zoo): a via or track end in a stale fill is counted as
//! joined, as KiCad will after its refill unless the fill no longer reaches there.

use std::cmp::Reverse;
use std::collections::{BTreeMap, BTreeSet, BinaryHeap, HashMap};

use crate::geom::{dist, merge_collinear, Shape, P};
use crate::model::Model;
use crate::obstacles::{check_new_copper, Item, Kind as ItemKind, NetRoute, NewVia, Obstacles, Routes, Seg};
use crate::place::{self, Piece, PlaneNet};
use crate::route::grid::{Grid, FREE};
use crate::route::{conn, general};
use crate::rules::Rules;
use crate::zoo::derive::{self, NetKind};
use crate::zoo::ir::fill_safe::{FillSafe, FillSafeParams};
use crate::zoo::ir::grid::GridParams;
use crate::zoo::ir::obstacles::ObsParams;
use crate::zoo::registry::Registry;
use crate::zoo::{score, Board, Ctx, Kind, Stage};

pub struct ZoneConnect {
    pub name: String,
    pub vias: bool,
    pub tracks: bool,
    /// cost of a via in grid steps (track phase)
    pub via_cost: f64,
    /// via candidate rings around a pad, up to this many via pitches (diameter + clearance) out
    pub rings: usize,
}

impl Default for ZoneConnect {
    fn default() -> Self {
        ZoneConnect { name: "zone-connect".into(), vias: true, tracks: true, via_cost: 10.0, rings: 4 }
    }
}

pub fn register(r: &mut Registry) {
    r.stage(ZoneConnect::default(), "zone nets left open: a via into the net's fill near each open pad, else a track to the nearest same-net copper / fill");
    r.stage(ZoneConnect { name: "zone-connect-vias".into(), tracks: false, ..Default::default() }, "zone-connect, via phase only (a via into the fill near each open zone-net pad)");
}

impl Stage for ZoneConnect {
    fn name(&self) -> &str {
        &self.name
    }
    fn kind(&self) -> Kind {
        Kind::Post
    }
    fn run(&self, b: &Board, ctx: &Ctx) -> anyhow::Result<Board> {
        let open = |b: &Board| -> Vec<String> {
            let s = score::fast(b, ctx);
            derive::zone_nets_scored(b.model()).into_iter().filter(|n| s.per_net.contains_key(n)).collect()
        };
        let nets = open(b);
        if nets.is_empty() {
            return Ok(b.clone());
        }
        let mut cur = b.clone();
        if self.vias {
            cur = via_phase(&cur, ctx, &nets, self.rings, &self.name, false);
        }
        if self.tracks && !ctx.budget.exhausted() {
            let nets = open(&cur);
            if !nets.is_empty() {
                cur = track_phase(&cur, ctx, &nets, self.via_cost, &self.name);
            }
        }
        Ok(cur)
    }
}

/// Distance from `p` to the boundary of a fill piece.
fn edge_dist(pc: &Piece, p: P) -> f64 {
    let pt = Shape::Point(p);
    let ring = |r: &Vec<P>| {
        let mut v = r.clone();
        if let Some(f) = r.first() {
            v.push(*f);
        }
        Shape::Line(v).distance(&pt)
    };
    let mut d = ring(&pc.poly.outer);
    for h in &pc.poly.holes {
        d = d.min(ring(h));
    }
    d
}

/// `p` lies inside a piece of `pieces` (on `layer` when given), at least `margin` from its edge.
fn in_pieces(pieces: &[&Piece], p: P, layer: Option<usize>, margin: f64) -> bool {
    pieces.iter().any(|pc| layer.map(|l| l == pc.layer).unwrap_or(true) && place::in_piece(pc, p) && edge_dist(pc, p) >= margin)
}

/// New copper this stage added so far, for the exact check of the next candidate (linear: it stays small).
#[derive(Default)]
struct Added {
    items: Vec<Item>,
}

impl Added {
    fn push_route(&mut self, obs: &Obstacles, net: &str, r: &NetRoute) {
        self.items.extend(conn::route_items(obs, &[(net.to_string(), r.clone())].into_iter().collect()));
        for v in &r.vias {
            self.items.push(Item { shape: Shape::Point(v.xy), r: v.drill / 2.0, net: net.into(), layer: None, kind: ItemKind::Hole, refd: "newvia".into(), clr: None, tag: None });
        }
    }

    /// Foreign copper added so far keeps the refilled zone of `net` out of the disc (p, r) on `layer`.
    fn knocks(&self, rules: &Rules, net: &str, layer: usize, p: P, r: f64) -> bool {
        let pt = Shape::Point(p);
        self.items.iter().any(|it| it.net != net && it.kind != ItemKind::Hole && (it.layer.is_none() || it.layer == Some(layer)) && pt.distance(&it.shape) - it.r - rules.clr(net, &it.net) < r - 1e-9)
    }

    /// `r` (of `net`) keeps clearance, hole clearance and hole-to-hole to everything added so far.
    fn clear(&self, obs: &Obstacles, net: &str, r: &NetRoute, rules: &Rules) -> bool {
        let mine = conn::route_items(obs, &[(net.to_string(), r.clone())].into_iter().collect());
        for it in &self.items {
            for m in &mine {
                if it.kind == ItemKind::Hole {
                    continue;
                }
                if it.layer == m.layer && it.net != net && m.shape.distance(&it.shape) - m.r - it.r < rules.clr(net, &it.net) - 1e-6 {
                    return false;
                }
            }
            for v in &r.vias {
                let d = Shape::Point(v.xy).distance(&it.shape);
                if it.kind == ItemKind::Hole && d - v.drill / 2.0 - it.r < obs.hole_to_hole - 1e-6 {
                    return false;
                }
                if it.kind != ItemKind::Hole && it.net != net && d - v.drill / 2.0 - it.r < obs.hole_clearance - 1e-6 {
                    return false;
                }
            }
            if it.kind == ItemKind::Hole && it.net != net {
                for m in &mine {
                    if m.shape.distance(&it.shape) - m.r - it.r < obs.hole_clearance - 1e-6 {
                        return false;
                    }
                }
            }
        }
        true
    }
}

fn pad_index(m: &Model) -> HashMap<String, Vec<(usize, usize)>> {
    let mut by: HashMap<String, Vec<(usize, usize)>> = HashMap::new();
    for (fi, f) in m.footprints.iter().enumerate() {
        for (pi, p) in f.pads.iter().enumerate() {
            by.entry(format!("{}.{}", f.reference, p.num)).or_default().push((fi, pi));
        }
    }
    by
}

/// Phase 1: a via into the main fill near every open pad component of the plane nets in `nets`; where none lands
/// in the main fill, a via into the fill of another pad-bearing group of the net (split planes, P1c-2: the two
/// groups merge, one missing connection less). `split_only`: only the second kind (`fanout-v3` after its own main
/// landings).
fn via_phase(b: &Board, ctx: &Ctx, nets: &[String], rings: usize, stage: &str, split_only: bool) -> Board {
    let m = b.model();
    let rules = ctx.rules(b);
    let obs = ctx.ir::<Obstacles>(b, &ObsParams::default());
    let kinds = derive::net_kinds(m);
    let pns: BTreeMap<String, PlaneNet> = place::plane_nets(m, &obs).into_iter().map(|p| (p.net.clone(), p)).collect();
    let pads = pad_index(m);
    let all: Vec<usize> = (0..obs.layers.len()).collect();
    let mut added = Added::default();
    let mut routes = Routes::new();
    let (mut tried, mut joined, mut split) = (0usize, 0usize, 0usize);
    // the refill-safe landing test of other groups' fills, built only when a net needs it
    let mut fs: Option<std::sync::Arc<FillSafe>> = None;
    let t = rules.setup.get("min_track").copied().unwrap_or(0.0).max(1e-3);
    'nets: for n in nets {
        if kinds.get(n) != Some(&NetKind::Plane) {
            continue;
        }
        let Some(pn) = pns.get(n) else { continue };
        let main = pn.main_pieces();
        if main.is_empty() {
            continue;
        }
        let others = crate::zoo::ir::fill_safe::other_groups(pn);
        if split_only && others.is_empty() {
            continue;
        }
        let (vd, vdr) = rules.via(n);
        let w = rules.width(n);
        let clr = rules.clr(n, "");
        let mut done: BTreeSet<usize> = BTreeSet::new();
        // groups joined to each other by this phase (ids are `PlaneNet` group ids)
        let mut dsu = conn::Dsu::new(pn.group.len() + pn.pieces.len());
        for (ci, cp) in pn.cpads.iter().enumerate() {
            let g = pn.group[ci];
            if g == pn.main || done.contains(&g) {
                continue;
            }
            // per pad of the component: (layer name, centre, candidates: via in the pad (SMD), then rings around
            // it, nearest first, 16 directions)
            let mut per_pad: Vec<PadCands> = vec![];
            for (key, centre) in cp {
                let Some(&(fi, pi)) = pads.get(key).and_then(|v| v.iter().min_by(|a, b| {
                    let pa = &m.footprints[a.0].pads[a.1];
                    let pb = &m.footprints[b.0].pads[b.1];
                    dist((pa.x, pa.y), *centre).partial_cmp(&dist((pb.x, pb.y), *centre)).unwrap()
                })) else { continue };
                let p = &m.footprints[fi].pads[pi];
                let Some(lname) = p.layers.iter().find(|l| obs.layer_index(l).is_some()).cloned() else { continue };
                let c = (p.x, p.y);
                let half = p.w.max(p.h) / 2.0;
                let mut cand: Vec<(f64, P)> = vec![];
                if p.drill <= 0.0 {
                    cand.push((0.0, c));
                }
                let step = vd + clr;
                for k in 0..rings {
                    let r = half + vd / 2.0 + clr + k as f64 * step / 2.0;
                    for a in 0..16 {
                        let t = a as f64 * std::f64::consts::TAU / 16.0;
                        cand.push((r, (c.0 + r * t.cos(), c.1 + r * t.sin())));
                    }
                }
                let excl = if p.drill <= 0.0 { obs.layer_index(&lname) } else { None };
                per_pad.push((lname, c, excl, cand));
            }
            // the exact checks of a candidate (stub on the pad layer, through via, against this phase's copper)
            let legal = |lname: &str, c: P, r: f64, xy: P, added: &Added| -> Option<NetRoute> {
                let mut nr = NetRoute { segs: vec![], vias: vec![NewVia { xy, d: vd, drill: vdr, layers: None }] };
                if r > 0.0 {
                    nr.segs.push(Seg { layer: lname.to_string(), a: c, b: xy, w });
                    if !obs.check_track(c, xy, w, n, lname, &rules).0 {
                        return None;
                    }
                }
                if !obs.check_via(xy, vd, vdr, n, &all, &rules).0 || !added.clear(&obs, n, &nr, &rules) {
                    return None;
                }
                Some(nr)
            };
            let mut ok = false;
            if !split_only {
                'pads: for (lname, c, _, cand) in &per_pad {
                    for &(r, xy) in cand {
                        tried += 1;
                        if !ctx.budget.spend(1) {
                            break 'nets;
                        }
                        if !in_pieces(&main, xy, None, vd / 2.0) {
                            continue;
                        }
                        let Some(nr) = legal(lname, *c, r, xy, &added) else { continue };
                        added.push_route(&obs, n, &nr);
                        let e = routes.entry(n.clone()).or_default();
                        e.segs.extend(nr.segs);
                        e.vias.extend(nr.vias);
                        ok = true;
                        break 'pads;
                    }
                }
            }
            if !ok && others.iter().any(|&y| dsu.find(y) != dsu.find(g)) {
                let f = fs.get_or_insert_with(|| ctx.ir::<FillSafe>(b, &FillSafeParams::default())).clone();
                f.others_charge(b, ctx);
                let gr = dsu.find(g);
                let same: BTreeSet<usize> = (0..pn.group.len() + pn.pieces.len()).filter(|&y| dsu.find(y) == gr).collect();
                let skip = |y: usize| same.contains(&y);
                'pads2: for (lname, c, excl, cand) in &per_pad {
                    let allowed: Vec<usize> = all.iter().copied().filter(|l| Some(*l) != *excl).collect();
                    for &(r, xy) in cand {
                        tried += 1;
                        if !ctx.budget.spend(1) {
                            break 'nets;
                        }
                        let extra = |l: usize, q: P, rr: f64| added.knocks(&rules, n, l, q, rr);
                        let Some((l, y)) = f.land_any(&obs, &rules, n, xy, vd / 2.0, t, Some(&allowed), &skip, &extra) else { continue };
                        let (probe_ok, work) = f.probe_group(&obs, &rules, n, y, l, xy, vd / 2.0, t, vd / 2.0 + 3.0 * (vd + clr), &extra);
                        if !ctx.budget.spend(work + 1) {
                            break 'nets;
                        }
                        if !probe_ok {
                            continue;
                        }
                        let Some(nr) = legal(lname, *c, r, xy, &added) else { continue };
                        added.push_route(&obs, n, &nr);
                        let e = routes.entry(n.clone()).or_default();
                        e.segs.extend(nr.segs);
                        e.vias.extend(nr.vias);
                        dsu.union(g, y);
                        split += 1;
                        ok = true;
                        break 'pads2;
                    }
                }
            }
            if ok {
                done.insert(g);
                joined += 1;
            }
        }
    }
    if !split_only {
        ctx.event(stage, "vias", serde_json::json!({"nets": nets.len(), "candidates": tried, "joined": joined}));
    }
    if split > 0 || (split_only && tried > 0) {
        ctx.event(stage, "split-plane", serde_json::json!({"nets": nets.len(), "candidates": tried, "joined": split}));
    }
    if routes.is_empty() {
        return b.clone();
    }
    // the exact check of everything together (the linear checks above should make this a no-op)
    let bad = check_new_copper(&obs, &routes, &rules);
    routes.retain(|n, _| !bad.contains_key(n));
    b.apply(&general::Edits { engine: stage.into(), rip_mode: "none".into(), routes, no_merge: true, ..Default::default() })
}

/// The split-plane landings of [`via_phase`] alone, for the open plane nets of `b` that have a pad-bearing fill
/// group other than the main one (`fanout-v3` after its main landings). Boards without such a net: `b` itself, no
/// budget spent.
pub fn split_plane_vias(b: &Board, ctx: &Ctx, stage: &str) -> Board {
    let m = b.model();
    if m.zone_nets().is_empty() {
        return b.clone();
    }
    let fs = ctx.ir::<FillSafe>(b, &FillSafeParams::default());
    let cand: Vec<String> = fs.nets.keys().filter(|n| !fs.other_groups(n).is_empty()).cloned().collect();
    if cand.is_empty() {
        return b.clone();
    }
    let s = score::fast(b, ctx);
    let nets: Vec<String> = cand.into_iter().filter(|n| s.per_net.contains_key(n)).collect();
    if nets.is_empty() {
        return b.clone();
    }
    via_phase(b, ctx, &nets, 4, stage, true)
}

/// Via candidates of one pad: (pad layer name, pad centre, the layer a via landing must avoid, (ring radius, site)).
type PadCands = (String, P, Option<usize>, Vec<(f64, P)>);
/// `Grid::kernels` (track, via, ring offsets).
type Kernels = (Vec<(i64, i64)>, Vec<(i64, i64)>, Vec<(i64, i64)>);

/// Search state on the grid (as `greedy-lee`'s, with lazily evaluated targets).
struct Maze<'a> {
    g: &'a Grid,
    wall_t: Vec<bool>,
    wall_v: Vec<bool>,
    dist: Vec<f64>,
    prev: Vec<usize>,
}

const NONE: usize = usize::MAX;

impl<'a> Maze<'a> {
    fn usable(&self, k: usize, ni: i32, f: usize) -> bool {
        let v = self.g.mask[k][f];
        (v == FREE || v == ni) && !self.wall_t[f]
    }

    fn via_ok(&self, k: usize, ni: i32, c: usize) -> bool {
        let v = self.g.vmask[k][c];
        (v == FREE || v == ni) && !self.wall_v[c]
    }

    /// Wavefront from `src` to the first cell where `tgt` says 1 (copper there) or 2 (a via there joins).
    fn search(&mut self, k: usize, ni: i32, src: &[usize], via_cost: f64, ctx: &Ctx, tgt: &mut dyn FnMut(&Self, usize) -> u8) -> Option<(Vec<usize>, u8)> {
        let g = self.g;
        let (nx, ny, nl) = (g.nx, g.ny, g.l);
        let plane = nx * ny;
        let mut heap: BinaryHeap<Reverse<(u64, usize)>> = BinaryHeap::new();
        let mut seen: Vec<usize> = vec![];
        for &s in src {
            if self.dist[s].is_infinite() {
                seen.push(s);
            }
            self.dist[s] = 0.0;
            self.prev[s] = NONE;
            heap.push(Reverse((0, s)));
        }
        let mut found = (NONE, 0u8);
        let mut pops = 0u64;
        while let Some(Reverse((pr, u))) = heap.pop() {
            if (pr as f64) > self.dist[u] * 1e6 + 0.5 {
                continue;
            }
            pops += 1;
            if pops.is_multiple_of(1024) && !ctx.budget.spend(1024) {
                break;
            }
            if self.dist[u] > 0.0 {
                let t = tgt(self, u);
                if t != 0 {
                    found = (u, t);
                    break;
                }
            }
            let (l, y, x) = g.unflat(u);
            let du = self.dist[u];
            let mut relax = |v: usize, c: f64, this: &mut Self, heap: &mut BinaryHeap<Reverse<(u64, usize)>>| {
                if du + c < this.dist[v] {
                    if this.dist[v].is_infinite() {
                        seen.push(v);
                    }
                    this.dist[v] = du + c;
                    this.prev[v] = u;
                    heap.push(Reverse((((du + c) * 1e6) as u64, v)));
                }
            };
            for (dy, dx, c) in [(-1i64, 0i64, 1.0), (1, 0, 1.0), (0, -1, 1.0), (0, 1, 1.0), (-1, -1, 1.5), (-1, 1, 1.5), (1, -1, 1.5), (1, 1, 1.5)] {
                let (yy, xx) = (y as i64 + dy, x as i64 + dx);
                if yy < 0 || xx < 0 || yy >= ny as i64 || xx >= nx as i64 {
                    continue;
                }
                let v = g.flat(l, yy as usize, xx as usize);
                if self.usable(k, ni, v) {
                    relax(v, c, self, &mut heap);
                }
            }
            let p = y * nx + x;
            if self.via_ok(k, ni, p) {
                for l2 in 0..nl {
                    let v = l2 * plane + p;
                    if l2 != l && self.usable(k, ni, v) {
                        relax(v, via_cost, self, &mut heap);
                    }
                }
            }
        }
        ctx.budget.spend(pops % 1024);
        let path = (found.0 != NONE).then(|| {
            let mut p = vec![found.0];
            while self.prev[*p.last().unwrap()] != NONE {
                p.push(self.prev[*p.last().unwrap()]);
            }
            p.reverse();
            (p, found.1)
        });
        for v in seen {
            self.dist[v] = f64::INFINITY;
            self.prev[v] = NONE;
        }
        path
    }

    fn wall(&mut self, cells: &[usize], vias: &[usize], kernels: &Kernels) {
        let g = self.g;
        let (nx, ny) = (g.nx as i64, g.ny as i64);
        let (kt, kvt, kvv) = kernels;
        let inb = |y: i64, x: i64| y >= 0 && x >= 0 && y < ny && x < nx;
        for &f in cells {
            let (l, y, x) = g.unflat(f);
            for &(dy, dx) in kt {
                if inb(y as i64 + dy, x as i64 + dx) {
                    self.wall_t[g.flat(l, (y as i64 + dy) as usize, (x as i64 + dx) as usize)] = true;
                }
            }
            for &(dy, dx) in kvt {
                if inb(y as i64 + dy, x as i64 + dx) {
                    self.wall_v[((y as i64 + dy) * nx + x as i64 + dx) as usize] = true;
                }
            }
        }
        for &c in vias {
            let (y, x) = ((c / g.nx) as i64, (c % g.nx) as i64);
            for &(dy, dx) in kvt {
                if inb(y + dy, x + dx) {
                    for l in 0..g.l {
                        self.wall_t[g.flat(l, (y + dy) as usize, (x + dx) as usize)] = true;
                    }
                }
            }
            for &(dy, dx) in kvv {
                if inb(y + dy, x + dx) {
                    self.wall_v[((y + dy) * nx + x + dx) as usize] = true;
                }
            }
        }
    }
}

/// Segments and vias of one cell path (+ a via at its end when `end_via`).
fn realise(g: &Grid, k: usize, p: &[usize], end_via: bool) -> NetRoute {
    let mut segs = vec![];
    let mut vias: Vec<NewVia> = vec![];
    let mut run: Vec<P> = vec![];
    let mut run_l = usize::MAX;
    let mut run_w = 0.0;
    let flush = |run: &mut Vec<P>, l: usize, w: f64, segs: &mut Vec<Seg>| {
        if run.len() >= 2 {
            for s in merge_collinear(run).windows(2) {
                segs.push(Seg { layer: g.layers[l].clone(), a: s[0], b: s[1], w });
            }
        }
        run.clear();
    };
    for w in p.windows(2) {
        let ((l0, y0, x0), (l1, y1, x1)) = (g.unflat(w[0]), g.unflat(w[1]));
        if l0 != l1 {
            flush(&mut run, run_l, run_w, &mut segs);
            let (d, dr) = g.via_at(k, y1 * g.nx + x1);
            let xy = g.xy(y1, x1);
            if !vias.iter().any(|v| v.xy == xy) {
                vias.push(NewVia { xy, d, drill: dr, layers: None });
            }
            continue;
        }
        let sw = g.seg_w(k, w[0], w[1]);
        if l0 != run_l || (sw - run_w).abs() > 1e-12 {
            let last = run.last().copied();
            flush(&mut run, run_l, run_w, &mut segs);
            if let Some(q) = last {
                if l0 == run_l {
                    run.push(q);
                }
            }
        }
        if run.is_empty() {
            run.push(g.xy(y0, x0));
        }
        run.push(g.xy(y1, x1));
        run_l = l0;
        run_w = sw;
    }
    flush(&mut run, run_l, run_w, &mut segs);
    if end_via {
        if let Some(&e) = p.last() {
            let (_, y, x) = g.unflat(e);
            let xy = g.xy(y, x);
            if !vias.iter().any(|v| v.xy == xy) {
                let (d, dr) = g.via_at(k, y * g.nx + x);
                vias.push(NewVia { xy, d, drill: dr, layers: None });
            }
        }
    }
    NetRoute { segs: general::split_at_junctions(&segs), vias }
}

/// Phase 2: tracks from every open component to the nearest same-net copper (see the module doc).
fn track_phase(b: &Board, ctx: &Ctx, nets: &[String], via_cost: f64, stage: &str) -> Board {
    let m = b.model();
    let rules = ctx.rules(b);
    let layers = derive::routing_layers(m);
    let obs = ctx.ir::<Obstacles>(b, &ObsParams::default());
    let g = ctx.ir::<Grid>(b, &GridParams { nets: nets.to_vec(), layers, pitch: None, obs: ObsParams::default() });
    if g.l == 0 || g.nx == 0 || g.ny == 0 {
        return b.clone();
    }
    let kinds = derive::net_kinds(m);
    let pns: BTreeMap<String, PlaneNet> = place::plane_nets(m, &obs).into_iter().map(|p| (p.net.clone(), p)).collect();
    let kernels = g.kernels(&rules);
    let size = g.l * g.ny * g.nx;
    let plane = g.nx * g.ny;
    let mut mz = Maze { g: &g, wall_t: vec![false; size], wall_v: vec![false; plane], dist: vec![f64::INFINITY; size], prev: vec![NONE; size] };
    let mut kept = Routes::new();
    let mut joined = 0usize;
    for n in nets {
        if ctx.budget.exhausted() {
            break;
        }
        let (Some(&k), Some(&ni)) = (g.cls_of.get(n), g.ni.get(n)) else { continue };
        // the net's copper components, in the order of `place::plane_nets` (same items, same filter)
        let items: Vec<&Item> = obs.items.iter().filter(|it| it.net == *n && it.refd != "zone").collect();
        let comps = conn::components(&items);
        let cells_of = |comp: &[usize], mz: &Maze| -> BTreeSet<usize> {
            let mut cs = BTreeSet::new();
            for &i in comp {
                let it = items[i];
                if it.kind == ItemKind::Hole {
                    continue;
                }
                if let Some(li) = it.layer.and_then(|ol| g.lmap.iter().position(|&x| x == ol)) {
                    cs.extend(g.copper_cells(it, li).into_iter().filter(|&f| mz.usable(k, ni, f)));
                }
            }
            cs
        };
        let pn = pns.get(n);
        let plane_net = kinds.get(n) == Some(&NetKind::Plane) && pn.map(|p| comps.len() == p.group.len() && !p.main_pieces().is_empty()).unwrap_or(false);
        // groups: a plane net joins every component to the main group; a track net grows one tree
        let mut groups: BTreeMap<usize, Vec<usize>> = BTreeMap::new();
        for ci in 0..comps.len() {
            let gid = if plane_net { pn.unwrap().group[ci] } else { ci };
            groups.entry(gid).or_default().push(ci);
        }
        let main_gid = if plane_net { pn.unwrap().main } else { groups.keys().next().copied().unwrap_or(0) };
        // (the main group of a plane net may hold fill pieces only: no pad reaches the plane yet)
        let main_comps = groups.remove(&main_gid).unwrap_or_default();
        let mut tree: BTreeSet<usize> = BTreeSet::new();
        for ci in &main_comps {
            tree.extend(cells_of(&comps[*ci], &mz));
        }
        let pieces: Vec<&Piece> = if plane_net { pn.unwrap().main_pieces() } else { vec![] };
        let (vd, _) = rules.via(n);
        let w = rules.width(n);
        let mut cache_v: HashMap<usize, bool> = HashMap::new();
        let mut routes_n = NetRoute::default();
        let (mut wall_c, mut wall_v): (Vec<usize>, Vec<usize>) = (vec![], vec![]);
        for (_, cis) in groups {
            if ctx.budget.exhausted() {
                break;
            }
            let mut src: BTreeSet<usize> = BTreeSet::new();
            for ci in &cis {
                src.extend(cells_of(&comps[*ci], &mz));
            }
            if src.is_empty() || (tree.is_empty() && pieces.is_empty()) {
                if !plane_net && tree.is_empty() {
                    tree = src;
                }
                continue;
            }
            let src_v: Vec<usize> = src.iter().cloned().collect();
            let found = {
                let tree_r = &tree;
                let srcs = &src;
                let pcs = &pieces;
                let cache = &mut cache_v;
                let mut tgt = |mz: &Maze, u: usize| -> u8 {
                    if srcs.contains(&u) {
                        return 0;
                    }
                    if tree_r.contains(&u) {
                        return 1;
                    }
                    if pcs.is_empty() {
                        return 0;
                    }
                    let (l, y, x) = mz.g.unflat(u);
                    let xy = mz.g.xy(y, x);
                    if in_pieces(pcs, xy, Some(mz.g.lmap[l]), w) {
                        return 1;
                    }
                    let c = y * mz.g.nx + x;
                    let v = *cache.entry(c).or_insert_with(|| mz.via_ok(k, ni, c) && in_pieces(pcs, xy, None, vd / 2.0));
                    if v {
                        2
                    } else {
                        0
                    }
                };
                mz.search(k, ni, &src_v, via_cost, ctx, &mut tgt)
            };
            let Some((path, how)) = found else { continue };
            let r = realise(&g, k, &path, how == 2);
            let mut trial = kept.clone();
            let e = trial.entry(n.clone()).or_default();
            e.segs.extend(routes_n.segs.iter().cloned());
            e.vias.extend(routes_n.vias.iter().cloned());
            e.segs.extend(r.segs.iter().cloned());
            e.vias.extend(r.vias.iter().cloned());
            if !check_new_copper(&obs, &trial, &rules).is_empty() {
                ctx.event(stage, "rejected", serde_json::json!({"net": n}));
                continue;
            }
            wall_v.extend(path.windows(2).filter(|w| w[0] / plane != w[1] / plane).map(|w| w[1] % plane).chain((how == 2).then(|| path[path.len() - 1] % plane)));
            wall_c.extend(path.iter().cloned());
            tree.extend(path.iter().cloned());
            tree.extend(src);
            routes_n.segs.extend(r.segs);
            routes_n.vias.extend(r.vias);
            joined += 1;
        }
        if !routes_n.segs.is_empty() || !routes_n.vias.is_empty() {
            kept.insert(n.clone(), routes_n);
        }
        // walls for the nets after this one (not during it: they would block its own later paths)
        mz.wall(&wall_c, &wall_v, &kernels);
    }
    ctx.event(stage, "tracks", serde_json::json!({"nets": nets.len(), "joined": joined}));
    if kept.is_empty() {
        return b.clone();
    }
    b.apply(&general::Edits { engine: stage.into(), rip_mode: "none".into(), routes: kept, no_merge: true, ..Default::default() })
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::zoo::fixtures;

    fn vias_only() -> ZoneConnect {
        ZoneConnect { name: "zone-connect-vias".into(), tracks: false, ..Default::default() }
    }

    #[test]
    fn open_pad_lands_on_the_split_piece_with_a_pad() {
        let ctx = Ctx::plain(0);
        let b = Board::new(fixtures::split_plane(true));
        let before = score::fast(&b, &ctx).unrouted;
        assert_eq!(before, 2, "A+main, C+small, B open");
        let out = vias_only().run(&b, &ctx).unwrap();
        assert_eq!(score::fast(&out, &ctx).unrouted, before - 1, "B joins the small piece");
        assert_eq!(out.model().vias.len(), 3);
        let (_, ev) = crate::zoo::guard::legality(&b, &out, &ctx.rules(&out));
        assert!(ev.is_empty(), "{ev:?}");
        let obs = ctx.ir::<Obstacles>(&b, &ObsParams::default());
        let mut rt = Routes::new();
        for v in &out.model().vias[2..] {
            rt.entry(v.net.clone()).or_default().vias.push(NewVia { xy: (v.x, v.y), d: v.d, drill: v.drill, layers: None });
        }
        assert!(check_new_copper(&obs, &rt, &ctx.rules(&b)).is_empty());
    }

    #[test]
    fn pad_less_island_is_no_target() {
        let ctx = Ctx::plain(0);
        let b = Board::new(fixtures::split_plane(false));
        let before = score::fast(&b, &ctx).unrouted;
        let out = vias_only().run(&b, &ctx).unwrap();
        assert_eq!(score::fast(&out, &ctx).unrouted, before);
        assert_eq!(out.hash(), b.hash());
    }

    #[test]
    fn split_only_skips_boards_without_split_planes() {
        let ctx = Ctx::plain(0);
        let b = Board::new(fixtures::ball_field());
        let used = ctx.budget.used();
        assert_eq!(split_plane_vias(&b, &ctx, "t").hash(), b.hash());
        // only the FillSafe and Obstacles IRs (shared with fanout-v3, charged once per run) were charged
        let ir_cost = crate::zoo::cost_units(&b);
        assert!(ctx.budget.used() - used <= 2 * ir_cost);
    }
}
