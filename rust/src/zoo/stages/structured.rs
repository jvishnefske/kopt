//! Structure-aware Pre stages: route what the board's geometry says belongs together before the general router
//! sees the rest (`zoo/ir/structure.rs` detects it). All three produce ordinary unlocked copper, checked exactly
//! (`check_new_copper`) per net / pair before it is kept; a structure that does not fit is left to the router.
//!
//! * `pair-route`: each differential pair as one coupled object. A centre-line search on the router grid where a
//!   centre cell is usable only when every cell within `s = (w + gap) / 2` (plus half a cell) is free for both nets
//!   (on every layer the path uses; a layer change needs a via disc of `max(s, via pitch / 2)` free), from cells
//!   near the midpoint of the two pads at one end to cells near the other end. The centre path is string-pulled
//!   (any-angle shortcuts that stay pair-legal) and split into the two tracks by a mitred offset of `+-s`, the side
//!   of each net chosen at the first end (minimum fan-in length); a layer change becomes two vias side by side
//!   (perpendicular to the incoming direction). Fan-in: one straight segment from each pad to its track end,
//!   symmetric by construction. When the far end arrives with the polarity swapped, the search is repeated with the
//!   targets restricted to the other side of the far pad pair (the approach side decides the polarity). Strict
//!   (only free cells) first, then relaxed (cells of the pair's own copper count as free). Skew tuning is not done
//!   (no board rule in sight asks for it); symmetric fan-in keeps the two lengths close.
//! * `bus-route`: buses between two footprints (`Structure::buses`, peripheral pads only) as river routing: the
//!   members in pad order, one after the other from the inner edge outwards, each hugging the previous one (its
//!   copper a wall, a soft cost on the next ring of cells spreads the tracks when there is room). A planar bus whose
//!   pads share a layer stays on one layer with no via; a bus with crossing (reversed) orders or with ends on
//!   different layers uses two layers and vias. The free layer of each bus is chosen by a min-cost assignment
//!   (`zoo/ir/flow.rs::min_cost_matching`, buses x (layer, slot), cost = foreign copper in the bus' box on that
//!   layer plus a slot penalty that spreads buses over layers). Before each member, a soft cost reserves room around
//!   the pads of the members still to come (one track pitch per remaining member), and the cells behind each pad
//!   row (the side away from the other end) are forbidden so no member wraps around a row and encloses the rest.
//!   Both member orders are tried; a bus is kept only when every member routes (a partial bus boxes in the rest).
//! * `fly-by`: chains (`Structure::chains`): each net routed pad to pad in the chain order (controller first) rather
//!   than as a spanning tree; the nets of a chain one after the other in pad order (a bundle), kept only when the
//!   whole bundle routes (all or nothing, like a bus: a partial bundle walls in the members it left out).
//!
//! Space for the others: every search pays a soft cost (`HALO` per cell) within two track pitches of a pad of
//! another open net, so structured copper does not wall in pads it does not need (it may still pass there when
//! nothing else fits). Searches are bounded to a window around their terminals. All work is metered.
//!
//! Algorithm `structured` (`zoo/algos/structured.rs`): pair-route, bus-route, fly-by, then the standard wrapper
//! with `pathfinder-v1`.

use std::cmp::Reverse;
use std::collections::{BTreeMap, BTreeSet, BinaryHeap};

use crate::geom::{dist, merge_collinear, offset_polyline, snap_pt, P};
use crate::obstacles::{check_new_copper, Item, NetRoute, NewVia, Obstacles, Routes, Seg};
use crate::route::grid::{kernel, Grid, FREE};
use crate::route::general;
use crate::rules::Rules;
use crate::zoo::algos::greedy_lee::{realise, Maze};
use crate::zoo::ir::grid::GridParams;
use crate::zoo::ir::obstacles::ObsParams;
use crate::zoo::ir::structure::{pad_xy, PadId, StructParams, Structure};
use crate::zoo::registry::Registry;
use crate::zoo::{derive, score, Board, Ctx, Kind, Stage};

/// extra cost per cell near a pad of another open net
const HALO: f32 = 2.0;
/// extra cost per cell on the ring just outside the exclusion of a bus member already routed
const SPACE: f32 = 0.4;
/// extra cost per cell near the pads of bus members still to be routed
const RESERVE: f32 = 3.0;
/// via cost in grid steps
const VIA_COST: f64 = 12.0;
const NONE: usize = usize::MAX;
const SINK: usize = usize::MAX - 1;

pub fn register(r: &mut Registry) {
    r.stage(PairRoute, "differential pairs (detected from pad adjacency) routed as one coupled centre line, split at constant gap");
    r.stage(BusRoute, "buses between two footprints routed in pad order (river routing), one layer per planar bus");
    r.stage(FlyBy, "multi-drop nets visiting the same footprints routed as daisy chains in the controller-first order");
}

#[derive(Clone, Copy)]
enum Mode {
    One { k: usize, ni: i32 },
    Pair { k: usize, nis: [i32; 2], strict: bool },
}

struct Eng<'a> {
    g: &'a Grid,
    obs: &'a Obstacles,
    rules: &'a Rules,
    mz: Maze<'a>,
    soft: Vec<f32>,
    disc: Vec<(i64, i64)>,
    vdisc: Vec<(i64, i64)>,
    kept: Routes,
    /// dense search state, valid where `seen[f] == gen` / closed where `done[f] == gen`
    dist: Vec<f64>,
    prev: Vec<usize>,
    seen: Vec<u32>,
    done: Vec<u32>,
    gen: u32,
    /// temporarily forbidden track cells (behind the pad rows of the bus being routed, a pair partner's copper)
    block: Vec<bool>,
    /// temporarily forbidden via cells (a pair partner's copper)
    vblock: Vec<bool>,
    /// exclusion radii in mm: track-track, via-track, via-via (as `Grid::kernels`)
    radii: (f64, f64, f64),
    /// unmetered work done outside `search` (walls, exact checks), charged at the next search
    work: u64,
}

/// `r` with every coordinate on KiCad's internal-unit grid (`geom::snap`): off-grid geometry (offsets, string
/// pulling) would otherwise be snapped by the board's canonical form after the exact check, and copper exactly at
/// the clearance could end up a nanometre short of it.
fn snapped(r: &NetRoute) -> NetRoute {
    let segs: Vec<Seg> = r.segs.iter().map(|s| Seg { layer: s.layer.clone(), a: snap_pt(s.a), b: snap_pt(s.b), w: s.w }).filter(|s| dist(s.a, s.b) > 0.0).collect();
    let vias = r.vias.iter().map(|v| NewVia { xy: snap_pt(v.xy), ..v.clone() }).collect();
    NetRoute { segs, vias }
}

fn cross(o: P, a: P, b: P) -> f64 {
    (a.0 - o.0) * (b.1 - o.1) - (a.1 - o.1) * (b.0 - o.0)
}

fn left_normal(a: P, b: P) -> P {
    let l = dist(a, b).max(1e-12);
    (-(b.1 - a.1) / l, (b.0 - a.0) / l)
}

fn add(a: P, n: P, s: f64) -> P {
    (a.0 + n.0 * s, a.1 + n.1 * s)
}

impl<'a> Eng<'a> {
    fn new(g: &'a Grid, obs: &'a Obstacles, rules: &'a Rules, open: &BTreeSet<String>, ctx: &Ctx) -> Eng<'a> {
        let w = g.classes.iter().map(|c| c.w).fold(0.0, f64::max);
        let clr = rules.max_clearance_all();
        let radii = {
            let cs = &g.classes;
            let mut c: f64 = 0.0;
            for a in cs {
                for b in cs {
                    c = c.max(rules.clr(&a.rep, &b.rep));
                }
            }
            let d = cs.iter().map(|k| k.via_d).fold(0.0, f64::max);
            let dr = cs.iter().map(|k| k.via_drill).fold(0.0, f64::max);
            (w + c, (d / 2.0 + w / 2.0 + c).max(dr / 2.0 + w / 2.0 + rules.hole_clearance), (d + c).max(dr + rules.hole_to_hole).max(d / 2.0 + dr / 2.0 + rules.hole_clearance))
        };
        let mut soft = vec![0f32; g.l * g.ny * g.nx];
        // halo around pads of other open nets
        let reach = 2.0 * (w + clr);
        let mut n = 0u64;
        for it in obs.items.iter().filter(|it| it.kind == crate::obstacles::Kind::Pad && !it.net.is_empty() && open.contains(&it.net)) {
            let Some(li) = it.layer.and_then(|ol| g.lmap.iter().position(|&x| x == ol)) else { continue };
            let cells = g.cells_near(&it.shape, it.r + reach);
            n += cells.len() as u64;
            for (y, x, _) in cells {
                soft[g.flat(li, y, x)] = HALO;
            }
            if n > 4096 {
                ctx.budget.spend(n);
                n = 0;
            }
        }
        ctx.budget.spend(n);
        let size = g.l * g.ny * g.nx;
        let mz = Maze { g, wall_t: vec![false; size], wall_v: vec![false; g.ny * g.nx], dist: vec![], prev: vec![], tgt: vec![] };
        Eng { g, obs, rules, mz, soft, disc: vec![], vdisc: vec![], kept: Routes::new(), dist: vec![0.0; size], prev: vec![NONE; size], seen: vec![0; size], done: vec![0; size], gen: 0, block: vec![false; size], vblock: vec![false; g.nx * g.ny], radii, work: 0 }
    }

    #[inline]
    fn inb(&self, y: i64, x: i64) -> bool {
        y >= 0 && x >= 0 && (y as usize) < self.g.ny && (x as usize) < self.g.nx
    }

    fn ok_t(&self, mode: Mode, f: usize) -> bool {
        match mode {
            Mode::One { k, ni } => self.mz.usable(k, ni, f) && !self.block[f],
            Mode::Pair { k, nis, strict } => {
                let (l, y, x) = self.g.unflat(f);
                for &(dy, dx) in &self.disc {
                    let (yy, xx) = (y as i64 + dy, x as i64 + dx);
                    if !self.inb(yy, xx) {
                        return false;
                    }
                    let c = self.g.flat(l, yy as usize, xx as usize);
                    let v = self.g.mask[k][c];
                    if self.mz.wall_t[c] || !(v == FREE || (!strict && nis.contains(&v))) {
                        return false;
                    }
                }
                true
            }
        }
    }

    fn ok_v(&self, mode: Mode, c: usize) -> bool {
        match mode {
            Mode::One { k, ni } => self.mz.via_ok(k, ni, c) && !self.vblock[c],
            Mode::Pair { k, nis, strict } => {
                let (y, x) = (c / self.g.nx, c % self.g.nx);
                for &(dy, dx) in &self.vdisc {
                    let (yy, xx) = (y as i64 + dy, x as i64 + dx);
                    if !self.inb(yy, xx) {
                        return false;
                    }
                    let q = yy as usize * self.g.nx + xx as usize;
                    let v = self.g.vmask[k][q];
                    if self.mz.wall_v[q] || !(v == FREE || (!strict && nis.contains(&v))) {
                        return false;
                    }
                }
                true
            }
        }
    }

    /// A* from `src` (cell, start cost) to any of `tgt` (cell -> arrival cost), on `layers`, inside `win`
    /// (y0, y1, x0, x1 inclusive). Path source first.
    #[allow(clippy::too_many_arguments)]
    fn search(&mut self, mode: Mode, src: &[(usize, f64)], tgt: &BTreeMap<usize, f64>, layers: &[bool], vias: bool, win: [usize; 4], ctx: &Ctx) -> Option<Vec<usize>> {
        ctx.budget.spend(std::mem::take(&mut self.work));
        if src.is_empty() || tgt.is_empty() {
            return None;
        }
        let g = self.g;
        let (nx, plane) = (g.nx, g.nx * g.ny);
        let (mut ty0, mut ty1, mut tx0, mut tx1) = (usize::MAX, 0, usize::MAX, 0);
        for &t in tgt.keys() {
            let (_, y, x) = g.unflat(t);
            ty0 = ty0.min(y);
            ty1 = ty1.max(y);
            tx0 = tx0.min(x);
            tx1 = tx1.max(x);
        }
        let h = |f: usize| -> f64 {
            let (_, y, x) = g.unflat(f);
            let dy = if y < ty0 { ty0 - y } else if y > ty1 { y - ty1 } else { 0 } as f64;
            let dx = if x < tx0 { tx0 - x } else if x > tx1 { x - tx1 } else { 0 } as f64;
            (dy * dy + dx * dx).sqrt()
        };
        self.gen = self.gen.wrapping_add(1);
        if self.gen == 0 {
            self.seen.iter_mut().for_each(|v| *v = 0);
            self.done.iter_mut().for_each(|v| *v = 0);
            self.gen = 1;
        }
        let gen = self.gen;
        let mut heap: BinaryHeap<Reverse<(u64, usize)>> = BinaryHeap::new();
        let pr = |v: f64| (v * 1e4) as u64;
        for &(s, c) in src {
            if self.seen[s] != gen || c < self.dist[s] {
                self.seen[s] = gen;
                self.dist[s] = c;
                self.prev[s] = NONE;
                heap.push(Reverse((pr(c + h(s)), s)));
            }
        }
        let mut best_t = (f64::INFINITY, NONE);
        let mut pops = 0u64;
        let mut found = NONE;
        let pair = matches!(mode, Mode::Pair { .. });
        let mut nb: Vec<(usize, f64)> = Vec::with_capacity(16);
        while let Some(Reverse((_, u))) = heap.pop() {
            pops += 1;
            if pops % 1024 == 0 && !ctx.budget.spend(1024) {
                break;
            }
            if u == SINK {
                found = best_t.1;
                break;
            }
            if self.done[u] == gen {
                continue;
            }
            self.done[u] = gen;
            let du = self.dist[u];
            if let Some(&tc) = tgt.get(&u) {
                if du + tc < best_t.0 {
                    best_t = (du + tc, u);
                    heap.push(Reverse((pr(du + tc), SINK)));
                }
            }
            let (l, y, x) = g.unflat(u);
            nb.clear();
            for (dy, dx, c) in [(-1i64, 0i64, 1.0), (1, 0, 1.0), (0, -1, 1.0), (0, 1, 1.0), (-1, -1, 1.5), (-1, 1, 1.5), (1, -1, 1.5), (1, 1, 1.5)] {
                let (yy, xx) = (y as i64 + dy, x as i64 + dx);
                if yy < win[0] as i64 || yy > win[1] as i64 || xx < win[2] as i64 || xx > win[3] as i64 || !self.inb(yy, xx) {
                    continue;
                }
                nb.push((g.flat(l, yy as usize, xx as usize), c));
            }
            if vias && self.ok_v(mode, y * nx + x) {
                for (l2, &ok) in layers.iter().enumerate() {
                    if ok && l2 != l {
                        nb.push((l2 * plane + y * nx + x, VIA_COST * if pair { 2.0 } else { 1.0 }));
                    }
                }
            }
            for i in 0..nb.len() {
                let (v, c) = nb[i];
                if self.done[v] == gen || !layers[v / plane] {
                    continue;
                }
                let nd = du + c + self.soft[v] as f64;
                if (self.seen[v] != gen || nd < self.dist[v]) && self.ok_t(mode, v) {
                    self.seen[v] = gen;
                    self.dist[v] = nd;
                    self.prev[v] = u;
                    heap.push(Reverse((pr(nd + h(v)), v)));
                }
            }
        }
        ctx.budget.spend(pops % 1024);
        if found == NONE {
            return None;
        }
        let mut p = vec![found];
        while self.prev[*p.last().unwrap()] != NONE {
            p.push(self.prev[*p.last().unwrap()]);
        }
        p.reverse();
        Some(p)
    }

    /// Point `q` on layer `l` usable: its nearest cell (`strict`: the four cells around it).
    fn point_ok(&self, mode: Mode, l: usize, q: P, strict: bool) -> bool {
        let g = self.g;
        let fy = (q.1 - g.y0) / g.p;
        let fx = (q.0 - g.x0) / g.p;
        if !strict {
            let (yy, xx) = (fy.round() as i64, fx.round() as i64);
            return self.inb(yy, xx) && self.ok_t(mode, g.flat(l, yy as usize, xx as usize));
        }
        for yy in [fy.floor() as i64, fy.ceil() as i64] {
            for xx in [fx.floor() as i64, fx.ceil() as i64] {
                if !self.inb(yy, xx) || !self.ok_t(mode, g.flat(l, yy as usize, xx as usize)) {
                    return false;
                }
            }
        }
        true
    }

    fn seg_ok(&self, mode: Mode, l: usize, a: P, b: P, strict: bool) -> bool {
        let n = ((dist(a, b) / (self.g.p * 0.25)).ceil() as usize).max(1);
        (0..=n).all(|i| {
            let t = i as f64 / n as f64;
            self.point_ok(mode, l, (a.0 + (b.0 - a.0) * t, a.1 + (b.1 - a.1) * t), strict)
        })
    }

    /// Any-angle string pulling of a polyline on layer `l`: from each kept point, jump to the farthest point the
    /// straight segment to which stays usable.
    fn pull(&self, mode: Mode, l: usize, pts: &[P], strict: bool, ctx: &Ctx) -> Vec<P> {
        if pts.len() <= 2 {
            return pts.to_vec();
        }
        let mut out = vec![pts[0]];
        let mut i = 0;
        let mut work = 0u64;
        while i + 1 < pts.len() {
            let mut j = i + 1;
            for c in ((i + 2)..pts.len()).rev() {
                work += 8;
                if self.seg_ok(mode, l, pts[i], pts[c], strict) {
                    j = c;
                    break;
                }
            }
            out.push(pts[j]);
            i = j;
        }
        ctx.budget.spend(work);
        out
    }

    /// Runs of a cell path per layer: (layer, points); via stacks collapsed.
    fn runs(&self, path: &[usize]) -> Vec<(usize, Vec<P>)> {
        let g = self.g;
        let mut runs: Vec<(usize, Vec<P>)> = vec![];
        for &f in path {
            let (l, y, x) = g.unflat(f);
            let q = g.xy(y, x);
            match runs.last_mut() {
                Some((rl, v)) if *rl == l => {
                    if v.last() != Some(&q) {
                        v.push(q)
                    }
                }
                _ => runs.push((l, vec![q])),
            }
        }
        // a one-point run between two layer changes at the same place: one through via
        let mut out: Vec<(usize, Vec<P>)> = vec![];
        for (i, r) in runs.iter().enumerate() {
            if r.1.len() < 2 && i > 0 && i + 1 < runs.len() {
                continue;
            }
            out.push(r.clone());
        }
        out.into_iter().map(|(l, v)| (l, merge_collinear(&v))).collect()
    }

    /// Mark new copper as walls and soften the next ring: a track cell is walled when its centre is closer than
    /// `r_tt` (width + clearance) to a new segment on that layer or `r_vt` to a new via; a via cell when closer than
    /// `r_vt` to a new segment or `r_vv` to a new via (the radii of `Grid::kernels`, measured exactly from the
    /// off-grid copper instead of a kernel around rounded cells).
    fn wall(&mut self, route: &NetRoute, soften: bool) {
        let g = self.g;
        let (rtt, rvt, rvv) = self.radii;
        let ring = rtt + 1.5 * g.p;
        let plane = g.nx * g.ny;
        for sg in &route.segs {
            let Some(l) = g.layers.iter().position(|x| *x == sg.layer) else { continue };
            let sh = crate::geom::Shape::seg(sg.a, sg.b);
            let cells = g.cells_near(&sh, ring.max(rvt));
            self.work += cells.len() as u64;
            for (y, x, d) in cells {
                let c = y * g.nx + x;
                if d < rtt - 1e-9 {
                    self.mz.wall_t[l * plane + c] = true;
                } else if soften && d < ring {
                    let f = l * plane + c;
                    self.soft[f] = self.soft[f].max(SPACE);
                }
                if d < rvt - 1e-9 {
                    self.mz.wall_v[c] = true;
                }
            }
        }
        for v in &route.vias {
            let sh = crate::geom::Shape::Point(v.xy);
            let cells = g.cells_near(&sh, rvt.max(rvv));
            self.work += cells.len() as u64 * g.l as u64;
            for (y, x, d) in cells {
                let c = y * g.nx + x;
                if d < rvt - 1e-9 {
                    for l in 0..g.l {
                        self.mz.wall_t[l * plane + c] = true;
                    }
                }
                if d < rvv - 1e-9 {
                    self.mz.wall_v[c] = true;
                }
            }
        }
    }

    /// Keep `rs` (net -> route) if exactly legal with everything kept so far.
    /// Exact check of `rs` together with everything kept so far (nothing is kept).
    fn check(&mut self, rs: &[(String, NetRoute)]) -> Result<(), String> {
        let rs: Vec<(String, NetRoute)> = rs.iter().map(|(n, r)| (n.clone(), snapped(r))).collect();
        let mut trial = self.kept.clone();
        for (n, r) in &rs {
            let e = trial.entry(n.clone()).or_default();
            e.segs.extend(r.segs.iter().cloned());
            e.vias.extend(r.vias.iter().cloned());
        }
        self.work += trial.values().map(|r| r.segs.len() + r.vias.len()).sum::<usize>() as u64 * 16;
        let bad = check_new_copper(self.obs, &trial, self.rules);
        match bad.iter().next() {
            None => Ok(()),
            Some((n, r)) => Err(format!("{:?}", (n, r.iter().take(2).collect::<Vec<_>>()))),
        }
    }

    /// Temporarily forbid (for single-net searches) the cells another net's copper `r` excludes; returns them.
    fn block_copper(&mut self, r: &NetRoute) -> (Vec<usize>, Vec<usize>) {
        let g = self.g;
        let (rtt, rvt, rvv) = self.radii;
        let plane = g.nx * g.ny;
        let (mut bt, mut bv) = (vec![], vec![]);
        for sg in &r.segs {
            let Some(l) = g.layers.iter().position(|x| *x == sg.layer) else { continue };
            let cells = g.cells_near(&crate::geom::Shape::seg(sg.a, sg.b), rtt.max(rvt));
            self.work += cells.len() as u64;
            for (y, x, d) in cells {
                let c = y * g.nx + x;
                if d < rtt - 1e-9 && !self.block[l * plane + c] {
                    self.block[l * plane + c] = true;
                    bt.push(l * plane + c);
                }
                if d < rvt - 1e-9 && !self.vblock[c] {
                    self.vblock[c] = true;
                    bv.push(c);
                }
            }
        }
        for v in &r.vias {
            let cells = g.cells_near(&crate::geom::Shape::Point(v.xy), rvt.max(rvv));
            self.work += cells.len() as u64 * g.l as u64;
            for (y, x, d) in cells {
                let c = y * g.nx + x;
                if d < rvt - 1e-9 {
                    for l in 0..g.l {
                        if !self.block[l * plane + c] {
                            self.block[l * plane + c] = true;
                            bt.push(l * plane + c);
                        }
                    }
                }
                if d < rvv - 1e-9 && !self.vblock[c] {
                    self.vblock[c] = true;
                    bv.push(c);
                }
            }
        }
        (bt, bv)
    }

    fn unblock(&mut self, b: (Vec<usize>, Vec<usize>)) {
        for f in b.0 {
            self.block[f] = false;
        }
        for c in b.1 {
            self.vblock[c] = false;
        }
    }

    fn try_keep_why(&mut self, rs: Vec<(String, NetRoute)>, soften: bool) -> Result<(), String> {
        let rs: Vec<(String, NetRoute)> = rs.into_iter().map(|(n, r)| (n, snapped(&r))).collect();
        let mut trial = self.kept.clone();
        for (n, r) in &rs {
            let e = trial.entry(n.clone()).or_default();
            e.segs.extend(r.segs.iter().cloned());
            e.vias.extend(r.vias.iter().cloned());
        }
        self.work += trial.values().map(|r| r.segs.len() + r.vias.len()).sum::<usize>() as u64 * 16;
        let bad = check_new_copper(self.obs, &trial, self.rules);
        if !bad.is_empty() {
            return Err(format!("{:?}", bad.iter().next().map(|(n, r)| (n, r.iter().take(2).collect::<Vec<_>>()))));
        }
        self.kept = trial;
        for (_, r) in &rs {
            self.wall(r, soften);
        }
        Ok(())
    }

    /// Track cells of pad `id` on routing layer `l` usable by `mode` (empty when the pad is not on that layer).
    fn pad_cells(&self, m: &crate::model::Model, id: PadId, mode: Mode) -> Vec<usize> {
        let f = &m.footprints[id.fp];
        let items: Vec<Item> = crate::obstacles::pad_items(f, &f.pads[id.pad], &self.obs.layers);
        let mut out = BTreeSet::new();
        for it in &items {
            if let Some(li) = it.layer.and_then(|ol| self.g.lmap.iter().position(|&x| x == ol)) {
                for c in self.g.copper_cells(it, li) {
                    if self.ok_t(mode, c) {
                        out.insert(c);
                    }
                }
                // a pad smaller than a cell: its nearest cell
                if out.is_empty() {
                    let (y, x) = self.g.cell_of(f.pads[id.pad].x, f.pads[id.pad].y);
                    if self.inb(y, x) {
                        let c = self.g.flat(li, y as usize, x as usize);
                        if self.ok_t(mode, c) {
                            out.insert(c);
                        }
                    }
                }
            }
        }
        out.into_iter().collect()
    }

    /// Search window around a set of points: their box grown by half its size plus 30 cells.
    fn window(&self, pts: &[P]) -> [usize; 4] {
        let g = self.g;
        let (mut x0, mut y0, mut x1, mut y1) = (f64::INFINITY, f64::INFINITY, f64::NEG_INFINITY, f64::NEG_INFINITY);
        for q in pts {
            x0 = x0.min(q.0);
            y0 = y0.min(q.1);
            x1 = x1.max(q.0);
            y1 = y1.max(q.1);
        }
        let m = 0.5 * (x1 - x0).max(y1 - y0) + 30.0 * g.p;
        let cy = |v: f64| (((v - g.y0) / g.p).round() as i64).clamp(0, g.ny as i64 - 1) as usize;
        let cx = |v: f64| (((v - g.x0) / g.p).round() as i64).clamp(0, g.nx as i64 - 1) as usize;
        [cy(y0 - m), cy(y1 + m), cx(x0 - m), cx(x1 + m)]
    }

    /// Single-net copper of cell paths: string-pulled straight segments (grid realisation where config regions
    /// change widths).
    fn realise_one(&self, k: usize, ni: i32, paths: &[Vec<usize>], level: u8, ctx: &Ctx) -> NetRoute {
        if self.g.has_regions(k) || level >= 2 {
            return realise(self.g, k, paths);
        }
        let mode = Mode::One { k, ni };
        let w = self.g.classes[k].w;
        let mut segs = vec![];
        let mut vias: Vec<NewVia> = vec![];
        for p in paths {
            let runs = self.runs(p);
            for (i, (l, pts)) in runs.iter().enumerate() {
                let pts = self.pull(mode, *l, pts, level == 1, ctx);
                for s in pts.windows(2) {
                    if dist(s[0], s[1]) > 1e-9 {
                        segs.push(Seg { layer: self.g.layers[*l].clone(), a: s[0], b: s[1], w });
                    }
                }
                if i + 1 < runs.len() {
                    let q = *pts.last().unwrap();
                    let (y, x) = self.g.cell_of(q.0, q.1);
                    let (d, dr) = self.g.via_at(k, y as usize * self.g.nx + x as usize);
                    if !vias.iter().any(|v| v.xy == q) {
                        vias.push(NewVia { xy: q, d, drill: dr, layers: None });
                    }
                }
            }
        }
        NetRoute { segs: general::split_at_junctions(&segs), vias }
    }
}

impl Eng<'_> {
    /// Forbid the cells behind a pad row (the side facing away from `toward`) on the layers of `lm`: a bus leaves
    /// its pads on the side of its other end, so no member can wrap around the row and enclose the others.
    /// Returns the cells set (to clear them afterwards).
    fn block_behind(&mut self, m: &crate::model::Model, ids: &[PadId], toward: P, lm: &[bool]) -> Vec<usize> {
        let g = self.g;
        let pts: Vec<P> = ids.iter().map(|&id| pad_xy(m, id)).collect();
        let n = pts.len() as f64;
        let c = (pts.iter().map(|p| p.0).sum::<f64>() / n, pts.iter().map(|p| p.1).sum::<f64>() / n);
        let (dx, dy) = (toward.0 - c.0, toward.1 - c.1);
        let dl = (dx * dx + dy * dy).sqrt();
        if dl < 1e-9 || pts.len() < 2 {
            return vec![];
        }
        // row axis: the end-to-end direction of the pads; front normal: towards the other end
        let (p0, p1) = (pts[0], pts[pts.len() - 1]);
        let ul = dist(p0, p1).max(1e-9);
        let u = ((p1.0 - p0.0) / ul, (p1.1 - p0.1) / ul);
        let mut nrm = (-u.1, u.0);
        if nrm.0 * dx + nrm.1 * dy < 0.0 {
            nrm = (-nrm.0, -nrm.1);
        }
        let mut hn: f64 = 0.0;
        let mut half: f64 = 0.0;
        for &id in ids {
            let pd = &m.footprints[id.fp].pads[id.pad];
            let corners: Vec<P> = match &pd.poly {
                Some(pl) if pl.len() >= 3 => pl.clone(),
                _ => {
                    let h = pd.w.max(pd.h) / 2.0;
                    vec![(pd.x - h, pd.y - h), (pd.x + h, pd.y - h), (pd.x + h, pd.y + h), (pd.x - h, pd.y + h)]
                }
            };
            for q in corners {
                hn = hn.max(((q.0 - c.0) * nrm.0 + (q.1 - c.1) * nrm.1).abs());
                half = half.max(((q.0 - c.0) * u.0 + (q.1 - c.1) * u.1).abs());
            }
        }
        let depth = half + 4.0 * g.p;
        let reach = (half + g.p).hypot(hn + depth);
        let mut out = vec![];
        for (y, x, _) in g.cells_near(&crate::geom::Shape::Point(c), reach) {
            let q = g.xy(y, x);
            let (a, b) = ((q.0 - c.0) * nrm.0 + (q.1 - c.1) * nrm.1, (q.0 - c.0) * u.0 + (q.1 - c.1) * u.1);
            if a < -0.25 * hn && a > -(hn + depth) && b.abs() <= half + g.p {
                for l in (0..g.l).filter(|&l| lm[l]) {
                    let f = g.flat(l, y, x);
                    if !self.block[f] {
                        self.block[f] = true;
                        out.push(f);
                    }
                }
            }
        }
        out
    }

    /// Keep a single net's cell paths: lenient string pulling, else strict, else the plain grid realisation —
    /// the first that passes the exact check.
    fn keep_single(&mut self, n: &str, k: usize, ni: i32, paths: &[Vec<usize>], soften: bool, ctx: &Ctx) -> Result<(), String> {
        let mut why = String::new();
        for level in 0..3u8 {
            let r = self.realise_one(k, ni, paths, level, ctx);
            match self.try_keep_why(vec![(n.to_string(), r)], soften) {
                Ok(()) => return Ok(()),
                Err(w) => why = w,
            }
        }
        Err(why)
    }
}

/// Shared set-up of a structured stage: open nets, grid over the structure's nets, engine.
struct Setup {
    open: BTreeSet<String>,
    layers: Vec<String>,
}

fn setup(b: &Board, ctx: &Ctx) -> Setup {
    let sc = score::fast(b, ctx);
    Setup { open: sc.per_net.keys().cloned().collect(), layers: derive::routing_layers(b.model()) }
}

fn finish(b: &Board, name: &str, kept: Routes) -> Board {
    if kept.is_empty() {
        return b.clone();
    }
    let ed = general::Edits { engine: name.into(), rip_mode: "none".into(), routes: kept, no_merge: true, ..Default::default() };
    b.apply(&ed)
}

fn layer_mask(g: &Grid, names: &[String]) -> Vec<bool> {
    g.layers.iter().map(|l| names.contains(l)).collect()
}

/// Routing layers (indices into the grid's layers) a pad has copper on.
fn pad_layers(m: &crate::model::Model, g: &Grid, id: PadId) -> Vec<usize> {
    let pd = &m.footprints[id.fp].pads[id.pad];
    (0..g.l).filter(|&l| pd.layers.contains(&g.layers[l])).collect()
}

// ------------------------------------------------------------------------------------------------ pair-route

pub struct PairRoute;

impl Stage for PairRoute {
    fn name(&self) -> &str {
        "pair-route"
    }
    fn kind(&self) -> Kind {
        Kind::Pre
    }
    fn run(&self, b: &Board, ctx: &Ctx) -> anyhow::Result<Board> {
        let st = ctx.ir::<Structure>(b, &StructParams::default());
        if st.pairs.is_empty() {
            return Ok(b.clone());
        }
        let su = setup(b, ctx);
        let pairs: Vec<_> = st.pairs.iter().filter(|p| su.open.contains(&p.p) && su.open.contains(&p.n)).collect();
        ctx.event(self.name(), "detected", serde_json::json!({"pairs": st.pairs.len(), "candidates": st.pair_candidates, "open": pairs.len(),
            "list": st.pairs.iter().map(|p| format!("{}/{} {:?}", p.p, p.n, p.evidence)).collect::<Vec<_>>()}));
        if pairs.is_empty() || su.layers.is_empty() {
            return Ok(b.clone());
        }
        let m = b.model();
        let rules = ctx.rules(b);
        let mine: BTreeSet<String> = pairs.iter().flat_map(|p| [p.p.clone(), p.n.clone()]).collect();
        let nets: Vec<String> = mine.iter().cloned().collect();
        let obs = ctx.ir::<crate::obstacles::Obstacles>(b, &ObsParams::default());
        let g = ctx.ir::<Grid>(b, &GridParams { nets: nets.clone(), layers: su.layers.clone(), pitch: None, obs: ObsParams::default() });
        let mut e = Eng::new(&g, &obs, &rules, &su.open, ctx);
        let mut routed = 0;
        let mut fails: BTreeMap<&str, usize> = BTreeMap::new();
        for pr in pairs {
            if ctx.budget.exhausted() {
                break;
            }
            match route_pair(&mut e, m, pr, ctx) {
                Ok(()) => routed += 1,
                Err(why) => *fails.entry(why).or_default() += 1,
            }
        }
        ctx.event(self.name(), "routed", serde_json::json!({"pairs": routed, "failed": fails}));
        Ok(finish(b, self.name(), e.kept))
    }
}

fn route_pair(e: &mut Eng, m: &crate::model::Model, pr: &crate::zoo::ir::structure::Pair, ctx: &Ctx) -> Result<(), &'static str> {
    let g = e.g;
    let (k, nip, nin) = (g.cls_of[&pr.p], g.ni[&pr.p], g.ni[&pr.n]);
    let clr = e.rules.clr(&pr.p, &pr.n);
    let s = (pr.w + pr.gap.max(clr)) / 2.0;
    let (vd, vdr) = (g.classes[k].via_d, g.classes[k].via_drill);
    let sv = s.max((vd + clr).max(vdr + e.rules.hole_to_hole) / 2.0);
    e.disc = kernel(s / g.p + 0.5);
    e.vdisc = kernel(sv / g.p + 0.5);
    let (ap, an, bp, bn) = (pad_xy(m, pr.a[0]), pad_xy(m, pr.a[1]), pad_xy(m, pr.b[0]), pad_xy(m, pr.b[1]));
    let la: Vec<usize> = pad_layers(m, g, pr.a[0]).into_iter().filter(|l| pad_layers(m, g, pr.a[1]).contains(l)).collect();
    let lb: Vec<usize> = pad_layers(m, g, pr.b[0]).into_iter().filter(|l| pad_layers(m, g, pr.b[1]).contains(l)).collect();
    if la.is_empty() || lb.is_empty() {
        return Err("pad layers");
    }
    let padsz = |id: PadId| {
        let pd = &m.footprints[id.fp].pads[id.pad];
        pd.w.max(pd.h)
    };
    let ma = ((ap.0 + an.0) / 2.0, (ap.1 + an.1) / 2.0);
    let mb = ((bp.0 + bn.0) / 2.0, (bp.1 + bn.1) / 2.0);
    let ra = dist(ap, an).max(2.0 * s) + padsz(pr.a[0]).max(padsz(pr.a[1])) + 3.0 * g.p;
    let rb = dist(bp, bn).max(2.0 * s) + padsz(pr.b[0]).max(padsz(pr.b[1])) + 3.0 * g.p;
    let win = e.window(&[ap, an, bp, bn]);
    // how far the pads reach along the bisector from the pads' midpoint (the stub ends there)
    let reach = |ids: [PadId; 2], u: P| -> f64 {
        let ul = (u.0 * u.0 + u.1 * u.1).sqrt().max(1e-12);
        let v = (-u.1 / ul, u.0 / ul);
        let mid = {
            let (p, q) = (pad_xy(m, ids[0]), pad_xy(m, ids[1]));
            ((p.0 + q.0) / 2.0, (p.1 + q.1) / 2.0)
        };
        let mut r: f64 = 0.0;
        for id in ids {
            let pd = &m.footprints[id.fp].pads[id.pad];
            let pts: Vec<P> = match &pd.poly {
                Some(pl) if pl.len() >= 3 => pl.clone(),
                _ => {
                    let h = pd.w.max(pd.h) / 2.0;
                    vec![(pd.x - h, pd.y - h), (pd.x + h, pd.y - h), (pd.x + h, pd.y + h), (pd.x - h, pd.y + h)]
                }
            };
            for q in pts {
                r = r.max(((q.0 - mid.0) * v.0 + (q.1 - mid.1) * v.1).abs());
            }
        }
        r
    };
    let stubs = [reach(pr.a, (an.0 - ap.0, an.1 - ap.1)), reach(pr.b, (bn.0 - bp.0, bn.1 - bp.1))];
    let layers = vec![true; g.l];
    let via_ok = e.rules.via_type_ok("through");
    let mut last_err = "no path";
    let mut last_why = String::new();
    for strict in [true, false] {
        let mode = Mode::Pair { k, nis: [nip, nin], strict };
        // end cells on the perpendicular bisector of the two pads (within a cell): the pair leaves / meets its
        // pads head-on, so the side of each net is well defined
        let ends = |e: &Eng, c: P, r: f64, ls: &[usize], u: P| -> Vec<(usize, f64)> {
            let mut out = vec![];
            let ul = (u.0 * u.0 + u.1 * u.1).sqrt().max(1e-12);
            for (y, x, d) in g.cells_near(&crate::geom::Shape::Point(c), r) {
                let q = g.xy(y, x);
                if (((q.0 - c.0) * u.0 + (q.1 - c.1) * u.1) / ul).abs() > 0.75 * g.p {
                    continue;
                }
                for &l in ls {
                    let f = g.flat(l, y, x);
                    if e.ok_t(mode, f) {
                        out.push((f, d / g.p));
                    }
                }
            }
            out
        };
        let src = ends(e, ma, ra, &la, (an.0 - ap.0, an.1 - ap.1));
        let tg_all = ends(e, mb, rb, &lb, (bn.0 - bp.0, bn.1 - bp.1));
        ctx.budget.spend((src.len() + tg_all.len()) as u64 * e.disc.len() as u64 / 4 + 1);
        if src.is_empty() || tg_all.is_empty() {
            last_err = "no room at the pads";
            continue;
        }
        let side = |f: usize| {
            let (_, y, x) = g.unflat(f);
            cross(bp, bn, g.xy(y, x)) > 0.0
        };
        let mut restrict: Option<bool> = None;
        for _attempt in 0..2 {
            let tgt: BTreeMap<usize, f64> = tg_all.iter().filter(|(f, _)| restrict.map(|sd| side(*f) == sd).unwrap_or(true)).cloned().collect();
            let Some(path) = e.search(mode, &src, &tgt, &layers, via_ok, win, ctx) else {
                last_err = "no path";
                break;
            };
            let end = *path.last().unwrap();
            // variants, first exactly legal wins: pulling (lenient, strict, none) x stubs into the pads (both
            // ends, A only, B only, none)
            let mut polarity_bad = false;
            let mut kept = false;
            'var: for pull in [Some(false), Some(true), None] {
                for st in [[true, true], [true, false], [false, true], [false, false]] {
                    let stb = [if st[0] { stubs[0] } else { f64::INFINITY }, if st[1] { stubs[1] } else { f64::INFINITY }];
                    match pair_copper(e, mode, k, &path, [ap, an], [bp, bn], stb, pull, s, sv, pr.w, ctx) {
                        None => continue,
                        Some((_, _, false)) => {
                            polarity_bad = true;
                            break 'var;
                        }
                        Some((rp, rn, true)) => match e.try_keep_why(vec![(pr.p.clone(), rp), (pr.n.clone(), rn)], false) {
                            Ok(()) => {
                                kept = true;
                                break 'var;
                            }
                            Err(why) => last_why = why,
                        },
                    }
                }
            }
            if kept {
                return Ok(());
            }
            if polarity_bad {
                last_err = "polarity";
                if restrict.is_some() {
                    break;
                }
                restrict = Some(!side(end));
                continue;
            }
            last_err = "exact check";
            ctx.event("pair-route", "exact", serde_json::json!({"pair": pr.p, "strict": strict, "why": last_why}));
            break;
        }
    }
    // loose ends: couple the pair away from the pads, join each pad to its track end by a single-net search
    match route_pair_loose(e, m, pr, [ap, an, bp, bn], s, sv, win, ctx) {
        Ok(()) => Ok(()),
        Err(_) => Err(last_err),
    }
}

#[allow(clippy::too_many_arguments)]
fn route_pair_loose(e: &mut Eng, m: &crate::model::Model, pr: &crate::zoo::ir::structure::Pair, q: [P; 4], s: f64, sv: f64, win: [usize; 4], ctx: &Ctx) -> Result<(), String> {
    let g = e.g;
    let (k, nip, nin) = (g.cls_of[&pr.p], g.ni[&pr.p], g.ni[&pr.n]);
    let [ap, an, bp, bn] = q;
    let via_ok = e.rules.via_type_ok("through");
    let layers = vec![true; g.l];
    let ma = ((ap.0 + an.0) / 2.0, (ap.1 + an.1) / 2.0);
    let mb = ((bp.0 + bn.0) / 2.0, (bp.1 + bn.1) / 2.0);
    // free coupling room within a few pair pitches plus a few pad pitches of each end
    let r = |x: P, y: P| 8.0 * s + 4.0 * dist(x, y);
    let mut why = String::from("no path");
    for strict in [true, false] {
        let mode = Mode::Pair { k, nis: [nip, nin], strict };
        let ends = |e: &Eng, c: P, rad: f64| -> Vec<(usize, f64)> {
            let mut out = vec![];
            for (y, x, d) in g.cells_near(&crate::geom::Shape::Point(c), rad) {
                for l in 0..g.l {
                    let f = g.flat(l, y, x);
                    if e.ok_t(mode, f) {
                        out.push((f, 2.0 * d / g.p));
                    }
                }
            }
            out
        };
        let src = ends(e, ma, r(ap, an));
        let tgt: BTreeMap<usize, f64> = ends(e, mb, r(bp, bn)).into_iter().collect();
        ctx.budget.spend((src.len() + tgt.len()) as u64 * e.disc.len() as u64 / 4 + 1);
        let Some(path) = e.search(mode, &src, &tgt, &layers, via_ok, win, ctx) else { continue };
        for pull in [Some(false), Some(true), None] {
            let Some((bp_, bn_, _, ends4)) = pair_body(e, mode, k, &path, [ap, an], [bp, bn], [f64::INFINITY; 2], pull, s, sv, pr.w, false, ctx) else { continue };
            if let Err(w) = e.check(&[(pr.p.clone(), bp_.clone()), (pr.n.clone(), bn_.clone())]) {
                why = w;
                continue;
            }
            // fan-ins: (net index 0 = P, 1 = N), pad, track end; string-pulled first, then the exact grid path
            for level in [0u8, 2] {
                let mut rts = [bp_.clone(), bn_.clone()];
                let jobs = [(0usize, pr.a[0], ends4[0]), (1, pr.a[1], ends4[1]), (0, pr.b[0], ends4[2]), (1, pr.b[1], ends4[3])];
                let mut ok = true;
                for (j, pad, (el, ept)) in jobs {
                    let (net, ni) = if j == 0 { (&pr.p, nip) } else { (&pr.n, nin) };
                    let one = Mode::One { k, ni };
                    let blocked = e.block_copper(&rts[1 - j]);
                    let srcs: Vec<(usize, f64)> = e.pad_cells(m, pad, one).into_iter().map(|c| (c, 0.0)).collect();
                    let tg: BTreeMap<usize, f64> = g
                        .cells_near(&crate::geom::Shape::Point(ept), 1.01 * g.p)
                        .into_iter()
                        .map(|(y, x, _)| g.flat(el, y, x))
                        .filter(|&f| e.ok_t(one, f))
                        .map(|f| (f, 0.0))
                        .collect();
                    let found = e.search(one, &srcs, &tg, &layers, via_ok, win, ctx);
                    e.unblock(blocked);
                    let Some(fp) = found else {
                        ok = false;
                        why = format!("fan-in {net}");
                        break;
                    };
                    let mut fr = e.realise_one(k, ni, &[fp.clone()], level, ctx);
                    let (_, y, x) = g.unflat(*fp.last().unwrap());
                    let cxy = g.xy(y, x);
                    if dist(cxy, ept) > 1e-9 {
                        fr.segs.push(Seg { layer: g.layers[el].clone(), a: cxy, b: ept, w: pr.w });
                    }
                    for sg in &mut fr.segs {
                        sg.w = pr.w;
                    }
                    rts[j].segs.extend(fr.segs);
                    rts[j].vias.extend(fr.vias);
                }
                if !ok {
                    break;
                }
                let [rp, rn] = rts;
                match e.try_keep_why(vec![(pr.p.clone(), rp), (pr.n.clone(), rn)], false) {
                    Ok(()) => return Ok(()),
                    Err(w) => why = w,
                }
            }
        }
    }
    ctx.event("pair-route", "loose-failed", serde_json::json!({"pair": pr.p, "why": why}));
    Err(why)
}

/// The two tracks of a centre path: (route of P, route of N, polarity at the far end ok).
#[allow(clippy::too_many_arguments)]
#[allow(clippy::too_many_arguments)]
fn pair_copper(e: &Eng, mode: Mode, k: usize, path: &[usize], a: [P; 2], b: [P; 2], stubs: [f64; 2], pull: Option<bool>, s: f64, sv: f64, w: f64, ctx: &Ctx) -> Option<(NetRoute, NetRoute, bool)> {
    pair_body(e, mode, k, path, a, b, stubs, pull, s, sv, w, true, ctx).map(|(p, n, pol, _)| (p, n, pol))
}

/// The two tracks of a centre path; `fanin`: with the straight segments from the pads, else open ends.
/// Returns (P, N, polarity ok at the far end, track ends: P start, N start, P end, N end as (layer, point)).
#[allow(clippy::too_many_arguments, clippy::type_complexity)]
fn pair_body(e: &Eng, mode: Mode, k: usize, path: &[usize], a: [P; 2], b: [P; 2], stubs: [f64; 2], pull: Option<bool>, s: f64, sv: f64, w: f64, fanin: bool, ctx: &Ctx) -> Option<(NetRoute, NetRoute, bool, [(usize, P); 4])> {
    let g = e.g;
    let mut runs: Vec<(usize, Vec<P>)> = e.runs(path).into_iter().map(|(l, v)| (l, if let Some(strict) = pull { e.pull(mode, l, &v, strict, ctx) } else { v })).collect();
    if runs.is_empty() {
        return None;
    }
    // stubs along the bisector into the pad pairs: the pair meets its pads head-on (polarity by approach side)
    for (end, pads, ext) in [(0usize, a, stubs[0]), (1, b, stubs[1])] {
        let mid = ((pads[0].0 + pads[1].0) / 2.0, (pads[0].1 + pads[1].1) / 2.0);
        let r = if end == 0 { &mut runs[0].1 } else { &mut runs.last_mut().unwrap().1 };
        let e0 = if end == 0 { r[0] } else { *r.last().unwrap() };
        let d = dist(e0, mid);
        if !ext.is_finite() || d <= ext + 1e-6 {
            continue;
        }
        let q = (mid.0 + (e0.0 - mid.0) * ext / d, mid.1 + (e0.1 - mid.1) * ext / d);
        if end == 0 {
            r.insert(0, q);
        } else {
            r.push(q);
        }
    }
    // single-cell path: no direction; take the pad-to-pad direction
    let dir_pts = |v: &Vec<P>| -> (P, P) {
        if v.len() >= 2 {
            (v[0], v[1])
        } else {
            (v[0], (v[0].0 + (b[0].0 + b[1].0) / 2.0 - (a[0].0 + a[1].0) / 2.0, v[0].1 + (b[0].1 + b[1].1) / 2.0 - (a[0].1 + a[1].1) / 2.0))
        }
    };
    let (d0, d1) = dir_pts(&runs[0].1);
    if dist(d0, d1) < 1e-9 {
        return None;
    }
    let n0 = left_normal(d0, d1);
    let (p0, q0) = (add(d0, n0, s), add(d0, n0, -s));
    let sigma = if dist(p0, a[0]) + dist(q0, a[1]) <= dist(p0, a[1]) + dist(q0, a[0]) { 1.0 } else { -1.0 };
    let mut lines: Vec<(usize, Vec<P>, Vec<P>)> = vec![];
    for (l, v) in &runs {
        let v = if v.len() >= 2 { v.clone() } else { vec![v[0], dir_pts(v).1] };
        lines.push((*l, offset_polyline(&v, sigma * s), offset_polyline(&v, -sigma * s)));
    }
    let (mut sp, mut sn): (Vec<Seg>, Vec<Seg>) = (vec![], vec![]);
    let (mut vp, mut vn): (Vec<NewVia>, Vec<NewVia>) = (vec![], vec![]);
    let (vd, vdr) = (g.classes[k].via_d, g.classes[k].via_drill);
    let push = |v: &mut Vec<Seg>, l: usize, x: P, y: P| {
        if dist(x, y) > 1e-9 {
            v.push(Seg { layer: g.layers[l].clone(), a: x, b: y, w });
        }
    };
    let l0 = lines[0].0;
    if fanin {
        push(&mut sp, l0, a[0], lines[0].1[0]);
        push(&mut sn, l0, a[1], lines[0].2[0]);
    }
    let starts = [(l0, lines[0].1[0]), (l0, lines[0].2[0])];
    for i in 0..lines.len() {
        let (l, ref pl, ref nl) = lines[i];
        for q in pl.windows(2) {
            push(&mut sp, l, q[0], q[1]);
        }
        for q in nl.windows(2) {
            push(&mut sn, l, q[0], q[1]);
        }
        if i + 1 < lines.len() {
            let v = &runs[i].1;
            let c = *v.last().unwrap();
            let nin = if v.len() >= 2 { left_normal(v[v.len() - 2], c) } else { n0 };
            let (xp, xn) = (add(c, nin, sigma * sv), add(c, nin, -sigma * sv));
            let l2 = lines[i + 1].0;
            push(&mut sp, l, *pl.last().unwrap(), xp);
            push(&mut sn, l, *nl.last().unwrap(), xn);
            push(&mut sp, l2, xp, lines[i + 1].1[0]);
            push(&mut sn, l2, xn, lines[i + 1].2[0]);
            vp.push(NewVia { xy: xp, d: vd, drill: vdr, layers: None });
            vn.push(NewVia { xy: xn, d: vd, drill: vdr, layers: None });
        }
    }
    let (ll, pl, nl) = lines.last().unwrap();
    let (pe, ne) = (*pl.last().unwrap(), *nl.last().unwrap());
    let polarity = dist(pe, b[0]) + dist(ne, b[1]) <= dist(pe, b[1]) + dist(ne, b[0]);
    if fanin {
        push(&mut sp, *ll, pe, b[0]);
        push(&mut sn, *ll, ne, b[1]);
    }
    let ends = [starts[0], starts[1], (*ll, pe), (*ll, ne)];
    Some((NetRoute { segs: general::split_at_junctions(&sp), vias: vp }, NetRoute { segs: general::split_at_junctions(&sn), vias: vn }, polarity, ends))
}

// ------------------------------------------------------------------------------------------------- bus-route

pub struct BusRoute;

impl Stage for BusRoute {
    fn name(&self) -> &str {
        "bus-route"
    }
    fn kind(&self) -> Kind {
        Kind::Pre
    }
    fn run(&self, b: &Board, ctx: &Ctx) -> anyhow::Result<Board> {
        let st = ctx.ir::<Structure>(b, &StructParams::default());
        if st.buses.is_empty() {
            return Ok(b.clone());
        }
        let su = setup(b, ctx);
        let m = b.model();
        // members still open, per peripheral bus
        let mut buses: Vec<(usize, Vec<usize>)> = vec![];
        for (bi, bus) in st.buses.iter().enumerate() {
            let mem: Vec<usize> = (0..bus.nets.len()).filter(|&i| su.open.contains(&bus.nets[i])).collect();
            if bus.peripheral && mem.len() >= 2 {
                buses.push((bi, mem));
            }
        }
        ctx.event(self.name(), "detected", serde_json::json!({"buses": st.buses.len(), "peripheral_open": buses.len(),
            "list": st.buses.iter().map(|b| format!("{}x {}..{} planar {} peripheral {}", b.nets.len(), b.nets[0], b.nets[b.nets.len() - 1], b.planar, b.peripheral)).collect::<Vec<_>>()}));
        if buses.is_empty() || su.layers.is_empty() {
            return Ok(b.clone());
        }
        let rules = ctx.rules(b);
        let mine: BTreeSet<String> = buses.iter().flat_map(|(bi, mem)| mem.iter().map(|&i| st.buses[*bi].nets[i].clone())).collect();
        let nets: Vec<String> = mine.iter().cloned().collect();
        let obs = ctx.ir::<crate::obstacles::Obstacles>(b, &ObsParams::default());
        let g = ctx.ir::<Grid>(b, &GridParams { nets: nets.clone(), layers: su.layers.clone(), pitch: None, obs: ObsParams::default() });
        let mut e = Eng::new(&g, &obs, &rules, &su.open, ctx);
        let via_ok = rules.via_type_ok("through");
        // layer options per bus: (fixed layers, choice set)
        struct Plan {
            fixed: Vec<usize>,
            choice: Vec<usize>,
            vias: bool,
        }
        let mut plans: Vec<Plan> = vec![];
        for (bi, mem) in &buses {
            let bus = &st.buses[*bi];
            let common_of = |ids: Vec<PadId>| -> Vec<usize> { (0..g.l).filter(|&l| ids.iter().all(|&id| pad_layers(m, &g, id).contains(&l))).collect() };
            let la = common_of(mem.iter().map(|&i| bus.a[i]).collect());
            let lb = common_of(mem.iter().map(|&i| bus.b[i]).collect());
            let both: Vec<usize> = la.iter().cloned().filter(|l| lb.contains(l)).collect();
            plans.push(if bus.planar && !both.is_empty() {
                Plan { fixed: vec![], choice: both, vias: false }
            } else if la.is_empty() || lb.is_empty() || !via_ok {
                Plan { fixed: vec![], choice: vec![], vias: false }
            } else {
                let x = *both.first().unwrap_or(&la[0]);
                let mut fixed = vec![x];
                if !both.contains(&x) || !lb.contains(&x) {
                    fixed.push(lb[0]);
                }
                let choice = if fixed.len() >= 2 { vec![] } else { (0..g.l).filter(|&l| l != x).collect() };
                Plan { fixed, choice, vias: true }
            });
        }
        // min-cost assignment of the free layer: buses x (layer, slot)
        let nb = buses.len();
        let crowd = |bi: usize, l: usize| -> i64 {
            let bus = &st.buses[bi];
            let pts: Vec<P> = bus.a.iter().chain(bus.b.iter()).map(|&id| pad_xy(m, id)).collect();
            let (x0, y0, x1, y1) = crate::geom::bbox_of(&pts);
            let ol = g.lmap[l];
            obs.items
                .iter()
                .filter(|it| it.layer == Some(ol) && !mine.contains(&it.net))
                .filter(|it| {
                    let (a, b2, c, d) = it.shape.bbox();
                    let (cx, cy) = ((a + c) / 2.0, (b2 + d) / 2.0);
                    cx >= x0 && cx <= x1 && cy >= y0 && cy <= y1
                })
                .count() as i64
        };
        let mut edges = vec![];
        for (gi, pl) in plans.iter().enumerate() {
            for &l in &pl.choice {
                let c = crowd(buses[gi].0, l);
                ctx.budget.spend(obs.items.len() as u64 / 16 + 1);
                for slot in 0..nb {
                    edges.push((gi, l * nb + slot, c * 10 + slot as i64 * 100));
                }
            }
        }
        let mut meter = |u: u64| ctx.budget.spend(u);
        let (assign, _, _) = crate::zoo::ir::flow::min_cost_matching(nb, g.l * nb, &edges, &mut meter);
        let chosen: BTreeMap<usize, usize> = assign.into_iter().map(|(gi, r)| (gi, r / nb)).collect();
        let (mut routed_nets, mut routed_buses, mut tried) = (0usize, 0usize, 0usize);
        let mut per_bus = vec![];
        for (gi, (bi, mem)) in buses.iter().enumerate() {
            if ctx.budget.exhausted() {
                break;
            }
            let bus = &st.buses[*bi];
            let mut ls = plans[gi].fixed.clone();
            if let Some(&l) = chosen.get(&gi) {
                ls.push(l);
            }
            if ls.is_empty() {
                per_bus.push(format!("{}: no layer", bus.nets[0]));
                continue;
            }
            tried += 1;
            let lm: Vec<bool> = (0..g.l).map(|l| ls.contains(&l)).collect();
            // inner edge first: the end member with the shorter pad-to-pad distance
            let mut order = mem.clone();
            let dd = |i: usize| dist(pad_xy(m, bus.a[i]), pad_xy(m, bus.b[i]));
            if dd(*order.last().unwrap()) < dd(order[0]) {
                order.reverse();
            }
            // no wrapping around the back of either pad row
            let cen = |ids: &[PadId]| -> P {
                let n = ids.len() as f64;
                (ids.iter().map(|&i| pad_xy(m, i).0).sum::<f64>() / n, ids.iter().map(|&i| pad_xy(m, i).1).sum::<f64>() / n)
            };
            let ia: Vec<PadId> = mem.iter().map(|&i| bus.a[i]).collect();
            let ib: Vec<PadId> = mem.iter().map(|&i| bus.b[i]).collect();
            let mut blocked = e.block_behind(m, &ia, cen(&ib), &lm);
            blocked.extend(e.block_behind(m, &ib, cen(&ia), &lm));
            ctx.budget.spend(blocked.len() as u64);
            // river routing, greedy: one order, and the reverse when the first leaves members out (kept: more nets)
            let snap = (e.kept.clone(), e.mz.wall_t.clone(), e.mz.wall_v.clone(), e.soft.clone());
            let mut best: Option<(usize, (Routes, Vec<bool>, Vec<bool>, Vec<f32>))> = None;
            for attempt in 0..2 {
                if attempt == 1 {
                    order.reverse();
                    e.kept = snap.0.clone();
                    e.mz.wall_t.clone_from(&snap.1);
                    e.mz.wall_v.clone_from(&snap.2);
                    e.soft.clone_from(&snap.3);
                }
                let mut ok = 0;
                for (pos, &i) in order.iter().enumerate() {
                    let n = &bus.nets[i];
                    let (k, ni) = (g.cls_of[n], g.ni[n]);
                    let mode = Mode::One { k, ni };
                    let src: Vec<(usize, f64)> = e.pad_cells(m, bus.a[i], mode).into_iter().filter(|c| lm[c / (g.nx * g.ny)]).map(|c| (c, 0.0)).collect();
                    let tgt: BTreeMap<usize, f64> = e.pad_cells(m, bus.b[i], mode).into_iter().filter(|c| lm[c / (g.nx * g.ny)]).map(|c| (c, 0.0)).collect();
                    let win = e.window(&[pad_xy(m, bus.a[i]), pad_xy(m, bus.b[i])]);
                    // reserve room at the pads of the members still to come: the more remain, the wider
                    let rest = &order[pos + 1..];
                    let pitch = g.classes[k].w + e.rules.clr(n, n);
                    let rad = pitch * (1.0 + rest.len().min(16) as f64);
                    let mut saved: Vec<(usize, f32)> = vec![];
                    for &j in rest {
                        for id in [bus.a[j], bus.b[j]] {
                            let pd = &m.footprints[id.fp].pads[id.pad];
                            for (y, x, _) in g.cells_near(&crate::geom::Shape::Point((pd.x, pd.y)), pd.w.max(pd.h) / 2.0 + rad) {
                                for l in (0..g.l).filter(|&l| lm[l]) {
                                    let f = g.flat(l, y, x);
                                    saved.push((f, e.soft[f]));
                                    e.soft[f] += RESERVE;
                                }
                            }
                        }
                    }
                    ctx.budget.spend(saved.len() as u64);
                    let found = e.search(mode, &src, &tgt, &lm, plans[gi].vias, win, ctx);
                    for (f, v) in saved.into_iter().rev() {
                        e.soft[f] = v;
                    }
                    let Some(path) = found else {
                        ctx.event("bus-route", "no-path", serde_json::json!({"net": n, "src": src.len(), "tgt": tgt.len()}));
                        continue;
                    };
                    match e.keep_single(n, k, ni, &[path], true, ctx) {
                        Ok(()) => ok += 1,
                        Err(why) => ctx.event("bus-route", "exact", serde_json::json!({"net": n, "why": why})),
                    }
                }
                ctx.budget.spend((snap.1.len() / 64) as u64);
                if best.as_ref().map(|b| ok > b.0).unwrap_or(true) {
                    best = Some((ok, (e.kept.clone(), e.mz.wall_t.clone(), e.mz.wall_v.clone(), e.soft.clone())));
                }
                if ok == mem.len() || ctx.budget.exhausted() {
                    break;
                }
            }
            for f in blocked {
                e.block[f] = false;
            }
            let (ok, st_best) = best.unwrap();
            // all or nothing: a partial bus boxes in the members it left out (measured: kept partial buses cost
            // the general router more than they saved)
            let st_keep = if ok == mem.len() { st_best } else { snap };
            e.kept = st_keep.0;
            e.mz.wall_t = st_keep.1;
            e.mz.wall_v = st_keep.2;
            e.soft = st_keep.3;
            if ok == mem.len() {
                routed_buses += 1;
                routed_nets += ok;
            }
            per_bus.push(format!("{}x{}: {} of {} on {:?}", bus.nets.len(), bus.nets[0], ok, mem.len(), ls.iter().map(|&l| g.layers[l].clone()).collect::<Vec<_>>()));
        }
        ctx.event(self.name(), "routed", serde_json::json!({"buses_tried": tried, "buses_complete": routed_buses, "nets": routed_nets, "per_bus": per_bus}));
        Ok(finish(b, self.name(), e.kept))
    }
}

// ----------------------------------------------------------------------------------------------------- fly-by

pub struct FlyBy;

impl Stage for FlyBy {
    fn name(&self) -> &str {
        "fly-by"
    }
    fn kind(&self) -> Kind {
        Kind::Pre
    }
    fn run(&self, b: &Board, ctx: &Ctx) -> anyhow::Result<Board> {
        let st = ctx.ir::<Structure>(b, &StructParams::default());
        if st.chains.is_empty() {
            return Ok(b.clone());
        }
        let su = setup(b, ctx);
        let m = b.model();
        ctx.event(self.name(), "detected", serde_json::json!({"chains": st.chains.len(),
            "list": st.chains.iter().map(|c| format!("{} nets over {:?}", c.nets.len(), c.fps.iter().map(|&f| m.footprints[f].reference.clone()).collect::<Vec<_>>())).collect::<Vec<_>>()}));
        let mine: BTreeSet<String> = st.chains.iter().flat_map(|c| c.nets.iter().cloned()).filter(|n| su.open.contains(n)).collect();
        if mine.is_empty() || su.layers.is_empty() {
            return Ok(b.clone());
        }
        let rules = ctx.rules(b);
        let nets: Vec<String> = mine.iter().cloned().collect();
        let obs = ctx.ir::<crate::obstacles::Obstacles>(b, &ObsParams::default());
        let g = ctx.ir::<Grid>(b, &GridParams { nets: nets.clone(), layers: su.layers.clone(), pitch: None, obs: ObsParams::default() });
        let mut e = Eng::new(&g, &obs, &rules, &su.open, ctx);
        let via_ok = rules.via_type_ok("through");
        let lm = layer_mask(&g, &su.layers);
        let (mut routed, mut tried) = (0usize, 0usize);
        for ch in &st.chains {
            // bundle order: by the pad position along the first footprint's principal direction (x, then y)
            let mut idx: Vec<usize> = (0..ch.nets.len()).filter(|&i| mine.contains(&ch.nets[i])).collect();
            idx.sort_by(|&i, &j| {
                let (p, q) = (pad_xy(m, ch.pads[i][0]), pad_xy(m, ch.pads[j][0]));
                p.0.partial_cmp(&q.0).unwrap().then(p.1.partial_cmp(&q.1).unwrap()).then(i.cmp(&j))
            });
            // the bundle as a whole or not at all: members left out would be walled in by the others
            let snap = (e.kept.clone(), e.mz.wall_t.clone(), e.mz.wall_v.clone(), e.soft.clone());
            ctx.budget.spend((snap.1.len() / 64) as u64);
            let want = idx.len();
            let mut got = 0;
            for i in idx {
                if ctx.budget.exhausted() {
                    break;
                }
                tried += 1;
                let n = &ch.nets[i];
                let (k, ni) = (g.cls_of[n], g.ni[n]);
                let mode = Mode::One { k, ni };
                let mut paths = vec![];
                for w in ch.pads[i].windows(2) {
                    let src: Vec<(usize, f64)> = e.pad_cells(m, w[0], mode).into_iter().map(|c| (c, 0.0)).collect();
                    let tgt: BTreeMap<usize, f64> = e.pad_cells(m, w[1], mode).into_iter().map(|c| (c, 0.0)).collect();
                    let win = e.window(&[pad_xy(m, w[0]), pad_xy(m, w[1])]);
                    match e.search(mode, &src, &tgt, &lm, via_ok, win, ctx) {
                        Some(p) => paths.push(p),
                        None => break,
                    }
                }
                if paths.is_empty() {
                    continue;
                }
                // the whole chain or nothing (a kept prefix walls in the rest without completing anything)
                if paths.len() + 1 == ch.pads[i].len() && e.keep_single(n, k, ni, &paths, false, ctx).is_ok() {
                    got += 1;
                }
            }
            if got == want {
                routed += got;
            } else {
                e.kept = snap.0;
                e.mz.wall_t = snap.1;
                e.mz.wall_v = snap.2;
                e.soft = snap.3;
            }
        }
        ctx.event(self.name(), "routed", serde_json::json!({"nets_tried": tried, "chains_complete_nets": routed}));
        Ok(finish(b, self.name(), e.kept))
    }
}

#[cfg(test)]
pub(crate) mod tests {
    use super::*;
    use crate::model::Model;
    use crate::obstacles::Obstacles;
    use serde_json::{json, Value};

    fn pad(num: &str, net: &str, x: f64, y: f64, w: f64, h: f64) -> Value {
        json!({"num": num, "net": net, "x": x, "y": y, "w": w, "h": h, "layers": ["F.Cu"], "type": "smd",
               "poly": [[x - w / 2.0, y - h / 2.0], [x + w / 2.0, y - h / 2.0], [x + w / 2.0, y + h / 2.0], [x - w / 2.0, y + h / 2.0]]})
    }

    /// `row` for other test modules.
    pub fn row_fp(r: &str, x: f64, y: f64, pitch: f64, nets: &[&str]) -> Value {
        row(r, x, y, pitch, nets)
    }

    /// A pad row footprint: `nets` left to right at `pitch`, centred at (x, y), pads w x h.
    fn row(r: &str, x: f64, y: f64, pitch: f64, nets: &[&str]) -> Value {
        let n = nets.len() as f64;
        let pads: Vec<Value> = nets.iter().enumerate().map(|(i, net)| pad(&(i + 1).to_string(), net, x + (i as f64 - (n - 1.0) / 2.0) * pitch, y, pitch * 0.55, 1.0)).collect();
        let hw = n * pitch / 2.0 + 0.5;
        json!({"ref": r, "x": x, "y": y, "side": "F", "bbox": [x - hw, y - 1.0, x + hw, y + 1.0], "pads": pads})
    }

    pub fn board(size: (f64, f64), nets: &[&str], fps: Vec<Value>) -> Model {
        let ns: serde_json::Map<String, Value> = nets.iter().filter(|n| !n.is_empty()).map(|n| (n.to_string(), json!({"class": "Default"}))).collect();
        serde_json::from_value(json!({
            "layers": [{"id": 0, "name": "F.Cu"}, {"id": 31, "name": "B.Cu"}],
            "rules": {"copper_edge": 0.3, "hole_clearance": 0.25, "hole_to_hole": 0.25, "min_clearance": 0.0, "min_track": 0.1, "min_via_d": 0.4, "min_drill": 0.2},
            "netclasses": {"Default": {"clearance": 0.15, "track": 0.15, "via_d": 0.6, "via_drill": 0.3, "dp_width": 0.15, "dp_gap": 0.2}},
            "nets": ns,
            "outline": [{"outer": [[0, 0], [size.0, 0], [size.0, size.1], [0, size.1]], "holes": []}],
            "outline_bbox": [0, 0, size.0, size.1],
            "footprints": fps, "tracks": [], "vias": [], "zones": []
        }))
        .unwrap()
    }

    /// A USB-like pair between two connectors plus two unrelated signals and an 8-bit bus between two rows.
    pub fn pair_bus() -> Model {
        let bus: Vec<String> = (0..8).map(|i| format!("B{i}")).collect();
        let br: Vec<&str> = bus.iter().map(|s| s.as_str()).collect();
        let mut nets = vec!["USB_DP", "USB_DM", "S1", "S2", ""];
        nets.extend(br.iter());
        let fps = vec![
            row("J1", 6.0, 5.0, 0.65, &["", "S1", "USB_DP", "USB_DM", "S2", ""]),
            row("U1", 22.0, 18.0, 0.5, &["S2", "", "USB_DM", "USB_DP", "", "S1"]),
            row("J2", 8.0, 24.0, 0.65, &br),
            row("U2", 26.0, 30.0, 0.65, &br),
        ];
        board((34.0, 34.0), &nets, fps)
    }

    /// A controller and three memories in a column (staggered): 5 nets visit all four (fly-by).
    pub fn flyby() -> Model {
        let ns: Vec<String> = (0..5).map(|i| format!("A{i}")).collect();
        let r: Vec<&str> = ns.iter().map(|s| s.as_str()).collect();
        // IC-scale parts (>= CHAIN_MIN_PADS pads): the chain nets plus unconnected pads
        let mut ctrl: Vec<&str> = r.clone();
        ctrl.extend([""; 15]);
        let mut mem: Vec<&str> = r.clone();
        mem.extend([""; 11]);
        let fps = vec![row("U1", 10.0, 4.0, 0.65, &ctrl), row("M1", 12.0, 10.0, 0.65, &mem), row("M2", 10.0, 16.0, 0.65, &mem), row("M3", 13.0, 22.0, 0.65, &mem)];
        board((30.0, 26.0), &r, fps)
    }

    fn rules_of(m: &Model) -> Rules {
        Rules::new(m, &crate::config::Config::default())
    }

    #[test]
    fn detects_pair_bus_and_chain() {
        let m = pair_bus();
        let st = crate::zoo::ir::structure::detect(&m, &rules_of(&m), &StructParams::default());
        assert_eq!(st.pairs.len(), 1, "{:?}", st.pairs);
        assert_eq!((st.pairs[0].p.as_str(), st.pairs[0].n.as_str()), ("USB_DP", "USB_DM"));
        assert!(st.pairs[0].evidence.contains(&"name") && st.pairs[0].evidence.contains(&"iso"));
        assert_eq!(st.buses.len(), 1);
        assert_eq!(st.buses[0].nets.len(), 8);
        assert!(st.buses[0].planar && st.buses[0].peripheral);
        // S1 / S2 are not adjacent: neither a pair nor a bus
        let f = flyby();
        let st = crate::zoo::ir::structure::detect(&f, &rules_of(&f), &StructParams::default());
        assert_eq!(st.chains.len(), 1);
        let refs: Vec<&str> = st.chains[0].fps.iter().map(|&i| f.footprints[i].reference.as_str()).collect();
        assert_eq!(refs, vec!["U1", "M1", "M2", "M3"]);
        // the bus rows of the fly-by board are no bus (> 2 footprints per net: not a two-footprint group)... but the
        // controller-memory pairs are 5-net groups between two footprints only when a net has no other pad
        assert!(st.pairs.is_empty());
    }

    fn legal_and_better(stage: &dyn Stage, m: Model) -> (usize, usize, Board) {
        let mut ctx = Ctx::plain(1);
        let sink = std::sync::Arc::new(crate::zoo::MemSink::default());
        ctx.log = sink.clone();
        let b = Board::new(m);
        let before = score::fast(&b, &ctx).unrouted;
        let out = stage.run(&b, &ctx).unwrap();
        for ev in sink.0.lock().unwrap().iter() {
            eprintln!("{ev}");
        }
        let after = score::fast(&out, &ctx).unrouted;
        // exact legality of everything new against the input board
        let rules = ctx.rules(&b);
        let obs = Obstacles::new(b.model(), &rules, &|_| false, true);
        let mut routes = Routes::new();
        let old: BTreeSet<String> = b.model().tracks.iter().map(|t| format!("{:?}", (t.a, t.b, &t.layer))).collect();
        for t in &out.model().tracks {
            if !old.contains(&format!("{:?}", (t.a, t.b, &t.layer))) {
                routes.entry(t.net.clone()).or_default().segs.push(Seg { layer: t.layer.clone(), a: t.a, b: t.b, w: t.w });
            }
        }
        for v in &out.model().vias {
            routes.entry(v.net.clone()).or_default().vias.push(NewVia { xy: (v.x, v.y), d: v.d, drill: v.drill, layers: None });
        }
        assert!(check_new_copper(&obs, &routes, &rules).is_empty(), "illegal copper from {}", stage.name());
        (before, after, out)
    }

    #[test]
    fn pair_route_couples_the_pair() {
        let (before, after, out) = legal_and_better(&PairRoute, pair_bus());
        assert_eq!(before - after, 2, "the pair is routed (two connections): {before} -> {after}");
        let len = |n: &str| out.model().tracks.iter().filter(|t| t.net == n).map(|t| dist(t.a, t.b)).sum::<f64>();
        let (lp, ln) = (len("USB_DP"), len("USB_DM"));
        assert!(lp > 5.0 && (lp - ln).abs() < 0.15 * lp, "lengths {lp} {ln}");
        // coupled: the midpoints of P's segments lie at about w + gap from N's copper
        let ts: Vec<_> = out.model().tracks.iter().filter(|t| t.net == "USB_DP").collect();
        let tn: Vec<_> = out.model().tracks.iter().filter(|t| t.net == "USB_DM").collect();
        let longest = ts.iter().max_by(|a, b| dist(a.a, a.b).partial_cmp(&dist(b.a, b.b)).unwrap()).unwrap();
        let mid = ((longest.a.0 + longest.b.0) / 2.0, (longest.a.1 + longest.b.1) / 2.0);
        let d = tn.iter().map(|t| crate::geom::pseg(mid, t.a, t.b)).fold(f64::INFINITY, f64::min);
        assert!((d - 0.35).abs() < 0.02, "centre distance {d}");
    }

    #[test]
    fn bus_route_routes_in_order_on_one_layer() {
        let (before, after, out) = legal_and_better(&BusRoute, pair_bus());
        assert_eq!(before - after, 8, "{before} -> {after}");
        assert!(out.model().vias.is_empty());
        let layers: BTreeSet<&str> = out.model().tracks.iter().map(|t| t.layer.as_str()).collect();
        assert_eq!(layers.len(), 1);
    }

    #[test]
    fn flyby_routes_chains() {
        let (before, after, out) = legal_and_better(&FlyBy, flyby());
        assert_eq!(after, 0, "{before} -> {after}");
        // a daisy chain: A0 has no copper at M3's x beyond M3's pad (no star), each net's length near the chain length
        let len = |n: &str| out.model().tracks.iter().filter(|t| t.net == n).map(|t| dist(t.a, t.b)).sum::<f64>();
        assert!(len("A2") < 30.0, "A2 {}", len("A2"));
    }

    #[test]
    fn nothing_to_do_is_identity() {
        for s in [&PairRoute as &dyn Stage, &BusRoute, &FlyBy] {
            let ctx = Ctx::plain(0);
            for m in [crate::zoo::fixtures::empty_netlist(), crate::zoo::fixtures::routed(), crate::zoo::fixtures::crossing()] {
                let b = Board::new(m);
                assert_eq!(s.run(&b, &ctx).unwrap().hash(), b.hash());
            }
        }
    }

    #[test]
    fn deterministic() {
        for s in [&PairRoute as &dyn Stage, &BusRoute] {
            let b = Board::new(pair_bus());
            let h1 = s.run(&b, &Ctx::plain(3)).unwrap().hex();
            let h2 = s.run(&b, &Ctx::plain(3)).unwrap().hex();
            assert_eq!(h1, h2);
        }
    }
}
