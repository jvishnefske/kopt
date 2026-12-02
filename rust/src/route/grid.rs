//! Routing grid + exact rasterised obstacle masks (port of kopt/route/grid.py).
//!
//! Cells: x = x0 + i*p, y = y0 + j*p. Per routing class k:
//!   mask[k][(l*ny + y)*nx + x]   -1 free, n >= 0 usable only by selected net n (own copper), -2 blocked
//!   vmask[k][y*nx + x]           same for a through via of class k (all copper layers + holes)
//! A cell is blocked for a track of class k when its centre is closer than
//!   item.r + w/2 + clearance + sagitta(R)  (sagitta = sqrt(R^2 + p^2/2) - R: a straight/45 step between two
//! free cells then clears convex obstacles), holes use hole clearance, vias also hole-to-hole.

use rayon::prelude::*;
use std::collections::HashMap;

use crate::geom::{snap, Shape};
use crate::obstacles::{Item, Kind, Obstacles};
use crate::rules::Rules;

pub const FREE: i32 = -1;
pub const BLOCK: i32 = -2;

#[derive(Clone, Debug)]
pub struct RouteClass {
    pub rep: String,
    pub w: f64,
    pub clr: f64,
    pub via_d: f64,
    pub via_drill: f64,
    /// config regions whose net filter matches the nets of this class (indices into Rules::regions)
    pub regs: Vec<usize>,
}

pub fn route_classes(rules: &Rules, nets: &[String]) -> (Vec<RouteClass>, HashMap<String, usize>) {
    let mut keys: HashMap<((i64, i64, i64, i64), Vec<usize>), usize> = HashMap::new();
    let mut out = vec![];
    let mut of = HashMap::new();
    for n in nets {
        let (d, dr) = rules.via(n);
        let (w, c) = (rules.width(n), rules.clearance(Some(n), None));
        let regs = rules.regions_of(n);
        let k = (((w * 1e6).round() as i64, (c * 1e6).round() as i64, (d * 1e6).round() as i64, (dr * 1e6).round() as i64), regs.clone());
        let idx = *keys.entry(k).or_insert_with(|| {
            out.push(RouteClass { rep: n.clone(), w, clr: c, via_d: d, via_drill: dr, regs });
            out.len() - 1
        });
        of.insert(n.clone(), idx);
    }
    (out, of)
}

pub fn default_pitch(classes: &[RouteClass]) -> f64 {
    classes.iter().map(|c| (c.w + c.clr) / 2.0).fold(f64::INFINITY, f64::min)
}

pub fn kernel(r: f64) -> Vec<(i64, i64)> {
    let n = r.ceil() as i64;
    let mut out = vec![];
    for dy in -n..=n {
        for dx in -n..=n {
            if ((dy * dy + dx * dx) as f64) < r * r - 1e-9 {
                out.push((dy, dx));
            }
        }
    }
    out
}

/// Via-track exclusion kernel of radius `r` cells: `kernel(r)` plus, for every 0/45/90 step whose two end cells
/// both lie outside `kernel(r)` but whose segment passes closer than `r` to the origin (a diagonal step passes up
/// to half a diagonal closer than its end cells), the nearer end cell (both on a tie, so the kernel keeps the
/// lattice symmetry and stays symmetric under negation). A track whose cells avoid it keeps `r` from the via
/// centre on every step, not only at its cells; smaller than the `sqrt(r^2 + 1/2)` disc that also guarantees it.
pub fn kernel_vt(r: f64) -> Vec<(i64, i64)> {
    let base: std::collections::HashSet<(i64, i64)> = kernel(r).into_iter().collect();
    let mut out: std::collections::BTreeSet<(i64, i64)> = base.iter().cloned().collect();
    let n = r.ceil() as i64 + 2;
    let d2 = |c: (i64, i64)| (c.0 * c.0 + c.1 * c.1) as f64;
    for dy in -n..=n {
        for dx in -n..=n {
            let c = (dy, dx);
            if base.contains(&c) {
                continue;
            }
            for s in [(0i64, 1i64), (1, 0), (1, 1), (1, -1)] {
                let e = (dy + s.0, dx + s.1);
                if base.contains(&e) {
                    continue;
                }
                let d = crate::geom::pseg((0.0, 0.0), (c.1 as f64, c.0 as f64), (e.1 as f64, e.0 as f64));
                if d < r - 1e-9 {
                    let (a, b) = (d2(c), d2(e));
                    if a <= b {
                        out.insert(c);
                    }
                    if b <= a {
                        out.insert(e);
                    }
                }
            }
        }
    }
    out.into_iter().collect()
}

/// Per cell (row-major over `ny x nx`, centres from `xy(j, i)`): (inside the board outline, distance to the nearest
/// outline edge). The distance is exact up to `reach` and `INFINITY` beyond (callers compare it with thresholds
/// below `reach` only); inside / outside is the even-odd rule of `geom::point_in_poly`, evaluated per row on the
/// edges spanning that row with the same float expression, so the result equals the per-cell `Shape::contains` /
/// `Shape::distance` test it replaces (which was O(cells x outline segments)).
pub fn outline_cells(obs: &Obstacles, nx: usize, ny: usize, xy: &(dyn Fn(usize, usize) -> (f64, f64) + Sync), reach: f64) -> Vec<(bool, f64)> {
    use rstar::{primitives::GeomWithData, primitives::Rectangle, RTree, AABB};
    if obs.inside.is_empty() {
        return vec![(true, 1e9); ny * nx];
    }
    // edge segments, as `Shape::distance` takes them from each edge polyline
    let mut segs: Vec<((f64, f64), (f64, f64))> = vec![];
    for e in &obs.edge {
        match e {
            Shape::Line(v) => segs.extend(v.windows(2).map(|w| (w[0], w[1]))),
            Shape::Point(p) => segs.push((*p, *p)),
            Shape::Poly(v, hs) => {
                segs.extend((0..v.len()).map(|i| (v[i], v[(i + 1) % v.len()])));
                for h in hs {
                    segs.extend((0..h.len()).map(|i| (h[i], h[(i + 1) % h.len()])));
                }
            }
        }
    }
    let tree = RTree::bulk_load(
        segs.iter()
            .enumerate()
            .map(|(k, (a, b))| GeomWithData::new(Rectangle::from_corners([a.0.min(b.0), a.1.min(b.1)], [a.0.max(b.0), a.1.max(b.1)]), k))
            .collect::<Vec<_>>(),
    );
    // rings of every inside polygon: (shape index, is hole, ring)
    // shapes 0..nshapes: `inside`; nshapes..nall: `edge_solid` (Margin graphics: a cell in one is outside)
    let rings: Vec<(usize, bool, &Vec<(f64, f64)>)> = obs
        .inside
        .iter()
        .chain(obs.edge_solid.iter())
        .enumerate()
        .flat_map(|(si, s)| match s {
            Shape::Poly(v, hs) => std::iter::once((si, false, v)).chain(hs.iter().map(move |h| (si, true, h))).collect::<Vec<_>>(),
            _ => vec![],
        })
        .collect();
    let nshapes = obs.inside.len();
    let nall = nshapes + obs.edge_solid.len();
    (0..ny)
        .into_par_iter()
        .flat_map_iter(|j| {
            let y = xy(j, 0).1;
            // per ring: the crossing abscissae of `point_in_poly`'s test `p.0 < xi` on this row, sorted
            let xs: Vec<Vec<f64>> = rings
                .iter()
                .map(|(_, _, poly)| {
                    let n = poly.len();
                    let mut v: Vec<f64> = (0..n)
                        .filter_map(|i| {
                            let (a, b) = (poly[i], poly[(i + 1) % n]);
                            ((a.1 > y) != (b.1 > y)).then(|| (b.0 - a.0) * (y - a.1) / (b.1 - a.1 + 1e-300) + a.0)
                        })
                        .collect();
                    v.sort_by(|a, b| a.partial_cmp(b).unwrap());
                    v
                })
                .collect();
            let (tree, segs, rings) = (&tree, &segs, &rings);
            (0..nx).map(move |i| {
                let (x, y) = xy(j, i);
                // in ring r: an odd number of crossings with x < xi
                let mut in_outer = vec![false; nall];
                let mut in_hole = vec![false; nall];
                for (r, (si, hole, _)) in rings.iter().enumerate() {
                    let v = &xs[r];
                    let gt = v.len() - v.partition_point(|&xi| !(x < xi));
                    if gt % 2 == 1 {
                        if *hole {
                            in_hole[*si] = true;
                        } else {
                            in_outer[*si] = true;
                        }
                    }
                }
                let inside = (0..nshapes).any(|s| in_outer[s] && !in_hole[s]) && !(nshapes..nall).any(|s| in_outer[s] && !in_hole[s]);
                let env = AABB::from_corners([x - reach, y - reach], [x + reach, y + reach]);
                let mut de = f64::INFINITY;
                for e in tree.locate_in_envelope_intersecting(&env) {
                    let (a, b) = segs[e.data];
                    let d = if a == b { crate::geom::dist(a, (x, y)) } else { crate::geom::pseg((x, y), a, b) };
                    if d < de {
                        de = d;
                    }
                }
                if de > reach {
                    de = f64::INFINITY;
                }
                (inside, de)
            })
        })
        .collect()
}

pub struct Grid {
    pub nets: Vec<String>,
    pub ni: HashMap<String, i32>,
    pub layers: Vec<String>,
    /// routing layer index -> obstacle layer index
    pub lmap: Vec<usize>,
    pub l: usize,
    pub classes: Vec<RouteClass>,
    pub cls_of: HashMap<String, usize>,
    pub p: f64,
    pub x0: f64,
    pub y0: f64,
    pub nx: usize,
    pub ny: usize,
    pub mask: Vec<Vec<i32>>,
    pub vmask: Vec<Vec<i32>>,
    /// config regions (DESIGN-AUTOROUTER section 15). Per class, empty when no region applies to it:
    /// areg[k][(l*ny + y)*nx + x] = region index + 1 where a region with a track width covers the cell on that layer;
    /// a step between two cells of the same region is realised with the region width (neck-down at the border).
    pub areg: Vec<Vec<u8>>,
    /// areg eroded by one cell: every step that touches the cell is narrow, so its mask uses the region width
    pub breg: Vec<Vec<u8>>,
    /// vreg[k][y*nx + x] = region index + 1 where a region with a via covers the cell: a via there has the region size
    pub vreg: Vec<Vec<u8>>,
    /// per region: track width / via (board minimums applied)
    pub reg_w: Vec<Option<f64>>,
    pub reg_via: Vec<Option<(f64, f64)>>,
}

#[inline]
fn mark(arr: &mut [i32], idx: usize, owner: i32) {
    let cur = arr[idx];
    arr[idx] = if cur == FREE || cur == owner { owner } else { BLOCK };
}

impl Grid {
    pub fn new(bbox: [f64; 4], rules: &Rules, obs: &Obstacles, nets: &[String], layers: &[String], pitch: Option<f64>) -> Grid {
        let (classes, cls_of) = route_classes(rules, nets);
        let p = snap(pitch.unwrap_or_else(|| default_pitch(&classes)));
        let x0 = snap((bbox[0] / p).floor() * p);
        let y0 = snap((bbox[1] / p).floor() * p);
        let nx = ((bbox[2] - x0) / p).ceil() as usize + 1;
        let ny = ((bbox[3] - y0) / p).ceil() as usize + 1;
        let lmap: Vec<usize> = layers.iter().map(|l| obs.layer_index(l).expect("routing layer not on board")).collect();
        let l = layers.len();
        let mut g = Grid {
            nets: nets.to_vec(),
            ni: nets.iter().enumerate().map(|(i, n)| (n.clone(), i as i32)).collect(),
            layers: layers.to_vec(),
            lmap,
            l,
            mask: vec![vec![FREE; l * ny * nx]; classes.len()],
            vmask: vec![vec![FREE; ny * nx]; classes.len()],
            areg: vec![vec![]; classes.len()],
            breg: vec![vec![]; classes.len()],
            vreg: vec![vec![]; classes.len()],
            reg_w: (0..rules.regions.len()).map(|i| rules.region_width(i)).collect(),
            reg_via: (0..rules.regions.len()).map(|i| rules.region_via(i)).collect(),
            classes,
            cls_of,
            p,
            x0,
            y0,
            nx,
            ny,
        };
        g.build_regions(rules);
        g.build(rules, obs);
        g
    }

    /// Fill areg / breg / vreg from the config regions (first matching region wins, as Rules::region_at).
    fn build_regions(&mut self, rules: &Rules) {
        let (nx, ny, nl) = (self.nx, self.ny, self.l);
        for k in 0..self.classes.len() {
            let regs = self.classes[k].regs.clone();
            if !regs.iter().any(|&i| self.reg_w[i].is_some() || self.reg_via[i].is_some()) {
                continue;
            }
            let mut a = vec![0u8; nl * ny * nx];
            let mut v = vec![0u8; ny * nx];
            // later regions first, so that the first matching region overwrites (precedence of region_at)
            for &ri in regs.iter().rev() {
                let reg = &rules.regions[ri];
                for rc in rules.region_rects(ri) {
                    let i0 = (((rc[0] - 1e-9 - self.x0) / self.p).ceil().max(0.0)) as usize;
                    let j0 = (((rc[1] - 1e-9 - self.y0) / self.p).ceil().max(0.0)) as usize;
                    let i1 = ((rc[2] + 1e-9 - self.x0) / self.p).floor();
                    let j1 = ((rc[3] + 1e-9 - self.y0) / self.p).floor();
                    if i1 < 0.0 || j1 < 0.0 {
                        continue;
                    }
                    let (i1, j1) = ((i1 as usize).min(nx - 1), (j1 as usize).min(ny - 1));
                    for j in j0..=j1 {
                        for i in i0..=i1 {
                            if self.reg_via[ri].is_some() {
                                v[j * nx + i] = ri as u8 + 1;
                            }
                            if self.reg_w[ri].is_some() {
                                for (l, name) in self.layers.iter().enumerate() {
                                    if reg.layers.is_empty() || reg.layers.iter().any(|x| x == name) {
                                        a[(l * ny + j) * nx + i] = ri as u8 + 1;
                                    }
                                }
                            }
                        }
                    }
                }
            }
            let mut b = vec![0u8; nl * ny * nx];
            for l in 0..nl {
                for j in 1..ny.saturating_sub(1) {
                    for i in 1..nx.saturating_sub(1) {
                        let f = (l * ny + j) * nx + i;
                        let r = a[f];
                        if r != 0 && [f - 1, f + 1, f - nx, f + nx, f - nx - 1, f - nx + 1, f + nx - 1, f + nx + 1].iter().all(|&g| a[g] == r) {
                            b[f] = r;
                        }
                    }
                }
            }
            self.areg[k] = a;
            self.breg[k] = b;
            self.vreg[k] = v;
        }
    }

    /// true when class k has region cells
    #[inline]
    pub fn has_regions(&self, k: usize) -> bool {
        !self.areg[k].is_empty()
    }

    /// Track width the mask of class k assumes at flat cell f (region width where every step at the cell is narrow).
    #[inline]
    pub fn mask_w(&self, k: usize, f: usize) -> f64 {
        if !self.breg[k].is_empty() {
            let r = self.breg[k][f];
            if r != 0 {
                return self.reg_w[r as usize - 1].unwrap_or(self.classes[k].w);
            }
        }
        self.classes[k].w
    }

    /// Width of the realised step between two cells of one layer: the region width when both lie in the same region.
    #[inline]
    pub fn seg_w(&self, k: usize, f0: usize, f1: usize) -> f64 {
        if !self.areg[k].is_empty() {
            let r = self.areg[k][f0];
            if r != 0 && self.areg[k][f1] == r {
                return self.reg_w[r as usize - 1].unwrap_or(self.classes[k].w);
            }
        }
        self.classes[k].w
    }

    /// (diameter, drill) of a class-k via at plane cell c.
    #[inline]
    pub fn via_at(&self, k: usize, c: usize) -> (f64, f64) {
        if !self.vreg[k].is_empty() {
            let r = self.vreg[k][c];
            if r != 0 {
                if let Some(v) = self.reg_via[r as usize - 1] {
                    return v;
                }
            }
        }
        (self.classes[k].via_d, self.classes[k].via_drill)
    }

    /// track cell f of class k is narrow (region kernel applies) / a via at plane cell c has the region size
    #[inline]
    pub fn narrow(&self, k: usize, f: usize) -> bool {
        !self.breg[k].is_empty() && self.breg[k][f] != 0
    }
    #[inline]
    pub fn region_via(&self, k: usize, c: usize) -> bool {
        !self.vreg[k].is_empty() && self.vreg[k][c] != 0
    }

    #[inline]
    pub fn flat(&self, l: usize, y: usize, x: usize) -> usize {
        (l * self.ny + y) * self.nx + x
    }
    #[inline]
    pub fn unflat(&self, f: usize) -> (usize, usize, usize) {
        let x = f % self.nx;
        let t = f / self.nx;
        (t / self.ny, t % self.ny, x)
    }
    #[inline]
    pub fn xy(&self, y: usize, x: usize) -> (f64, f64) {
        (snap(self.x0 + x as f64 * self.p), snap(self.y0 + y as f64 * self.p))
    }
    pub fn cell_of(&self, x: f64, y: f64) -> (i64, i64) {
        (((y - self.y0) / self.p).round() as i64, ((x - self.x0) / self.p).round() as i64)
    }

    /// (y, x, distance to shape) for cells within reach of the shape.
    pub fn cells_near(&self, s: &Shape, reach: f64) -> Vec<(usize, usize, f64)> {
        let (bx0, by0, bx1, by1) = s.bbox();
        let i0 = (((bx0 - reach - self.x0) / self.p).floor()).max(0.0) as i64;
        let i1 = (((bx1 + reach - self.x0) / self.p).ceil() as i64).min(self.nx as i64 - 1);
        let j0 = (((by0 - reach - self.y0) / self.p).floor()).max(0.0) as i64;
        let j1 = (((by1 + reach - self.y0) / self.p).ceil() as i64).min(self.ny as i64 - 1);
        let mut out = vec![];
        if i0 > i1 || j0 > j1 {
            return out;
        }
        for j in j0..=j1 {
            for i in i0..=i1 {
                let (x, y) = self.xy(j as usize, i as usize);
                let d = s.distance(&Shape::Point((x, y)));
                if d <= reach {
                    out.push((j as usize, i as usize, d));
                }
            }
        }
        out
    }

    fn sag(&self, r: f64) -> f64 {
        (r * r + self.p * self.p / 2.0).sqrt() - r
    }

    fn build(&mut self, rules: &Rules, obs: &Obstacles) {
        let maxc = rules.max_clearance_all();
        let rw = self.reg_w.iter().flatten().cloned().fold(0.0, f64::max);
        let rvd = self.reg_via.iter().flatten().map(|v| v.0).fold(0.0, f64::max);
        let rvdr = self.reg_via.iter().flatten().map(|v| v.1).fold(0.0, f64::max);
        let max_r = self.classes.iter().map(|c| c.w.max(rw) / 2.0 + c.clr.max(maxc)).fold(0.0, f64::max) + 1e-6;
        let max_vd = self.classes.iter().map(|c| c.via_d).fold(rvd, f64::max);
        let max_vdr = self.classes.iter().map(|c| c.via_drill).fold(rvdr, f64::max);
        let max_w2 = self.classes.iter().map(|c| c.w / 2.0).fold(rw / 2.0, f64::max);
        let rev: HashMap<usize, usize> = self.lmap.iter().enumerate().map(|(ri, oi)| (*oi, ri)).collect();
        let hole_c = rules.hole_clearance;
        // per item: (class, routing layer or usize::MAX for the via mask, flat cell, owner)
        let marks: Vec<Vec<(usize, usize, usize, i32)>> = obs
            .items
            .par_iter()
            .map(|it: &Item| {
                let owner = if it.net.is_empty() { BLOCK } else { *self.ni.get(&it.net).unwrap_or(&BLOCK) };
                let mut out = vec![];
                if it.kind == Kind::Hole {
                    // a pad's own clearance override applies to its hole as well (KiCad: "pad clearance")
                    let hole_c = hole_c.max(it.clr.unwrap_or(0.0));
                    let reach = it.r + max_w2 + hole_c.max(rules.hole_to_hole + max_vdr) + max_vd;
                    for (j, i, d) in self.cells_near(&it.shape, reach) {
                        for k in 0..self.classes.len() {
                            for l in 0..self.l {
                                let f = self.flat(l, j, i);
                                let r = it.r + self.mask_w(k, f) / 2.0 + hole_c;
                                if d < r + self.sag(r) {
                                    out.push((k, l, f, owner));
                                }
                            }
                            let (vd, vdr) = self.via_at(k, j * self.nx + i);
                            let rv = (it.r + vd / 2.0 + hole_c).max(it.r + vdr / 2.0 + rules.hole_to_hole);
                            if d < rv + 1e-6 {
                                out.push((k, usize::MAX, j * self.nx + i, BLOCK));
                            }
                        }
                    }
                    return out;
                }
                let reach = it.r + max_r + max_vd + it.clr.unwrap_or(0.0);
                for (j, i, d) in self.cells_near(&it.shape, reach) {
                    for (k, c) in self.classes.iter().enumerate() {
                        // an item's own clearance override (pads, zones) applies as a minimum
                        let clr = rules.clr(&c.rep, &it.net).max(it.clr.unwrap_or(0.0));
                        if let Some(ol) = it.layer {
                            if let Some(&rl) = rev.get(&ol) {
                                let f = self.flat(rl, j, i);
                                let r = it.r + self.mask_w(k, f) / 2.0 + clr;
                                if d < r + self.sag(r) {
                                    out.push((k, rl, f, owner));
                                }
                            }
                            let (vd, vdr) = self.via_at(k, j * self.nx + i);
                            let rv = (it.r + vd / 2.0 + clr).max(it.r + vdr / 2.0 + hole_c);
                            if d < rv + 1e-6 {
                                out.push((k, usize::MAX, j * self.nx + i, owner));
                            }
                        }
                    }
                }
                out
            })
            .collect();
        for v in marks {
            for (k, l, f, owner) in v {
                if l == usize::MAX {
                    mark(&mut self.vmask[k], f, owner);
                } else {
                    mark(&mut self.mask[k], f, owner);
                }
            }
        }
        // outline: outside the board or within copper-to-edge
        let (nx, ny) = (self.nx, self.ny);
        let ce = rules.copper_edge;
        // distances beyond this never block (the largest width / via any class can have at a cell)
        let w_any = self.classes.iter().map(|c| c.w).fold(rw, f64::max);
        let reach = ce + (w_any / 2.0).max(max_vd / 2.0) + 1e-6 + self.p;
        let cells = outline_cells(obs, nx, ny, &|j, i| self.xy(j, i), reach);
        for k in 0..self.classes.len() {
            for (f, &(inside, de)) in cells.iter().enumerate() {
                for l in 0..self.l {
                    if !inside || de < ce + self.mask_w(k, l * ny * nx + f) / 2.0 + 1e-6 {
                        self.mask[k][l * ny * nx + f] = BLOCK;
                    }
                }
                if !inside || de < ce + self.via_at(k, f).0 / 2.0 + 1e-6 {
                    self.vmask[k][f] = BLOCK;
                }
            }
        }
        // rule areas
        for (gs, ra) in &obs.keepouts {
            for g in gs {
                for (j, i, d) in self.cells_near(g, max_vd + self.p) {
                    for k in 0..self.classes.len() {
                        if ra.no_tracks {
                            for l in 0..self.l {
                                let w2 = self.mask_w(k, (l * ny + j) * nx + i) / 2.0;
                                if ra.layers.iter().any(|x| *x == self.layers[l]) && d < w2 + self.sag(w2) + 1e-6 {
                                    self.mask[k][(l * ny + j) * nx + i] = BLOCK;
                                }
                            }
                        }
                        if ra.no_vias && d < self.via_at(k, j * nx + i).0 / 2.0 + 1e-6 {
                            self.vmask[k][j * nx + i] = BLOCK;
                        }
                    }
                }
            }
        }
    }

    /// Exclusion kernels (track-track, via-track, via-via) from the worst pair of selected classes.
    pub fn kernels(&self, rules: &Rules) -> (Vec<(i64, i64)>, Vec<(i64, i64)>, Vec<(i64, i64)>) {
        let cs = &self.classes;
        let mut clr: f64 = 0.0;
        for a in cs {
            for b in cs {
                clr = clr.max(rules.clr(&a.rep, &b.rep));
            }
        }
        let w = cs.iter().map(|c| c.w).fold(0.0, f64::max);
        let d = cs.iter().map(|c| c.via_d).fold(0.0, f64::max);
        let dr = cs.iter().map(|c| c.via_drill).fold(0.0, f64::max);
        let r_tt = (w + clr) / self.p;
        let r_vt = (d / 2.0 + w / 2.0 + clr).max(dr / 2.0 + w / 2.0 + rules.hole_clearance) / self.p;
        let r_vv = (d + clr).max(dr + rules.hole_to_hole).max(d / 2.0 + dr / 2.0 + rules.hole_clearance) / self.p;
        (kernel(r_tt), kernel_vt(r_vt), kernel(r_vv))
    }

    /// Exclusion kernels between narrow region copper: (track-track, via-track, via-via) for two nets that both use
    /// the region width / region via (the widest region values), with the worst class clearance. None without regions.
    /// A pair with one wide member is covered by the wide member's global kernel.
    pub fn region_kernels(&self, rules: &Rules) -> Option<(Vec<(i64, i64)>, Vec<(i64, i64)>, Vec<(i64, i64)>)> {
        if !(0..self.classes.len()).any(|k| self.has_regions(k) || !self.vreg[k].is_empty()) {
            return None;
        }
        let cs = &self.classes;
        let mut clr: f64 = 0.0;
        for a in cs {
            for b in cs {
                clr = clr.max(rules.clr(&a.rep, &b.rep));
            }
        }
        let wmax = cs.iter().map(|c| c.w).fold(0.0, f64::max);
        let dmax = cs.iter().map(|c| c.via_d).fold(0.0, f64::max);
        let drmax = cs.iter().map(|c| c.via_drill).fold(0.0, f64::max);
        let used: Vec<usize> = cs.iter().flat_map(|c| c.regs.iter().cloned()).collect();
        // a region without a width (via) keeps the class width (via) there: take the class maximum for it
        let w = used.iter().map(|&i| self.reg_w[i].unwrap_or(wmax)).fold(0.0, f64::max);
        let d = used.iter().map(|&i| self.reg_via[i].map(|v| v.0).unwrap_or(dmax)).fold(0.0, f64::max);
        let dr = used.iter().map(|&i| self.reg_via[i].map(|v| v.1).unwrap_or(drmax)).fold(0.0, f64::max);
        let r_tt = (w + clr) / self.p;
        let r_vt = (d / 2.0 + w / 2.0 + clr).max(dr / 2.0 + w / 2.0 + rules.hole_clearance) / self.p;
        let r_vv = (d + clr).max(dr + rules.hole_to_hole).max(d / 2.0 + dr / 2.0 + rules.hole_clearance) / self.p;
        Some((kernel(r_tt), kernel_vt(r_vt), kernel(r_vv)))
    }

    /// Flat cells on routing layer `l` whose centre lies inside the item's copper.
    pub fn copper_cells(&self, it: &Item, l: usize) -> Vec<usize> {
        self.cells_near(&it.shape, it.r + self.p)
            .into_iter()
            .filter(|&(_, _, d)| if it.r > 0.0 { d <= (it.r - 1e-6).max(0.0) } else { d <= 1e-9 })
            .map(|(j, i, _)| self.flat(l, j, i))
            .collect()
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::geom::segseg;

    /// `outline_cells` (row scan + R-tree) gives exactly the blocked cells of the per-cell test it replaced, on an
    /// outline with many segments, a hole and a concave notch (masks hash-equal).
    #[test]
    fn outline_cells_equal_the_per_cell_test() {
        use crate::geom::Shape;
        let mut m = crate::zoo::fixtures::two_nets();
        let circle: Vec<(f64, f64)> = (0..720).map(|k| { let a = k as f64 * std::f64::consts::TAU / 720.0; (15.0 + 14.0 * a.cos(), 15.0 + 14.0 * a.sin()) }).collect();
        let hole: Vec<(f64, f64)> = vec![(13.0, 20.0), (17.0, 20.0), (17.0, 23.0), (15.0, 21.5), (13.0, 23.0)];
        m.outline = vec![crate::model::PolyH { outer: circle, holes: vec![hole] }];
        m.outline_bbox = [1.0, 1.0, 29.0, 29.0];
        // Margin items: a thin stroke across the board, a filled square and a ring (unfilled rectangle) that
        // overlaps the outline's hole
        let sq = |x0: f64, y0: f64, x1: f64, y1: f64| vec![(x0, y0), (x1, y0), (x1, y1), (x0, y1)];
        m.edge_items = vec![
            crate::model::PolyH { outer: sq(3.0, 9.9, 27.0, 10.1), holes: vec![] },
            crate::model::PolyH { outer: sq(6.0, 14.0, 10.0, 18.0), holes: vec![] },
            crate::model::PolyH { outer: sq(12.0, 19.0, 22.0, 26.0), holes: vec![sq(12.2, 19.2, 21.8, 25.8)] },
        ];
        let rules = Rules::new(&m, &crate::config::Config::default());
        let obs = Obstacles::new(&m, &rules, &|_| false, true);
        let nets: Vec<String> = vec!["SIG1".into(), "GND".into()];
        let layers: Vec<String> = vec!["F.Cu".into(), "B.Cu".into()];
        let g = Grid::new(m.outline_bbox, &rules, &obs, &nets, &layers, None);
        let (nx, ny) = (g.nx, g.ny);
        let reach = rules.copper_edge + 0.3 + 1e-6 + g.p;
        let fast = outline_cells(&obs, nx, ny, &|j, i| g.xy(j, i), reach);
        let mut differ = 0;
        for f in 0..nx * ny {
            let (x, y) = g.xy(f / nx, f % nx);
            let pt = Shape::Point((x, y));
            let inside = obs.inside.iter().any(|s| s.contains((x, y))) && !obs.edge_solid.iter().any(|s| s.contains((x, y)));
            let de = obs.edge.iter().map(|e| e.distance(&pt)).fold(f64::INFINITY, f64::min);
            let (fi, fd) = fast[f];
            if fi != inside || (de <= reach && fd != de) || (de > reach && fd.is_finite()) {
                differ += 1;
            }
        }
        assert_eq!(differ, 0);
        // and the grid itself blocks outside cells and keeps the centre free
        let c = g.cell_of(15.0, 15.0);
        assert_eq!(g.mask[0][(c.0 as usize) * nx + c.1 as usize], FREE);
        assert_eq!(g.mask[0][0], BLOCK);
        // Margin: the stroke and the deep inside of the filled square are blocked, the ring's inside is free
        for (x, y, want) in [(15.0, 10.0, BLOCK), (8.0, 16.0, BLOCK), (19.0, 22.5, FREE), (15.0, 12.0, FREE)] {
            let c = g.cell_of(x, y);
            assert_eq!(g.mask[0][(c.0 as usize) * nx + c.1 as usize], want, "({x}, {y})");
        }
    }

    /// Via-track: a via at the origin and any 0/45/90 step whose end cells avoid the via-track kernel keep
    /// via radius + half width + clearance (regression: `kernel(r)` alone let diagonal steps through).
    #[test]
    fn via_track_kernel_covers_diagonal_steps() {
        let steps = [(0i64, 1i64), (1, 0), (1, 1), (1, -1)];
        let worst = |k: &[(i64, i64)], r: f64| -> f64 {
            let inside: std::collections::HashSet<(i64, i64)> = k.iter().cloned().collect();
            let mut m = f64::INFINITY;
            let n = r.ceil() as i64 + 3;
            for dy in -n..=n {
                for dx in -n..=n {
                    for s in steps {
                        let (a, b) = ((dy, dx), (dy + s.0, dx + s.1));
                        if inside.contains(&a) || inside.contains(&b) {
                            continue;
                        }
                        m = m.min(crate::geom::pseg((0.0, 0.0), (a.1 as f64, a.0 as f64), (b.1 as f64, b.0 as f64)));
                    }
                }
            }
            m
        };
        let mut legacy_bad = 0;
        for (d, w, c) in [(0.6, 0.2, 0.2), (0.45, 0.127, 0.127), (0.4, 0.1, 0.09), (0.8, 0.254, 0.15), (0.5, 0.15, 0.1)] {
            let p: f64 = (w + c) / 2.0;
            let r = (d / 2.0 + w / 2.0 + c) / p;
            let k = kernel_vt(r);
            assert!(worst(&k, r) >= r - 1e-9, "d {d} w {w} c {c}: a step passes {} < {r} cells", worst(&k, r));
            if worst(&kernel(r), r) < r - 1e-9 {
                legacy_bad += 1;
            }
            // symmetric, and no larger than the sqrt(r^2 + 1/2) disc
            let ks: std::collections::HashSet<(i64, i64)> = k.iter().cloned().collect();
            assert!(k.iter().all(|&(a, b)| ks.contains(&(-a, -b)) && ks.contains(&(b, a))));
            assert!(k.len() <= kernel((r * r + 0.5).sqrt()).len());
        }
        assert!(legacy_bad > 0, "the old end-cell kernel lets some diagonal step through (the bug this guards)");
    }

    /// Kernel-legal steps keep track + clearance apart exactly (brute force over 0/45/90 step pairs).
    #[test]
    fn kernel_legal_steps_keep_clearance() {
        for (w, c) in [(0.2, 0.2), (0.254, 0.085), (0.1, 0.09)] {
            let p: f64 = (w + c) / 2.0;
            let inside: std::collections::HashSet<(i64, i64)> = kernel((w + c) / p).into_iter().collect();
            let steps = [(0i64, 1i64), (1, 0), (1, 1), (1, -1)];
            for dy in -6i64..=6 {
                for dx in -6i64..=6 {
                    for sa in steps {
                        for sb in steps {
                            let (a0, a1) = ((0i64, 0i64), sa);
                            let (b0, b1) = ((dy, dx), (dy + sb.0, dx + sb.1));
                            let legal = [a0, a1].iter().all(|pa| [b0, b1].iter().all(|pb| !inside.contains(&(pb.0 - pa.0, pb.1 - pa.1))));
                            if !legal {
                                continue;
                            }
                            let f = |q: (i64, i64)| (q.1 as f64 * p, q.0 as f64 * p);
                            let d = segseg(f(a0), f(a1), f(b0), f(b1));
                            assert!(d >= w + c - 1e-9, "w {} c {} a {:?}->{:?} b {:?}->{:?} d {}", w, c, a0, a1, b0, b1, d);
                        }
                    }
                }
            }
        }
    }
}
