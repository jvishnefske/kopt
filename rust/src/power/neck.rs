//! The copper neck of a power rail (port of `power_copper.py` `neck`): the minimum cut of the net's rasterised
//! copper between a source pad set and a load pad set, through every copper layer at once.
//!
//! * 8-neighbour grid graph per layer with Boykov-Kolmogorov edge weights (orthogonal pi/8, diagonal pi/(8 sqrt 2)), so
//!   a cut's capacity is its Euclidean length (+-5 %); weights per mm are current-equivalent (outer 1.0, inner
//!   [`Stackup::inner_weight`]), i.e. the cut minimises `sum_L W_L * weight_L`.
//! * Vias (and plated holes that are not terminals) are zero-resistance hubs joining their rings' pixels (grown by
//!   `via_exempt_mm`) on every layer; terminal pads inside their courtyard are grown by `exempt_mm` (neck-down).
//! * The cut is the source side of the residual graph of a maximum flow (unique for every maximum flow, so any
//!   max-flow algorithm reproduces the reference); its arcs are summed per layer and split into pieces (8-connected
//!   after a 2-step dilation) with width and centroid.
use super::ipc::Stackup;
use super::raster::{dilate4, label8, Mask, PadDump, Raster};
use serde::Serialize;

pub const SCALE: f64 = 1000.0;
pub const INF: i64 = 1 << 28;
pub const BK_ORTH: f64 = std::f64::consts::PI / 8.0;
pub fn bk_diag() -> f64 {
    std::f64::consts::PI / (8.0 * std::f64::consts::SQRT_2)
}
/// capacity of a straight cut per pixel of length
pub fn bk_norm() -> f64 {
    BK_ORTH + 2.0 * bk_diag()
}

/// One piece of a cut: layer, width mm, centroid.
#[derive(Clone, Debug, Serialize, PartialEq)]
pub struct Piece {
    pub layer: String,
    pub width: f64,
    pub x: f64,
    pub y: f64,
}

/// The neck between a source and a load pad set.
#[derive(Clone, Debug, Serialize, Default)]
pub struct Neck {
    /// cut width per layer, mm (layer order)
    pub widths: Vec<(String, f64)>,
    /// location of the widest piece per layer
    pub at: Vec<(String, (f64, f64))>,
    /// every piece, widest first
    pub pieces: Vec<Piece>,
    /// outer-equivalent width `sum_L W_L * weight_L`
    pub eq_outer_mm: f64,
    /// source and load share copper inside the neck-down zone: no neck
    pub same: bool,
    /// source or load pads without copper
    pub missing: bool,
    /// max-flow value (capacity units)
    pub flow: Option<i64>,
}

// ------------------------------------------------------------------------------------------------- max flow

/// A flow network of paired arcs (arc `e` and `e ^ 1` are each other's reverse), Dinic's algorithm.
pub struct FlowNet {
    n: usize,
    from: Vec<u32>,
    to: Vec<u32>,
    cap: Vec<i64>,
    // CSR adjacency (arc ids per node), built by `finish`
    start: Vec<u32>,
    adj: Vec<u32>,
}

impl FlowNet {
    pub fn new(n: usize) -> FlowNet {
        FlowNet { n, from: vec![], to: vec![], cap: vec![], start: vec![], adj: vec![] }
    }
    pub fn nodes(&self) -> usize {
        self.n
    }
    pub fn add_node(&mut self) -> usize {
        self.n += 1;
        self.n - 1
    }
    /// arc u -> v of capacity `c` and its reverse of capacity `c_rev` (an undirected edge: c == c_rev)
    pub fn add(&mut self, u: usize, v: usize, c: i64, c_rev: i64) {
        self.from.extend([u as u32, v as u32]);
        self.to.extend([v as u32, u as u32]);
        self.cap.extend([c, c_rev]);
    }
    fn finish(&mut self) {
        let mut cnt = vec![0u32; self.n + 1];
        for &u in &self.from {
            cnt[u as usize + 1] += 1;
        }
        for i in 0..self.n {
            cnt[i + 1] += cnt[i];
        }
        let mut pos = cnt.clone();
        let mut adj = vec![0u32; self.from.len()];
        for (e, &u) in self.from.iter().enumerate() {
            adj[pos[u as usize] as usize] = e as u32;
            pos[u as usize] += 1;
        }
        self.start = cnt;
        self.adj = adj;
    }

    /// Maximum flow s -> t; afterwards `cap` holds the residual capacities. Returns the flow value.
    pub fn max_flow(&mut self, s: usize, t: usize) -> i64 {
        self.finish();
        let n = self.n;
        let mut level = vec![-1i32; n];
        let mut it = vec![0u32; n];
        let mut q: Vec<u32> = Vec::with_capacity(n);
        let mut total = 0i64;
        loop {
            // BFS levels
            level.iter_mut().for_each(|l| *l = -1);
            level[s] = 0;
            q.clear();
            q.push(s as u32);
            let mut h = 0;
            while h < q.len() {
                let u = q[h] as usize;
                h += 1;
                if u == t {
                    continue;
                }
                for k in self.start[u]..self.start[u + 1] {
                    let e = self.adj[k as usize] as usize;
                    let v = self.to[e] as usize;
                    if self.cap[e] > 0 && level[v] < 0 {
                        level[v] = level[u] + 1;
                        q.push(v as u32);
                    }
                }
            }
            if level[t] < 0 {
                return total;
            }
            it.copy_from_slice(&self.start[..n]);
            // blocking flow (iterative DFS)
            let mut path: Vec<u32> = vec![]; // arcs
            let mut u = s;
            loop {
                if u == t {
                    let f = path.iter().map(|&e| self.cap[e as usize]).min().unwrap_or(0);
                    total += f;
                    let mut cut_at = path.len();
                    for (i, &e) in path.iter().enumerate() {
                        self.cap[e as usize] -= f;
                        self.cap[(e ^ 1) as usize] += f;
                        if self.cap[e as usize] == 0 && cut_at == path.len() {
                            cut_at = i;
                        }
                    }
                    path.truncate(cut_at);
                    u = if cut_at == 0 { s } else { self.to[path[cut_at - 1] as usize] as usize };
                    continue;
                }
                let mut advanced = false;
                while it[u] < self.start[u + 1] {
                    let e = self.adj[it[u] as usize] as usize;
                    let v = self.to[e] as usize;
                    if self.cap[e] > 0 && level[v] == level[u] + 1 {
                        path.push(e as u32);
                        u = v;
                        advanced = true;
                        break;
                    }
                    it[u] += 1;
                }
                if !advanced {
                    // dead end: retreat
                    level[u] = -1;
                    match path.pop() {
                        Some(e) => {
                            u = self.from[e as usize] as usize;
                            it[u] += 1;
                        }
                        None => break,
                    }
                }
            }
        }
    }

    /// nodes reachable from `s` over arcs with residual capacity
    pub fn reachable(&self, s: usize) -> Vec<bool> {
        let mut r = vec![false; self.n];
        r[s] = true;
        let mut st = vec![s];
        while let Some(u) = st.pop() {
            for k in self.start[u]..self.start[u + 1] {
                let e = self.adj[k as usize] as usize;
                let v = self.to[e] as usize;
                if self.cap[e] > 0 && !r[v] {
                    r[v] = true;
                    st.push(v);
                }
            }
        }
        r
    }
}

// ------------------------------------------------------------------------------------------------- the neck

/// Min cut between `src` and `dst` through all copper layers of the raster.
#[allow(clippy::too_many_arguments)]
pub fn neck(r: &Raster, st: &Stackup, src: &[&PadDump], dst: &[&PadDump], vias: &[super::raster::ViaDump], all_pads: &[PadDump], exempt_mm: f64, via_exempt_mm: f64) -> Neck {
    let nl = r.layers.len();
    let layers: Vec<usize> = (0..nl).filter(|&l| r.cu[l].any()).collect();
    // pixel ids per layer, row-major
    let mut idx: Vec<Option<Vec<i32>>> = vec![None; nl];
    let mut off = vec![0usize; nl];
    let mut n = 0usize;
    for &l in &layers {
        let mut a = vec![-1i32; r.w * r.h];
        off[l] = n;
        for (i, j) in r.cu[l].iter() {
            a[i * r.w + j] = n as i32;
            n += 1;
        }
        idx[l] = Some(a);
    }
    let (s, t) = (n, n + 1);
    let mut g = FlowNet::new(n + 2);
    let iw = st.inner_weight();
    let lw = |l: usize| if l == 0 || l == nl - 1 { 1.0 } else { iw };
    let cap_of = |w: f64, l: usize| -> i64 { 1i64.max((SCALE * w * lw(l)).round_ties_even() as i64) };
    for &l in &layers {
        let a = idx[l].as_ref().expect("layer index");
        for (di, dj, w) in [(0i64, 1i64, BK_ORTH), (1, 0, BK_ORTH), (1, 1, bk_diag()), (1, -1, bk_diag())] {
            let c = cap_of(w, l);
            for (i, j) in r.cu[l].iter() {
                let (y, x) = (i as i64 + di, j as i64 + dj);
                if y < 0 || x < 0 || y >= r.h as i64 || x >= r.w as i64 {
                    continue;
                }
                let v = a[y as usize * r.w + x as usize];
                if v >= 0 {
                    g.add(a[i * r.w + j] as usize, v as usize, c, c);
                }
            }
        }
    }
    let link = |g: &mut FlowNet, node: usize, l: usize, m: &Mask| -> usize {
        let Some(a) = idx[l].as_ref() else { return 0 };
        let mut k = 0;
        for (i, j) in m.iter() {
            let u = a[i * r.w + j];
            if u >= 0 {
                g.add(node, u as usize, INF, INF);
                k += 1;
            }
        }
        k
    };
    let sm = r.terminal_masks(src, exempt_mm);
    let dm = r.terminal_masks(dst, exempt_mm);
    let same = (0..nl).any(|l| matches!((&sm[l], &dm[l]), (Some(a), Some(b)) if a.intersects(b)));
    for l in 0..nl {
        if let Some(m) = &sm[l] {
            link(&mut g, s, l, m);
        }
        if let Some(m) = &dm[l] {
            link(&mut g, t, l, m);
        }
    }
    // hubs: vias, and plated holes that are not terminals
    let mut hubs: Vec<Vec<(usize, Mask)>> = vec![];
    for v in vias {
        hubs.push(v.pad.iter().filter_map(|(ln, d)| r.layer(ln).filter(|&l| idx[l].is_some()).map(|l| (l, r.disc(v.x, v.y, d / 2.0 + via_exempt_mm, l)))).collect());
    }
    let term: std::collections::HashSet<(String, String)> = src.iter().chain(dst.iter()).map(|p| (p.reference.clone(), p.num.clone())).collect();
    for p in all_pads {
        if p.drill > 0.0 && !term.contains(&(p.reference.clone(), p.num.clone())) {
            hubs.push(p.poly.iter().filter_map(|(ln, poly)| r.layer(ln).filter(|&l| idx[l].is_some()).map(|l| (l, r.polys(poly).and(&r.cu[l])))).collect());
        }
    }
    for h in hubs {
        let node = g.add_node();
        // an unlinked hub node stays isolated: harmless
        for (l, m) in &h {
            link(&mut g, node, *l, m);
        }
    }
    if same {
        return Neck { eq_outer_mm: f64::INFINITY, same: true, ..Default::default() };
    }
    if sm.iter().all(|m| m.is_none()) || dm.iter().all(|m| m.is_none()) {
        return Neck { flow: Some(0), missing: true, ..Default::default() };
    }
    let flow = g.max_flow(s, t);
    let reach = g.reachable(s);
    // per-pixel cut capacity (arcs pixel -> pixel from the source side to the sink side; original capacities)
    let mut per = vec![0f64; n];
    for e in 0..g.from.len() {
        let (u, v) = (g.from[e] as usize, g.to[e] as usize);
        if u < n && v < n && reach[u] && !reach[v] {
            // original capacity of a pixel arc: residual + flow; the arcs are symmetric (c, c): c = (cap[e] + cap[e^1]) / 2
            per[u] += ((g.cap[e] + g.cap[e ^ 1]) / 2) as f64;
        }
    }
    let mut out = Neck { flow: Some(flow), ..Default::default() };
    let mut pieces: Vec<Piece> = vec![];
    for &l in &layers {
        let nlp = r.cu[l].count();
        let lo = off[l];
        if !(lo..lo + nlp).any(|u| per[u] > 0.0) {
            continue;
        }
        let mut img = vec![0f64; r.w * r.h];
        let mut pos = Mask::new(r.w, r.h);
        for (k, (i, j)) in r.cu[l].iter().enumerate() {
            let c = per[lo + k];
            img[i * r.w + j] = c;
            if c > 0.0 {
                pos.set(i, j, true);
            }
        }
        let (lab, k) = label8(&dilate4(&pos, 2));
        let norm = SCALE * bk_norm() * lw(l);
        let mut tot = 0.0;
        let first = pieces.len();
        let mut acc: Vec<(f64, f64, f64, usize)> = vec![(0.0, 0.0, 0.0, 0); k as usize + 1];
        for (i, j) in pos.iter() {
            let q = lab[i * r.w + j] as usize;
            let a = &mut acc[q];
            a.0 += img[i * r.w + j];
            a.1 += j as f64;
            a.2 += i as f64;
            a.3 += 1;
        }
        for &(c, sj, si, cnt) in acc.iter().skip(1) {
            if cnt == 0 {
                continue;
            }
            let w = c / norm * r.p;
            let x = round2(r.x0 + sj / cnt as f64 * r.p);
            let y = round2(r.y0 + si / cnt as f64 * r.p);
            pieces.push(Piece { layer: r.layers[l].clone(), width: w, x, y });
            tot += w;
        }
        out.widths.push((r.layers[l].clone(), tot));
        let big = pieces[first..].iter().fold(None::<&Piece>, |b, p| match b {
            Some(b) if b.width >= p.width => Some(b),
            _ => Some(p),
        });
        if let Some(b) = big {
            out.at.push((r.layers[l].clone(), (b.x, b.y)));
        }
    }
    pieces.sort_by(|a, b| b.width.partial_cmp(&a.width).unwrap_or(std::cmp::Ordering::Equal));
    out.eq_outer_mm = out.widths.iter().map(|(ln, w)| w * lw(r.layer(ln).unwrap_or(0))).sum();
    out.pieces = pieces;
    out
}

/// Python `round(x, 2)`: the exact binary value rounded to 2 decimals (ties to even). `x * 100` is computed exactly
/// as `p + err` (FMA), so a product that only rounds to a .5 tie is resolved by the sign of the rounding error.
pub fn round2(x: f64) -> f64 {
    let p = x * 100.0;
    let err = x.mul_add(100.0, -p);
    let mut r = p.round_ties_even();
    if (p - p.trunc()).abs() == 0.5 && err != 0.0 {
        r = if err > 0.0 { p.ceil() } else { p.floor() };
    }
    r / 100.0
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::power::raster::{NetDump, ViaDump};

    fn rect(x0: f64, y0: f64, x1: f64, y1: f64) -> Vec<Vec<[f64; 2]>> {
        vec![vec![[x0, y0], [x1, y0], [x1, y1], [x0, y1]]]
    }

    fn pad(r: &str, num: &str, layer: &str, x0: f64, y0: f64, x1: f64, y1: f64) -> PadDump {
        PadDump { reference: r.into(), num: num.into(), value: String::new(), x: (x0 + x1) / 2.0, y: (y0 + y1) / 2.0, drill: 0.0, courtyard: false, layers: vec![layer.into()], poly: vec![(layer.into(), vec![rect(x0, y0, x1, y1)])] }
    }

    #[test]
    fn round2_is_pythons() {
        // python3 -c 'print(round(2.675, 2), round(102.475, 2), round(0.125, 2), round(1.005, 2), round(-0.375, 2))'
        assert_eq!((round2(2.675), round2(102.475), round2(0.125), round2(1.005), round2(-0.375)), (2.67, 102.47, 0.12, 1.0, -0.38));
    }

    #[test]
    fn flow_net_small_cut() {
        // s -> a (3), s -> b (2), a -> t (2), b -> t (3), a -> b (1): max flow 5
        let mut g = FlowNet::new(4);
        g.add(0, 1, 3, 0);
        g.add(0, 2, 2, 0);
        g.add(1, 3, 2, 0);
        g.add(2, 3, 3, 0);
        g.add(1, 2, 1, 0);
        assert_eq!(g.max_flow(0, 3), 5);
        let r = g.reachable(0);
        assert!(r[0] && !r[3]);
    }

    /// a dumbbell: two 4 mm wide pads joined by a 1 mm wide strip; the neck is the strip, 1 mm wide
    #[test]
    fn dumbbell_neck_width_and_location() {
        let l = "F.Cu".to_string();
        // three outlines (the fill ORs them)
        let cu = vec![rect(0.0, 0.0, 4.0, 4.0), rect(4.0, 1.5, 10.0, 2.5), rect(10.0, 0.0, 14.0, 4.0)];
        let net = NetDump { copper: vec![(l.clone(), cu)], pads: vec![], vias: vec![] };
        let layers = vec![l.clone(), "B.Cu".to_string()];
        let r = Raster::new(&net, &layers, 0.05, 1.0);
        let a = pad("J1", "1", &l, 0.5, 0.5, 3.5, 3.5);
        let b = pad("U1", "1", &l, 10.5, 0.5, 13.5, 3.5);
        let st = Stackup::jlc6();
        let nk = neck(&r, &st, &[&a], &[&b], &[], &[], 1.0, 0.5);
        assert!(!nk.same && !nk.missing);
        let w = nk.widths[0].1;
        assert!((w - 1.0).abs() < 0.08, "neck {w}");
        assert!(nk.at[0].1 .0 > 4.0 && nk.at[0].1 .0 < 10.0, "{:?}", nk.at);
        assert!((nk.eq_outer_mm - w).abs() < 1e-12);
    }

    /// two layers in parallel through vias: the neck is the sum of both layers' strips, the inner one weighted
    #[test]
    fn layers_in_parallel_via_hubs() {
        let (f, i1, b) = ("F.Cu".to_string(), "In1.Cu".to_string(), "B.Cu".to_string());
        let fcu: Vec<Vec<Vec<[f64; 2]>>> = vec![rect(0.0, 0.0, 4.0, 4.0), rect(4.0, 1.5, 10.0, 2.5), rect(10.0, 0.0, 14.0, 4.0)];
        let icu = vec![rect(1.0, 1.0, 13.0, 3.0)]; // 2 mm inner strip from via to via
        let net = NetDump {
            copper: vec![(f.clone(), fcu), (i1.clone(), icu)],
            pads: vec![],
            vias: vec![],
        };
        let layers = vec![f.clone(), i1.clone(), b.clone()];
        let r = Raster::new(&net, &layers, 0.05, 1.0);
        let vias = vec![
            ViaDump { x: 2.0, y: 2.0, drill: 0.3, layers: layers.clone(), pad: vec![(f.clone(), 0.6), (i1.clone(), 0.6)] },
            ViaDump { x: 12.0, y: 2.0, drill: 0.3, layers: layers.clone(), pad: vec![(f.clone(), 0.6), (i1.clone(), 0.6)] },
        ];
        let a = pad("J1", "1", &f, 0.5, 0.5, 3.5, 3.5);
        let bb = pad("U1", "1", &f, 10.5, 0.5, 13.5, 3.5);
        let st = Stackup::jlc6();
        let nk = neck(&r, &st, &[&a], &[&bb], &vias, &[], 1.0, 0.5);
        let wf = nk.widths.iter().find(|x| x.0 == f).map(|x| x.1).unwrap_or(0.0);
        let wi = nk.widths.iter().find(|x| x.0 == i1).map(|x| x.1).unwrap_or(0.0);
        assert!((wf - 1.0).abs() < 0.08 && (wi - 2.0).abs() < 0.1, "{:?}", nk.widths);
        assert!((nk.eq_outer_mm - (wf + wi * st.inner_weight())).abs() < 1e-9);
        // dT of the parallel set at 3 A is below the outer strip's alone
        let par = [(wf, true), (wi, false)];
        assert!(st.dt_parallel(3.0, &par) < st.dt_parallel(3.0, &[(wf, true)]));
    }

    #[test]
    fn same_copper_inside_the_neck_down_zone() {
        let l = "F.Cu".to_string();
        let net = NetDump { copper: vec![(l.clone(), vec![rect(0.0, 0.0, 3.0, 1.0)])], pads: vec![], vias: vec![] };
        let r = Raster::new(&net, std::slice::from_ref(&l), 0.05, 0.5);
        let mut a = pad("U1", "1", &l, 0.0, 0.0, 1.0, 1.0);
        let mut b = pad("U1", "2", &l, 2.0, 0.0, 3.0, 1.0);
        a.courtyard = true;
        b.courtyard = true;
        let nk = neck(&r, &Stackup::jlc6(), &[&a], &[&b], &[], &[], 1.0, 0.5);
        assert!(nk.same && nk.eq_outer_mm.is_infinite());
        // outside the courtyard: a real 1 mm neck
        a.courtyard = false;
        b.courtyard = false;
        let nk = neck(&r, &Stackup::jlc6(), &[&a], &[&b], &[], &[], 1.0, 0.5);
        assert!(!nk.same && (nk.widths[0].1 - 1.0).abs() < 0.1, "{:?}", nk.widths);
    }
}
