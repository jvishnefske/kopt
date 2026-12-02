//! IR: the escape problem of dense area-array (BGA / LGA, any pitch, depopulated too) and perimeter-ring
//! (QFN / QFP / SO) packages, detected from the board alone, as a min-cost flow network
//! (Yan & Wong, "Correctly modeling the diagonal capacity in escape routing", without ordered escape).
//!
//! **Detection** (`detect`): per footprint, the SMD pads of its main copper layer in the footprint frame. An *array*
//! is >= 3 x 3 lattice positions of near-square pads of one size whose centres sit on a regular lattice (missing
//! positions allowed: depopulated). A *ring* is >= 2 sides of >= 3 elongated pads each, long axis pointing out of
//! the package, at a regular pitch along the side (a large centre / thermal pad is ignored).
//!
//! **Channels** (`channel_capacity`): between two pad rows the free gap is `pitch - pad`; `k` tracks of width `w`
//! fit when `k w + (k + 1) c <= gap` with `c` the largest clearance among the package's nets. `k` is the largest
//! count possible with the board's own minimum track width (`min_track`; the neck-down width may be below the net
//! class width), `w` the widest width that still gives `k` (never above the widest net-class width of the escaping
//! nets). The `k` lanes are spread evenly over the gap.
//!
//! **Network** (one per package, all routing layers): lane intersections inside every cell between four pad
//! positions (and in the ring of cells around the array) are nodes of capacity 1 (node splitting), so the diagonal
//! capacity of a cell is modelled exactly by its `kx x ky` lane crossings; arcs run along lanes to the next crossing
//! (through a channel between two pads). Source -> each pad that needs escape (signal pad of an incomplete net
//! without copper; a zone-net pad not yet joined is a *via-to-plane* demand) -> on its own layer a diagonal stub to
//! the nearest crossing of each of its four cells, or through a via (in the pad; between four balls, dog-bone, when
//! the pad cannot take one) to the crossings on any other layer -> lanes -> boundary *slots*: the outermost lane
//! crossings of the ring cells, each with one exit that leaves the package straight out, spreads to an even pitch
//! (45-degree jog) and ends on the router's grid -> sink. Costs: length in um; a via costs more than any length.
//! Every lane arc, stub and exit is pre-checked against the board's copper (exact obstacle model) and left out when
//! illegal, so a unit of flow is realisable as copper on its own; units of different nets are disjoint by
//! construction on a lane. Rings: pad -> straight outward stub on its layer (or a via in the pad and the same stub on
//! another layer) -> sink.
//!
//! Units: mm. Costs are integers (um).

use rayon::prelude::*;
use std::collections::{BTreeMap, BTreeSet};

use crate::geom::{dist, point_in_poly, Shape, P};
use crate::model::{Footprint, Model, Pad};
use crate::obstacles::{Item, Kind, Obstacles};
use crate::rules::Rules;
use crate::zoo::ir::flow::{split_nodes, Network};
use crate::zoo::ir::obstacles::ObsParams;
use crate::zoo::{derive, score, Board, Ctx, Ir};

/// cost of a via in flow units (um of length): above any escape length, below nothing
pub const VIA_COST: i64 = 1_000_000;
/// margin kept on every exact fit (nm rounding of the written coordinates)
const FIT_MARGIN: f64 = 4e-6;

// ------------------------------------------------------------------------------------------------- frames

/// Local frame of a package: `local = R(-a) (p - o)`, `board = o + R(a) local`.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Frame {
    pub o: P,
    pub c: f64,
    pub s: f64,
}

impl Frame {
    pub fn new(o: P, deg: f64) -> Frame {
        let (s, c) = deg.to_radians().sin_cos();
        // exact quarter turns
        let r = |v: f64| if v.abs() < 1e-12 { 0.0 } else if (v.abs() - 1.0).abs() < 1e-12 { v.signum() } else { v };
        Frame { o, c: r(c), s: r(s) }
    }
    pub fn to_local(&self, p: P) -> P {
        let (x, y) = (p.0 - self.o.0, p.1 - self.o.1);
        (x * self.c + y * self.s, -x * self.s + y * self.c)
    }
    pub fn to_board(&self, q: P) -> P {
        (self.o.0 + q.0 * self.c - q.1 * self.s, self.o.1 + q.0 * self.s + q.1 * self.c)
    }
    /// local axes parallel to the board axes (exits can end on the router grid)
    pub fn axis_aligned(&self) -> bool {
        self.c.abs() < 1e-9 || self.s.abs() < 1e-9
    }
}

// ------------------------------------------------------------------------------------------------- packages

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum PkgKind {
    Array,
    Ring,
}

/// One pad of a detected package.
#[derive(Clone, Debug)]
pub struct PkgPad {
    /// index of the pad in its footprint
    pub pad: usize,
    pub net: String,
    /// centre, board frame
    pub at: P,
    /// centre, package frame
    pub loc: P,
    /// half extents in the package frame
    pub half: (f64, f64),
    /// lattice position (array)
    pub ij: (usize, usize),
    /// ring side: 0 = -y, 1 = +x, 2 = +y, 3 = -x (outward normal)
    pub side: u8,
}

#[derive(Clone, Debug)]
pub struct Package {
    pub reference: String,
    pub fp: usize,
    pub kind: PkgKind,
    pub frame: Frame,
    /// the pads' copper layer
    pub layer: String,
    /// lattice pitch (array) / smallest pad pitch along a side (ring), package frame
    pub pitch: (f64, f64),
    /// pad size (full extents, package frame)
    pub pad: (f64, f64),
    /// package-frame position of lattice (0, 0) (array)
    pub origin: P,
    /// lattice size (array)
    pub dims: (usize, usize),
    pub pads: Vec<PkgPad>,
}

impl Package {
    pub fn population(&self) -> usize {
        self.pads.len()
    }
}

fn pad_half(p: &Pad, f: &Frame, rot_deg: f64) -> (f64, f64) {
    let c = f.to_local((p.x, p.y));
    if let Some(poly) = &p.poly {
        if poly.len() >= 3 {
            let mut h = (0.0f64, 0.0f64);
            for q in poly {
                let l = f.to_local(*q);
                h.0 = h.0.max((l.0 - c.0).abs());
                h.1 = h.1.max((l.1 - c.1).abs());
            }
            return h;
        }
    }
    let rel = (p.rot - rot_deg).to_radians();
    if rel.sin().abs() > 0.7 {
        (p.h / 2.0, p.w / 2.0)
    } else {
        (p.w / 2.0, p.h / 2.0)
    }
}

/// Cluster sorted values within `tol`; returns the cluster means.
fn clusters(mut v: Vec<f64>, tol: f64) -> Vec<f64> {
    v.sort_by(|a, b| a.partial_cmp(b).unwrap());
    let mut out: Vec<(f64, usize)> = vec![];
    for x in v {
        match out.last_mut() {
            Some((m, n)) if (x - *m / *n as f64).abs() <= tol => {
                *m += x;
                *n += 1;
            }
            _ => out.push((x, 1)),
        }
    }
    out.into_iter().map(|(m, n)| m / n as f64).collect()
}

/// Regular spacing of sorted cluster positions: (pitch, count of lattice steps) when every gap is a multiple of the
/// smallest one.
fn regular(cs: &[f64]) -> Option<(f64, usize)> {
    if cs.len() < 2 {
        return None;
    }
    let p = cs.windows(2).map(|w| w[1] - w[0]).fold(f64::INFINITY, f64::min);
    if p <= 1e-6 {
        return None;
    }
    for w in cs.windows(2) {
        let k = (w[1] - w[0]) / p;
        if (k - k.round()).abs() > 0.05 {
            return None;
        }
    }
    Some((p, ((cs[cs.len() - 1] - cs[0]) / p).round() as usize))
}

struct Cand<'a> {
    i: usize,
    p: &'a Pad,
    loc: P,
    half: (f64, f64),
}

fn try_array(fp: &Footprint, fi: usize, layer: &str, pads: &[(usize, &Pad)], deg: f64) -> Option<Package> {
    let f = Frame::new((fp.x, fp.y), deg);
    let cs: Vec<Cand> = pads.iter().map(|&(i, p)| Cand { i, p, loc: f.to_local((p.x, p.y)), half: pad_half(p, &f, deg) }).collect();
    // the modal pad size (10 um bins) of near-square pads
    let mut bins: BTreeMap<(i64, i64), usize> = BTreeMap::new();
    for c in &cs {
        let (a, b) = (c.half.0.max(1e-9), c.half.1.max(1e-9));
        if a / b > 1.34 || b / a > 1.34 {
            continue;
        }
        *bins.entry(((c.half.0 * 200.0).round() as i64, (c.half.1 * 200.0).round() as i64)).or_default() += 1;
    }
    let (&key, &n) = bins.iter().max_by_key(|(k, n)| (**n, std::cmp::Reverse(**k)))?;
    if n < 9 {
        return None;
    }
    let sel: Vec<&Cand> = cs.iter().filter(|c| ((c.half.0 * 200.0).round() as i64, (c.half.1 * 200.0).round() as i64) == key).collect();
    let size = (key.0 as f64 / 100.0, key.1 as f64 / 100.0);
    let tol = 0.1 * size.0.min(size.1).max(0.05);
    let xs = clusters(sel.iter().map(|c| c.loc.0).collect(), tol);
    let ys = clusters(sel.iter().map(|c| c.loc.1).collect(), tol);
    let (px, sx) = regular(&xs)?;
    let (py, sy) = regular(&ys)?;
    let (nx, ny) = (sx + 1, sy + 1);
    if nx < 3 || ny < 3 || px <= size.0 + 1e-6 || py <= size.1 + 1e-6 {
        return None;
    }
    let origin = (xs[0], ys[0]);
    let mut seen = BTreeSet::new();
    let mut out = vec![];
    let mut half = (0.0f64, 0.0f64);
    for c in &sel {
        let (fi_, fj) = ((c.loc.0 - origin.0) / px, (c.loc.1 - origin.1) / py);
        let (i, j) = (fi_.round(), fj.round());
        if (fi_ - i).abs() * px > tol || (fj - j).abs() * py > tol || !seen.insert((i as usize, j as usize)) {
            return None;
        }
        half.0 = half.0.max(c.half.0);
        half.1 = half.1.max(c.half.1);
        out.push(PkgPad { pad: c.i, net: c.p.net.clone(), at: (c.p.x, c.p.y), loc: c.loc, half: c.half, ij: (i as usize, j as usize), side: 0 });
    }
    // more than one row deep somewhere (a two-row connector is not an escape problem)
    if out.len() < 9 {
        return None;
    }
    Some(Package { reference: fp.reference.clone(), fp: fi, kind: PkgKind::Array, frame: f, layer: layer.into(), pitch: (px, py), pad: (2.0 * half.0, 2.0 * half.1), origin, dims: (nx, ny), pads: out })
}

fn try_ring(fp: &Footprint, fi: usize, layer: &str, pads: &[(usize, &Pad)], deg: f64) -> Option<Package> {
    let f = Frame::new((fp.x, fp.y), deg);
    let mut cs: Vec<Cand> = pads.iter().map(|&(i, p)| Cand { i, p, loc: f.to_local((p.x, p.y)), half: pad_half(p, &f, deg) }).collect();
    if cs.len() < 8 {
        return None;
    }
    // drop a centre / thermal pad (area above 3 x the median)
    let mut areas: Vec<f64> = cs.iter().map(|c| c.half.0 * c.half.1).collect();
    areas.sort_by(|a, b| a.partial_cmp(b).unwrap());
    let med = areas[areas.len() / 2];
    cs.retain(|c| c.half.0 * c.half.1 <= 3.0 * med + 1e-12);
    let n = cs.len() as f64;
    let cen = (cs.iter().map(|c| c.loc.0).sum::<f64>() / n, cs.iter().map(|c| c.loc.1).sum::<f64>() / n);
    let mut sides: [Vec<&Cand>; 4] = [vec![], vec![], vec![], vec![]];
    for c in &cs {
        let (hx, hy) = c.half;
        if hx >= 1.3 * hy {
            sides[if c.loc.0 > cen.0 { 1 } else { 3 }].push(c);
        } else if hy >= 1.3 * hx {
            sides[if c.loc.1 > cen.1 { 2 } else { 0 }].push(c);
        }
    }
    let mut out = vec![];
    let mut pitch = f64::INFINITY;
    let mut size = (0.0f64, 0.0f64);
    let mut good = 0;
    for (si, s) in sides.iter().enumerate() {
        if s.len() < 3 {
            continue;
        }
        let horiz = si == 1 || si == 3; // pads along y, long axis x
        let perp: Vec<f64> = s.iter().map(|c| if horiz { c.loc.0 } else { c.loc.1 }).collect();
        let short = s.iter().map(|c| if horiz { c.half.1 } else { c.half.0 }).fold(f64::INFINITY, f64::min);
        let pm = perp.iter().sum::<f64>() / perp.len() as f64;
        if perp.iter().any(|x| (x - pm).abs() > short) {
            continue;
        }
        let along = clusters(s.iter().map(|c| if horiz { c.loc.1 } else { c.loc.0 }).collect(), 0.2 * short);
        if along.len() != s.len() {
            continue;
        }
        let Some((p, _)) = regular(&along) else { continue };
        if p <= 2.0 * short + 1e-6 {
            continue;
        }
        pitch = pitch.min(p);
        good += 1;
        for c in s {
            size.0 = size.0.max(2.0 * c.half.0);
            size.1 = size.1.max(2.0 * c.half.1);
            out.push(PkgPad { pad: c.i, net: c.p.net.clone(), at: (c.p.x, c.p.y), loc: c.loc, half: c.half, ij: (0, 0), side: si as u8 });
        }
    }
    if good < 2 || out.len() < 8 {
        return None;
    }
    out.sort_by_key(|p| p.pad);
    Some(Package { reference: fp.reference.clone(), fp: fi, kind: PkgKind::Ring, frame: f, layer: layer.into(), pitch: (pitch, pitch), pad: size, origin: cen, dims: (0, 0), pads: out })
}

/// Every array and ring package of the board, in footprint order: `detect_binned` (modal pad size in 5 um bins)
/// with a tolerant second look at area arrays (`fit_array`): polygon pads whose extents jitter around a bin edge
/// split one ball size into two bins, and the array shrank to one bin's balls (a 0.65 mm BGA of 144 balls was
/// found with 49). The refit takes every near-square pad within 15 % of the median near-square size; the larger
/// of the two fits wins (same lattice rules: >= 3 x 3 positions at a regular pitch above the pad size). This is
/// the detector `pattern_fanout::detect_pkgs` had; the Escape IR uses it since 2026-11-26.
pub fn detect(m: &Model) -> Vec<Package> {
    let mut out = detect_binned(m);
    let have: BTreeMap<usize, usize> = out.iter().enumerate().map(|(i, p)| (p.fp, i)).collect();
    let cu = m.layer_names();
    for (fi, fp) in m.footprints.iter().enumerate() {
        if let Some(&i) = have.get(&fi) {
            if out[i].kind == PkgKind::Ring {
                continue;
            }
        }
        let mut by: BTreeMap<String, Vec<usize>> = BTreeMap::new();
        for (i, p) in fp.pads.iter().enumerate() {
            let ls: Vec<&String> = p.layers.iter().filter(|l| cu.contains(l)).collect();
            if p.drill <= 0.0 && ls.len() == 1 {
                by.entry(ls[0].clone()).or_default().push(i);
            }
        }
        let Some((layer, pads)) = by.iter().max_by_key(|(l, v)| (v.len(), std::cmp::Reverse((*l).clone()))) else { continue };
        if pads.len() < 9 {
            continue;
        }
        let mut angles = vec![fp.rot, -fp.rot, 0.0];
        angles.dedup();
        let fit = angles.iter().find_map(|&a| fit_array(fp, fi, layer, pads, a));
        if let Some(p) = fit {
            match have.get(&fi) {
                Some(&i) if out[i].pads.len() >= p.pads.len() => {}
                Some(&i) => out[i] = p,
                None => out.push(p),
            }
        }
    }
    out.sort_by_key(|p| p.fp);
    out
}

/// The detector before 2026-11-26 (modal pad size in 5 um bins only), in footprint order.
pub fn detect_binned(m: &Model) -> Vec<Package> {
    let cu = m.layer_names();
    let mut out = vec![];
    for (fi, fp) in m.footprints.iter().enumerate() {
        // SMD pads with exactly one copper layer, grouped by it
        let mut by: BTreeMap<String, Vec<(usize, &Pad)>> = BTreeMap::new();
        for (i, p) in fp.pads.iter().enumerate() {
            let ls: Vec<&String> = p.layers.iter().filter(|l| cu.contains(l)).collect();
            if p.drill <= 0.0 && ls.len() == 1 {
                by.entry(ls[0].clone()).or_default().push((i, p));
            }
        }
        let Some((layer, pads)) = by.iter().max_by_key(|(l, v)| (v.len(), std::cmp::Reverse((*l).clone()))) else { continue };
        if pads.len() < 8 {
            continue;
        }
        let mut angles = vec![fp.rot, -fp.rot, 0.0];
        angles.dedup();
        let found = angles.iter().find_map(|&a| try_array(fp, fi, layer, pads, a)).or_else(|| angles.iter().find_map(|&a| try_ring(fp, fi, layer, pads, a)));
        if let Some(p) = found {
            out.push(p);
        }
    }
    out
}

fn fit_array(fp: &crate::model::Footprint, fi: usize, layer: &str, pads: &[usize], deg: f64) -> Option<Package> {
    let f = Frame::new((fp.x, fp.y), deg);
    let half = |p: &Pad| -> (f64, f64) {
        let c = f.to_local((p.x, p.y));
        if let Some(poly) = &p.poly {
            if poly.len() >= 3 {
                let mut h = (0.0f64, 0.0f64);
                for q in poly {
                    let l = f.to_local(*q);
                    h.0 = h.0.max((l.0 - c.0).abs());
                    h.1 = h.1.max((l.1 - c.1).abs());
                }
                return h;
            }
        }
        let rel = (p.rot - deg).to_radians();
        if rel.sin().abs() > 0.7 { (p.h / 2.0, p.w / 2.0) } else { (p.w / 2.0, p.h / 2.0) }
    };
    let sq: Vec<(usize, P, (f64, f64))> = pads.iter().map(|&i| (i, f.to_local((fp.pads[i].x, fp.pads[i].y)), half(&fp.pads[i]))).filter(|(_, _, h)| h.0 > 1e-6 && h.1 > 1e-6 && h.0 / h.1 <= 1.34 && h.1 / h.0 <= 1.34).collect();
    if sq.len() < 9 {
        return None;
    }
    let mut sizes: Vec<f64> = sq.iter().map(|x| x.2 .0.max(x.2 .1)).collect();
    sizes.sort_by(|a, b| a.partial_cmp(b).unwrap());
    let med = sizes[sizes.len() / 2];
    let sel: Vec<&(usize, P, (f64, f64))> = sq.iter().filter(|x| (x.2 .0.max(x.2 .1) - med).abs() <= 0.15 * med).collect();
    if sel.len() < 9 {
        return None;
    }
    let size = 2.0 * med;
    let tol = 0.1 * size.max(0.1);
    let clus = |mut v: Vec<f64>| -> Vec<f64> {
        v.sort_by(|a, b| a.partial_cmp(b).unwrap());
        let mut o: Vec<(f64, usize)> = vec![];
        for x in v {
            match o.last_mut() {
                Some((m, n)) if (x - *m / *n as f64).abs() <= tol => {
                    *m += x;
                    *n += 1;
                }
                _ => o.push((x, 1)),
            }
        }
        o.into_iter().map(|(m, n)| m / n as f64).collect()
    };
    let regular = |cs: &[f64]| -> Option<(f64, usize)> {
        if cs.len() < 2 {
            return None;
        }
        let p = cs.windows(2).map(|w| w[1] - w[0]).fold(f64::INFINITY, f64::min);
        if p <= 1e-6 || cs.windows(2).any(|w| (((w[1] - w[0]) / p) - ((w[1] - w[0]) / p).round()).abs() > 0.05) {
            return None;
        }
        Some((p, ((cs[cs.len() - 1] - cs[0]) / p).round() as usize))
    };
    let xs = clus(sel.iter().map(|c| c.1 .0).collect());
    let ys = clus(sel.iter().map(|c| c.1 .1).collect());
    let (px, sx) = regular(&xs)?;
    let (py, sy) = regular(&ys)?;
    let (nx, ny) = (sx + 1, sy + 1);
    if nx < 3 || ny < 3 || px <= size + 1e-6 || py <= size + 1e-6 {
        return None;
    }
    let origin = (xs[0], ys[0]);
    let mut seen = BTreeSet::new();
    let mut out = vec![];
    let mut hm = (0.0f64, 0.0f64);
    for c in &sel {
        let (fx, fy) = ((c.1 .0 - origin.0) / px, (c.1 .1 - origin.1) / py);
        let (i, j) = (fx.round(), fy.round());
        if (fx - i).abs() * px > tol || (fy - j).abs() * py > tol || !seen.insert((i as usize, j as usize)) {
            return None;
        }
        hm.0 = hm.0.max(c.2 .0);
        hm.1 = hm.1.max(c.2 .1);
        let p = &fp.pads[c.0];
        out.push(PkgPad { pad: c.0, net: p.net.clone(), at: (p.x, p.y), loc: c.1, half: c.2, ij: (i as usize, j as usize), side: 0 });
    }
    out.sort_by_key(|q| q.pad);
    Some(Package { reference: fp.reference.clone(), fp: fi, kind: PkgKind::Array, frame: f, layer: layer.into(), pitch: (px, py), pad: (2.0 * hm.0, 2.0 * hm.1), origin, dims: (nx, ny), pads: out })
}

/// Tracks per channel: the largest `k` with `k w_min + (k + 1) c <= gap`, and the widest width (at most `w_pref`,
/// floored to 1 um) that still fits `k`. `(0, 0.0)` when not even one track fits.
pub fn channel_capacity(gap: f64, w_min: f64, w_pref: f64, c: f64) -> (usize, f64) {
    let g = gap - FIT_MARGIN;
    if w_min <= 0.0 || g < w_min + 2.0 * c {
        return (0, 0.0);
    }
    let k = ((g - c) / (w_min + c) + 1e-9).floor() as usize;
    if k == 0 {
        return (0, 0.0);
    }
    let w = ((g - (k as f64 + 1.0) * c) / k as f64).min(w_pref.max(w_min));
    let w = (w * 1000.0 + 1e-9).floor() / 1000.0;
    if w + 1e-12 < w_min {
        // the um floor went below the minimum: the minimum itself fits
        return (k, w_min);
    }
    (k, w)
}

/// Centre offsets of `k` lanes of width `w` spread evenly over a channel of width `gap`.
pub fn lane_offsets(k: usize, w: f64, gap: f64) -> Vec<f64> {
    if k == 0 {
        return vec![];
    }
    let s = (gap - k as f64 * w) / (k as f64 + 1.0) + w;
    (0..k).map(|b| (b as f64 - (k as f64 - 1.0) / 2.0) * s).collect()
}

// ------------------------------------------------------------------------------------------------- network

/// Geometry of one network arc: a polyline on a layer (board frame), then optionally a through via at its end
/// (or alone).
#[derive(Clone, Debug, Default, PartialEq)]
pub struct ArcGeo {
    pub layer: Option<String>,
    pub pts: Vec<P>,
    /// (position, diameter, drill)
    pub via: Option<(P, f64, f64)>,
}

/// One escape demand: a pad of a package.
#[derive(Clone, Debug)]
pub struct Demand {
    /// index into the package's pads
    pub pad: usize,
    pub net: String,
    /// a zone-net pad: a via into a fill of its net is enough
    pub plane: bool,
    /// the source arc of this demand
    pub arc: usize,
}

/// The escape problem of one package.
#[derive(Clone, Debug)]
pub struct Problem {
    pub pkg: usize,
    pub g: Network,
    pub s: usize,
    pub t: usize,
    /// geometry per forward arc (`arc / 2`)
    pub geo: Vec<Option<ArcGeo>>,
    pub demands: Vec<Demand>,
    /// lane width (neck-down) and the lane counts (kx: tracks in a channel between two pad columns, ky: rows)
    pub w: f64,
    pub lanes: (usize, usize),
    /// the largest clearance among the package's nets
    pub clr: f64,
    /// lane crossings kept / precheck work done
    pub nodes: usize,
    pub slots: usize,
}

impl Problem {
    pub fn arc_geo(&self, e: usize) -> Option<&ArcGeo> {
        self.geo.get(e / 2).and_then(|g| g.as_ref())
    }
    /// Track width of `net` in this escape: its class width, at most the lane width, at least the board minimum.
    pub fn width(&self, rules: &Rules, net: &str) -> f64 {
        let wmin = rules.setup.get("min_track").copied().unwrap_or(0.0);
        rules.width(net).min(self.w).max(wmin.min(self.w))
    }
}

#[derive(Clone, Debug)]
pub struct EscapeParams {
    pub via_cost: i64,
    /// restrict to these routing layers (None: `derive::routing_layers`)
    pub layers: Option<Vec<String>>,
}

impl Default for EscapeParams {
    fn default() -> Self {
        EscapeParams { via_cost: VIA_COST, layers: None }
    }
}

/// The escape IR of a board: detected packages and one flow problem per package that has demands.
pub struct Escape {
    pub packages: Vec<Package>,
    pub problems: Vec<Problem>,
    /// exact checks done to build it (the stage charges them)
    pub work: u64,
    /// the router grid (pitch, x0, y0) stub ends are snapped to
    pub grid: Option<(f64, f64, f64)>,
}

impl Ir for Escape {
    type Params = EscapeParams;
    fn build(b: &Board, ctx: &Ctx, p: &EscapeParams) -> Escape {
        let rules = ctx.rules(b);
        let obs = ctx.ir::<Obstacles>(b, &ObsParams::default());
        let open: BTreeSet<String> = score::fast(b, ctx).per_net.keys().cloned().collect();
        build(b.model(), &rules, &obs, &open, p)
    }
}

/// The router's grid for the board's signal nets (as `Grid::new`): (pitch, x0, y0).
pub fn router_grid(m: &Model, rules: &Rules) -> Option<(f64, f64, f64)> {
    let nets = derive::signal_nets(m);
    if nets.is_empty() {
        return None;
    }
    let (cls, _) = crate::route::grid::route_classes(rules, &nets);
    let p = crate::geom::snap(crate::route::grid::default_pitch(&cls));
    if !(p > 1e-6) {
        return None;
    }
    let bb = m.outline_bbox;
    Some((p, crate::geom::snap((bb[0] / p).floor() * p), crate::geom::snap((bb[1] / p).floor() * p)))
}

pub fn snap_to(v: f64, g0: f64, p: f64, mode: i8) -> f64 {
    let k = (v - g0) / p;
    let k = match mode {
        1 => (k - 1e-9).ceil(),
        -1 => (k + 1e-9).floor(),
        _ => k.round(),
    };
    crate::geom::snap(g0 + k * p)
}

/// Exit polyline in the package frame: from `start` straight along `dir` to along-coordinate `a_jog`, a 45-degree
/// jog to lateral `lat`, then straight to an end at least `a_min` along (and one grid step past the jog), the end
/// on the router grid when the frame allows it.
pub fn exit_pts(f: &Frame, start: P, dir: (f64, f64), a_jog: f64, lat: f64, a_min: f64, grid: Option<(f64, f64, f64)>) -> Vec<P> {
    let perp = (-dir.1, dir.0);
    let along = |p: P| p.0 * dir.0 + p.1 * dir.1;
    let latc = |p: P| p.0 * perp.0 + p.1 * perp.1;
    let at = |a: f64, l: f64| (a * dir.0 + l * perp.0, a * dir.1 + l * perp.1);
    let (a0, l0) = (along(start), latc(start));
    let a_jog = a_jog.max(a0);
    let step = grid.map(|g| g.0).unwrap_or(0.05);
    let mut lat = lat;
    let mut a_end = a_min;
    if let (Some((p, gx, gy)), true) = (grid, f.axis_aligned()) {
        // board direction of the exit and of the lateral axis
        let bd = (dir.0 * f.c - dir.1 * f.s, dir.0 * f.s + dir.1 * f.c);
        let lp = f.to_board(at(a_end.max(a_jog + (lat - l0).abs() + step), lat));
        let q = if bd.0.abs() > 0.5 {
            (snap_to(lp.0, gx, p, if bd.0 > 0.0 { 1 } else { -1 }), snap_to(lp.1, gy, p, 0))
        } else {
            (snap_to(lp.0, gx, p, 0), snap_to(lp.1, gy, p, if bd.1 > 0.0 { 1 } else { -1 }))
        };
        let ql = f.to_local(q);
        lat = latc(ql);
        a_end = along(ql);
        let a1 = a_jog + (lat - l0).abs();
        while a_end < a1 + 0.5 * step {
            a_end += p;
        }
    } else {
        a_end = a_end.max(a_jog + (lat - l0).abs() + step);
    }
    let a1 = a_jog + (lat - l0).abs();
    let mut v = vec![start];
    if a_jog > a0 + 1e-9 {
        v.push(at(a_jog, l0));
    }
    if (lat - l0).abs() > 1e-9 {
        v.push(at(a1, lat));
    }
    v.push(at(a_end, lat));
    v.into_iter().map(|q| f.to_board(q)).collect()
}

pub fn len_cost(pts: &[P]) -> i64 {
    (pts.windows(2).map(|w| dist(w[0], w[1])).sum::<f64>() * 1000.0).round() as i64 + 1
}

fn put(g: &mut Network, geo: &mut Vec<Option<ArcGeo>>, u: usize, v: usize, cost: i64, ag: Option<ArcGeo>) -> usize {
    let e = g.add_edge(u, v, 1, cost);
    geo.resize(g.arcs.len() / 2, None);
    geo[e / 2] = ag;
    e
}

/// What a candidate arc must pass before it enters the network.
pub enum Check {
    Track { pts: Vec<P>, w: f64, net: String, layer: String },
    Via { at: P, d: f64, drill: f64, net: String },
}

pub fn check_ok(obs: &Obstacles, rules: &Rules, c: &Check) -> bool {
    match c {
        Check::Track { pts, w, net, layer } => pts.windows(2).all(|s| obs.check_track(s[0], s[1], *w, net, layer, rules).0),
        Check::Via { at, d, drill, net } => {
            let all: Vec<usize> = (0..obs.layers.len()).collect();
            obs.check_via(*at, *d, *drill, net, &all, rules).0
        }
    }
}

/// Pads already touched by copper of their net (a track or via of the net reaching the pad), or (zone nets) whose
/// centre lies in a fill of their net on their layer.
pub fn pad_has_copper(m: &Model, obs: &Obstacles, items: &BTreeMap<&str, Vec<&Item>>, pad: &Pad, layer: &str) -> bool {
    let li = obs.layer_index(layer);
    let shape = match &pad.poly {
        Some(p) if p.len() >= 3 => Shape::Poly(p.clone(), vec![]),
        _ => Shape::Point((pad.x, pad.y)),
    };
    let r = if matches!(shape, Shape::Point(_)) { pad.w.max(pad.h) / 2.0 } else { 0.0 };
    if let Some(v) = items.get(pad.net.as_str()) {
        for it in v {
            if it.layer.is_some() && it.layer != li {
                continue;
            }
            if it.shape.distance(&shape) - it.r - r <= 1e-6 {
                return true;
            }
        }
    }
    m.zones.iter().filter(|z| z.net == pad.net).any(|z| z.fills.get(layer).map(|ps| ps.iter().any(|p| point_in_poly((pad.x, pad.y), &p.outer) && !p.holes.iter().any(|h| point_in_poly((pad.x, pad.y), h)))).unwrap_or(false))
}

/// A through via at `p` lands in a fill of `net` on some layer (via-to-plane).
pub fn in_own_fill(m: &Model, net: &str, p: P) -> bool {
    m.zones.iter().filter(|z| z.net == net).any(|z| z.fills.values().flatten().any(|q| point_in_poly(p, &q.outer) && !q.holes.iter().any(|h| point_in_poly(p, h))))
}

/// Build the escape IR (see the module doc). `open`: nets with missing connections.
pub fn build(m: &Model, rules: &Rules, obs: &Obstacles, open: &BTreeSet<String>, p: &EscapeParams) -> Escape {
    let packages = detect(m);
    let grid = router_grid(m, rules);
    let mut esc = Escape { packages: vec![], problems: vec![], work: 0, grid };
    if packages.is_empty() || open.is_empty() {
        esc.packages = packages;
        return esc;
    }
    let layers = p.layers.clone().unwrap_or_else(|| derive::routing_layers(m));
    let zone_nets = m.zone_nets();
    let mut items: BTreeMap<&str, Vec<&Item>> = BTreeMap::new();
    for it in &obs.items {
        if matches!(it.kind, Kind::Track | Kind::Via) && open.contains(&it.net) {
            items.entry(it.net.as_str()).or_default().push(it);
        }
    }
    for (pi, pkg) in packages.iter().enumerate() {
        if !layers.contains(&pkg.layer) {
            continue;
        }
        let fp = &m.footprints[pkg.fp];
        let dem: Vec<(usize, bool)> = pkg
            .pads
            .iter()
            .enumerate()
            .filter(|(_, pp)| !pp.net.is_empty() && open.contains(&pp.net))
            .filter(|(_, pp)| !pad_has_copper(m, obs, &items, &fp.pads[pp.pad], &pkg.layer))
            .map(|(k, pp)| (k, zone_nets.contains(&pp.net)))
            .collect();
        if dem.is_empty() {
            continue;
        }
        let prob = match pkg.kind {
            PkgKind::Array => build_array(m, rules, obs, pkg, pi, &dem, &layers, grid, p),
            PkgKind::Ring => build_ring(m, rules, obs, pkg, pi, &dem, &layers, grid, p),
        };
        if let Some((pr, work)) = prob {
            esc.work += work;
            esc.problems.push(pr);
        }
    }
    esc.packages = packages;
    esc
}

/// Rules of one package's escape (`common`): the largest clearance among its nets, the board's minimum and the
/// preferred track width, the minimum via (diameter, drill), whether through vias are allowed.
pub struct Common {
    pub clr: f64,
    pub w_min: f64,
    pub w_pref: f64,
    pub via_min: (f64, f64),
    pub vias_ok: bool,
}

pub fn common(m: &Model, rules: &Rules, pkg: &Package, dem: &[(usize, bool)]) -> Common {
    let nets: Vec<String> = pkg.pads.iter().map(|p| p.net.clone()).filter(|n| !n.is_empty()).collect::<BTreeSet<_>>().into_iter().collect();
    let clr = rules.max_clearance(nets.iter());
    let setup = |k: &str| rules.setup.get(k).copied().unwrap_or(0.0);
    let class_min = m.netclasses.values().filter_map(|c| c.track).fold(f64::INFINITY, f64::min);
    let w_min = if setup("min_track") > 0.0 { setup("min_track") } else if class_min.is_finite() { class_min } else { 0.1 };
    // neck-down: the width a region (config or derived) gives the pad's position, else the class width
    let w_pref = dem.iter().filter(|d| !d.1).map(|d| { let pp = &pkg.pads[d.0]; rules.width_at(&pp.net, pp.at.0, pp.at.1, Some(&pkg.layer)) }).fold(w_min, f64::max);
    let drill = if setup("min_drill") > 0.0 { setup("min_drill") } else { rules.via("").1 };
    let d = setup("min_via_d").max(drill + 2.0 * setup("min_annular"));
    let d = if d > 0.0 { d } else { rules.via("").0 };
    Common { clr, w_min, w_pref, via_min: (d, drill), vias_ok: rules.via_type_ok("through") }
}

/// Via candidates for `net` at a pad of half size `half`: the class via when it fits the pad, else the board minimum
/// first.
pub fn via_cands(rules: &Rules, cm: &Common, net: &str, half: (f64, f64)) -> Vec<(f64, f64)> {
    via_cands_with(cm, rules.via(net), half)
}

/// `via_cands` with the via a region gives position `at` (`Rules::via_at`) in place of the class via.
pub fn via_cands_at(rules: &Rules, cm: &Common, net: &str, half: (f64, f64), at: P) -> Vec<(f64, f64)> {
    via_cands_with(cm, rules.via_at(net, at.0, at.1), half)
}

fn via_cands_with(cm: &Common, cls: (f64, f64), half: (f64, f64)) -> Vec<(f64, f64)> {
    if !cm.vias_ok {
        return vec![];
    }
    let fits = cls.0 <= 2.0 * half.0.min(half.1) + 1e-9;
    let mut v = if fits { vec![cls, cm.via_min] } else { vec![cm.via_min, cls] };
    v.dedup();
    v.retain(|x| x.0 > 0.0 && x.1 > 0.0);
    v
}

/// Run the checks in parallel, results in input order.
pub fn run_checks(obs: &Obstacles, rules: &Rules, cs: &[Check]) -> Vec<bool> {
    cs.par_iter().map(|c| check_ok(obs, rules, c)).collect()
}

#[allow(clippy::too_many_arguments)]
fn build_array(m: &Model, rules: &Rules, obs: &Obstacles, pkg: &Package, pi: usize, dem: &[(usize, bool)], layers: &[String], grid: Option<(f64, f64, f64)>, p: &EscapeParams) -> Option<(Problem, u64)> {
    let cm = common(m, rules, pkg, dem);
    let f = pkg.frame;
    let (px, py) = pkg.pitch;
    let (nx, ny) = pkg.dims;
    let (ncx, ncy) = (nx + 1, ny + 1);
    let nl = layers.len();
    let lp = layers.iter().position(|x| *x == pkg.layer)?;
    let cell_c = |cx: usize, cy: usize| -> P { (pkg.origin.0 + (cx as f64 - 0.5) * px, pkg.origin.1 + (cy as f64 - 0.5) * py) };
    let mut work = 0u64;

    // 1. via sites per demand in the pad (the class via when it fits the pad, else the board minimum)
    let mut inpad: Vec<Option<(f64, f64)>> = vec![None; dem.len()];
    let mut cks = vec![];
    let mut cidx = vec![];
    for (k, &(di, _)) in dem.iter().enumerate() {
        let pp = &pkg.pads[di];
        for v in via_cands_at(rules, &cm, &pp.net, pp.half, pp.at) {
            cks.push(Check::Via { at: pp.at, d: v.0, drill: v.1, net: pp.net.clone() });
            cidx.push((k, v));
        }
    }
    work += cks.len() as u64;
    let res = run_checks(obs, rules, &cks);
    for (i, &(k, v)) in cidx.iter().enumerate() {
        if res[i] && inpad[k].is_none() {
            inpad[k] = Some(v);
        }
    }

    // channel capacity per layer, from what actually sits on the lattice sites of that layer: the pads (pad layer)
    // and the in-pad vias (every layer). Before 2026-11-26 the via radius was reserved on every layer whether or
    // not a via was there, so a 0.65 mm BGA had no lane at all. When in-pad vias larger than the pad would close
    // every channel, only the in-pad vias that fit inside their pad are kept (the rest use dog-bones).
    let caps = |inpad: &[Option<(f64, f64)>]| -> Vec<((usize, f64), (usize, f64), f64, f64)> {
        let rv = inpad.iter().flatten().map(|v| v.0 / 2.0).fold(0.0f64, f64::max);
        (0..nl)
            .map(|l| {
                let (rx, ry) = if l == lp {
                    ((pkg.pad.0 / 2.0).max(rv), (pkg.pad.1 / 2.0).max(rv))
                } else if rv > 0.0 {
                    (rv, rv)
                } else {
                    // no in-pad via: keep the pad's footprint free on the other layers too (conservative)
                    (pkg.pad.0 / 2.0, pkg.pad.1 / 2.0)
                };
                let (gx, gy) = (px - 2.0 * rx, py - 2.0 * ry);
                (channel_capacity(gx, cm.w_min, cm.w_pref, cm.clr), channel_capacity(gy, cm.w_min, cm.w_pref, cm.clr), gx, gy)
            })
            .collect()
    };
    let mut cap = caps(&inpad);
    if cap.iter().all(|c| c.0 .0 == 0 || c.1 .0 == 0) {
        for (k, &(di, _)) in dem.iter().enumerate() {
            let h = pkg.pads[di].half;
            if inpad[k].map(|v| v.0 > 2.0 * h.0.min(h.1) + 1e-9).unwrap_or(false) {
                inpad[k] = None;
            }
        }
        cap = caps(&inpad);
    }
    // a layer routes lanes only when both directions have one
    let on: Vec<bool> = cap.iter().map(|c| c.0 .0 > 0 && c.1 .0 > 0).collect();
    if !on.iter().any(|x| *x) {
        return None;
    }
    let w = cap.iter().zip(&on).filter(|x| *x.1).map(|(c, _)| c.0 .1.min(c.1 .1)).fold(f64::INFINITY, f64::min);
    let kxl: Vec<usize> = cap.iter().zip(&on).map(|(c, o)| if *o { c.0 .0 } else { 0 }).collect();
    let kyl: Vec<usize> = cap.iter().zip(&on).map(|(c, o)| if *o { c.1 .0 } else { 0 }).collect();
    let offx: Vec<Vec<f64>> = (0..nl).map(|l| lane_offsets(kxl[l], w, cap[l].2)).collect();
    let offy: Vec<Vec<f64>> = (0..nl).map(|l| lane_offsets(kyl[l], w, cap[l].3)).collect();
    let (kx, ky) = (kxl.iter().cloned().max().unwrap_or(0), kyl.iter().cloned().max().unwrap_or(0));
    let per_cell = kx * ky;
    let nnodes = nl * ncx * ncy * per_cell;
    let node = |l: usize, cx: usize, cy: usize, a: usize, b: usize| ((l * ncy + cy) * ncx + cx) * per_cell + a * kx + b;
    let pos = |l: usize, cx: usize, cy: usize, a: usize, b: usize| -> P { (pkg.origin.0 + (cx as f64 - 0.5) * px + offx[l][b], pkg.origin.1 + (cy as f64 - 0.5) * py + offy[l][a]) };
    // obstacle radius at the lattice sites (exit start beyond the outermost ones)
    let r_site = cap.iter().map(|c| ((px - c.2) / 2.0).max((py - c.3) / 2.0)).fold(0.0f64, f64::max);

    // dog-bones for the demands without an in-pad via: a via between four positions (reserving that cell)
    let mut reserved: BTreeSet<(usize, usize)> = BTreeSet::new();
    let mut dogbone: Vec<Option<((usize, usize), (f64, f64))>> = vec![None; dem.len()];
    for (k, &(di, _)) in dem.iter().enumerate() {
        if inpad[k].is_some() || !cm.vias_ok {
            continue;
        }
        let pp = &pkg.pads[di];
        let (i, j) = pp.ij;
        'cells: for (cx, cy) in [(i, j), (i + 1, j), (i, j + 1), (i + 1, j + 1)] {
            if reserved.contains(&(cx, cy)) {
                continue;
            }
            let c = f.to_board(cell_c(cx, cy));
            let wn = rules.width(&pp.net).min(w);
            for v in via_cands_at(rules, &cm, &pp.net, (0.0, 0.0), c) {
                work += 2;
                let a = Check::Via { at: c, d: v.0, drill: v.1, net: pp.net.clone() };
                let s = Check::Track { pts: vec![pp.at, c], w: wn, net: pp.net.clone(), layer: pkg.layer.clone() };
                if check_ok(obs, rules, &a) && check_ok(obs, rules, &s) {
                    reserved.insert((cx, cy));
                    dogbone[k] = Some(((cx, cy), v));
                    break 'cells;
                }
            }
        }
    }

    // 2. lane arcs (undirected), pre-checked with the lane width against everything on the board
    let mut lane: Vec<(usize, usize, usize, Vec<P>)> = vec![]; // (layer, node u, node v, board pts)
    for l in (0..nl).filter(|&l| on[l]) {
        let (kx, ky) = (kxl[l], kyl[l]);
        for cy in 0..ncy {
            for cx in 0..ncx {
                if reserved.contains(&(cx, cy)) {
                    continue;
                }
                for a in 0..ky {
                    for b in 0..kx {
                        let u = node(l, cx, cy, a, b);
                        // +x neighbour along lane a
                        let right = if b + 1 < kx { Some((cx, b + 1)) } else if cx + 1 < ncx && !reserved.contains(&(cx + 1, cy)) { Some((cx + 1, 0)) } else { None };
                        if let Some((cx2, b2)) = right {
                            lane.push((l, u, node(l, cx2, cy, a, b2), vec![f.to_board(pos(l, cx, cy, a, b)), f.to_board(pos(l, cx2, cy, a, b2))]));
                        }
                        let down = if a + 1 < ky { Some((cy, a + 1)) } else if cy + 1 < ncy && !reserved.contains(&(cx, cy + 1)) { Some((cy + 1, 0)) } else { None };
                        if let Some((cy2, a2)) = down {
                            lane.push((l, u, node(l, cx, cy2, a2, b), vec![f.to_board(pos(l, cx, cy, a, b)), f.to_board(pos(l, cx, cy2, a2, b))]));
                        }
                    }
                }
            }
        }
    }
    let cks: Vec<Check> = lane.iter().map(|(l, _, _, pts)| Check::Track { pts: pts.clone(), w, net: String::new(), layer: layers[*l].clone() }).collect();
    work += cks.len() as u64;
    let lane_ok = run_checks(obs, rules, &cks);

    // 3. exits from the outermost crossings of the ring cells
    let along_max = |dir: (f64, f64)| pkg.pads.iter().map(|q| q.loc.0 * dir.0 + q.loc.1 * dir.1).fold(f64::NEG_INFINITY, f64::max);
    let w_cls = cm.w_pref;
    let gstep = grid.map(|g| g.0).unwrap_or(0.0);
    let mut exits: Vec<(usize, usize, Vec<P>)> = vec![]; // (layer, node, pts)
    for l in (0..nl).filter(|&l| on[l]) {
        let (kx, ky) = (kxl[l], kyl[l]);
        for cy in 0..ncy {
            for cx in 0..ncx {
                if reserved.contains(&(cx, cy)) {
                    continue;
                }
                let mut ds: Vec<((f64, f64), usize, usize, f64, f64)> = vec![]; // dir, a, b, lateral spread, lateral pitch
                if cy == 0 {
                    for b in 0..kx {
                        ds.push(((0.0, -1.0), 0, b, cell_c(cx, cy).0 + (b as f64 - (kx as f64 - 1.0) / 2.0) * px / kx as f64, 0.0));
                    }
                }
                if cy + 1 == ncy {
                    for b in 0..kx {
                        ds.push(((0.0, 1.0), ky - 1, b, cell_c(cx, cy).0 + (b as f64 - (kx as f64 - 1.0) / 2.0) * px / kx as f64, 0.0));
                    }
                }
                if cx == 0 {
                    for a in 0..ky {
                        ds.push(((-1.0, 0.0), a, 0, cell_c(cx, cy).1 + (a as f64 - (ky as f64 - 1.0) / 2.0) * py / ky as f64, 0.0));
                    }
                }
                if cx + 1 == ncx {
                    for a in 0..ky {
                        ds.push(((1.0, 0.0), a, kx - 1, cell_c(cx, cy).1 + (a as f64 - (ky as f64 - 1.0) / 2.0) * py / ky as f64, 0.0));
                    }
                }
                for (dir, a, b, spread, _) in ds {
                    let st = pos(l, cx, cy, a, b);
                    // the lateral coordinate in the exit's frame: perp = (-dir.1, dir.0)
                    let lat = spread * if dir.1 != 0.0 { -dir.1 } else { dir.0 };
                    let a_min = along_max(dir) + r_site + cm.clr + w_cls / 2.0 + gstep;
                    let pts = exit_pts(&f, st, dir, 0.0, lat, a_min, grid);
                    exits.push((l, node(l, cx, cy, a, b), pts));
                }
            }
        }
    }
    let cks: Vec<Check> = exits.iter().map(|(l, _, pts)| Check::Track { pts: pts.clone(), w, net: String::new(), layer: layers[*l].clone() }).collect();
    work += cks.len() as u64;
    let exit_ok = run_checks(obs, rules, &cks);

    // 4. pad stubs: to the nearest crossing of each of the four cells, on the pad layer and (through the via) on
    //    every other layer
    let corners = |l: usize, i: usize, j: usize| -> Vec<(usize, usize, usize, usize)> {
        let (kx, ky) = (kxl[l], kyl[l]);
        vec![(i, j, ky - 1, kx - 1), (i + 1, j, ky - 1, 0), (i, j + 1, 0, kx - 1), (i + 1, j + 1, 0, 0)]
    };
    // (demand, layer, node, pts, from via?)
    let mut stubs: Vec<(usize, usize, usize, Vec<P>, bool)> = vec![];
    for (k, &(di, plane)) in dem.iter().enumerate() {
        if plane {
            continue;
        }
        let pp = &pkg.pads[di];
        let (i, j) = pp.ij;
        if on[lp] {
            for (cx, cy, a, b) in corners(lp, i, j) {
                if reserved.contains(&(cx, cy)) {
                    continue;
                }
                stubs.push((k, lp, node(lp, cx, cy, a, b), vec![pp.at, f.to_board(pos(lp, cx, cy, a, b))], false));
            }
        }
        if inpad[k].is_some() {
            for l in (0..nl).filter(|&l| l != lp && on[l]) {
                for (cx, cy, a, b) in corners(l, i, j) {
                    if reserved.contains(&(cx, cy)) {
                        continue;
                    }
                    stubs.push((k, l, node(l, cx, cy, a, b), vec![pp.at, f.to_board(pos(l, cx, cy, a, b))], true));
                }
            }
        }
        if let Some(((cx, cy), _)) = dogbone[k] {
            // from the dog-bone via to the nearest crossing of the four cells beside its cell
            let c = f.to_board(cell_c(cx, cy));
            for l in (0..nl).filter(|&l| l != lp && on[l]) {
                let (kx, ky) = (kxl[l], kyl[l]);
                let mut nb: Vec<(usize, usize, usize, usize)> = vec![];
                if cx + 1 < ncx {
                    nb.push((cx + 1, cy, ky / 2, 0));
                }
                if cx > 0 {
                    nb.push((cx - 1, cy, ky / 2, kx - 1));
                }
                if cy + 1 < ncy {
                    nb.push((cx, cy + 1, 0, kx / 2));
                }
                if cy > 0 {
                    nb.push((cx, cy - 1, ky - 1, kx / 2));
                }
                for (cx2, cy2, a, b) in nb {
                    if reserved.contains(&(cx2, cy2)) {
                        continue;
                    }
                    stubs.push((k, l, node(l, cx2, cy2, a, b), vec![c, f.to_board(pos(l, cx2, cy2, a, b))], true));
                }
            }
        }
    }
    let cks: Vec<Check> = stubs.iter().map(|(k, l, _, pts, _)| {
        let net = pkg.pads[dem[*k].0].net.clone();
        Check::Track { pts: pts.clone(), w: rules.width(&net).min(w), net, layer: layers[*l].clone() }
    }).collect();
    work += cks.len() as u64;
    let stub_ok = run_checks(obs, rules, &cks);

    // 5. the network
    let mut g = Network::new(0);
    let sp = split_nodes(&mut g, &vec![1; nnodes], &vec![0; nnodes]);
    let s = g.add_node();
    let t = g.add_node();
    let mut geo: Vec<Option<ArcGeo>> = vec![None; g.arcs.len() / 2];
    let mut used = vec![false; nnodes];
    for (i, (l, u, v, pts)) in lane.iter().enumerate() {
        if !lane_ok[i] {
            continue;
        }
        let c = len_cost(pts);
        let ag = |pts: Vec<P>| Some(ArcGeo { layer: Some(layers[*l].clone()), pts, via: None });
        put(&mut g, &mut geo, sp.out[*u], sp.inn[*v], c, ag(pts.clone()));
        put(&mut g, &mut geo, sp.out[*v], sp.inn[*u], c, ag(pts.iter().rev().cloned().collect()));
        used[*u] = true;
        used[*v] = true;
    }
    let mut slots = 0;
    for (i, (l, u, pts)) in exits.iter().enumerate() {
        if exit_ok[i] {
            put(&mut g, &mut geo, sp.out[*u], t, len_cost(pts), Some(ArcGeo { layer: Some(layers[*l].clone()), pts: pts.clone(), via: None }));
            used[*u] = true;
            slots += 1;
        }
    }
    let mut demands = vec![];
    let mut pad_node = vec![usize::MAX; dem.len()];
    let mut via_node = vec![usize::MAX; dem.len()];
    for (k, &(di, plane)) in dem.iter().enumerate() {
        let pp = &pkg.pads[di];
        let pn = g.add_node();
        pad_node[k] = pn;
        let e = put(&mut g, &mut geo, s, pn, 0, None);
        demands.push(Demand { pad: di, net: pp.net.clone(), plane, arc: e });
        if let Some(v) = inpad[k] {
            let vn = g.add_node();
            via_node[k] = vn;
            put(&mut g, &mut geo, pn, vn, p.via_cost, Some(ArcGeo { layer: None, pts: vec![], via: Some((pp.at, v.0, v.1)) }));
            if plane && in_own_fill(m, &pp.net, pp.at) {
                put(&mut g, &mut geo, vn, t, 0, None);
            }
        } else if let Some(((cx, cy), v)) = dogbone[k] {
            let vn = g.add_node();
            via_node[k] = vn;
            let c = f.to_board(cell_c(cx, cy));
            put(&mut g, &mut geo, pn, vn, p.via_cost + len_cost(&[pp.at, c]), Some(ArcGeo { layer: Some(pkg.layer.clone()), pts: vec![pp.at, c], via: Some((c, v.0, v.1)) }));
            if plane && in_own_fill(m, &pp.net, c) {
                put(&mut g, &mut geo, vn, t, 0, None);
            }
        }
    }
    for (i, (k, l, n, pts, from_via)) in stubs.iter().enumerate() {
        if !stub_ok[i] || !used[*n] {
            continue;
        }
        let from = if *from_via { via_node[*k] } else { pad_node[*k] };
        if from == usize::MAX {
            continue;
        }
        put(&mut g, &mut geo, from, sp.inn[*n], len_cost(pts), Some(ArcGeo { layer: Some(layers[*l].clone()), pts: pts.clone(), via: None }));
    }
    let nodes = used.iter().filter(|x| **x).count();
    Some((Problem { pkg: pi, g, s, t, geo, demands, w, lanes: (kx, ky), clr: cm.clr, nodes, slots }, work))
}

#[allow(clippy::too_many_arguments)]
fn build_ring(m: &Model, rules: &Rules, obs: &Obstacles, pkg: &Package, pi: usize, dem: &[(usize, bool)], layers: &[String], grid: Option<(f64, f64, f64)>, p: &EscapeParams) -> Option<(Problem, u64)> {
    let cm = common(m, rules, pkg, dem);
    let f = pkg.frame;
    let lp = layers.iter().position(|x| *x == pkg.layer)?;
    let dirs = [(0.0, -1.0), (1.0, 0.0), (0.0, 1.0), (-1.0, 0.0)];
    let gstep = grid.map(|g| g.0).unwrap_or(0.0);
    let mut work = 0u64;
    // per side: the outer end of the pad row (package frame, along the side normal)
    let mut outer = [f64::NEG_INFINITY; 4];
    for q in &pkg.pads {
        let d = dirs[q.side as usize];
        let half_along = if d.0 != 0.0 { q.half.0 } else { q.half.1 };
        outer[q.side as usize] = outer[q.side as usize].max(q.loc.0 * d.0 + q.loc.1 * d.1 + half_along);
    }
    struct Cand {
        k: usize,
        layer: usize,
        pts: Vec<P>,
        w: f64,
        via: bool,
    }
    let mut cs: Vec<Cand> = vec![];
    let mut vias: Vec<Option<(f64, f64)>> = vec![None; dem.len()];
    let mut vck = vec![];
    let mut vidx = vec![];
    for (k, &(di, _)) in dem.iter().enumerate() {
        let pp = &pkg.pads[di];
        for v in via_cands_at(rules, &cm, &pp.net, pp.half, pp.at) {
            vck.push(Check::Via { at: pp.at, d: v.0, drill: v.1, net: pp.net.clone() });
            vidx.push((k, v));
        }
    }
    work += vck.len() as u64;
    let vres = run_checks(obs, rules, &vck);
    for (i, &(k, v)) in vidx.iter().enumerate() {
        if vres[i] && vias[k].is_none() {
            vias[k] = Some(v);
        }
    }
    for (k, &(di, plane)) in dem.iter().enumerate() {
        if plane {
            continue;
        }
        let pp = &pkg.pads[di];
        let side = pp.side as usize;
        let d = dirs[side];
        let short = if d.0 != 0.0 { pp.half.1 } else { pp.half.0 };
        let pitch = pkg.pitch.0;
        let w = rules.width(&pp.net).min(2.0 * short).min(pitch - cm.clr - FIT_MARGIN).max(cm.w_min);
        let w = (w * 1000.0 + 1e-9).floor() / 1000.0;
        if w + 1e-12 < cm.w_min {
            continue;
        }
        let perp = (-d.1, d.0);
        let lat = pp.loc.0 * perp.0 + pp.loc.1 * perp.1;
        let a_jog = outer[side] + cm.clr + w / 2.0;
        let a_min = outer[side] + cm.clr + cm.w_pref / 2.0 + gstep;
        let pts = exit_pts(&f, pp.loc, d, a_jog, lat, a_min, grid);
        cs.push(Cand { k, layer: lp, pts: pts.clone(), w, via: false });
        if vias[k].is_some() {
            for l in (0..layers.len()).filter(|&l| l != lp) {
                cs.push(Cand { k, layer: l, pts: pts.clone(), w, via: true });
            }
        }
    }
    let cks: Vec<Check> = cs.iter().map(|c| Check::Track { pts: c.pts.clone(), w: c.w, net: pkg.pads[dem[c.k].0].net.clone(), layer: layers[c.layer].clone() }).collect();
    work += cks.len() as u64;
    let ok = run_checks(obs, rules, &cks);
    let mut g = Network::new(2);
    let (s, t) = (0, 1);
    let mut geo: Vec<Option<ArcGeo>> = vec![];
    let mut demands = vec![];
    let mut pn = vec![0; dem.len()];
    let mut vn = vec![usize::MAX; dem.len()];
    let mut w_max: f64 = 0.0;
    for (k, &(di, plane)) in dem.iter().enumerate() {
        let pp = &pkg.pads[di];
        pn[k] = g.add_node();
        let e = put(&mut g, &mut geo, s, pn[k], 0, None);
        demands.push(Demand { pad: di, net: pp.net.clone(), plane, arc: e });
        if let Some(v) = vias[k] {
            vn[k] = g.add_node();
            put(&mut g, &mut geo, pn[k], vn[k], p.via_cost, Some(ArcGeo { layer: None, pts: vec![], via: Some((pp.at, v.0, v.1)) }));
            if plane && in_own_fill(m, &pp.net, pp.at) {
                put(&mut g, &mut geo, vn[k], t, 0, None);
            }
        }
    }
    let mut slots = 0;
    for (i, c) in cs.iter().enumerate() {
        if !ok[i] {
            continue;
        }
        let from = if c.via { vn[c.k] } else { pn[c.k] };
        put(&mut g, &mut geo, from, t, len_cost(&c.pts), Some(ArcGeo { layer: Some(layers[c.layer].clone()), pts: c.pts.clone(), via: None }));
        w_max = w_max.max(c.w);
        slots += 1;
    }
    Some((Problem { pkg: pi, g, s, t, geo, demands, w: if w_max > 0.0 { w_max } else { cm.w_min }, lanes: (1, 1), clr: cm.clr, nodes: 0, slots }, work))
}

#[cfg(test)]
pub mod tests {
    use super::*;
    use serde_json::{json, Value};

    fn round_pad(num: &str, net: &str, x: f64, y: f64, d: f64) -> Value {
        let poly: Vec<[f64; 2]> = (0..16).map(|k| { let a = k as f64 * std::f64::consts::TAU / 16.0; [x + d / 2.0 * a.cos() / (std::f64::consts::PI / 16.0).cos(), y + d / 2.0 * a.sin() / (std::f64::consts::PI / 16.0).cos()] }).collect();
        json!({"num": num, "net": net, "x": x, "y": y, "w": d, "h": d, "layers": ["F.Cu"], "type": "smd", "poly": poly})
    }

    fn rect_pad(num: &str, net: &str, x: f64, y: f64, w: f64, h: f64) -> Value {
        json!({"num": num, "net": net, "x": x, "y": y, "w": w, "h": h, "layers": ["F.Cu"], "type": "smd",
               "poly": [[x - w / 2.0, y - h / 2.0], [x + w / 2.0, y - h / 2.0], [x + w / 2.0, y + h / 2.0], [x - w / 2.0, y + h / 2.0]]})
    }

    /// A board with an `n x n` BGA (pitch 1.0, ball 0.4, centre (15, 15)) on F.Cu; `keep(i, j)` says which balls are
    /// populated; every ball has its own net, joined to a pad of a header far away (so every net is open). Rules:
    /// clearance 0.2, track 0.2, min track 0.1, via 0.6/0.3, min via 0.4/0.2. `vias`: through vias allowed.
    pub fn bga_board(n: usize, keep: &dyn Fn(usize, usize) -> bool, vias: bool) -> Model {
        let mut balls = vec![];
        let mut hdr = vec![];
        let mut nets = serde_json::Map::new();
        let c0 = 15.0 - (n as f64 - 1.0) / 2.0;
        let mut k = 0;
        for j in 0..n {
            for i in 0..n {
                if !keep(i, j) {
                    continue;
                }
                let net = format!("N{i}_{j}");
                nets.insert(net.clone(), json!({"class": "Default"}));
                balls.push(round_pad(&format!("{i}_{j}"), &net, c0 + i as f64, c0 + j as f64, 0.4));
                hdr.push(rect_pad(&format!("{k}"), &net, 2.0 + 0.6 * (k % 40) as f64, 28.0 + 0.0 * (k / 40) as f64, 0.4, 0.4));
                k += 1;
            }
        }
        let fps = vec![
            json!({"ref": "U1", "x": 15.0, "y": 15.0, "side": "F", "bbox": [c0 - 0.5, c0 - 0.5, c0 + n as f64 - 0.5, c0 + n as f64 - 0.5], "pads": balls}),
            json!({"ref": "J1", "x": 15.0, "y": 28.0, "side": "F", "bbox": [1.0, 27.0, 29.0, 29.0], "pads": hdr}),
        ];
        let dru = if vias { json!([]) } else { serde_json::to_value(crate::rules::parse_dru("(version 1)(rule novia (constraint disallow via))")).unwrap() };
        serde_json::from_value(json!({
            "layers": [{"id": 0, "name": "F.Cu"}, {"id": 2, "name": "B.Cu"}],
            "rules": {"copper_edge": 0.3, "hole_clearance": 0.25, "hole_to_hole": 0.25, "min_clearance": 0.0, "min_track": 0.1, "min_via_d": 0.4, "min_drill": 0.2},
            "netclasses": {"Default": {"clearance": 0.2, "track": 0.2, "via_d": 0.6, "via_drill": 0.3}},
            "nets": nets, "dru": dru,
            "outline": [{"outer": [[0, 0], [30, 0], [30, 30], [0, 30]], "holes": []}],
            "outline_bbox": [0, 0, 30, 30],
            "footprints": fps, "tracks": [], "vias": [], "zones": []
        }))
        .unwrap()
    }

    /// A QFN-like ring: `per` pads per side, pitch 0.5, pads 0.25 x 0.8, a 3 x 3 thermal pad; rotated by `rot`.
    pub fn qfn_board(per: usize, rot: f64) -> Model {
        let mut pads = vec![];
        let mut nets = serde_json::Map::new();
        let f = Frame::new((15.0, 15.0), rot);
        let span = (per as f64 - 1.0) * 0.5;
        let mut k = 0;
        for side in 0..4 {
            for i in 0..per {
                let t = -span / 2.0 + i as f64 * 0.5;
                let (lx, ly, w, h) = match side {
                    0 => (t, -2.5, 0.25, 0.8),
                    1 => (2.5, t, 0.8, 0.25),
                    2 => (t, 2.5, 0.25, 0.8),
                    _ => (-2.5, t, 0.8, 0.25),
                };
                let b = f.to_board((lx, ly));
                let net = format!("Q{k}");
                nets.insert(net.clone(), json!({"class": "Default"}));
                let mut pd = rect_pad(&format!("{k}"), &net, b.0, b.1, w, h);
                let poly: Vec<[f64; 2]> = [(-w / 2.0, -h / 2.0), (w / 2.0, -h / 2.0), (w / 2.0, h / 2.0), (-w / 2.0, h / 2.0)].iter().map(|&(x, y)| { let q = f.to_board((lx + x, ly + y)); [q.0, q.1] }).collect();
                pd["poly"] = json!(poly);
                pads.push(pd);
                k += 1;
            }
        }
        pads.push(rect_pad("EP", "", 15.0, 15.0, 3.0, 3.0));
        // partners far away: every ring net is open
        let hdr: Vec<Value> = (0..k).map(|i| rect_pad(&format!("{i}"), &format!("Q{i}"), 2.0 + 0.6 * i as f64, 28.0, 0.4, 0.4)).collect();
        serde_json::from_value(json!({
            "layers": [{"id": 0, "name": "F.Cu"}, {"id": 2, "name": "B.Cu"}],
            "rules": {"copper_edge": 0.3, "hole_clearance": 0.25, "hole_to_hole": 0.25, "min_clearance": 0.0, "min_track": 0.1, "min_via_d": 0.4, "min_drill": 0.2},
            "netclasses": {"Default": {"clearance": 0.15, "track": 0.2, "via_d": 0.6, "via_drill": 0.3}},
            "nets": nets,
            "outline": [{"outer": [[0, 0], [30, 0], [30, 30], [0, 30]], "holes": []}],
            "outline_bbox": [0, 0, 30, 30],
            "footprints": [{"ref": "U2", "x": 15.0, "y": 15.0, "rot": rot, "side": "F", "bbox": [12.0, 12.0, 18.0, 18.0], "pads": pads},
                           {"ref": "J1", "x": 15.0, "y": 28.0, "side": "F", "bbox": [1.0, 27.0, 29.0, 29.0], "pads": hdr}],
            "tracks": [], "vias": [], "zones": []
        }))
        .unwrap()
    }

    /// `bga_board(n)` rescaled to `pitch` with ball diameter alternating `d0` / `d1` (polygon extents straddling a
    /// 5 um bin edge) and rules clearance / track `c`.
    fn fine_bga(n: usize, pitch: f64, d0: f64, d1: f64, c: f64) -> Model {
        let mut m = bga_board(n, &|_, _| true, true);
        let fp = m.footprints.iter_mut().find(|f| f.reference == "U1").unwrap();
        for (k, p) in fp.pads.iter_mut().enumerate() {
            let (x, y) = (15.0 + (p.x - 15.0) * pitch, 15.0 + (p.y - 15.0) * pitch);
            let d = if k % 2 == 0 { d0 } else { d1 };
            let v: Value = round_pad(&p.num, &p.net, x, y, d);
            *p = serde_json::from_value(v).unwrap();
        }
        let nc = m.netclasses.get_mut("Default").unwrap();
        nc.clearance = Some(c);
        nc.track = Some(c);
        m
    }

    /// Regression (2026-11-26): ball polygons whose extents straddle a 5 um bin edge split one ball size into two
    /// bins, and a 144-ball BGA was detected with a fraction of its balls; the tolerant refit finds all 144.
    #[test]
    fn detects_jittered_ball_sizes() {
        let m = fine_bga(12, 0.65, 0.3374, 0.3394, 0.1);
        let old = detect_binned(&m);
        assert!(old.iter().all(|p| p.population() < 144), "the binned detector alone misses balls: {:?}", old.iter().map(|p| p.population()).collect::<Vec<_>>());
        let new = detect(&m);
        assert_eq!(new.len(), 1);
        assert_eq!((new[0].dims, new[0].population()), ((12, 12), 144));
    }

    /// Regression (2026-11-26): at 0.65 mm pitch (ball 0.3, clearance / track 0.1, minimum via 0.4) the channels
    /// had capacity 0 because the via radius was reserved on every layer; with the pads' own extent on the pad
    /// layer there is one lane per channel and the outer balls escape.
    #[test]
    fn fine_pitch_array_has_lanes() {
        let (flow, esc) = flow_of(fine_bga(8, 0.65, 0.3, 0.3, 0.1));
        assert_eq!(esc.problems.len(), 1, "a problem is built");
        let pr = &esc.problems[0];
        assert!(pr.lanes.0 >= 1 && pr.lanes.1 >= 1, "lanes {:?}", pr.lanes);
        assert!(flow >= 28, "the outer ring (28 balls) escapes at least: flow {flow}");
    }

    #[test]
    fn detects_full_and_depopulated_arrays() {
        let full = detect(&bga_board(6, &|_, _| true, true));
        assert_eq!(full.len(), 1);
        let p = &full[0];
        assert_eq!((p.kind, p.reference.as_str(), p.dims, p.population()), (PkgKind::Array, "U1", (6, 6), 36));
        assert!((p.pitch.0 - 1.0).abs() < 1e-9 && (p.pitch.1 - 1.0).abs() < 1e-9);
        assert!((p.pad.0 - 0.4).abs() < 0.02, "pad {:?}", p.pad);
        // depopulated centre (a 2-deep perimeter of a 7 x 7 array) and a missing corner
        let dep = detect(&bga_board(7, &|i, j| !((2..=4).contains(&i) && (2..=4).contains(&j)) && (i, j) != (6, 6), true));
        assert_eq!(dep.len(), 1);
        assert_eq!((dep[0].kind, dep[0].dims, dep[0].population()), (PkgKind::Array, (7, 7), 49 - 9 - 1));
        // the header row (one line of pads) is neither an array nor a ring
        assert!(dep.iter().all(|p| p.reference == "U1"));
    }

    #[test]
    fn detects_qfn_rings_any_quarter_turn() {
        for rot in [0.0, 90.0, 180.0] {
            let ps = detect(&qfn_board(6, rot));
            assert_eq!(ps.len(), 1, "rot {rot}");
            let p = &ps[0];
            assert_eq!(p.kind, PkgKind::Ring);
            assert_eq!(p.pads.len(), 24, "thermal pad excluded");
            assert!((p.pitch.0 - 0.5).abs() < 1e-6);
            let mut per = [0; 4];
            for q in &p.pads {
                per[q.side as usize] += 1;
            }
            assert_eq!(per, [6, 6, 6, 6]);
        }
    }

    #[test]
    fn channel_capacity_known_values() {
        // 0.8 mm BGA, 0.35 mm balls, clearance 0.09, board minimum 0.05: two tracks of 0.089 (um floor + margin)
        assert_eq!(channel_capacity(0.45, 0.05, 0.254, 0.09), (2, 0.089));
        // the minimum 0.1: one track, as wide as the class allows when that fits
        assert_eq!(channel_capacity(0.45, 0.1, 0.254, 0.09), (1, 0.254));
        // 1.0 mm / 0.4 balls / clearance 0.2: one track, 0.6 - 0.4 = 0.2 minus the margin
        assert_eq!(channel_capacity(0.6, 0.1, 0.2, 0.2), (1, 0.199));
        // 0.5 mm / 0.3 / 0.1: one 0.1 track needs 0.3 > 0.2
        assert_eq!(channel_capacity(0.2, 0.1, 0.2, 0.1), (0, 0.0));
        // lanes are spread evenly and keep the clearance to the balls
        let off = lane_offsets(2, 0.089, 0.45);
        let edge = 0.45 / 2.0 - off[1] - 0.089 / 2.0;
        assert!(edge >= 0.09 - 1e-9 && (off[1] - off[0]) - 0.089 >= 0.09 - 1e-9, "{off:?}");
    }

    fn flow_of(m: Model) -> (i64, Escape) {
        let b = Board::new(m);
        let ctx = Ctx::plain(0);
        let e = ctx.ir::<Escape>(&b, &EscapeParams::default());
        let mut total = 0;
        for pr in &e.problems {
            let mut g = pr.g.clone();
            total += g.min_cost_flow(pr.s, pr.t, crate::zoo::ir::flow::INF, &mut |_| true).flow;
        }
        let esc = Escape { packages: e.packages.clone(), problems: e.problems.clone(), work: e.work, grid: e.grid };
        (total, esc)
    }

    #[test]
    fn flow_value_is_the_escapable_count() {
        // 5 x 5 at 1.0 / 0.4 / clearance 0.2: one lane per channel, one crossing per cell. Every path ends in a ring
        // cell; the ring has 6 * 4 - 4 = 20 cells of capacity 1, and 20 is reached (corner balls take the corner
        // cells, the 12 edge balls 12 of the 16 side cells, 4 inner balls the other 4). On one layer: 20 of 25.
        let (f, e) = flow_of(bga_board(5, &|_, _| true, false));
        assert_eq!(e.problems.len(), 1);
        assert_eq!(e.problems[0].lanes, (1, 1));
        assert_eq!(e.problems[0].demands.len(), 25);
        assert_eq!(f, 20);
        // with vias the inner balls go down to B.Cu (in-pad vias): all 25
        assert_eq!(flow_of(bga_board(5, &|_, _| true, true)).0, 25);
        // 3 x 3: everything escapes on the top layer alone
        assert_eq!(flow_of(bga_board(3, &|_, _| true, false)).0, 9);
    }
}
