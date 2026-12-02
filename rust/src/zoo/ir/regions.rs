//! IR: neck-down regions derived from the board alone (no `kopt.toml`): dense pad arrays (BGA / LGA / CSP of any
//! pitch, depopulated allowed) and fine-pitch perimeter packages (QFN / QFP / SON / fine-pitch connectors).
//!
//! `ctx.rules(&b)` adds these regions to the board's rules when the configuration has no `[[rules.region]]` of its
//! own and `rules.derive_regions` is on (the default; `[rules] derive_regions = false` turns it off for an A/B).
//! Config regions, when present, always win (they replace the derived ones entirely).
//!
//! ## Manufacturing minimums (`Mins`)
//! Every quantity (track, clearance, via diameter, drill, annular ring, hole-to-hole, hole clearance) comes from the
//! first source that knows it, in this order of trust:
//! 1. the board's own DRC limits: the larger of an unconditional custom rule (`.kicad_dru` `track_width`,
//!    `clearance`, `via_diameter`, `hole_size`, `annular_width`, `hole_to_hole`, `hole_clearance` with no
//!    condition) and the board setup minimum (`min_track`, ...), when either is > 0 (both are enforced by DRC);
//! 2. the smallest net-class value;
//! 3. the smallest copper actually present on the board (track width, via diameter / drill / annular ring).
//! Hole clearances that no source knows fall back to the copper clearance (conservative and scale-free).
//!
//! ## Per package
//! * Pads: the SMD copper pads of a footprint (at least 8), pads much larger than the median (exposed pads) are
//!   left out of the lattice analysis. The lattice orientation is the mean of the nearest-neighbour directions
//!   (mod 90 degrees), so any footprint rotation works.
//! * Kind: an **array** when at least half the pads have a neighbour at one pitch along both lattice axes, else a
//!   **perimeter** package when the pads sit in rows at a regular pitch.
//! * Pitch and gaps: medians of the axis-neighbour centre distances and of the exact copper gaps between the
//!   neighbours' pad shapes (the obstacle model's pad shapes). Clearance `c`: the largest clearance of the nets on
//!   the package (net class, board minimum, custom rules as `Rules::clearance`), never below `Mins.clearance`.
//! * Track width (array): the widest `w` with `n` tracks per channel, `n w + (n + 1) c <= gap`, two tracks when
//!   `w >= Mins.track` allows it, else one; never wider than the narrowest class width of the package's nets. When
//!   not even one track at the minimum fits, the region width is the entry width (a track centred on a pad that
//!   keeps `c` from the neighbour pads: `pitch + gap - 2 c`).
//! * Track width (perimeter): the entry width, capped by the class width (no tracks between the pads of a row).
//! * Via (array, dog-bone): the via at the centre of four balls. Default `ViaPick::Minimum` (the board's smallest
//!   legal via; `[rules] derive_via = "largest"` for the rule below: measured 2026-11-26, the minimum won on train).
//!   `ViaPick::Largest`: `pocket` = exact distance from the pocket centre
//!   to the nearest ball copper. Largest via `d` with `d / 2 + c + slack <= pocket` (`slack` = half the diagonal of
//!   the router's grid cell, `(w_class + c) / 2 / sqrt 2`, because the router puts vias on its grid, not on the exact
//!   pocket centre), `d + c <= pitch` (neighbouring dog-bones), capped by the smallest class via of the package's
//!   nets, never below the board's smallest legal via `max(Mins.via_d, Mins.drill + 2 Mins.annular)`; drill
//!   `max(Mins.drill, d - 2 Mins.annular)`; hole clearance and hole-to-hole checked. If even the smallest legal via
//!   does not fit in a pocket, `vip_required` is set (only a via in the pad can escape).
//! * Via (perimeter): the smallest legal via (near fine-pitch parts the class via rarely fits).
//! * Via in pad: `vip = true` for every derived region by default (owner decision: via in pad is allowed on any
//!   pad; the fan-out tries dog-bones first and in-pad vias last), `VipPolicy::WhenRequired` limits it to packages
//!   where no dog-bone fits.
//! * Rectangle: the copper extent of all the package's pads plus `margin_pitches` pitches.
//! * A package gets a region only when it is dense: (array) the neck-down fits more tracks per channel than the
//!   class width, or no class track fits, or the class via does not fit in a pocket; (perimeter) a class track does
//!   not fit between two neighbour pads.
//! Regions are ordered by width (narrowest first: the first matching region wins in `Rules::region_at`), then by
//! reference; at most `MAX_REGIONS` (the grid stores region indices in a `u8`).

use std::collections::BTreeMap;

use crate::geom::{Shape, P};
use crate::model::{Footprint, Model, Pad};
use crate::obstacles::pad_items;
use crate::rules::{Region, Rules};
use crate::zoo::{Board, Ctx, Ir};

/// the grid keeps region indices in a u8 (0 = none)
pub const MAX_REGIONS: usize = 200;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum VipPolicy {
    /// via in pad allowed in every derived region (fallback after dog-bones)
    Always,
    /// only where no dog-bone via fits
    WhenRequired,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ViaPick {
    /// the largest via that fits a pocket (with grid slack), capped by the class via
    Largest,
    /// the board's smallest legal via
    Minimum,
}

#[derive(Clone, Debug, PartialEq)]
pub struct RegionParams {
    /// at most this many tracks per channel (1 or 2)
    pub max_tracks: usize,
    pub via: ViaPick,
    pub vip: VipPolicy,
    /// rectangle margin around the pads' copper, in pitches
    pub margin_pitches: f64,
    /// also derive regions for perimeter packages (QFN / QFP / SON), not only for pad arrays
    pub perimeter: bool,
}

impl Default for RegionParams {
    fn default() -> Self {
        RegionParams { max_tracks: 2, via: ViaPick::Minimum, vip: VipPolicy::Always, margin_pitches: 3.0, perimeter: true }
    }
}

/// One manufacturing minimum and where it came from.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize)]
pub struct Min {
    pub v: f64,
    pub src: &'static str,
}

#[derive(Clone, Debug, PartialEq, serde::Serialize)]
pub struct Mins {
    pub track: Min,
    pub clearance: Min,
    pub via_d: Min,
    pub drill: Min,
    pub annular: Min,
    pub hole_to_hole: Min,
    pub hole_clearance: Min,
}

impl Mins {
    /// smallest legal through via (diameter, drill)
    pub fn via(&self) -> (f64, f64) {
        let dr = self.drill.v;
        (self.via_d.v.max(dr + 2.0 * self.annular.v), dr)
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, serde::Serialize)]
pub enum PkgKind {
    Array,
    Perimeter,
}

/// The derivation for one dense package.
#[derive(Clone, Debug, serde::Serialize)]
pub struct Derived {
    pub reference: String,
    pub kind: PkgKind,
    pub pads: usize,
    /// lattice pitch along the two axes (perimeter: both the row pitch)
    pub pitch: (f64, f64),
    /// lattice orientation, degrees (mod 90)
    pub angle: f64,
    /// copper gap between neighbour pads (the narrower axis)
    pub gap: f64,
    /// pocket centre to the nearest ball copper (arrays with complete 2 x 2 pockets)
    pub pocket: Option<f64>,
    /// clearance used (largest of the package's nets)
    pub clearance: f64,
    /// narrowest class width / smallest class via of the package's nets
    pub class_w: f64,
    pub class_via: (f64, f64),
    /// tracks per channel at the region width (0: none, the width is the entry width)
    pub tracks: usize,
    pub width: f64,
    pub via: (f64, f64),
    pub vip: bool,
    /// no legal via fits between the pads: only a via in the pad escapes
    pub vip_required: bool,
    pub rect: [f64; 4],
}

impl Derived {
    pub fn region(&self) -> Region {
        Region {
            name: format!("derived:{}", self.reference),
            nets: None,
            fps: None,
            rect: Some(self.rect),
            layers: vec![],
            width: Some(self.width),
            clearance: Some(self.clearance),
            margin: 0.0,
            via: Some(self.via),
            vip: self.vip,
            escape_layers: vec![],
        }
    }
}

/// The IR: minimums and one derivation per dense package (in region order).
#[derive(Clone, Debug, serde::Serialize)]
pub struct DerivedRegions {
    pub mins: Mins,
    pub packages: Vec<Derived>,
}

impl DerivedRegions {
    pub fn regions(&self) -> Vec<Region> {
        self.packages.iter().map(|d| d.region()).collect()
    }
}

impl Ir for DerivedRegions {
    type Params = RegionParams;
    /// from the board's own rules (`Rules::new` with the context's config: net classes, minimums, custom rules)
    fn build(b: &Board, ctx: &Ctx, p: &RegionParams) -> DerivedRegions {
        let base = Rules::new(b.model(), &ctx.cfg);
        derive(b.model(), &base, p)
    }
}

// ------------------------------------------------------------------------------------------------ minimums

fn dru_min(m: &Model, kind: &str) -> f64 {
    m.dru
        .iter()
        .filter(|r| r.condition.trim().is_empty())
        .flat_map(|r| r.constraints.iter())
        .filter(|c| c.kind == kind)
        .filter_map(|c| c.min)
        .fold(0.0, f64::max)
}

fn pick(cands: &[(f64, &'static str)]) -> Min {
    for &(v, src) in cands {
        if v.is_finite() && v > 1e-9 {
            return Min { v, src };
        }
    }
    Min { v: 0.0, src: "unknown" }
}

fn minpos(it: impl Iterator<Item = f64>) -> f64 {
    let v = it.filter(|x| *x > 1e-9).fold(f64::INFINITY, f64::min);
    if v.is_finite() {
        v
    } else {
        0.0
    }
}

/// The board's manufacturing minimums (see the module doc for the order of trust).
pub fn minimums(m: &Model) -> Mins {
    let g = |k: &str| m.rules.get(k).copied().unwrap_or(0.0);
    let drc = |dru: &str, setup: &str| dru_min(m, dru).max(g(setup));
    let nc = |f: fn(&crate::model::NetClass) -> Option<f64>| minpos(m.netclasses.values().filter_map(f));
    let nc_ann = minpos(m.netclasses.values().filter_map(|c| Some((c.via_d? - c.via_drill?) / 2.0)));
    let ex_track = minpos(m.tracks.iter().map(|t| t.w));
    let ex_vd = minpos(m.vias.iter().map(|v| v.d));
    let ex_dr = minpos(m.vias.iter().map(|v| v.drill));
    let ex_ann = minpos(m.vias.iter().map(|v| (v.d - v.drill) / 2.0));
    let track = pick(&[(drc("track_width", "min_track"), "drc"), (nc(|c| c.track), "netclass"), (ex_track, "board copper")]);
    let clearance = pick(&[(drc("clearance", "min_clearance"), "drc"), (nc(|c| c.clearance), "netclass")]);
    let via_d = pick(&[(drc("via_diameter", "min_via_d"), "drc"), (nc(|c| c.via_d), "netclass"), (ex_vd, "board copper")]);
    let drill = pick(&[(drc("hole_size", "min_drill"), "drc"), (nc(|c| c.via_drill), "netclass"), (ex_dr, "board copper")]);
    let annular = pick(&[(drc("annular_width", "min_annular"), "drc"), (nc_ann, "netclass"), (ex_ann, "board copper")]);
    let h2h = pick(&[(drc("hole_to_hole", "hole_to_hole"), "drc"), (clearance.v, "= clearance")]);
    let hclr = pick(&[(drc("hole_clearance", "hole_clearance"), "drc"), (clearance.v, "= clearance")]);
    Mins { track, clearance, via_d, drill, annular, hole_to_hole: h2h, hole_clearance: hclr }
}

// ------------------------------------------------------------------------------------------------ geometry

fn floor_to(v: f64, q: f64) -> f64 {
    ((v / q) + 1e-6).floor() * q
}

fn round6(v: f64) -> f64 {
    (v * 1e6).round() / 1e6
}

fn median(mut v: Vec<f64>) -> Option<f64> {
    if v.is_empty() {
        return None;
    }
    v.sort_by(|a, b| a.partial_cmp(b).unwrap());
    Some(v[v.len() / 2])
}

/// copper shape of a pad as the obstacle model sees it: (shape, radius)
fn pad_shape(f: &Footprint, p: &Pad) -> Option<(Shape, f64)> {
    let layers = p.layers.clone();
    pad_items(f, p, &layers).into_iter().find(|i| i.layer.is_some()).map(|i| (i.shape, i.r))
}

fn shape_gap(a: &(Shape, f64), b: &(Shape, f64)) -> f64 {
    a.0.distance(&b.0) - a.1 - b.1
}

fn shape_bbox(s: &(Shape, f64)) -> [f64; 4] {
    let (x0, y0, x1, y1) = s.0.bbox();
    [x0 - s.1, y0 - s.1, x1 + s.1, y1 + s.1]
}

struct PadG {
    xy: P,
    uv: P,
    shape: (Shape, f64),
}

/// Analyse one footprint; None when it is not a dense package.
fn analyse(f: &Footprint, rules: &Rules, mins: &Mins, p: &RegionParams) -> Option<Derived> {
    let all: Vec<(&Pad, (Shape, f64))> = f.pads.iter().filter(|q| q.drill <= 0.0 && !q.layers.is_empty()).filter_map(|q| Some((q, pad_shape(f, q)?))).collect();
    if all.len() < 8 {
        return None;
    }
    // leave out pads much larger than the median (exposed / thermal pads, shield tabs)
    let area = |q: &Pad| (q.w.max(1e-6) * q.h.max(1e-6)).abs();
    let amed = median(all.iter().map(|(q, _)| area(q)).collect())?;
    let small: Vec<&(&Pad, (Shape, f64))> = all.iter().filter(|(q, _)| area(q) <= 2.5 * amed).collect();
    if small.len() < 8 {
        return None;
    }
    let n = small.len();
    // nearest neighbour of every pad (centre distance)
    let xy: Vec<P> = small.iter().map(|(q, _)| (q.x, q.y)).collect();
    let mut nn = vec![(f64::INFINITY, 0usize); n];
    for i in 0..n {
        for j in 0..n {
            if i != j {
                let d = ((xy[i].0 - xy[j].0).powi(2) + (xy[i].1 - xy[j].1).powi(2)).sqrt();
                if d > 1e-6 && d < nn[i].0 {
                    nn[i] = (d, j);
                }
            }
        }
    }
    let p0 = median(nn.iter().map(|x| x.0).filter(|d| d.is_finite()).collect())?;
    // lattice orientation: mean of 4 x the nearest-neighbour angles
    let (mut sx, mut sy) = (0.0, 0.0);
    for i in 0..n {
        let (d, j) = nn[i];
        if (d - p0).abs() < 0.2 * p0 {
            let a = (xy[j].1 - xy[i].1).atan2(xy[j].0 - xy[i].0) * 4.0;
            sx += a.cos();
            sy += a.sin();
        }
    }
    let th = sy.atan2(sx) / 4.0;
    let (c, s) = (th.cos(), th.sin());
    let pads: Vec<PadG> = small
        .iter()
        .map(|(q, sh)| {
            let (x, y) = (q.x - f.x, q.y - f.y);
            PadG { xy: (q.x, q.y), uv: (x * c + y * s, -x * s + y * c), shape: sh.clone() }
        })
        .collect();
    // axis neighbours: the nearest pad along +u (|dv| small) and along +v
    let tol = 0.25 * p0;
    let mut nu: Vec<Option<usize>> = vec![None; n];
    let mut nv: Vec<Option<usize>> = vec![None; n];
    for i in 0..n {
        let (mut bu, mut bv) = (f64::INFINITY, f64::INFINITY);
        for j in 0..n {
            let (du, dv) = (pads[j].uv.0 - pads[i].uv.0, pads[j].uv.1 - pads[i].uv.1);
            if du > 0.5 * p0 && du < 1.6 * p0 && dv.abs() < tol && du < bu {
                bu = du;
                nu[i] = Some(j);
            }
            if dv > 0.5 * p0 && dv < 1.6 * p0 && du.abs() < tol && dv < bv {
                bv = dv;
                nv[i] = Some(j);
            }
        }
    }
    let pu = median((0..n).filter_map(|i| nu[i].map(|j| pads[j].uv.0 - pads[i].uv.0)).collect());
    let pv = median((0..n).filter_map(|i| nv[i].map(|j| pads[j].uv.1 - pads[i].uv.1)).collect());
    // a pad with a neighbour along both axes (either side)
    let mut has_u = vec![false; n];
    let mut has_v = vec![false; n];
    for i in 0..n {
        if let Some(j) = nu[i] {
            has_u[i] = true;
            has_u[j] = true;
        }
        if let Some(j) = nv[i] {
            has_v[i] = true;
            has_v[j] = true;
        }
    }
    let both = (0..n).filter(|&i| has_u[i] && has_v[i]).count();
    let in_rows = (0..n).filter(|&i| has_u[i] || has_v[i]).count();
    let kind = if both * 2 >= n && pu.is_some() && pv.is_some() {
        PkgKind::Array
    } else if p.perimeter && in_rows * 4 >= n * 3 {
        PkgKind::Perimeter
    } else {
        return None;
    };
    let gaps_u: Vec<f64> = (0..n).filter_map(|i| nu[i].map(|j| shape_gap(&pads[i].shape, &pads[j].shape))).collect();
    let gaps_v: Vec<f64> = (0..n).filter_map(|i| nv[i].map(|j| shape_gap(&pads[i].shape, &pads[j].shape))).collect();
    let (pitch, gap) = match kind {
        PkgKind::Array => ((pu?, pv?), median(gaps_u)?.min(median(gaps_v)?)),
        PkgKind::Perimeter => {
            let ps: Vec<f64> = (0..n).filter_map(|i| nu[i].map(|j| pads[j].uv.0 - pads[i].uv.0)).chain((0..n).filter_map(|i| nv[i].map(|j| pads[j].uv.1 - pads[i].uv.1))).collect();
            let pm = median(ps)?;
            ((pm, pm), median(gaps_u.into_iter().chain(gaps_v).collect())?)
        }
    };
    if gap <= 0.0 {
        return None;
    }
    let pmin = pitch.0.min(pitch.1);
    // rules of the package's nets
    let nets: Vec<&str> = all.iter().map(|(q, _)| q.net.as_str()).filter(|x| !x.is_empty()).collect();
    let clr = nets.iter().map(|x| rules.clearance(Some(x), None)).fold(rules.clearance(None, None), f64::max).max(mins.clearance.v);
    let (class_w, class_via) = if nets.is_empty() {
        (rules.width(""), rules.via(""))
    } else {
        let w = nets.iter().map(|x| rules.width(x)).fold(f64::INFINITY, f64::min);
        let v = nets.iter().map(|x| rules.via(x)).fold((f64::INFINITY, f64::INFINITY), |a, b| if b.0 < a.0 { b } else { a });
        (w, v)
    };
    let tmin = mins.track.v;
    let wq = |w: f64| floor_to(w, 0.001).max(tmin);
    let per = |k: usize| (gap - (k as f64 + 1.0) * clr) / k as f64;
    let entry = pmin + gap - 2.0 * clr;
    let class_tracks = (1..=p.max_tracks.max(1)).rev().find(|&k| per(k) >= class_w - 1e-9).unwrap_or(0);
    let (tracks, width) = match kind {
        PkgKind::Array => match (1..=p.max_tracks.max(1)).rev().find(|&k| per(k) >= tmin - 1e-9) {
            Some(k) => (k, wq(per(k).min(class_w))),
            None => (0, wq(entry.min(class_w))),
        },
        PkgKind::Perimeter => (0, wq(entry.min(class_w))),
    };
    // via
    let (dmin, drmin) = mins.via();
    let ann = mins.annular.v;
    let drill_of = |d: f64| round6(mins.drill.v.max(d - 2.0 * ann));
    let fits = |d: f64, room: f64| {
        let dr = drill_of(d);
        d / 2.0 + clr <= room + 1e-9 && dr / 2.0 + mins.hole_clearance.v <= room + 1e-9 && d + clr <= pmin + 1e-9 && dr + mins.hole_to_hole.v <= pmin + 1e-9
    };
    let pocket = match kind {
        PkgKind::Array => {
            let mut ds = vec![];
            for i in 0..n {
                let (Some(a), Some(b)) = (nu[i], nv[i]) else { continue };
                let Some(d) = nu[b] else { continue };
                if nv[a] != Some(d) {
                    continue;
                }
                let q = [i, a, b, d];
                let cxy = (q.iter().map(|&k| pads[k].xy.0).sum::<f64>() / 4.0, q.iter().map(|&k| pads[k].xy.1).sum::<f64>() / 4.0);
                let pt = (Shape::Point(cxy), 0.0);
                ds.push(q.iter().map(|&k| shape_gap(&pt, &pads[k].shape)).fold(f64::INFINITY, f64::min));
            }
            median(ds)
        }
        PkgKind::Perimeter => None,
    };
    let slack = (class_w.min(width.max(tmin)) + clr) / 2.0 * std::f64::consts::FRAC_1_SQRT_2;
    let (via, vip_required) = match pocket {
        Some(room) => {
            if !fits(dmin, room) {
                ((dmin, drmin), true)
            } else {
                let d = match p.via {
                    ViaPick::Minimum => dmin,
                    ViaPick::Largest => {
                        let cap = (2.0 * (room - clr - slack)).min(pmin - clr).min(class_via.0);
                        let mut d = floor_to(cap, 0.01).max(dmin);
                        while d > dmin + 1e-9 && !fits(d, room - slack) {
                            d = (d - 0.01).max(dmin);
                        }
                        d
                    }
                };
                ((round6(d), drill_of(d)), false)
            }
        }
        None => ((dmin, drmin), kind == PkgKind::Array && !fits(dmin, (((pitch.0 / 2.0).powi(2) + (pitch.1 / 2.0).powi(2)).sqrt() - (pmin - gap) / 2.0 * std::f64::consts::SQRT_2).max(0.0))),
    };
    // dense?
    let class_via_fits = pocket.map(|r| fits(class_via.0, r)).unwrap_or(true);
    let dense = match kind {
        PkgKind::Array => tracks > class_tracks || class_tracks == 0 || !class_via_fits,
        PkgKind::Perimeter => gap < class_w + 2.0 * clr - 1e-9,
    };
    if !dense {
        return None;
    }
    let vip = vip_required || p.vip == VipPolicy::Always;
    // rectangle: copper extent of all the package's pads + margin
    let mut r = [f64::INFINITY, f64::INFINITY, f64::NEG_INFINITY, f64::NEG_INFINITY];
    for (_, sh) in &all {
        let b = shape_bbox(sh);
        r = [r[0].min(b[0]), r[1].min(b[1]), r[2].max(b[2]), r[3].max(b[3])];
    }
    let mg = p.margin_pitches * pitch.0.max(pitch.1);
    let rect = [round6(r[0] - mg), round6(r[1] - mg), round6(r[2] + mg), round6(r[3] + mg)];
    Some(Derived {
        reference: f.reference.clone(),
        kind,
        pads: all.len(),
        pitch: (round6(pitch.0), round6(pitch.1)),
        angle: round6(th.to_degrees()),
        gap: round6(gap),
        pocket: pocket.map(round6),
        clearance: round6(clr),
        class_w: round6(class_w),
        class_via,
        tracks,
        width: round6(width),
        via,
        vip,
        vip_required,
        rect,
    })
}

/// Derive the regions of a board from its base rules (`Rules::new`, config regions are ignored here).
pub fn derive(m: &Model, rules: &Rules, p: &RegionParams) -> DerivedRegions {
    let mins = minimums(m);
    let mut packages: Vec<Derived> = if mins.track.v <= 0.0 { vec![] } else { m.footprints.iter().filter_map(|f| analyse(f, rules, &mins, p)).collect() };
    packages.sort_by(|a, b| a.width.partial_cmp(&b.width).unwrap().then_with(|| a.reference.cmp(&b.reference)).then_with(|| a.rect.partial_cmp(&b.rect).unwrap_or(std::cmp::Ordering::Equal)));
    packages.truncate(MAX_REGIONS);
    DerivedRegions { mins, packages }
}

/// `derive` with the default parameters, as `Region`s.
pub fn derived_regions(m: &Model, rules: &Rules) -> Vec<Region> {
    derive(m, rules, &RegionParams::default()).regions()
}

/// The parameters `ctx.rules` derives with: the defaults, with `[rules] derive_perimeter` / `derive_via` of the
/// configuration applied.
pub fn params_of(cfg: &crate::config::RulesCfg) -> RegionParams {
    let mut p = RegionParams { perimeter: cfg.derive_perimeter, ..RegionParams::default() };
    p.via = if cfg.derive_via == "largest" { ViaPick::Largest } else { ViaPick::Minimum };
    p
}

/// JSON report of the derivation (diagnostics, the arena's records).
pub fn report(d: &DerivedRegions) -> serde_json::Value {
    let by_kind: BTreeMap<String, usize> = d.packages.iter().fold(BTreeMap::new(), |mut m, x| {
        *m.entry(format!("{:?}", x.kind)).or_insert(0) += 1;
        m
    });
    serde_json::json!({"mins": d.mins, "by_kind": by_kind, "packages": d.packages})
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::config::Config;
    use serde_json::{json, Value};

    /// typical fab minimums (6-layer prototype service): 0.09 track / clearance, 0.3 / 0.15 via, 0.075 ring
    fn board(fps: Vec<Value>, nets: &[&str], class: (f64, f64, f64, f64)) -> Model {
        let ns: serde_json::Map<String, Value> = nets.iter().map(|n| (n.to_string(), json!({"class": "Default"}))).collect();
        serde_json::from_value(json!({
            "layers": [{"id": 0, "name": "F.Cu"}, {"id": 2, "name": "B.Cu"}],
            "rules": {"copper_edge": 0.3, "hole_clearance": 0.2, "hole_to_hole": 0.2, "min_clearance": 0.09, "min_track": 0.09,
                      "min_via_d": 0.3, "min_drill": 0.15, "min_annular": 0.075},
            "netclasses": {"Default": {"clearance": class.0, "track": class.1, "via_d": class.2, "via_drill": class.3}},
            "nets": ns, "outline": [{"outer": [[0, 0], [60, 0], [60, 60], [0, 60]], "holes": []}], "outline_bbox": [0, 0, 60, 60],
            "footprints": fps
        }))
        .unwrap()
    }

    fn circle(x: f64, y: f64, r: f64) -> Vec<[f64; 2]> {
        (0..32).map(|k| { let a = k as f64 * std::f64::consts::TAU / 32.0; [x + r * a.cos(), y + r * a.sin()] }).collect()
    }

    /// n x n ball grid at `pitch`, ball diameter `ball`, centre (cx, cy), rotated `rot` degrees; `depop`: no balls in
    /// the centre (n/2 - 1 .. n/2 + 1)
    fn bga(r: &str, cx: f64, cy: f64, n: usize, pitch: f64, ball: f64, rot: f64, depop: bool) -> (Value, Vec<String>) {
        let mut pads = vec![];
        let mut nets = vec![];
        let (c, s) = (rot.to_radians().cos(), rot.to_radians().sin());
        for j in 0..n {
            for i in 0..n {
                if depop && (n / 2 - 1..=n / 2).contains(&i) && (n / 2 - 1..=n / 2).contains(&j) {
                    continue;
                }
                let (u, v) = ((i as f64 - (n - 1) as f64 / 2.0) * pitch, (j as f64 - (n - 1) as f64 / 2.0) * pitch);
                let (x, y) = (cx + u * c - v * s, cy + u * s + v * c);
                let net = format!("{r}_{i}_{j}");
                pads.push(json!({"num": format!("{i}.{j}"), "net": net, "x": x, "y": y, "w": ball, "h": ball, "rot": rot, "layers": ["F.Cu"], "type": "smd", "poly": circle(x, y, ball / 2.0)}));
                nets.push(net);
            }
        }
        let h = n as f64 * pitch / 2.0 + 1.0;
        (json!({"ref": r, "x": cx, "y": cy, "rot": rot, "side": "F", "bbox": [cx - h, cy - h, cx + h, cy + h], "pads": pads}), nets)
    }

    /// QFN: `per` pads per side at `pitch`, pad (w along the row, l across), plus an exposed pad on GND
    fn qfn(r: &str, cx: f64, cy: f64, per: usize, pitch: f64, w: f64, l: f64) -> (Value, Vec<String>) {
        let mut pads = vec![];
        let mut nets = vec!["GND".to_string()];
        let half = (per as f64 + 1.0) * pitch / 2.0 + l / 2.0;
        let mut k = 0;
        for side in 0..4 {
            for i in 0..per {
                let t = (i as f64 - (per - 1) as f64 / 2.0) * pitch;
                let (x, y, pw, ph) = match side {
                    0 => (cx + t, cy - half, w, l),
                    1 => (cx + half, cy + t, l, w),
                    2 => (cx - t, cy + half, w, l),
                    _ => (cx - half, cy - t, l, w),
                };
                k += 1;
                let net = format!("{r}_{k}");
                let poly = vec![[x - pw / 2.0, y - ph / 2.0], [x + pw / 2.0, y - ph / 2.0], [x + pw / 2.0, y + ph / 2.0], [x - pw / 2.0, y + ph / 2.0]];
                pads.push(json!({"num": k.to_string(), "net": net, "x": x, "y": y, "w": pw, "h": ph, "layers": ["F.Cu"], "type": "smd", "poly": poly}));
                nets.push(net);
            }
        }
        let e = half - l - 0.3;
        pads.push(json!({"num": "EP", "net": "GND", "x": cx, "y": cy, "w": 2.0 * e, "h": 2.0 * e, "layers": ["F.Cu"], "type": "smd",
                         "poly": [[cx - e, cy - e], [cx + e, cy - e], [cx + e, cy + e], [cx - e, cy + e]]}));
        (json!({"ref": r, "x": cx, "y": cy, "side": "F", "bbox": [cx - half - 1.0, cy - half - 1.0, cx + half + 1.0, cy + half + 1.0], "pads": pads}), nets)
    }

    fn one(fp: (Value, Vec<String>), class: (f64, f64, f64, f64)) -> DerivedRegions {
        let nets: Vec<&str> = fp.1.iter().map(|s| s.as_str()).collect();
        let m = board(vec![fp.0], &nets, class);
        derive(&m, &Rules::new(&m, &Config::default()), &RegionParams::default())
    }

    /// the invariants every derived region must keep
    fn check(d: &Derived, mins: &Mins) {
        assert!(d.width >= mins.track.v - 1e-9 && d.width <= d.class_w + 1e-9, "{d:?}");
        match d.tracks {
            0 => assert!(d.width <= d.pitch.0.min(d.pitch.1) + d.gap - 2.0 * d.clearance + 1e-6, "{d:?}"),
            k => assert!(k as f64 * d.width + (k as f64 + 1.0) * d.clearance <= d.gap + 1e-6, "{d:?}"),
        }
        let (dmin, drmin) = mins.via();
        assert!(d.via.0 >= dmin - 1e-9 && d.via.1 >= drmin - 1e-9 && d.via.0 - d.via.1 >= 2.0 * mins.annular.v - 1e-6, "{d:?}");
        if let (Some(room), false) = (d.pocket, d.vip_required) {
            assert!(d.via.0 / 2.0 + d.clearance <= room + 1e-6, "{d:?}");
        }
        let (x0, y0, x1, y1) = (d.rect[0], d.rect[1], d.rect[2], d.rect[3]);
        assert!(x1 - x0 > 0.0 && y1 - y0 > 0.0);
    }

    // fine-pitch class (typical for a board with BGAs): clearance 0.1, track 0.127, via 0.45 / 0.2
    const FINE: (f64, f64, f64, f64) = (0.1, 0.127, 0.45, 0.2);

    #[test]
    fn minimums_follow_the_order_of_trust() {
        let m = board(vec![], &[], FINE);
        let mi = minimums(&m);
        assert_eq!((mi.track.v, mi.track.src), (0.09, "drc"));
        assert_eq!(mi.via(), (0.3, 0.15));
        assert_eq!(mi.annular.v, 0.075);
        // custom unconditional rule raises the board minimum; a conditional one does not
        let mut m2 = m.clone();
        m2.dru = crate::rules::parse_dru("(version 1)(rule a (constraint track_width (min 0.1mm)))(rule b (condition \"A.NetClass == 'P'\") (constraint track_width (min 0.5mm)))");
        assert_eq!(minimums(&m2).track.v, 0.1);
        // no board minimums: the smallest net class, then the smallest copper on the board
        let mut m3 = m.clone();
        m3.rules.clear();
        let mi3 = minimums(&m3);
        assert_eq!((mi3.track.v, mi3.track.src), (0.127, "netclass"));
        assert_eq!((mi3.annular.v * 1000.0).round(), 125.0);
        m3.netclasses.clear();
        m3.tracks = serde_json::from_value(json!([{"net": "", "layer": "F.Cu", "a": [0, 0], "b": [1, 0], "w": 0.076}])).unwrap();
        let mi4 = minimums(&m3);
        assert_eq!((mi4.track.v, mi4.track.src), (0.076, "board copper"));
        assert_eq!(mi4.via_d.src, "unknown");
    }

    #[test]
    fn bga_1_0_mm_two_tracks_per_channel() {
        let d = one(bga("U1", 20.0, 20.0, 10, 1.0, 0.5, 0.0, false), FINE);
        let p = &d.packages[0];
        check(p, &d.mins);
        assert_eq!(p.kind, PkgKind::Array);
        assert_eq!(p.pitch, (1.0, 1.0));
        // gap 0.5: (0.5 - 3 * 0.1) / 2 = 0.1 -> two 0.1 tracks; the class 0.127 fits one only
        assert_eq!((p.tracks, p.width), (2, 0.1));
        assert!(!p.vip_required);
        // default via: the board minimum (measured 2026-11-26: better than the largest that fits on train)
        assert_eq!(p.via, d.mins.via(), "{p:?}");
        // the largest that fits the pocket lies between 0.3 and 0.45
        let fp = bga("U1", 20.0, 20.0, 10, 1.0, 0.5, 0.0, false);
        let nets: Vec<&str> = fp.1.iter().map(|s| s.as_str()).collect();
        let m = board(vec![fp.0.clone()], &nets, FINE);
        let big = derive(&m, &Rules::new(&m, &Config::default()), &RegionParams { via: ViaPick::Largest, ..RegionParams::default() });
        let v = big.packages[0].via;
        assert!(v.0 > 0.3 && v.0 <= 0.45, "{v:?}");
    }

    #[test]
    fn bga_1_27_mm_needs_no_region() {
        // gap 0.77 fits two class tracks and the class via fits a pocket
        let d = one(bga("U1", 20.0, 20.0, 8, 1.27, 0.5, 0.0, false), FINE);
        assert!(d.packages.is_empty(), "{:?}", d.packages);
    }

    #[test]
    fn bga_0_8_mm_depopulated_and_rotated() {
        // 0.8 / 0.35 balls (gap 0.45) with a 0.09 clearance class: two 0.09 tracks per channel (0.09 * 2 + 0.27 =
        // 0.45) where the 0.127 class fits one
        for rot in [0.0, 90.0, 30.0] {
            let d = one(bga("U7", 25.0, 25.0, 12, 0.8, 0.35, rot, true), (0.09, 0.127, 0.45, 0.2));
            let p = &d.packages[0];
            check(p, &d.mins);
            assert_eq!(p.kind, PkgKind::Array, "rot {rot}");
            assert!((p.pitch.0 - 0.8).abs() < 1e-6 && (p.pitch.1 - 0.8).abs() < 1e-6, "rot {rot}: {p:?}");
            assert_eq!((p.tracks, p.width), (2, 0.09), "rot {rot}");
            assert!(!p.vip_required);
            assert!(p.via.0 <= 0.45 && p.via.0 >= 0.3);
            let a = (p.angle - rot).rem_euclid(90.0);
            assert!(a < 1e-6 || a > 90.0 - 1e-6, "{p:?}");
        }
        // the same balls with a 0.4 class that fits one track and its via: no gain from a neck-down, no region
        let d = one(bga("U7", 25.0, 25.0, 12, 0.8, 0.4, 0.0, true), FINE);
        assert!(d.packages.is_empty(), "{:?}", d.packages);
    }

    #[test]
    fn bga_0_65_and_0_5_mm() {
        // 0.65 / 0.3 balls: gap 0.35, one 0.15 -> capped 0.127 track; via 0.3 + 0.1 * 2 <= pocket 0.31 * 2 -> dog-bone
        let d = one(bga("U3", 20.0, 20.0, 12, 0.65, 0.3, 0.0, false), FINE);
        let p = &d.packages[0];
        check(p, &d.mins);
        assert_eq!(p.tracks, 1);
        // 0.5 / 0.25 balls: gap 0.25 -> 0.25 - 0.2 = 0.05 < 0.09: no track between balls (entry width); pocket
        // 0.354 - 0.125 = 0.229 < 0.15 + 0.1: no dog-bone, via in pad required
        let d = one(bga("U4", 20.0, 20.0, 12, 0.5, 0.25, 0.0, false), FINE);
        let p = &d.packages[0];
        check(p, &d.mins);
        assert_eq!(p.tracks, 0);
        assert!(p.vip_required && p.vip);
        assert_eq!(p.via, d.mins.via());
    }

    #[test]
    fn bga_0_4_mm_tight_class() {
        // 0.4 mm CSP with a 0.075 / 0.075 class on a 0.075-capable fab: gap 0.15 -> 0.15 - 0.15 = 0 no track
        let fp = bga("U5", 20.0, 20.0, 10, 0.4, 0.25, 0.0, false);
        let nets: Vec<&str> = fp.1.iter().map(|s| s.as_str()).collect();
        let mut m = board(vec![fp.0], &nets, (0.075, 0.075, 0.25, 0.1));
        for (k, v) in [("min_track", 0.075), ("min_clearance", 0.075), ("min_via_d", 0.25), ("min_drill", 0.1), ("min_annular", 0.075), ("hole_to_hole", 0.15), ("hole_clearance", 0.15)] {
            m.rules.insert(k.into(), v);
        }
        let d = derive(&m, &Rules::new(&m, &Config::default()), &RegionParams::default());
        let p = &d.packages[0];
        check(p, &d.mins);
        assert_eq!(p.tracks, 0);
        assert!(p.vip_required);
    }

    #[test]
    fn qfn_0_5_and_0_4_mm() {
        // 0.5 mm QFN, 0.25 pads: gap 0.25 < class 0.127 + 2 * 0.1 -> fine pitch; entry width 0.5 + 0.25 - 0.2 = 0.55
        // -> the class width; via: the board's smallest
        let d = one(qfn("U9", 20.0, 20.0, 8, 0.5, 0.25, 0.8), FINE);
        let p = &d.packages[0];
        check(p, &d.mins);
        assert_eq!(p.kind, PkgKind::Perimeter);
        assert!((p.pitch.0 - 0.5).abs() < 1e-6);
        assert_eq!(p.width, 0.127);
        assert_eq!(p.via, d.mins.via());
        assert!(p.vip);
        // 0.4 mm, 0.2 pads, with a wide 0.3 / 0.2 class: entry 0.4 + 0.2 - 0.4 = 0.2 -> neck-down to 0.2
        let d = one(qfn("U10", 20.0, 20.0, 16, 0.4, 0.2, 0.8), (0.2, 0.3, 0.6, 0.3));
        let p = &d.packages[0];
        check(p, &d.mins);
        assert_eq!(p.kind, PkgKind::Perimeter);
        assert!((p.width - 0.2).abs() < 1e-9, "{p:?}");
        // the rectangle covers the exposed pad and a margin of 3 pitches beyond the outer pads
        assert!(p.rect[0] < 20.0 - 3.4 - 1.2 + 1e-6);
    }

    #[test]
    fn passives_and_coarse_parts_get_nothing() {
        let m = crate::zoo::fixtures::crossing();
        assert!(derive(&m, &Rules::new(&m, &Config::default()), &RegionParams::default()).packages.is_empty());
        let m = crate::zoo::fixtures::ball_field();
        assert!(derive(&m, &Rules::new(&m, &Config::default()), &RegionParams::default()).packages.is_empty());
    }

    #[test]
    fn ctx_rules_use_derived_regions_unless_off_or_configured() {
        let fp = bga("U1", 20.0, 20.0, 10, 1.0, 0.5, 0.0, false);
        let nets: Vec<&str> = fp.1.iter().map(|s| s.as_str()).collect();
        let b = Board::new(board(vec![fp.0], &nets, FINE));
        let on = Ctx::plain(0);
        assert_eq!(on.rules(&b).regions.len(), 1);
        assert_eq!(on.rules(&b).width_at("U1_0_0", 20.0, 20.0, None), 0.1);
        let off = on.with_derived_regions(false);
        assert!(off.rules(&b).regions.is_empty());
        assert_eq!(off.rules(&b).width_at("U1_0_0", 20.0, 20.0, None), 0.127);
        // IR cache keys see the switch: the shared cache gives distinct obstacle models / grids
        let a = on.ir::<crate::obstacles::Obstacles>(&b, &Default::default());
        let c = off.ir::<crate::obstacles::Obstacles>(&b, &Default::default());
        assert!(!std::sync::Arc::ptr_eq(&a, &c));
        let gp = crate::zoo::ir::grid::GridParams { nets: vec!["U1_0_0".into()], layers: vec!["F.Cu".into(), "B.Cu".into()], pitch: None, obs: Default::default() };
        let ga = on.ir::<crate::route::grid::Grid>(&b, &gp);
        let gc = off.ir::<crate::route::grid::Grid>(&b, &gp);
        assert!(ga.has_regions(0) && !gc.has_regions(0));
        // a config region wins over the derived ones
        let cfg: Config = toml::from_str("[[rules.region]]\nfootprints = \"U1\"\nwidth = 0.095\n").unwrap();
        let c2 = Ctx::new(cfg, 0, crate::zoo::Budget::unlimited());
        assert_eq!(c2.rules(&b).regions.len(), 1);
        assert_eq!(c2.rules(&b).regions[0].width, Some(0.095));
    }

    /// `KOPT_BOARD=path/to/model.json cargo test --release derived_on_a_real_board -- --ignored --nocapture`
    #[test]
    #[ignore]
    fn derived_on_a_real_board() {
        let Ok(p) = std::env::var("KOPT_BOARD") else { return };
        let m = Model::load(std::path::Path::new(&p)).unwrap();
        let mut ps = RegionParams::default();
        for via in [ViaPick::Largest, ViaPick::Minimum] {
            ps.via = via;
            let d = derive(&m, &Rules::new(&m, &Config::default()), &ps);
            println!("{via:?}: {}", serde_json::to_string_pretty(&report(&d)).unwrap());
        }
    }
}
