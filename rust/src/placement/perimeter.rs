//! Board perimeter detector (`kopt check BOARD perimeter`; the containment constraint of the placement stages).
//!
//! **Input.** The Edge.Cuts graphics as drawn (`Model::edge_shapes`: lines, arcs, circles, rectangles, polygons,
//! beziers, of the board and of footprints), in any order and direction. Older models without them fall back to
//! `Model::outline`, KiCad's own chaining of the same shapes (which is empty whenever KiCad cannot close it).
//!
//! **Chaining.** Closed primitives (circle, rectangle, polygon, a full-circle arc) are loops as they are. Open
//! ones (line, arc, bezier) are flattened (arcs to a chord error of `ARC_ERR`) and chained end to end: from the
//! end of a chain, the nearest free end within `gap` continues it (exact joins first), and a chain whose two ends
//! come within `gap` closes. What cannot close is an [`OpenChain`] with its two loose ends: an error, since a board
//! with an open outline has no inside. The result does not depend on the order or direction of the shapes.
//!
//! **Outer boundary and cutouts.** A loop inside an even number of other loops bounds board material (the outer
//! boundary; also an island inside a cutout), one inside an odd number is a cutout (hole, slot) of the smallest
//! loop around it. [`Perimeter::polys`] has one polygon with holes per piece of board.
//!
//! **What it is used for.** (1) Containment: a courtyard is inside the board when all its corners are and none of
//! its sides crosses a boundary or a cutout ([`Perimeter::contains_ring`]; the copper-to-edge distance of pads and
//! tracks is the obstacle model's `edge_ok` on the same outline). (2) Edge connectors ([`edge_parts`]): parts named
//! by `[edge_footprints]` or connectors whose body reaches the perimeter keep their mating face on it: they only
//! slide along their edge, or stay. (3) [`usage`]: how much of the board the placement takes.
//!
//! The detector only reads the outline. Nothing here (or in the stages) ever changes it.

use regex::Regex;
use serde::Serialize;

use crate::geom::{dist, point_in_poly, poly_area, pseg, rot_pt, P};
use crate::model::{EdgeShape, Footprint, Model, PolyH};

/// Largest gap between two shape ends that still chains them, mm (`[perimeter] gap`).
pub const DEFAULT_GAP: f64 = 0.05;
/// A connector closer than this to the perimeter is an edge connector, mm (`[perimeter] edge_margin`).
pub const DEFAULT_EDGE_MARGIN: f64 = 0.5;
/// References taken for connectors by the edge-connector detection (`[perimeter] connectors`).
pub const DEFAULT_CONNECTORS: &str = r"(J|P|CN|CON|USB|X|XS|XP|RJ|SD)\d+";
/// Chord error of flattened arcs and circles, mm.
const ARC_ERR: f64 = 0.005;
/// Two points closer than this are one point, mm.
const SAME: f64 = 1e-9;

/// A chain of Edge.Cuts shapes that does not close.
#[derive(Clone, Debug, PartialEq, Serialize)]
pub struct OpenChain {
    pub a: P,
    pub b: P,
    /// what is missing to continue at its loose ends: the distance to the nearest other shape end (or to its own
    /// other end, when that is nearer), mm
    pub gap: f64,
    pub length: f64,
    /// shapes in the chain
    pub pieces: usize,
}

/// The board perimeter (module doc).
#[derive(Clone, Debug, Default, Serialize)]
pub struct Perimeter {
    /// one polygon per piece of board: the outer boundary and its cutouts
    pub polys: Vec<PolyH>,
    pub open: Vec<OpenChain>,
    /// `edge-shapes` (chained here), `kicad-outline` (the model's outline) or `none`
    pub source: String,
    /// Edge.Cuts shapes read
    pub shapes: usize,
    /// joins that bridged a gap, and the largest of them, mm
    pub bridged: usize,
    pub max_gap: f64,
    /// shapes that could not be read (unknown type, too few points, zero size)
    pub skipped: Vec<String>,
}

fn cmp_p(a: &P, b: &P) -> std::cmp::Ordering {
    a.0.total_cmp(&b.0).then(a.1.total_cmp(&b.1))
}

/// Segments for an arc of radius `r` over `sweep` radians at chord error `ARC_ERR`.
fn arc_steps(r: f64, sweep: f64) -> usize {
    let da = 2.0 * (1.0 - (ARC_ERR / r.max(ARC_ERR)).min(1.0)).acos();
    ((sweep.abs() / da.max(1e-3)).ceil() as usize).clamp(2, 1440)
}

fn circle_pts(c: P, r: f64) -> Vec<P> {
    let n = arc_steps(r, std::f64::consts::TAU).max(12);
    (0..n).map(|k| (c.0 + r * (std::f64::consts::TAU * k as f64 / n as f64).cos(), c.1 + r * (std::f64::consts::TAU * k as f64 / n as f64).sin())).collect()
}

/// The circle through three points: centre and radius (None when they are collinear).
fn circumcircle(a: P, m: P, b: P) -> Option<(P, f64)> {
    let d = 2.0 * (a.0 * (m.1 - b.1) + m.0 * (b.1 - a.1) + b.0 * (a.1 - m.1));
    if d.abs() < 1e-12 {
        return None;
    }
    let (sa, sm, sb) = (a.0 * a.0 + a.1 * a.1, m.0 * m.0 + m.1 * m.1, b.0 * b.0 + b.1 * b.1);
    let c = ((sa * (m.1 - b.1) + sm * (b.1 - a.1) + sb * (a.1 - m.1)) / d, (sa * (b.0 - m.0) + sm * (a.0 - b.0) + sb * (m.0 - a.0)) / d);
    Some((c, dist(c, a)))
}

/// An arc from `a` through `m` to `b` as a polyline that starts at `a` and ends at `b` exactly.
fn arc_pts(a: P, m: P, b: P) -> Vec<P> {
    let Some((c, r)) = circumcircle(a, m, b) else { return vec![a, b] };
    let tau = std::f64::consts::TAU;
    let t0 = (a.1 - c.1).atan2(a.0 - c.0);
    let norm = |p: P| ((p.1 - c.1).atan2(p.0 - c.0) - t0).rem_euclid(tau);
    let mut sweep = norm(b);
    if norm(m) > sweep {
        sweep -= tau;
    }
    let n = arc_steps(r, sweep);
    let mut v: Vec<P> = (0..=n).map(|k| (c.0 + r * (t0 + sweep * k as f64 / n as f64).cos(), c.1 + r * (t0 + sweep * k as f64 / n as f64).sin())).collect();
    v[0] = a;
    v[n] = b;
    v
}

fn bezier_pts(p: &[P]) -> Vec<P> {
    const N: usize = 32;
    (0..=N)
        .map(|k| {
            let t = k as f64 / N as f64;
            let u = 1.0 - t;
            let w = [u * u * u, 3.0 * u * u * t, 3.0 * u * t * t, t * t * t];
            (w[0] * p[0].0 + w[1] * p[1].0 + w[2] * p[2].0 + w[3] * p[3].0, w[0] * p[0].1 + w[1] * p[1].1 + w[2] * p[2].1 + w[3] * p[3].1)
        })
        .collect()
}

enum Flat {
    Closed(Vec<P>),
    Open(Vec<P>),
}

/// One shape as a polyline (open) or a ring (closed); Err: why it was skipped.
fn flatten(s: &EdgeShape) -> Result<Flat, String> {
    let p = &s.pts;
    let bad = |why: &str| Err(format!("{} {}: {why}", s.kind, if s.reference.is_empty() { "(board)".to_string() } else { s.reference.clone() }));
    match (s.kind.as_str(), p.len()) {
        ("line", 2) => {
            if dist(p[0], p[1]) <= SAME {
                return bad("zero length");
            }
            Ok(Flat::Open(vec![p[0], p[1]]))
        }
        ("arc", 3) => {
            if dist(p[0], p[2]) <= SAME {
                // start = end: a full circle through the mid point
                let c = ((p[0].0 + p[1].0) / 2.0, (p[0].1 + p[1].1) / 2.0);
                let r = dist(p[0], p[1]) / 2.0;
                if r <= SAME {
                    return bad("zero size");
                }
                return Ok(Flat::Closed(circle_pts(c, r)));
            }
            Ok(Flat::Open(arc_pts(p[0], p[1], p[2])))
        }
        ("circle", 1) => {
            if s.r <= SAME {
                return bad("zero radius");
            }
            Ok(Flat::Closed(circle_pts(p[0], s.r)))
        }
        ("rect", 2) => Ok(Flat::Closed(vec![p[0], (p[1].0, p[0].1), p[1], (p[0].0, p[1].1)])),
        ("rect", n) | ("poly", n) if n >= 3 => Ok(Flat::Closed(p.clone())),
        ("bezier", 4) => {
            let v = bezier_pts(p);
            if dist(v[0], v[v.len() - 1]) <= SAME {
                Ok(Flat::Closed(v[..v.len() - 1].to_vec()))
            } else {
                Ok(Flat::Open(v))
            }
        }
        _ => bad("unknown type or point count"),
    }
}

fn polyline_len(v: &[P]) -> f64 {
    v.windows(2).map(|w| dist(w[0], w[1])).sum()
}

/// A ring without repeated points; None when it has no area.
fn clean_ring(v: Vec<P>) -> Option<Vec<P>> {
    let mut out: Vec<P> = vec![];
    for p in v {
        if out.last().map(|q| dist(*q, p) > SAME).unwrap_or(true) {
            out.push(p);
        }
    }
    while out.len() > 1 && dist(out[0], out[out.len() - 1]) <= SAME {
        out.pop();
    }
    (out.len() >= 3 && poly_area(&out) > 1e-9).then_some(out)
}

struct Chained {
    rings: Vec<Vec<P>>,
    open: Vec<OpenChain>,
    bridged: usize,
    max_gap: f64,
}

/// Chain open polylines end to end (module doc, "Chaining").
fn chain(mut open: Vec<Vec<P>>, gap: f64) -> Chained {
    // a fixed order whatever the order and direction the shapes were drawn in
    for v in open.iter_mut() {
        if cmp_p(&v[v.len() - 1], &v[0]) == std::cmp::Ordering::Less {
            v.reverse();
        }
    }
    open.sort_by(|a, b| cmp_p(&a[0], &b[0]).then(cmp_p(&a[a.len() - 1], &b[b.len() - 1])).then(a.len().cmp(&b.len())));
    let n = open.len();
    let mut used = vec![false; n];
    let mut out = Chained { rings: vec![], open: vec![], bridged: 0, max_gap: 0.0 };
    for s in 0..n {
        if used[s] {
            continue;
        }
        used[s] = true;
        let mut pts = open[s].clone();
        let (mut pieces, mut bridged, mut max_gap, mut flipped) = (1usize, 0usize, 0.0f64, false);
        loop {
            let (head, tail) = (pts[0], pts[pts.len() - 1]);
            let d_close = if pts.len() >= 3 { dist(tail, head) } else { f64::INFINITY };
            let mut best: Option<(f64, usize, bool)> = None;
            for (j, v) in open.iter().enumerate().filter(|(j, _)| !used[*j]) {
                for (rev, e) in [(false, v[0]), (true, v[v.len() - 1])] {
                    let d = dist(tail, e);
                    if d <= gap && best.map(|b| d < b.0 - 1e-12).unwrap_or(true) {
                        best = Some((d, j, rev));
                    }
                }
            }
            if d_close <= gap && best.map(|b| d_close <= b.0).unwrap_or(true) {
                if d_close > SAME {
                    bridged += 1;
                    max_gap = max_gap.max(d_close);
                }
                if let Some(r) = clean_ring(pts) {
                    out.rings.push(r);
                    out.bridged += bridged;
                    out.max_gap = out.max_gap.max(max_gap);
                }
                break;
            }
            if let Some((d, j, rev)) = best {
                used[j] = true;
                pieces += 1;
                if d > SAME {
                    bridged += 1;
                    max_gap = max_gap.max(d);
                }
                let mut q = open[j].clone();
                if rev {
                    q.reverse();
                }
                pts.extend(q.into_iter().skip(usize::from(d <= SAME)));
                continue;
            }
            if !flipped {
                flipped = true;
                pts.reverse();
                continue;
            }
            // open: how far its loose ends are from anything they could join
            let mut g = dist(head, tail);
            for (j, v) in open.iter().enumerate() {
                // its own pieces are used; an end of another chain's piece counts
                if j == s {
                    continue;
                }
                for e in [v[0], v[v.len() - 1]] {
                    for q in [head, tail] {
                        let d = dist(q, e);
                        if d > gap {
                            g = g.min(d);
                        }
                    }
                }
            }
            let (a, b) = if cmp_p(&head, &tail) == std::cmp::Ordering::Greater { (tail, head) } else { (head, tail) };
            out.open.push(OpenChain { a, b, gap: g, length: polyline_len(&pts), pieces });
            break;
        }
    }
    out
}

/// Loops to polygons with holes by nesting depth (module doc).
fn nest(mut rings: Vec<Vec<P>>) -> Vec<PolyH> {
    rings.sort_by(|a, b| poly_area(b).total_cmp(&poly_area(a)).then(cmp_p(&a[0], &b[0])));
    let n = rings.len();
    // parents[i]: the rings that contain ring i (by its first vertex; loops of an outline do not cross)
    let parents: Vec<Vec<usize>> = (0..n).map(|i| (0..n).filter(|&j| j != i && poly_area(&rings[j]) > poly_area(&rings[i]) && point_in_poly(rings[i][0], &rings[j])).collect()).collect();
    let mut polys: Vec<(usize, PolyH)> = vec![];
    for i in 0..n {
        if parents[i].len().is_multiple_of(2) {
            polys.push((i, PolyH { outer: rings[i].clone(), holes: vec![] }));
        }
    }
    for i in 0..n {
        if parents[i].len() % 2 == 1 {
            // the smallest ring around it (rings are sorted by area, largest first: the last parent)
            let owner = *parents[i].iter().max().expect("odd depth has a parent");
            if let Some((_, p)) = polys.iter_mut().find(|(j, _)| *j == owner) {
                p.holes.push(rings[i].clone());
            }
        }
    }
    polys.into_iter().map(|x| x.1).collect()
}

/// A proper crossing of segments ab and cd (touching or collinear overlap is not one).
fn proper_cross(a: P, b: P, c: P, d: P) -> bool {
    let o = |p: P, q: P, r: P| (q.0 - p.0) * (r.1 - p.1) - (q.1 - p.1) * (r.0 - p.0);
    let tol = 1e-9;
    let (o1, o2, o3, o4) = (o(a, b, c), o(a, b, d), o(c, d, a), o(c, d, b));
    ((o1 > tol && o2 < -tol) || (o1 < -tol && o2 > tol)) && ((o3 > tol && o4 < -tol) || (o3 < -tol && o4 > tol))
}

/// The nearest boundary segment of a point.
#[derive(Clone, Copy, Debug, PartialEq, Serialize)]
pub struct EdgeHit {
    pub d: f64,
    pub a: P,
    pub b: P,
    /// unit normal of the segment pointing out of the board material
    pub normal: P,
    /// the segment bounds a cutout
    pub cutout: bool,
}

impl Perimeter {
    /// The perimeter of a model: chained from its `edge_shapes`, else its `outline` (module doc).
    pub fn detect(m: &Model, gap: f64) -> Perimeter {
        let kicad = || m.outline.iter().filter(|p| p.outer.len() >= 3).cloned().collect::<Vec<_>>();
        if m.edge_shapes.is_empty() {
            let polys = kicad();
            return Perimeter { source: if polys.is_empty() { "none" } else { "kicad-outline" }.into(), polys, ..Default::default() };
        }
        let mut p = Perimeter::from_shapes(&m.edge_shapes, gap);
        if p.polys.is_empty() && p.open.is_empty() {
            p.polys = kicad();
            p.source = if p.polys.is_empty() { "none" } else { "kicad-outline" }.into();
        }
        p
    }

    /// Chain `shapes` (module doc).
    pub fn from_shapes(shapes: &[EdgeShape], gap: f64) -> Perimeter {
        let mut rings: Vec<Vec<P>> = vec![];
        let mut open: Vec<Vec<P>> = vec![];
        let mut skipped = vec![];
        for s in shapes {
            match flatten(s) {
                Ok(Flat::Closed(v)) => match clean_ring(v) {
                    Some(r) => rings.push(r),
                    None => skipped.push(format!("{}: no area", s.kind)),
                },
                Ok(Flat::Open(v)) => open.push(v),
                Err(e) => skipped.push(e),
            }
        }
        let c = chain(open, gap.max(0.0));
        rings.extend(c.rings);
        skipped.sort();
        Perimeter { polys: nest(rings), open: c.open, source: "edge-shapes".into(), shapes: shapes.len(), bridged: c.bridged, max_gap: c.max_gap, skipped }
    }

    /// A closed outline: at least one piece of board and no loose end.
    pub fn closed(&self) -> bool {
        !self.polys.is_empty() && self.open.is_empty()
    }

    /// What is wrong with the outline (empty: nothing).
    pub fn errors(&self) -> Vec<String> {
        let mut v: Vec<String> = self
            .open
            .iter()
            .map(|o| format!("open outline: {} shape(s), {:.3} mm long, loose ends at ({:.4}, {:.4}) and ({:.4}, {:.4}), {:.4} mm from the nearest other end", o.pieces, o.length, o.a.0, o.a.1, o.b.0, o.b.1, o.gap))
            .collect();
        if self.polys.is_empty() && self.open.is_empty() {
            v.push("no board outline (nothing closed on Edge.Cuts)".into());
        }
        v
    }

    /// Board area: outer boundaries minus cutouts, mm^2.
    pub fn area(&self) -> f64 {
        self.polys.iter().map(|p| poly_area(&p.outer) - p.holes.iter().map(|h| poly_area(h)).sum::<f64>()).sum()
    }

    pub fn cutout_area(&self) -> f64 {
        self.polys.iter().flat_map(|p| p.holes.iter()).map(|h| poly_area(h)).sum()
    }

    pub fn cutouts(&self) -> usize {
        self.polys.iter().map(|p| p.holes.len()).sum()
    }

    /// Length of every boundary (outer and cutouts), mm.
    pub fn length(&self) -> f64 {
        self.edges().iter().map(|e| dist(e.0, e.1)).sum()
    }

    /// Bounding box of the outer boundaries.
    pub fn bbox(&self) -> [f64; 4] {
        let mut b = [f64::INFINITY, f64::INFINITY, f64::NEG_INFINITY, f64::NEG_INFINITY];
        for p in self.polys.iter().flat_map(|p| p.outer.iter()) {
            b = [b[0].min(p.0), b[1].min(p.1), b[2].max(p.0), b[3].max(p.1)];
        }
        b
    }

    /// Every boundary segment: (a, b, bounds a cutout).
    pub fn edges(&self) -> Vec<(P, P, bool)> {
        let mut v = vec![];
        for p in &self.polys {
            for (ring, cut) in std::iter::once((&p.outer, false)).chain(p.holes.iter().map(|h| (h, true))) {
                for i in 0..ring.len() {
                    v.push((ring[i], ring[(i + 1) % ring.len()], cut));
                }
            }
        }
        v
    }

    /// Is `p` on board material (inside an outer boundary, in none of its cutouts)?
    pub fn contains_point(&self, p: P) -> bool {
        self.polys.iter().any(|q| point_in_poly(p, &q.outer) && !q.holes.iter().any(|h| point_in_poly(p, h)))
    }

    /// Is the closed ring wholly on board material: every corner on it (within `tol` of a boundary counts) and no
    /// side crossing a boundary or a cutout? A ring around a whole cutout is not.
    pub fn contains_ring(&self, ring: &[P], tol: f64) -> bool {
        if ring.is_empty() || self.polys.is_empty() {
            return false;
        }
        let edges = self.edges();
        let near = |p: P| edges.iter().any(|e| pseg(p, e.0, e.1) <= tol);
        if !ring.iter().all(|&p| self.contains_point(p) || near(p)) {
            return false;
        }
        for i in 0..ring.len() {
            let (a, b) = (ring[i], ring[(i + 1) % ring.len()]);
            if edges.iter().any(|e| proper_cross(a, b, e.0, e.1)) {
                return false;
            }
        }
        // a cutout wholly inside the ring (no crossing, no corner in it)
        !self.polys.iter().flat_map(|p| p.holes.iter()).any(|h| point_in_poly(h[0], ring) && !ring.iter().any(|&p| dist(p, h[0]) <= tol))
    }

    /// The boundary segment nearest to `p` (None without an outline).
    pub fn nearest_edge(&self, p: P) -> Option<EdgeHit> {
        let mut best: Option<(f64, P, P, bool)> = None;
        for (a, b, cut) in self.edges() {
            let d = pseg(p, a, b);
            if best.map(|x| d < x.0 - 1e-12).unwrap_or(true) {
                best = Some((d, a, b, cut));
            }
        }
        best.map(|(d, a, b, cutout)| EdgeHit { d, a, b, normal: self.outward(a, b), cutout })
    }

    /// Unit normal of boundary segment ab pointing away from the board material.
    fn outward(&self, a: P, b: P) -> P {
        let l = dist(a, b).max(1e-12);
        let n = ((b.1 - a.1) / l, -(b.0 - a.0) / l);
        let mid = ((a.0 + b.0) / 2.0, (a.1 + b.1) / 2.0);
        let eps = 1e-4;
        if self.contains_point((mid.0 + eps * n.0, mid.1 + eps * n.1)) {
            (-n.0, -n.1)
        } else {
            n
        }
    }
}

/// Compass name of a board side by its outward normal (KiCad's y axis points down: north is -y).
pub fn side_name(n: P) -> &'static str {
    if n.0.abs() > n.1.abs() {
        if n.0 > 0.0 {
            "E"
        } else {
            "W"
        }
    } else if n.1 > 0.0 {
        "S"
    } else {
        "N"
    }
}

/// Parameters of the edge-connector detection (`[perimeter]`).
#[derive(Clone, Debug)]
pub struct EdgeParams {
    pub gap: f64,
    pub edge_margin: f64,
    pub connectors: Regex,
    /// `[edge_footprints]`: (footprint name pattern, mating vector in the footprint's own frame)
    pub table: Vec<(Regex, Option<P>)>,
}

impl EdgeParams {
    pub fn new(cfg: &crate::config::Config) -> anyhow::Result<EdgeParams> {
        let c = &cfg.perimeter;
        let gap = c.gap.unwrap_or(DEFAULT_GAP);
        let edge_margin = c.edge_margin.unwrap_or(DEFAULT_EDGE_MARGIN);
        anyhow::ensure!(gap.is_finite() && (0.0..=5.0).contains(&gap), "[perimeter] gap = {gap}: 0 to 5 mm");
        anyhow::ensure!(edge_margin.is_finite() && (0.0..=20.0).contains(&edge_margin), "[perimeter] edge_margin = {edge_margin}: 0 to 20 mm");
        let connectors = crate::config::rx(c.connectors.as_deref().unwrap_or(DEFAULT_CONNECTORS))?;
        let mut table = vec![];
        for (k, v) in &cfg.edge_footprints {
            let re = crate::config::rx(k).map_err(|e| anyhow::anyhow!("[edge_footprints] {k:?}: {e}"))?;
            let mate = v.get("mate").and_then(|m| m.as_array()).filter(|a| a.len() == 2).and_then(|a| Some((a[0].as_f64()?, a[1].as_f64()?)));
            table.push((re, mate));
        }
        Ok(EdgeParams { gap, edge_margin, connectors, table })
    }
}

/// A part that sits on the board edge with its mating face (module doc).
#[derive(Clone, Debug, Serialize)]
pub struct EdgePart {
    pub reference: String,
    #[serde(skip)]
    pub fp: usize,
    /// `table` ([edge_footprints]) or `auto` (a connector at the edge)
    pub source: &'static str,
    /// N | S | E | W: the side of the board it is on
    pub side: &'static str,
    /// the boundary segment it sits on and its outward normal
    pub edge: (P, P),
    pub normal: P,
    /// body (courtyard, else bounding box) to edge: 0 flush, negative = overhang, mm
    pub gap: f64,
    /// the mating vector of `[edge_footprints]` in board coordinates points out through that edge (None: no entry)
    pub faces_out: Option<bool>,
    pub through_hole: bool,
}

impl EdgePart {
    /// The part of displacement `d` that slides along its edge (the mating face stays where it is).
    pub fn slide(&self, d: P) -> P {
        let (a, b) = self.edge;
        let l = dist(a, b).max(1e-12);
        let u = ((b.0 - a.0) / l, (b.1 - a.1) / l);
        let t = d.0 * u.0 + d.1 * u.1;
        (t * u.0, t * u.1)
    }

    /// May the part's body ring, slid by `d` along its edge, still be on that edge segment (not past its ends)?
    pub fn on_segment(&self, ring_pts: &[P], d: P) -> bool {
        let (a, b) = self.edge;
        let l = dist(a, b).max(1e-12);
        let u = ((b.0 - a.0) / l, (b.1 - a.1) / l);
        ring_pts.iter().all(|p| {
            let t = (p.0 + d.0 - a.0) * u.0 + (p.1 + d.1 - a.1) * u.1;
            (-1e-9..=l + 1e-9).contains(&t)
        })
    }
}

fn body_rings(f: &Footprint) -> Vec<Vec<P>> {
    if f.courtyard.is_empty() {
        let b = f.bbox;
        return vec![vec![(b[0], b[1]), (b[2], b[1]), (b[2], b[3]), (b[0], b[3])]];
    }
    f.courtyard.iter().map(|c| c.outer.clone()).collect()
}

/// The footprint name of a library id (`Lib:Name` -> `Name`).
pub fn fp_name(lib_id: &str) -> &str {
    lib_id.rsplit(':').next().unwrap_or(lib_id)
}

/// The edge parts of a board (module doc): footprints named by `[edge_footprints]` and connectors (by reference)
/// whose body comes within `edge_margin` of an outer boundary or hangs over it.
pub fn edge_parts(m: &Model, per: &Perimeter, p: &EdgeParams) -> Vec<EdgePart> {
    let mut out = vec![];
    if per.polys.is_empty() {
        return out;
    }
    let outer: Vec<(P, P)> = per.edges().into_iter().filter(|e| !e.2).map(|e| (e.0, e.1)).collect();
    for (fi, f) in m.footprints.iter().enumerate() {
        let entry = p.table.iter().find(|(re, _)| re.is_match(fp_name(&f.lib_id)));
        if entry.is_none() && !p.connectors.is_match(&f.reference) {
            continue;
        }
        let pts: Vec<P> = body_rings(f).into_iter().flatten().collect();
        if pts.is_empty() || !pts.iter().all(|q| q.0.is_finite() && q.1.is_finite()) {
            continue;
        }
        // the outer boundary segment nearest to the body, and how far the body is from it (negative: beyond it)
        let mut best: Option<(f64, (P, P))> = None;
        for &q in &pts {
            for &(a, b) in &outer {
                let d = pseg(q, a, b);
                if best.map(|x| d < x.0 - 1e-12).unwrap_or(true) {
                    best = Some((d, (a, b)));
                }
            }
        }
        let Some((d_in, mut edge)) = best else { continue };
        // a body that reaches beyond the board sits on the edge it crosses: the one nearest to its farthest point
        // outside (not the one nearest to a corner that is still inside, which can be a side edge)
        let mut far: Option<(f64, (P, P))> = None;
        for &q in pts.iter().filter(|&&q| !per.contains_point(q)) {
            let mut near: Option<(f64, (P, P))> = None;
            for &(a, b) in &outer {
                let d = pseg(q, a, b);
                if near.map(|x| d < x.0 - 1e-12).unwrap_or(true) {
                    near = Some((d, (a, b)));
                }
            }
            if let Some(nq) = near {
                if far.map(|x| nq.0 > x.0 + 1e-12).unwrap_or(true) {
                    far = Some(nq);
                }
            }
        }
        let gap = match far {
            Some((d, e)) if d > 1e-9 => {
                edge = e;
                -d
            }
            _ => d_in,
        };
        let normal = per.outward(edge.0, edge.1);
        if gap > p.edge_margin {
            continue;
        }
        let faces_out = entry.and_then(|(_, mate)| *mate).map(|u| {
            let w = rot_pt(u, f.rot, (0.0, 0.0));
            w.0 * normal.0 + w.1 * normal.1 > 0.7
        });
        out.push(EdgePart {
            reference: f.reference.clone(),
            fp: fi,
            source: if entry.is_some() { "table" } else { "auto" },
            side: side_name(normal),
            edge,
            normal,
            gap,
            faces_out,
            through_hole: f.pads.iter().any(|pd| pd.drill > 0.0),
        });
    }
    out
}

/// How much of the board the placement takes.
#[derive(Clone, Debug, Default, Serialize)]
pub struct Usage {
    /// board material (outer boundaries minus cutouts), mm^2
    pub board_area: f64,
    pub cutout_area: f64,
    /// courtyard area (bounding box for parts without one) per side, mm^2; overlaps are counted twice
    pub parts_area_front: f64,
    pub parts_area_back: f64,
    /// parts area over board area, per side
    pub fill_front: f64,
    pub fill_back: f64,
    /// what is left on each side, mm^2
    pub free_front: f64,
    pub free_back: f64,
    /// bounding box of every part body, and its area over the outline bounding box's
    pub parts_bbox: [f64; 4],
    pub bbox_fill: f64,
}

pub fn usage(m: &Model, per: &Perimeter) -> Usage {
    let board_area = per.area();
    let (mut f_area, mut b_area) = (0.0, 0.0);
    let mut bb = [f64::INFINITY, f64::INFINITY, f64::NEG_INFINITY, f64::NEG_INFINITY];
    for f in &m.footprints {
        let rings = body_rings(f);
        let a: f64 = rings.iter().map(|r| poly_area(r)).sum();
        if !a.is_finite() {
            continue;
        }
        if f.side == "B" {
            b_area += a;
        } else {
            f_area += a;
        }
        for p in rings.iter().flatten() {
            bb = [bb[0].min(p.0), bb[1].min(p.1), bb[2].max(p.0), bb[3].max(p.1)];
        }
    }
    let ob = per.bbox();
    let ob_area = ((ob[2] - ob[0]) * (ob[3] - ob[1])).max(0.0);
    let has = bb[0].is_finite();
    let frac = |a: f64| if board_area > 0.0 { a / board_area } else { 0.0 };
    Usage {
        board_area,
        cutout_area: per.cutout_area(),
        parts_area_front: f_area,
        parts_area_back: b_area,
        fill_front: frac(f_area),
        fill_back: frac(b_area),
        free_front: (board_area - f_area).max(0.0),
        free_back: (board_area - b_area).max(0.0),
        parts_bbox: if has { bb } else { [0.0; 4] },
        bbox_fill: if has && ob_area > 0.0 && ob_area.is_finite() { (bb[2] - bb[0]) * (bb[3] - bb[1]) / ob_area } else { 0.0 },
    }
}

/// The model `m` with the detected perimeter as its outline, when the model has none of its own (KiCad could not
/// chain it, the detector bridged the gaps): what the placement stages build their obstacles from. The board a
/// stage returns keeps the input's outline untouched.
pub fn with_outline<'m>(m: &'m Model, per: &Perimeter) -> std::borrow::Cow<'m, Model> {
    if !m.outline.is_empty() || per.polys.is_empty() {
        return std::borrow::Cow::Borrowed(m);
    }
    let mut c = m.clone();
    c.outline = per.polys.clone();
    c.outline_bbox = per.bbox();
    std::borrow::Cow::Owned(c)
}

#[cfg(test)]
mod tests {
    use super::*;
    use serde_json::json;

    fn line(a: P, b: P) -> EdgeShape {
        EdgeShape { kind: "line".into(), pts: vec![a, b], ..Default::default() }
    }

    fn rect_lines(x0: f64, y0: f64, x1: f64, y1: f64) -> Vec<EdgeShape> {
        vec![line((x0, y0), (x1, y0)), line((x1, y0), (x1, y1)), line((x1, y1), (x0, y1)), line((x0, y1), (x0, y0))]
    }

    fn circle(c: P, r: f64) -> EdgeShape {
        EdgeShape { kind: "circle".into(), pts: vec![c], r, ..Default::default() }
    }

    #[test]
    fn lines_in_any_order_and_direction_close() {
        // drawn out of order, two of them backwards
        let s = vec![line((50.0, 30.0), (50.0, 0.0)), line((0.0, 0.0), (50.0, 0.0)), line((0.0, 0.0), (0.0, 30.0)), line((50.0, 30.0), (0.0, 30.0))];
        let p = Perimeter::from_shapes(&s, DEFAULT_GAP);
        assert!(p.closed(), "{:?}", p.errors());
        assert_eq!((p.polys.len(), p.cutouts(), p.bridged), (1, 0, 0));
        assert!((p.area() - 1500.0).abs() < 1e-9 && (p.length() - 160.0).abs() < 1e-9);
        assert_eq!(p.bbox(), [0.0, 0.0, 50.0, 30.0]);
        // any permutation and direction gives the same polygon
        let mut r: Vec<EdgeShape> = s.iter().rev().cloned().collect();
        r[0].pts.reverse();
        r[2].pts.reverse();
        let q = Perimeter::from_shapes(&r, DEFAULT_GAP);
        assert_eq!(q.polys, p.polys);
    }

    #[test]
    fn rounded_corners_cutouts_and_slots() {
        // 40 x 20 board with r = 2 corners: four lines and four arcs
        let (w, h, r) = (40.0, 20.0, 2.0);
        let k = r * (1.0 - std::f64::consts::FRAC_1_SQRT_2);
        let arc = |a: P, m: P, b: P| EdgeShape { kind: "arc".into(), pts: vec![a, m, b], ..Default::default() };
        let mut s = vec![
            line((r, 0.0), (w - r, 0.0)),
            arc((w - r, 0.0), (w - k, k), (w, r)),
            line((w, r), (w, h - r)),
            arc((w, h - r), (w - k, h - k), (w - r, h)),
            line((w - r, h), (r, h)),
            arc((r, h), (k, h - k), (0.0, h - r)),
            line((0.0, h - r), (0.0, r)),
            arc((0.0, r), (k, k), (r, 0.0)),
        ];
        let p = Perimeter::from_shapes(&s, DEFAULT_GAP);
        assert!(p.closed(), "{:?}", p.errors());
        let want = w * h - (4.0 - std::f64::consts::PI) * r * r;
        // (arcs are flattened to a 5 um chord error: the polygon is a little inside the true outline)
        assert!((p.area() - want).abs() < 0.05, "{} vs {want}", p.area());
        // a mounting hole, and a slot of two lines and two half-circle arcs
        s.push(circle((5.0, 5.0), 1.5));
        s.extend([line((20.0, 9.0), (30.0, 9.0)), arc((30.0, 9.0), (31.0, 10.0), (30.0, 11.0)), line((30.0, 11.0), (20.0, 11.0)), arc((20.0, 11.0), (19.0, 10.0), (20.0, 9.0))]);
        let p = Perimeter::from_shapes(&s, DEFAULT_GAP);
        assert!(p.closed());
        assert_eq!((p.polys.len(), p.cutouts()), (1, 2));
        let cut = std::f64::consts::PI * 1.5 * 1.5 + 10.0 * 2.0 + std::f64::consts::PI;
        assert!((p.cutout_area() - cut).abs() < 0.08, "{} vs {cut}", p.cutout_area());
        assert!((p.area() - (want - cut)).abs() < 0.15);
        // points: on the board, in the hole, in the slot, outside
        assert!(p.contains_point((10.0, 15.0)) && !p.contains_point((5.0, 5.0)) && !p.contains_point((25.0, 10.0)) && !p.contains_point((41.0, 10.0)));
        // the corner square of the bounding box is cut off by the rounding
        assert!(!p.contains_point((0.2, 0.2)));
    }

    #[test]
    fn small_gaps_are_bridged_and_large_ones_reported() {
        let mut s = rect_lines(0.0, 0.0, 30.0, 20.0);
        s[1] = line((30.0, 0.02), (30.0, 20.0));
        let p = Perimeter::from_shapes(&s, DEFAULT_GAP);
        assert!(p.closed());
        assert_eq!(p.bridged, 1);
        assert!((p.max_gap - 0.02).abs() < 1e-9 && (p.area() - 600.0).abs() < 0.5);
        // 0.4 mm: open, with the two loose ends and the gap
        s[1] = line((30.0, 0.4), (30.0, 20.0));
        let p = Perimeter::from_shapes(&s, DEFAULT_GAP);
        assert!(!p.closed() && p.polys.is_empty());
        assert_eq!(p.open.len(), 1);
        let o = &p.open[0];
        assert_eq!((o.pieces, o.a, o.b), (4, (30.0, 0.0), (30.0, 0.4)));
        assert!((o.gap - 0.4).abs() < 1e-9 && (o.length - 99.6).abs() < 1e-9);
        assert!(p.errors()[0].contains("open outline"), "{:?}", p.errors());
        // a larger tolerance closes it
        assert!(Perimeter::from_shapes(&s, 0.5).closed());
        // nothing at all on Edge.Cuts
        let none = Perimeter::from_shapes(&[], DEFAULT_GAP);
        assert!(!none.closed() && none.errors()[0].contains("no board outline"));
    }

    #[test]
    fn rect_poly_bezier_and_full_circle_arc() {
        let rect = EdgeShape { kind: "rect".into(), pts: vec![(0.0, 0.0), (20.0, 10.0)], ..Default::default() };
        let p = Perimeter::from_shapes(&[rect], DEFAULT_GAP);
        assert!(p.closed() && (p.area() - 200.0).abs() < 1e-9);
        let tri = EdgeShape { kind: "poly".into(), pts: vec![(0.0, 0.0), (10.0, 0.0), (0.0, 10.0)], ..Default::default() };
        assert!((Perimeter::from_shapes(&[tri], DEFAULT_GAP).area() - 50.0).abs() < 1e-9);
        // a lens of two beziers
        let b1 = EdgeShape { kind: "bezier".into(), pts: vec![(0.0, 0.0), (5.0, -6.0), (15.0, -6.0), (20.0, 0.0)], ..Default::default() };
        let b2 = EdgeShape { kind: "bezier".into(), pts: vec![(20.0, 0.0), (15.0, 6.0), (5.0, 6.0), (0.0, 0.0)], ..Default::default() };
        let p = Perimeter::from_shapes(&[b1, b2], DEFAULT_GAP);
        assert!(p.closed() && p.area() > 100.0 && p.area() < 200.0, "{}", p.area());
        // an arc whose start is its end is a circle through its mid point
        let full = EdgeShape { kind: "arc".into(), pts: vec![(10.0, 0.0), (-10.0, 0.0), (10.0, 0.0)], ..Default::default() };
        let p = Perimeter::from_shapes(&[full], DEFAULT_GAP);
        assert!(p.closed() && (p.area() - std::f64::consts::PI * 100.0).abs() < 0.3, "{}", p.area());
        // unknown shapes and zero-size ones are named, not fatal
        let junk = vec![EdgeShape { kind: "spline9".into(), pts: vec![(0.0, 0.0)], ..Default::default() }, line((1.0, 1.0), (1.0, 1.0)), circle((0.0, 0.0), 0.0)];
        let p = Perimeter::from_shapes(&junk, DEFAULT_GAP);
        assert_eq!(p.skipped.len(), 3);
        assert!(!p.closed());
    }

    #[test]
    fn panels_and_islands_nest_by_depth() {
        // two boards side by side; the left one has a cutout with an island in it
        let mut s = rect_lines(0.0, 0.0, 30.0, 30.0);
        s.extend(rect_lines(40.0, 0.0, 60.0, 30.0));
        s.extend(rect_lines(5.0, 5.0, 25.0, 25.0));
        s.extend(rect_lines(10.0, 10.0, 20.0, 20.0));
        let p = Perimeter::from_shapes(&s, DEFAULT_GAP);
        assert!(p.closed());
        assert_eq!((p.polys.len(), p.cutouts()), (3, 1));
        assert!((p.area() - (900.0 - 400.0 + 100.0 + 600.0)).abs() < 1e-9);
        assert!(p.contains_point((15.0, 15.0)) && !p.contains_point((7.0, 7.0)) && p.contains_point((2.0, 2.0)) && p.contains_point((50.0, 15.0)) && !p.contains_point((35.0, 15.0)));
    }

    fn sq(x0: f64, y0: f64, x1: f64, y1: f64) -> Vec<P> {
        vec![(x0, y0), (x1, y0), (x1, y1), (x0, y1)]
    }

    #[test]
    fn ring_containment_sees_slots_and_edges() {
        let mut s = rect_lines(0.0, 0.0, 40.0, 20.0);
        // a narrow slot: a courtyard can straddle it with every corner on the board
        s.extend(rect_lines(19.5, 5.0, 20.5, 15.0));
        s.push(circle((35.0, 10.0), 0.5));
        let p = Perimeter::from_shapes(&s, DEFAULT_GAP);
        assert!(p.contains_ring(&sq(2.0, 2.0, 6.0, 4.0), 1e-6));
        assert!(!p.contains_ring(&sq(18.0, 8.0, 22.0, 12.0), 1e-6), "straddles the slot");
        assert!(!p.contains_ring(&sq(38.0, 2.0, 42.0, 4.0), 1e-6), "over the edge");
        assert!(!p.contains_ring(&sq(50.0, 2.0, 52.0, 4.0), 1e-6), "outside");
        assert!(p.contains_ring(&sq(0.0, 0.0, 4.0, 4.0), 1e-6), "flush in the corner");
        assert!(!p.contains_ring(&sq(33.0, 8.0, 37.0, 12.0), 1e-6), "around a hole");
        assert!(!p.contains_ring(&[], 1e-6));
        // the nearest edge and its outward normal
        let h = p.nearest_edge((10.0, 18.0)).unwrap();
        assert!((h.d - 2.0).abs() < 1e-9 && h.normal == (0.0, 1.0) && !h.cutout);
        assert_eq!(side_name(h.normal), "S");
        let h = p.nearest_edge((21.0, 10.0)).unwrap();
        assert!(h.cutout && (h.d - 0.5).abs() < 1e-9 && h.normal == (-1.0, 0.0), "{h:?}");
        assert_eq!((side_name((1.0, 0.0)), side_name((-1.0, 0.2)), side_name((0.0, -1.0))), ("E", "W", "N"));
        assert!(Perimeter::default().nearest_edge((0.0, 0.0)).is_none());
    }

    fn fp(r: &str, lib: &str, (x, y): P, (w, h): P, rot: f64, drill: f64) -> serde_json::Value {
        json!({"ref": r, "lib_id": lib, "x": x, "y": y, "rot": rot, "side": "F", "bbox": [x - w / 2.0, y - h / 2.0, x + w / 2.0, y + h / 2.0],
               "courtyard": [{"outer": [[x - w / 2.0, y - h / 2.0], [x + w / 2.0, y - h / 2.0], [x + w / 2.0, y + h / 2.0], [x - w / 2.0, y + h / 2.0]]}],
               "pads": [{"num": "1", "net": "A", "x": x, "y": y, "w": 0.5, "h": 0.5, "layers": ["F.Cu"], "drill": drill}]})
    }

    fn model(fps: Vec<serde_json::Value>, shapes: &[EdgeShape], outline: bool) -> Model {
        serde_json::from_value(json!({
            "layers": [{"id": 0, "name": "F.Cu"}, {"id": 31, "name": "B.Cu"}], "rules": {}, "netclasses": {}, "nets": {"A": {}},
            "outline": if outline { json!([{"outer": [[0, 0], [50, 0], [50, 30], [0, 30]], "holes": []}]) } else { json!([]) },
            "outline_bbox": [0, 0, 50, 30], "edge_shapes": shapes, "footprints": fps
        }))
        .unwrap()
    }

    #[test]
    fn edge_connectors_by_table_and_by_reach() {
        let shapes = rect_lines(0.0, 0.0, 50.0, 30.0);
        let m = model(
            vec![
                fp("J1", "Conn:USB_C_Receptacle_X", (25.0, 27.5), (9.0, 7.0), 0.0, 0.0), // overhangs the south edge by 1 mm
                fp("J2", "Conn:PinHeader", (3.0, 15.0), (5.0, 10.0), 0.0, 1.0),          // 0.5 mm from the west edge, through-hole
                fp("J3", "Conn:PinHeader", (25.0, 10.0), (5.0, 5.0), 0.0, 1.0),          // mid-board: not an edge part
                fp("R1", "R:R_0402", (49.0, 5.0), (1.0, 0.5), 0.0, 0.0),                 // at the edge, not a connector
                fp("U9", "Conn:RJ45_Thing", (45.0, 3.0), (8.0, 6.0), 180.0, 0.0),        // named by the table, wrong way round
                fp("J8", "Conn:Wide", (25.0, 27.0), (46.0, 12.0), 0.0, 1.0),             // 3 mm over the south edge; its inside corners are only 2 mm from the side edges
            ],
            &shapes,
            true,
        );
        let mut cfg = crate::config::Config::default();
        cfg.edge_footprints.insert("USB_C_Receptacle_.*".into(), json!({"mate": [0, 1], "face": "fab"}));
        cfg.edge_footprints.insert("RJ45_.*".into(), json!({"mate": [0, -1]}));
        let ep = EdgeParams::new(&cfg).unwrap();
        let per = Perimeter::detect(&m, ep.gap);
        assert_eq!(per.source, "edge-shapes");
        let parts = edge_parts(&m, &per, &ep);
        let by: std::collections::BTreeMap<&str, &EdgePart> = parts.iter().map(|e| (e.reference.as_str(), e)).collect();
        assert_eq!(by.keys().cloned().collect::<Vec<_>>(), ["J1", "J2", "J8", "U9"]);
        assert_eq!(by["J8"].side, "S");
        assert!((by["J8"].gap + 3.0).abs() < 1e-9, "overhang {}", by["J8"].gap);
        let j1 = by["J1"];
        assert_eq!((j1.source, j1.side, j1.faces_out, j1.through_hole), ("table", "S", Some(true), false));
        assert!((j1.gap + 1.0).abs() < 1e-9, "overhang {}", j1.gap);
        let j2 = by["J2"];
        assert_eq!((j2.source, j2.side, j2.faces_out, j2.through_hole), ("auto", "W", None, true));
        assert!((j2.gap - 0.5).abs() < 1e-9);
        // rotated 180 degrees, its mating vector (0, -1) points south while it sits on the north edge
        assert_eq!((by["U9"].side, by["U9"].faces_out), ("N", Some(false)));
        // sliding keeps only the part along the edge, and stops at the ends of the edge segment
        let sl = j1.slide((2.0, 3.0));
        assert!((sl.0 - 2.0).abs() < 1e-12 && sl.1.abs() < 1e-12, "{sl:?}");
        let ring = sq(20.5, 24.0, 29.5, 31.0);
        assert!(j1.on_segment(&ring, (10.0, 0.0)) && !j1.on_segment(&ring, (25.0, 0.0)));
        // bad settings are errors
        cfg.perimeter.gap = Some(-1.0);
        assert!(EdgeParams::new(&cfg).is_err());
        cfg.perimeter.gap = None;
        cfg.edge_footprints.insert("(".into(), json!({}));
        assert!(EdgeParams::new(&cfg).is_err());
    }

    #[test]
    fn usage_and_fallbacks() {
        let shapes = rect_lines(0.0, 0.0, 50.0, 30.0);
        let mut fps = vec![fp("U1", "x", (10.0, 10.0), (10.0, 10.0), 0.0, 0.0), fp("U2", "x", (30.0, 20.0), (10.0, 5.0), 0.0, 0.0)];
        fps[1]["side"] = json!("B");
        let m = model(fps.clone(), &shapes, true);
        let per = Perimeter::detect(&m, DEFAULT_GAP);
        let u = usage(&m, &per);
        assert_eq!((u.board_area, u.parts_area_front, u.parts_area_back), (1500.0, 100.0, 50.0));
        assert!((u.fill_front - 100.0 / 1500.0).abs() < 1e-12 && (u.free_back - 1450.0).abs() < 1e-9);
        assert_eq!(u.parts_bbox, [5.0, 5.0, 35.0, 22.5]);
        assert!((u.bbox_fill - 30.0 * 17.5 / 1500.0).abs() < 1e-12);
        // an older model (no edge shapes): KiCad's outline
        let old = model(fps.clone(), &[], true);
        let per = Perimeter::detect(&old, DEFAULT_GAP);
        assert_eq!((per.source.as_str(), per.closed()), ("kicad-outline", true));
        assert!(matches!(with_outline(&old, &per), std::borrow::Cow::Borrowed(_)));
        // KiCad could not close it (no outline in the model) but the detector bridges the gap: the stages get it
        let mut gappy = rect_lines(0.0, 0.0, 50.0, 30.0);
        gappy[0] = line((0.03, 0.0), (50.0, 0.0));
        let g = model(fps.clone(), &gappy, false);
        let per = Perimeter::detect(&g, DEFAULT_GAP);
        assert!(per.closed() && per.bridged == 1);
        let w = with_outline(&g, &per);
        assert_eq!(w.outline.len(), 1);
        assert_eq!(w.outline_bbox, [0.0, 0.0, 50.0, 30.0]);
        assert!(g.outline.is_empty(), "the model itself is not changed");
        // nothing anywhere
        let none = model(fps, &[], false);
        let per = Perimeter::detect(&none, DEFAULT_GAP);
        assert_eq!((per.source.as_str(), per.closed()), ("none", false));
        assert_eq!(usage(&none, &per).board_area, 0.0);
        assert!(edge_parts(&none, &per, &EdgeParams::new(&crate::config::Config::default()).unwrap()).is_empty());
    }

    #[test]
    fn edge_shapes_survive_a_json_round_trip_and_stay_out_of_the_hash() {
        let m = model(vec![], &[circle((5.0, 5.0), 2.0), line((0.0, 0.0), (1.0, 0.0))], true);
        let j = serde_json::to_string(&m).unwrap();
        let back: Model = serde_json::from_str(&j).unwrap();
        assert_eq!(back.edge_shapes, m.edge_shapes);
        let mut bare = m.clone();
        bare.edge_shapes.clear();
        assert!(!serde_json::to_string(&bare).unwrap().contains("edge_shapes"));
        assert_eq!(crate::zoo::board::content_hash(&bare), crate::zoo::board::content_hash(&m));
    }
}
