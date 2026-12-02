//! Geometry (port of kopt/geom.py) plus the exact distance kernel used by the obstacle model
//! (port of the shapely calls in kopt/obstacles.py: distance between points, segments and polygons).
//!
//! Coordinates are mm f64. KiCad's internal unit is 1 nm, so coordinates handed to a board or a lattice are
//! snapped with [`snap`] (lesson: float noise lost exact-fit slots).

pub const IU_PER_MM: f64 = 1_000_000.0;
pub const EPS: f64 = 1e-9;

pub type P = (f64, f64);

pub fn snap(v: f64) -> f64 {
    (v * IU_PER_MM).round() / IU_PER_MM
}

pub fn snap_pt(p: P) -> P {
    (snap(p.0), snap(p.1))
}

pub fn dist(a: P, b: P) -> f64 {
    ((a.0 - b.0).powi(2) + (a.1 - b.1).powi(2)).sqrt()
}

/// Distance from point p to segment ab.
pub fn pseg(p: P, a: P, b: P) -> f64 {
    let (dx, dy) = (b.0 - a.0, b.1 - a.1);
    let l2 = dx * dx + dy * dy;
    if l2 < EPS * EPS {
        return dist(p, a);
    }
    let t = (((p.0 - a.0) * dx + (p.1 - a.1) * dy) / l2).clamp(0.0, 1.0);
    dist(p, (a.0 + t * dx, a.1 + t * dy))
}

/// Side of c relative to the line ab: 0 when c lies within `EPS` (1e-9 mm, far below KiCad's 1 nm) of the line,
/// so the answer does not depend on the order of the points (an absolute epsilon on the cross product did: its
/// rounding noise, ~1e-14 at board coordinates, decided the sign for collinear points).
fn orient(a: P, b: P, c: P) -> i32 {
    let v = (b.0 - a.0) * (c.1 - a.1) - (b.1 - a.1) * (c.0 - a.0);
    // |v| = |ab| x distance(c, line ab); for a degenerate ab use the other lengths as the scale
    let scale = dist(a, b).max(dist(a, c).min(dist(b, c))).max(EPS);
    if v.abs() < EPS * scale {
        0
    } else if v > 0.0 {
        1
    } else {
        -1
    }
}

fn on_seg(p: P, q: P, r: P) -> bool {
    q.0 >= p.0.min(r.0) - EPS && q.0 <= p.0.max(r.0) + EPS && q.1 >= p.1.min(r.1) - EPS && q.1 <= p.1.max(r.1) + EPS
}

pub fn segs_cross(a: P, b: P, c: P, d: P) -> bool {
    let (o1, o2, o3, o4) = (orient(a, b, c), orient(a, b, d), orient(c, d, a), orient(c, d, b));
    // a proper crossing needs strict sides; a point on (within EPS of) the other line is the touching case below
    // (with `!=`, one zero and one sign on each side made two disjoint collinear pieces "cross")
    if o1 * o2 < 0 && o3 * o4 < 0 {
        return true;
    }
    (o1 == 0 && on_seg(a, c, b)) || (o2 == 0 && on_seg(a, d, b)) || (o3 == 0 && on_seg(c, a, d)) || (o4 == 0 && on_seg(c, b, d))
}

/// Distance between segments ab and cd.
pub fn segseg(a: P, b: P, c: P, d: P) -> f64 {
    if segs_cross(a, b, c, d) {
        return 0.0;
    }
    pseg(a, c, d).min(pseg(b, c, d)).min(pseg(c, a, b)).min(pseg(d, a, b))
}

pub fn rectseg(rect: (f64, f64, f64, f64), a: P, b: P) -> f64 {
    let (x0, y0, x1, y1) = rect;
    if x0 <= a.0 && a.0 <= x1 && y0 <= a.1 && a.1 <= y1 {
        return 0.0;
    }
    let c = [(x0, y0), (x1, y0), (x1, y1), (x0, y1)];
    (0..4).map(|i| segseg(a, b, c[i], c[(i + 1) % 4])).fold(f64::INFINITY, f64::min)
}

pub fn polyline_length(pts: &[P]) -> f64 {
    pts.windows(2).map(|w| dist(w[0], w[1])).sum()
}

pub fn direction(a: P, b: P) -> Option<(f64, f64)> {
    let (dx, dy) = (b.0 - a.0, b.1 - a.1);
    let l = (dx * dx + dy * dy).sqrt();
    if l < 1e-9 {
        return None;
    }
    let r = |v: f64| (v * 1e6).round() / 1e6;
    Some((r(dx / l), r(dy / l)))
}

/// Drop repeated points and interior points of straight same-direction runs (reversals are kept).
pub fn merge_collinear(pts: &[P]) -> Vec<P> {
    let tol = 1e-6;
    let mut out: Vec<P> = vec![pts[0]];
    for &p in &pts[1..] {
        if dist(p, *out.last().unwrap()) < tol {
            continue;
        }
        if out.len() >= 2 {
            let (a, b) = (out[out.len() - 2], out[out.len() - 1]);
            let cross = (b.0 - a.0) * (p.1 - a.1) - (b.1 - a.1) * (p.0 - a.0);
            let dot = (b.0 - a.0) * (p.0 - b.0) + (b.1 - a.1) * (p.1 - b.1);
            if cross.abs() < tol && dot > 0.0 {
                *out.last_mut().unwrap() = p;
                continue;
            }
        }
        out.push(p);
    }
    out
}

pub fn bends(pts: &[P]) -> usize {
    let d: Vec<(f64, f64)> = pts.windows(2).filter_map(|w| direction(w[0], w[1])).collect();
    d.windows(2).filter(|w| w[0] != w[1]).count()
}

/// Shortest 0/45/90 deg path a->b: one diagonal and one orthogonal leg.
pub fn path45(a: P, b: P, diag_first: bool) -> Vec<P> {
    let (dx, dy) = (b.0 - a.0, b.1 - a.1);
    let m = dx.abs().min(dy.abs());
    let (sx, sy) = (dx.signum(), dy.signum());
    if m < EPS || (dx.abs() - dy.abs()).abs() < EPS {
        return vec![a, b];
    }
    let mid = if diag_first { (a.0 + sx * m, a.1 + sy * m) } else { (b.0 - sx * m, b.1 - sy * m) };
    vec![a, snap_pt(mid), b]
}

/// Offset a polyline by d (left of travel positive) with mitred joints.
pub fn offset_polyline(pts: &[P], d: f64) -> Vec<P> {
    if pts.len() < 2 {
        return pts.to_vec();
    }
    let norms: Vec<(f64, f64)> = pts
        .windows(2)
        .map(|w| {
            let l = dist(w[0], w[1]);
            (-(w[1].1 - w[0].1) / l, (w[1].0 - w[0].0) / l)
        })
        .collect();
    let mut out = vec![(pts[0].0 + d * norms[0].0, pts[0].1 + d * norms[0].1)];
    for i in 1..pts.len() - 1 {
        let (n1, n2) = (norms[i - 1], norms[i]);
        let (bx, by) = (n1.0 + n2.0, n1.1 + n2.1);
        let bl = (bx * bx + by * by).sqrt();
        if bl < 1e-9 {
            out.push((pts[i].0 + d * n1.0, pts[i].1 + d * n1.1));
            continue;
        }
        let (bx, by) = (bx / bl, by / bl);
        let k = d / (bx * n1.0 + by * n1.1);
        out.push((pts[i].0 + k * bx, pts[i].1 + k * by));
    }
    let n = norms[norms.len() - 1];
    let l = pts[pts.len() - 1];
    out.push((l.0 + d * n.0, l.1 + d * n.1));
    out
}

pub fn poly_area(poly: &[P]) -> f64 {
    let n = poly.len();
    let mut s = 0.0;
    for i in 0..n {
        let (a, b) = (poly[i], poly[(i + 1) % n]);
        s += a.0 * b.1 - b.0 * a.1;
    }
    s.abs() / 2.0
}

/// Rotate like KiCad: positive degrees are counter-clockwise on screen (y down).
pub fn rot_pt(p: P, deg: f64, origin: P) -> P {
    let r = deg.to_radians();
    let (c, s) = (r.cos(), r.sin());
    let (x, y) = (p.0 - origin.0, p.1 - origin.1);
    (origin.0 + x * c + y * s, origin.1 - x * s + y * c)
}

pub fn point_in_poly(p: P, poly: &[P]) -> bool {
    let n = poly.len();
    let mut inside = false;
    for i in 0..n {
        let (a, b) = (poly[i], poly[(i + 1) % n]);
        if (a.1 > p.1) != (b.1 > p.1) && p.0 < (b.0 - a.0) * (p.1 - a.1) / (b.1 - a.1 + 1e-300) + a.0 {
            inside = !inside;
        }
    }
    inside
}

// ------------------------------------------------------------------------------------------- shapes
/// A base geometry of the obstacle model: copper is (shape, radius); clearance is exact
/// `distance(a, b) - ra - rb`.
#[derive(Clone, Debug)]
pub enum Shape {
    Point(P),
    /// polyline (a track is 2 points; an arc is sampled)
    Line(Vec<P>),
    /// polygon with optional holes (outer ring, no closing duplicate)
    Poly(Vec<P>, Vec<Vec<P>>),
}

impl Shape {
    pub fn seg(a: P, b: P) -> Shape {
        if a == b {
            Shape::Point(a)
        } else {
            Shape::Line(vec![a, b])
        }
    }

    pub fn bbox(&self) -> (f64, f64, f64, f64) {
        let pts: Box<dyn Iterator<Item = &P>> = match self {
            Shape::Point(p) => Box::new(std::iter::once(p)),
            Shape::Line(v) => Box::new(v.iter()),
            Shape::Poly(v, _) => Box::new(v.iter()),
        };
        let mut b = (f64::INFINITY, f64::INFINITY, f64::NEG_INFINITY, f64::NEG_INFINITY);
        for p in pts {
            b.0 = b.0.min(p.0);
            b.1 = b.1.min(p.1);
            b.2 = b.2.max(p.0);
            b.3 = b.3.max(p.1);
        }
        b
    }

    pub fn centroid(&self) -> P {
        match self {
            Shape::Point(p) => *p,
            Shape::Line(v) | Shape::Poly(v, _) => {
                let n = v.len() as f64;
                (v.iter().map(|p| p.0).sum::<f64>() / n, v.iter().map(|p| p.1).sum::<f64>() / n)
            }
        }
    }

    fn segments(&self) -> Vec<(P, P)> {
        match self {
            Shape::Point(p) => vec![(*p, *p)],
            Shape::Line(v) => v.windows(2).map(|w| (w[0], w[1])).collect(),
            Shape::Poly(v, holes) => {
                let mut out: Vec<(P, P)> = (0..v.len()).map(|i| (v[i], v[(i + 1) % v.len()])).collect();
                for h in holes {
                    out.extend((0..h.len()).map(|i| (h[i], h[(i + 1) % h.len()])));
                }
                out
            }
        }
    }

    fn first_point(&self) -> P {
        match self {
            Shape::Point(p) => *p,
            Shape::Line(v) | Shape::Poly(v, _) => v[0],
        }
    }

    /// is p inside the area of this shape (polygons only)
    pub fn contains(&self, p: P) -> bool {
        match self {
            Shape::Poly(v, holes) => point_in_poly(p, v) && !holes.iter().any(|h| point_in_poly(p, h)),
            _ => false,
        }
    }

    /// Exact (up to float) Euclidean distance, 0 when the shapes touch or one contains the other.
    pub fn distance(&self, o: &Shape) -> f64 {
        if let Shape::Poly(..) = self {
            if self.contains(o.first_point()) {
                return 0.0;
            }
        }
        if let Shape::Poly(..) = o {
            if o.contains(self.first_point()) {
                return 0.0;
            }
        }
        let a = self.segments();
        let b = o.segments();
        let mut best = f64::INFINITY;
        for &(p, q) in &a {
            for &(r, s) in &b {
                let d = if p == q && r == s {
                    dist(p, r)
                } else if p == q {
                    pseg(p, r, s)
                } else if r == s {
                    pseg(r, p, q)
                } else {
                    segseg(p, q, r, s)
                };
                if d < best {
                    best = d;
                    if best == 0.0 {
                        return 0.0;
                    }
                }
            }
        }
        best
    }
}

// ------------------------------------------------------------------------------------------- big polygons
/// Polygons with more vertices than this are split into pieces by `split_poly` where the obstacle model takes
/// them in (`obstacles::copper_items`). Above every copper graphic of the train / heldout corpus (largest 1 061
/// vertices), so boards without such a polygon keep their exact items and outputs.
pub const BIG_POLY: usize = 2000;
/// Most vertices of a piece of `split_poly` (a clearance query against a piece costs O(piece)).
pub const POLY_PIECE: usize = 64;

/// A polygon: outer ring and holes (no closing duplicates).
pub type PolyRings = (Vec<P>, Vec<Vec<P>>);

/// Twice the signed area (positive: counter-clockwise in a y-up frame).
pub fn area2(r: &[P]) -> f64 {
    let n = r.len();
    let mut s = 0.0;
    for i in 0..n {
        let (a, b) = (r[i], r[(i + 1) % n]);
        s += a.0 * b.1 - b.0 * a.1;
    }
    s
}

#[inline]
fn axis_c(p: P, axis: usize) -> f64 {
    if axis == 0 {
        p.0
    } else {
        p.1
    }
}

/// Point of edge ab on the line `axis` = x (a and b on opposite sides): computed from the endpoints in a fixed
/// order, so both halves of a cut get the bit-identical point; its `axis` coordinate is exactly x.
fn cut_pt(a: P, b: P, axis: usize, x: f64) -> P {
    let (p, q) = if axis_c(a, axis) < axis_c(b, axis) { (a, b) } else { (b, a) };
    let o = |s: P| if axis == 0 { s.1 } else { s.0 };
    let t = (x - axis_c(p, axis)) / (axis_c(q, axis) - axis_c(p, axis));
    let v = o(p) + t * (o(q) - o(p));
    if axis == 0 {
        (x, v)
    } else {
        (v, x)
    }
}

/// The part of polygon `pg` (outer counter-clockwise, holes clockwise: the inside is left of every edge) on one
/// side of the line `axis` = x (`hi`: the side above x), as polygons of the same orientation. The inside runs of
/// the rings are joined along the line through the intervals where the line is inside the polygon; rings that do
/// not meet the line are kept whole (an outer as a new polygon, a hole in the smallest polygon around it). No
/// vertex may lie on the line. None when the crossings do not pair up (rings that are not simple).
fn clip_half(pg: &PolyRings, axis: usize, x: f64, hi: bool) -> Option<Vec<PolyRings>> {
    let inside = |p: P| if hi { axis_c(p, axis) > x } else { axis_c(p, axis) < x };
    // position along the line in the frame where the kept side is "right" and the orientation is kept
    let along = |p: P| match (axis, hi) {
        (0, true) => p.1,
        (0, false) => -p.1,
        (_, true) => -p.0,
        (_, false) => p.0,
    };
    let mut chains: Vec<Vec<P>> = vec![];
    // (along, is_enter, chain)
    let mut xs: Vec<(f64, bool, usize)> = vec![];
    let (mut free_outer, mut free_holes): (Vec<Vec<P>>, Vec<Vec<P>>) = (vec![], vec![]);
    for (ri, r) in std::iter::once(&pg.0).chain(pg.1.iter()).enumerate() {
        let n = r.len();
        if n == 0 {
            continue;
        }
        let ins: Vec<bool> = r.iter().map(|&p| inside(p)).collect();
        // start at an entering edge (outside -> inside); crossings alternate enter / exit along a ring
        let Some(first) = (0..n).find(|&i| !ins[i] && ins[(i + 1) % n]) else {
            if ins[0] {
                if ri == 0 { free_outer.push(r.clone()) } else { free_holes.push(r.clone()) }
            }
            continue;
        };
        let c0 = cut_pt(r[first], r[(first + 1) % n], axis, x);
        xs.push((along(c0), true, chains.len()));
        let mut cur: Option<Vec<P>> = Some(vec![c0]);
        for k in 1..n {
            let i = (first + k) % n;
            let j = (i + 1) % n;
            if ins[i] {
                cur.as_mut()?.push(r[i]);
            }
            if ins[i] != ins[j] {
                let c = cut_pt(r[i], r[j], axis, x);
                if ins[j] {
                    if cur.is_some() {
                        return None;
                    }
                    cur = Some(vec![c]);
                    xs.push((along(c), true, chains.len()));
                } else {
                    let mut ch = cur.take()?;
                    ch.push(c);
                    xs.push((along(c), false, chains.len()));
                    chains.push(ch);
                }
            }
        }
        if cur.is_some() {
            return None;
        }
    }
    if xs.len() != 2 * chains.len() {
        return None;
    }
    // ascending along the line the inside intervals are [enter, exit]; at a tie an exit closes the lower interval
    xs.sort_by(|a, b| a.0.total_cmp(&b.0).then(a.1.cmp(&b.1)).then(a.2.cmp(&b.2)));
    let mut next = vec![usize::MAX; chains.len()];
    for w in xs.chunks(2) {
        let (e, x_) = (w[0], w[1]);
        if !e.1 || x_.1 {
            return None;
        }
        next[x_.2] = e.2;
    }
    let mut seen = vec![false; chains.len()];
    let mut outers: Vec<Vec<P>> = vec![];
    for s in 0..chains.len() {
        if seen[s] {
            continue;
        }
        let mut ring: Vec<P> = vec![];
        let mut c = s;
        while !seen[c] {
            seen[c] = true;
            for &p in &chains[c] {
                if ring.last() != Some(&p) {
                    ring.push(p);
                }
            }
            c = next[c];
        }
        if c != s {
            return None;
        }
        while ring.len() > 1 && ring.first() == ring.last() {
            ring.pop();
        }
        outers.push(ring);
    }
    outers.extend(free_outer);
    let mut out: Vec<PolyRings> = outers.into_iter().map(|o| (o, vec![])).collect();
    for h in free_holes {
        // the smallest polygon around the hole (an island in a hole of a polygon lies in both)
        let p = h[0];
        let best = (0..out.len()).filter(|&k| point_in_poly(p, &out[k].0)).min_by(|&a, &b| area2(&out[a].0).total_cmp(&area2(&out[b].0)).then(a.cmp(&b)))?;
        out[best].1.push(h);
    }
    Some(out)
}

/// Cut coordinate of polygon `pg` on `axis`: between the two middle distinct vertex coordinates (no vertex on it).
fn cut_at(pg: &PolyRings, axis: usize) -> Option<f64> {
    let mut v: Vec<f64> = std::iter::once(&pg.0).chain(pg.1.iter()).flatten().map(|&p| axis_c(p, axis)).collect();
    v.sort_by(|a, b| a.total_cmp(b));
    v.dedup();
    if v.len() < 2 {
        return None;
    }
    let m = v.len() / 2;
    let x = v[m - 1] + (v[m] - v[m - 1]) / 2.0;
    (v[m - 1] < x && x < v[m]).then_some(x)
}

fn nverts(pg: &PolyRings) -> usize {
    pg.0.len() + pg.1.iter().map(|h| h.len()).sum::<usize>()
}

/// Pieces of the polygon `ring` (no holes): `split_polys` of the ring, checked against the ring's own even-odd
/// containment. None (keep the ring whole) when the ring is not simple (a self-intersecting ring: simplify it
/// first, `obstacles::big_poly_pieces`) or the check fails.
pub fn split_poly(ring: &[P], max_v: usize) -> Option<Vec<PolyRings>> {
    split_polys(&[(ring.to_vec(), vec![])], max_v, &|p| point_in_poly(p, ring))
}

/// Pieces of the polygons `pgs` (simple rings, any orientation; holes inside their outer) with at most `max_v`
/// vertices each (outer counter-clockwise, holes clockwise; a piece may be degenerate where a ring has zero-width
/// parts): recursive cuts at the median vertex coordinate of the longer bbox side. The union of the pieces is the
/// polygon set: a point is inside it iff it is inside a piece, and the boundary of every piece lies in the closed
/// polygon, so `distance` to the nearest piece is the distance to the polygon (up to the rounding of the cut
/// points, ~1e-15 mm). None when a cut does not pair up, the areas differ, or the pieces disagree with
/// `reference` (the containment the pieces must reproduce) on a lattice of sample points.
pub fn split_polys(pgs: &[PolyRings], max_v: usize, reference: &dyn Fn(P) -> bool) -> Option<Vec<PolyRings>> {
    let mut stack: Vec<(PolyRings, usize)> = vec![];
    let mut a0 = 0.0;
    let mut bb = (f64::INFINITY, f64::INFINITY, f64::NEG_INFINITY, f64::NEG_INFINITY);
    for (o, hs) in pgs.iter().rev() {
        if o.len() < 3 {
            return None;
        }
        let mut o = o.clone();
        if area2(&o) < 0.0 {
            o.reverse();
        }
        let hs: Vec<Vec<P>> = hs.iter().filter(|h| h.len() >= 3).map(|h| {
            let mut h = h.clone();
            if area2(&h) > 0.0 {
                h.reverse();
            }
            h
        }).collect();
        a0 += area2(&o) + hs.iter().map(|h| area2(h)).sum::<f64>();
        let b = bbox_of(&o);
        bb = (bb.0.min(b.0), bb.1.min(b.1), bb.2.max(b.2), bb.3.max(b.3));
        stack.push(((o, hs), 0));
    }
    if !(a0 > 0.0) || !a0.is_finite() {
        return None;
    }
    let mut out: Vec<PolyRings> = vec![];
    while let Some((pg, depth)) = stack.pop() {
        if nverts(&pg) <= max_v.max(4) || depth >= 64 {
            out.push(pg);
            continue;
        }
        let (x0, y0, x1, y1) = bbox_of(&pg.0);
        let long = if x1 - x0 >= y1 - y0 { 0 } else { 1 };
        let Some((axis, x)) = [long, 1 - long].into_iter().find_map(|a| cut_at(&pg, a).map(|x| (a, x))) else {
            out.push(pg);
            continue;
        };
        let lo = clip_half(&pg, axis, x, false)?;
        let hi = clip_half(&pg, axis, x, true)?;
        for p in hi.into_iter().rev().chain(lo.into_iter().rev()) {
            stack.push((p, depth + 1));
        }
    }
    // the pieces must tile the polygons: equal area, and the reference containment on a lattice of sample points
    let sum: f64 = out.iter().map(|(o, hs)| area2(o) + hs.iter().map(|h| area2(h)).sum::<f64>()).sum();
    if (sum - a0).abs() > 1e-9 * a0 + 1e-12 {
        return None;
    }
    let (x0, y0, x1, y1) = bb;
    let k = 32;
    let boxes: Vec<(f64, f64, f64, f64)> = out.iter().map(|p| bbox_of(&p.0)).collect();
    for j in 0..k {
        for i in 0..k {
            let p = (x0 + (x1 - x0) * (i as f64 + 0.5) / k as f64, y0 + (y1 - y0) * (j as f64 + 0.37) / k as f64);
            let got = out.iter().zip(&boxes).any(|((o, hs), b)| {
                p.0 >= b.0 && p.0 <= b.2 && p.1 >= b.1 && p.1 <= b.3 && point_in_poly(p, o) && !hs.iter().any(|h| point_in_poly(p, h))
            });
            if reference(p) != got {
                return None;
            }
        }
    }
    Some(out)
}

pub fn bbox_of(points: &[P]) -> (f64, f64, f64, f64) {
    Shape::Line(points.to_vec()).bbox()
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Nearly collinear segments with a gap between them do not "cross", in any point order (regression: the
    /// absolute 1e-15 orientation epsilon let rounding noise of order 1e-14 decide, which gave distance 0 for one
    /// order and the true gap for another; seen as false guard drops on hackrf). Shallow true crossings still cross.
    #[test]
    fn near_collinear_segments_are_order_independent() {
        let mut rng = 0x9E37_79B9_7F4A_7C15u64;
        let mut rnd = || {
            rng ^= rng << 13;
            rng ^= rng >> 7;
            rng ^= rng << 17;
            (rng >> 11) as f64 / (1u64 << 53) as f64
        };
        let mut bad = 0;
        for _ in 0..20000 {
            let (ox, oy) = (snap(50.0 + 150.0 * rnd()), snap(50.0 + 150.0 * rnd()));
            let th = rnd() * std::f64::consts::TAU;
            let (ux, uy) = (th.cos(), th.sin());
            let (l1, gap, l2) = (0.05 + 3.0 * rnd(), 0.01 + 0.5 * rnd(), 0.05 + 3.0 * rnd());
            let off = if rnd() < 0.5 { 0.0 } else { (rnd() - 0.5) * 2e-7 }; // none or sub-nm: still collinear for copper
            let sn = rnd() < 0.5;
            let pt = |t: f64, o: f64| { let q = (ox + t * ux - o * uy, oy + t * uy + o * ux); if sn { (snap(q.0), snap(q.1)) } else { q } };
            let (a, b, c, d) = (pt(0.0, 0.0), pt(l1, 0.0), pt(l1 + gap, off), pt(l1 + gap + l2, off));
            let want = dist(b, c);
            for (p, q, r, s2) in [(a, b, c, d), (b, a, c, d), (a, b, d, c), (b, a, d, c), (c, d, a, b), (d, c, b, a)] {
                let got = segseg(p, q, r, s2);
                if (got - want).abs() > 1e-6 {
                    bad += 1;
                }
            }
            // a shallow true crossing (1 um over the segment length) is still a crossing
            let (e, f) = (pt(0.2 * l1, -1e-3), pt(0.8 * l1, 1e-3));
            assert_eq!(segseg(a, b, e, f), 0.0);
            assert_eq!(segseg(f, e, b, a), 0.0);
        }
        assert_eq!(bad, 0, "{bad} nearly collinear pairs got a wrong distance");
    }

    #[test]
    fn segseg_and_merge() {
        assert_eq!(segseg((0., 0.), (1., 0.), (0., 1.), (1., 1.)), 1.0);
        assert_eq!(segseg((0., 0.), (2., 2.), (0., 2.), (2., 0.)), 0.0);
        assert!((pseg((1., 1.), (0., 0.), (2., 0.)) - 1.0).abs() < 1e-12);
        assert_eq!(
            merge_collinear(&[(0., 0.), (1., 0.), (2., 0.), (2., 1.), (2., 2.)]),
            vec![(0., 0.), (2., 0.), (2., 2.)]
        );
        assert_eq!(merge_collinear(&[(0., 0.), (2., 0.), (1., 0.)]), vec![(0., 0.), (2., 0.), (1., 0.)]);
        assert_eq!(bends(&[(0., 0.), (1., 0.), (2., 1.), (2., 3.)]), 2);
        assert_eq!(snap(0.1 + 0.2), 0.3);
    }

    #[test]
    fn path45_offset() {
        assert_eq!(path45((0., 0.), (3., 1.), true), vec![(0., 0.), (1.0, 1.0), (3., 1.)]);
        let o = offset_polyline(&[(0., 0.), (1., 0.), (2., 1.)], 0.1);
        assert!((o[0].1 - 0.1).abs() < 1e-12);
    }

    fn xs(seed: u64) -> impl FnMut() -> f64 {
        let mut rng = seed;
        move || {
            rng ^= rng << 13;
            rng ^= rng >> 7;
            rng ^= rng << 17;
            (rng >> 11) as f64 / (1u64 << 53) as f64
        }
    }

    /// Test rings: a star with `n` spikes, a thin serpentine band (the `make_graphic_stress.py` shape), a comb, a
    /// ring with a zero-width slit to a hole (KiCad fractured polygon), all snapped to nm.
    fn test_rings(n: usize) -> Vec<Vec<P>> {
        let mut rnd = xs(0x2545_F491_4F6C_DD1D);
        let mut out = vec![];
        let star: Vec<P> = (0..n).map(|i| {
            let t = std::f64::consts::TAU * i as f64 / n as f64;
            let r = 20.0 + 15.0 * rnd() + if i % 2 == 0 { 5.0 } else { 0.0 };
            snap_pt((50.0 + r * t.cos(), 40.0 + r * t.sin()))
        }).collect();
        out.push(star);
        let (x0, y0, x1, y1) = (1.0, 1.0, 38.0, 60.0);
        let per = 2.0 * (x1 - x0) + 2.0 * (y1 - y0);
        let at = |t: f64| -> (P, P) {
            if t < x1 - x0 { return ((x0 + t, y0), (0.0, 1.0)); }
            let t = t - (x1 - x0);
            if t < y1 - y0 { return ((x1, y0 + t), (-1.0, 0.0)); }
            let t = t - (y1 - y0);
            if t < x1 - x0 { return ((x1 - t, y1), (0.0, -1.0)); }
            let t = t - (x1 - x0);
            ((x0, y1 - t), (1.0, 0.0))
        };
        let (mut o, mut inn) = (vec![], vec![]);
        for i in 0..n / 2 {
            let t = per * i as f64 / (n / 2) as f64;
            let ((px, py), (nx, ny)) = at(t);
            let s = 0.1 * (std::f64::consts::TAU * t / 0.4).sin() + 0.1;
            o.push(snap_pt((px + nx * s, py + ny * s)));
            inn.push(snap_pt((px + nx * (s + 0.15), py + ny * (s + 0.15))));
        }
        inn.reverse();
        o.extend(inn);
        out.push(o);
        // comb: teeth down from a bar, with many vertices on each tooth edge
        let mut comb = vec![(0.0, 0.0)];
        let teeth = n / 40;
        for k in 0..teeth {
            let xa = 1.0 + 2.0 * k as f64;
            for m in 0..=9 { comb.push(snap_pt((xa, 1.0 + m as f64))); }
            for m in (0..=9).rev() { comb.push(snap_pt((xa + 1.0, 1.0 + m as f64 + 0.05 * rnd()))); }
        }
        comb.push((2.0 * teeth as f64 + 1.0, 0.0));
        comb.reverse(); // clockwise too
        out.push(comb);
        // square 0..30 with a square hole 10..20 joined by a zero-width slit at y = 15, densified
        let dens = |a: P, b: P, k: usize| -> Vec<P> { (0..k).map(|i| snap_pt((a.0 + (b.0 - a.0) * i as f64 / k as f64, a.1 + (b.1 - a.1) * i as f64 / k as f64))).collect() };
        let k = n / 8;
        let mut sl = vec![];
        for (a, b) in [((0.0, 15.0), (0.0, 0.0)), ((0.0, 0.0), (30.0, 0.0)), ((30.0, 0.0), (30.0, 30.0)), ((30.0, 30.0), (0.0, 30.0)), ((0.0, 30.0), (0.0, 15.0)),
                       ((0.0, 15.0), (10.0, 15.0)), ((10.0, 15.0), (10.0, 20.0)), ((10.0, 20.0), (20.0, 20.0)), ((20.0, 20.0), (20.0, 10.0)), ((20.0, 10.0), (10.0, 10.0)), ((10.0, 10.0), (10.0, 15.0)), ((10.0, 15.0), (0.0, 15.0))] {
            sl.extend(dens(a, b, k));
        }
        out.push(sl);
        out
    }

    /// `split_poly` is exact: pieces of at most POLY_PIECE vertices (+ cut points), the same containment and the
    /// same distance (to 1e-9 mm) as the whole ring for random points and segments near and far, inside and out.
    #[test]
    fn split_poly_is_exact() {
        let mut rnd = xs(0x9E37_79B9_7F4A_7C15);
        for (ri, ring) in test_rings(4000).into_iter().enumerate() {
            let pieces = split_poly(&ring, POLY_PIECE).unwrap_or_else(|| panic!("ring {ri} refused"));
            assert!(pieces.len() > 10, "ring {ri}: {} pieces", pieces.len());
            assert!(pieces.iter().all(|p| nverts(p) <= 3 * POLY_PIECE), "ring {ri}: max {}", pieces.iter().map(nverts).max().unwrap());
            let whole = Shape::Poly(ring.clone(), vec![]);
            let ps: Vec<Shape> = pieces.iter().map(|p| Shape::Poly(p.0.clone(), p.1.clone())).collect();
            let (x0, y0, x1, y1) = bbox_of(&ring);
            let mut inside = 0;
            for q in 0..6000 {
                let p0 = if q % 2 == 0 {
                    (x0 - 2.0 + (x1 - x0 + 4.0) * rnd(), y0 - 2.0 + (y1 - y0 + 4.0) * rnd())
                } else {
                    // near a vertex of the ring: within 0.3 mm of the boundary
                    let v = ring[(rnd() * ring.len() as f64) as usize % ring.len()];
                    (v.0 + 0.6 * (rnd() - 0.5), v.1 + 0.6 * (rnd() - 0.5))
                };
                let th = rnd() * std::f64::consts::TAU;
                let l = if q % 3 == 0 { 0.0 } else { 0.05 + 1.0 * rnd() };
                let s = if l == 0.0 { Shape::Point(p0) } else { Shape::seg(p0, (p0.0 + l * th.cos(), p0.1 + l * th.sin())) };
                let want = whole.distance(&s);
                let got = ps.iter().map(|p| p.distance(&s)).fold(f64::INFINITY, f64::min);
                assert!((want - got).abs() < 1e-9, "ring {ri} query {q}: {want} vs {got} ({s:?})");
                if l == 0.0 {
                    let a = whole.contains(p0);
                    assert_eq!(a, ps.iter().any(|p| p.contains(p0)), "ring {ri}: containment of {p0:?}");
                    inside += a as usize;
                }
            }
            assert!(inside > 20, "ring {ri}: only {inside} inside samples");
        }
        // small or degenerate rings are not split
        assert!(split_poly(&[(0.0, 0.0), (1.0, 0.0)], 64).is_none());
        assert!(split_poly(&[(0.0, 0.0), (1.0, 0.0), (2.0, 0.0)], 64).is_none());
        // a self-intersecting ring (a bow tie, densified) is refused, not split wrongly
        let mut bow = vec![];
        for (a, b) in [((0.0, 0.0), (10.0, 10.0)), ((10.0, 10.0), (10.0, 0.0)), ((10.0, 0.0), (0.0, 10.0)), ((0.0, 10.0), (0.0, 0.0))] {
            for i in 0..500 {
                let t = i as f64 / 500.0;
                bow.push(((a.0 + (b.0 - a.0) * t) + 1e-4 * (i % 3) as f64, a.1 + (b.1 - a.1) * t));
            }
        }
        if let Some(p) = split_poly(&bow, 64) {
            // if accepted, it must still be exact
            let whole = Shape::Poly(bow.clone(), vec![]);
            for q in 0..2000 {
                let pt = (-1.0 + 12.0 * rnd(), -1.0 + 12.0 * rnd());
                let got = p.iter().map(|r| Shape::Poly(r.0.clone(), r.1.clone()).distance(&Shape::Point(pt))).fold(f64::INFINITY, f64::min);
                assert!((whole.distance(&Shape::Point(pt)) - got).abs() < 1e-9, "bow tie query {q}");
            }
        }
    }

    #[test]
    fn shape_distances() {
        let sq = Shape::Poly(vec![(0., 0.), (1., 0.), (1., 1.), (0., 1.)], vec![]);
        assert_eq!(sq.distance(&Shape::Point((0.5, 0.5))), 0.0);
        assert!((sq.distance(&Shape::Point((2., 0.5))) - 1.0).abs() < 1e-12);
        assert!((sq.distance(&Shape::seg((3., -1.), (3., 2.))) - 2.0).abs() < 1e-12);
        assert_eq!(sq.distance(&Shape::seg((-1., 0.5), (2., 0.5))), 0.0);
        let sq2 = Shape::Poly(vec![(2., 0.), (3., 0.), (3., 1.), (2., 1.)], vec![]);
        assert!((sq.distance(&sq2) - 1.0).abs() < 1e-12);
        assert_eq!(rot_pt((1., 0.), 90., (0., 0.)).1.round(), -1.0);
    }
}
