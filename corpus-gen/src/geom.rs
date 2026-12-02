//! Planar geometry for the generators and the built-in clearance checker. Coordinates in mm, y down (KiCad).

pub type P = (f64, f64);

/// snap to the 1 nm board grid, as `kopt.model.extract` does
pub fn snap(v: f64) -> f64 {
    let r = (v * 1e6).round() / 1e6;
    if r == 0.0 {
        0.0
    } else {
        r
    }
}
pub fn snapp(p: P) -> P {
    (snap(p.0), snap(p.1))
}

/// KiCad's RotatePoint: positive angles turn counter-clockwise on screen (y down)
pub fn rot(p: P, deg: f64) -> P {
    if deg == 0.0 {
        return p;
    }
    let a = deg.to_radians();
    let (s, c) = a.sin_cos();
    let (x, y) = p;
    let r = (x * c + y * s, -x * s + y * c);
    // keep right angles exact
    let q = |v: f64| if (v - v.round()).abs() < 1e-12 { v.round() } else { v };
    (q(r.0 * 1e9) / 1e9, q(r.1 * 1e9) / 1e9)
}

pub fn add(a: P, b: P) -> P {
    (a.0 + b.0, a.1 + b.1)
}
pub fn sub(a: P, b: P) -> P {
    (a.0 - b.0, a.1 - b.1)
}
fn dot(a: P, b: P) -> f64 {
    a.0 * b.0 + a.1 * b.1
}
fn cross(a: P, b: P) -> f64 {
    a.0 * b.1 - a.1 * b.0
}
pub fn dist(a: P, b: P) -> f64 {
    ((a.0 - b.0).powi(2) + (a.1 - b.1).powi(2)).sqrt()
}

pub fn point_seg(p: P, a: P, b: P) -> f64 {
    let ab = sub(b, a);
    let l2 = dot(ab, ab);
    if l2 == 0.0 {
        return dist(p, a);
    }
    let t = (dot(sub(p, a), ab) / l2).clamp(0.0, 1.0);
    dist(p, (a.0 + ab.0 * t, a.1 + ab.1 * t))
}

fn orient(a: P, b: P, c: P) -> f64 {
    cross(sub(b, a), sub(c, a))
}

pub fn segs_intersect(a: P, b: P, c: P, d: P) -> bool {
    let d1 = orient(c, d, a);
    let d2 = orient(c, d, b);
    let d3 = orient(a, b, c);
    let d4 = orient(a, b, d);
    if ((d1 > 0.0 && d2 < 0.0) || (d1 < 0.0 && d2 > 0.0)) && ((d3 > 0.0 && d4 < 0.0) || (d3 < 0.0 && d4 > 0.0)) {
        return true;
    }
    let on = |p: P, q: P, r: P| point_seg(r, p, q) < 1e-12;
    on(c, d, a) || on(c, d, b) || on(a, b, c) || on(a, b, d)
}

pub fn seg_seg(a: P, b: P, c: P, d: P) -> f64 {
    if segs_intersect(a, b, c, d) {
        return 0.0;
    }
    point_seg(a, c, d).min(point_seg(b, c, d)).min(point_seg(c, a, b)).min(point_seg(d, a, b))
}

pub fn point_in_poly(p: P, poly: &[P]) -> bool {
    let mut inside = false;
    let n = poly.len();
    let mut j = n.wrapping_sub(1);
    for i in 0..n {
        let (xi, yi) = poly[i];
        let (xj, yj) = poly[j];
        if (yi > p.1) != (yj > p.1) && p.0 < (xj - xi) * (p.1 - yi) / (yj - yi) + xi {
            inside = !inside;
        }
        j = i;
    }
    inside
}

/// distance from a segment to a polygon (0 when it touches or enters it)
pub fn seg_poly(a: P, b: P, poly: &[P]) -> f64 {
    if point_in_poly(a, poly) || point_in_poly(b, poly) {
        return 0.0;
    }
    let mut d = f64::INFINITY;
    for i in 0..poly.len() {
        let c = poly[i];
        let e = poly[(i + 1) % poly.len()];
        d = d.min(seg_seg(a, b, c, e));
        if d == 0.0 {
            return 0.0;
        }
    }
    d
}

pub fn poly_poly(p: &[P], q: &[P]) -> f64 {
    if p.iter().any(|&v| point_in_poly(v, q)) || q.iter().any(|&v| point_in_poly(v, p)) {
        return 0.0;
    }
    let mut d = f64::INFINITY;
    for i in 0..p.len() {
        d = d.min(seg_poly(p[i], p[(i + 1) % p.len()], q));
        if d == 0.0 {
            return 0.0;
        }
    }
    d
}

pub fn bbox(pts: &[P]) -> [f64; 4] {
    let mut b = [f64::INFINITY, f64::INFINITY, f64::NEG_INFINITY, f64::NEG_INFINITY];
    for &(x, y) in pts {
        b[0] = b[0].min(x);
        b[1] = b[1].min(y);
        b[2] = b[2].max(x);
        b[3] = b[3].max(y);
    }
    b
}

/// segments KiCad uses for a circle of radius r with max error `err` (ERROR_OUTSIDE)
pub fn circle_segs(r: f64, err: f64) -> usize {
    if r <= err {
        return 8;
    }
    let n = (std::f64::consts::PI / (1.0 - err / r).acos()).ceil() as usize;
    let n = n.max(8);
    (n + 3) / 4 * 4
}

/// circle polygon with its vertices outside the circle (the polygon contains the circle)
pub fn circle_poly(c: P, r: f64, n: usize) -> Vec<P> {
    let ro = r / (std::f64::consts::PI / n as f64).cos();
    (0..n)
        .map(|k| {
            let a = (k as f64 + 0.5) * std::f64::consts::TAU / n as f64;
            (c.0 + ro * a.cos(), c.1 + ro * a.sin())
        })
        .collect()
}

pub fn convex_hull(mut pts: Vec<P>) -> Vec<P> {
    pts.sort_by(|a, b| a.partial_cmp(b).unwrap());
    pts.dedup_by(|a, b| (a.0 - b.0).abs() < 1e-12 && (a.1 - b.1).abs() < 1e-12);
    if pts.len() < 3 {
        return pts;
    }
    let mut lo: Vec<P> = vec![];
    for &p in &pts {
        while lo.len() >= 2 && orient(lo[lo.len() - 2], lo[lo.len() - 1], p) <= 0.0 {
            lo.pop();
        }
        lo.push(p);
    }
    let mut hi: Vec<P> = vec![];
    for &p in pts.iter().rev() {
        while hi.len() >= 2 && orient(hi[hi.len() - 2], hi[hi.len() - 1], p) <= 0.0 {
            hi.pop();
        }
        hi.push(p);
    }
    lo.pop();
    hi.pop();
    lo.extend(hi);
    lo
}

/// convex polygon grown by `c` (contains the exact Minkowski sum)
pub fn buffer_convex(poly: &[P], c: f64) -> Vec<P> {
    if c <= 0.0 {
        return poly.to_vec();
    }
    let mut pts = vec![];
    for &v in poly {
        pts.extend(circle_poly(v, c, 16));
    }
    convex_hull(pts)
}

pub fn capsule_poly(a: P, b: P, r: f64) -> Vec<P> {
    let mut pts = circle_poly(a, r, 16);
    pts.extend(circle_poly(b, r, 16));
    convex_hull(pts)
}

/// rounded rectangle (w x h, corner radius rr) centred at the origin, as KiCad approximates it
pub fn roundrect(w: f64, h: f64, rr: f64, err: f64) -> Vec<P> {
    let rr = rr.min(w / 2.0).min(h / 2.0);
    if rr <= 1e-9 {
        return vec![(-w / 2.0, -h / 2.0), (w / 2.0, -h / 2.0), (w / 2.0, h / 2.0), (-w / 2.0, h / 2.0)];
    }
    let n = (circle_segs(rr, err) / 4).max(2);
    let ro = rr / (std::f64::consts::FRAC_PI_4 / n as f64).cos();
    let mut out = vec![];
    let corners = [(w / 2.0 - rr, -h / 2.0 + rr, -90.0f64), (w / 2.0 - rr, h / 2.0 - rr, 0.0), (-w / 2.0 + rr, h / 2.0 - rr, 90.0), (-w / 2.0 + rr, -h / 2.0 + rr, 180.0)];
    for (cx, cy, a0) in corners {
        for k in 0..=n {
            let a = (a0 + 90.0 * k as f64 / n as f64).to_radians();
            let r = if k == 0 || k == n { rr } else { ro };
            out.push((cx + r * a.cos(), cy + r * a.sin()));
        }
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn rotation_is_kicads() {
        // +90 deg maps +x to -y (up on screen)
        let p = rot((1.0, 0.0), 90.0);
        assert!((p.0).abs() < 1e-9 && (p.1 + 1.0).abs() < 1e-9);
    }
    #[test]
    fn distances() {
        assert!((seg_seg((0., 0.), (1., 0.), (0., 1.), (1., 1.)) - 1.0).abs() < 1e-12);
        assert_eq!(seg_seg((0., 0.), (1., 1.), (0., 1.), (1., 0.)), 0.0);
        let sq = vec![(0., 0.), (1., 0.), (1., 1.), (0., 1.)];
        assert!((seg_poly((2., 0.5), (3., 0.5), &sq) - 1.0).abs() < 1e-12);
        let c = circle_poly((0., 0.), 1.0, 16);
        assert!(c.iter().all(|&p| dist(p, (0., 0.)) >= 1.0));
        let h = convex_hull(vec![(0., 0.), (1., 0.), (0.5, 0.2), (1., 1.), (0., 1.)]);
        assert_eq!(h.len(), 4);
    }
}
