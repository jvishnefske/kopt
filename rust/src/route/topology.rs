//! Topology stage (first of "topology, then constraints"): per net, a rectilinear minimum spanning tree over the
//! pad centres. It ignores copper, clearance, vias and zones. An MST is an upper bound on the minimum rectilinear
//! Steiner tree (at most 1.5x it), so it is a reference length and a candidate connection order, not a bound.
//! Realisation against every constraint is a separate, later stage: abstract topologies that do not realise are
//! worthless (kopt README lesson 2), so nothing here is accepted on its own.

use std::collections::BTreeMap;

use crate::geom::P;
use crate::model::Model;
use crate::route::general::{net_order, select_nets, RouteOpts};

/// Manhattan distance (rectilinear routing metric).
pub fn l1(a: P, b: P) -> f64 {
    (a.0 - b.0).abs() + (a.1 - b.1).abs()
}

/// Prim's rectilinear MST. Returns edges (i, j) into `pts` and the total length.
pub fn rmst(pts: &[P]) -> (Vec<(usize, usize)>, f64) {
    let n = pts.len();
    if n < 2 {
        return (vec![], 0.0);
    }
    let mut in_tree = vec![false; n];
    let mut best = vec![f64::INFINITY; n];
    let mut from = vec![0usize; n];
    in_tree[0] = true;
    for j in 1..n {
        best[j] = l1(pts[0], pts[j]);
    }
    let mut edges = vec![];
    let mut total = 0.0;
    for _ in 1..n {
        let (j, d) = (0..n).filter(|&j| !in_tree[j]).map(|j| (j, best[j])).min_by(|a, b| a.1.partial_cmp(&b.1).unwrap().then(a.0.cmp(&b.0))).unwrap();
        in_tree[j] = true;
        edges.push((from[j], j));
        total += d;
        for k in 0..n {
            if !in_tree[k] {
                let dk = l1(pts[j], pts[k]);
                if dk < best[k] {
                    best[k] = dk;
                    from[k] = j;
                }
            }
        }
    }
    (edges, total)
}

/// Pad centres per net (from footprints), deduplicated.
pub fn pad_points(m: &Model) -> BTreeMap<String, Vec<P>> {
    let mut out: BTreeMap<String, Vec<P>> = BTreeMap::new();
    for f in &m.footprints {
        for p in &f.pads {
            let v = out.entry(p.net.clone()).or_default();
            if !v.iter().any(|q| (q.0 - p.x).abs() < 1e-6 && (q.1 - p.y).abs() < 1e-6) {
                v.push((p.x, p.y));
            }
        }
    }
    out
}

/// Reference topology for the nets the router would select: (net, mst length mm, edges).
pub fn topologies(m: &Model, o: &RouteOpts) -> Vec<(String, f64, Vec<(usize, usize)>)> {
    let sel = select_nets(m, o);
    let pts = pad_points(m);
    let order = net_order(m, &sel, o.seed);
    order
        .into_iter()
        .filter_map(|n| {
            let p = pts.get(&n)?;
            let (e, len) = rmst(p);
            Some((n, len, e))
        })
        .collect()
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn mst_of_square_and_line() {
        // unit square corners: three edges of length 1
        let (e, t) = rmst(&[(0.0, 0.0), (1.0, 0.0), (1.0, 1.0), (0.0, 1.0)]);
        assert_eq!(e.len(), 3);
        assert!((t - 3.0).abs() < 1e-12);
        // collinear points: total = span
        let (_, t) = rmst(&[(0.0, 0.0), (5.0, 0.0), (2.0, 0.0)]);
        assert!((t - 5.0).abs() < 1e-12);
        assert_eq!(rmst(&[(1.0, 1.0)]).1, 0.0);
    }
}
