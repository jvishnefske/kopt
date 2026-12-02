//! Built-in clearance + connectivity checker on a `Model` (independent of the router crate's internals).
//! Used to certify the reference routing of a generated board ("feasible = known") and by the unit tests.
//! Rules: copper-copper clearance = max of the two nets' class clearances (and the board minimum), copper to the
//! board edge, hole to foreign copper, hole to hole, minimum track / via / drill / annular ring. Connectivity uses
//! KiCad's anchor rule (a track end, via or pad centre inside the other item's copper; fills join overlapping
//! pads/vias and track ends inside them).

use std::collections::{BTreeMap, HashMap};

use kopt::model::Model;

use crate::geom::{self, P};

#[derive(Clone, Debug)]
enum G {
    Poly(Vec<P>),
    /// segment a-b with radius r (a == b: circle)
    Cap(P, P, f64),
    /// fill polygon with holes
    Fill(Vec<P>, Vec<Vec<P>>),
}

#[derive(Clone, Debug, PartialEq)]
enum K {
    Pad,
    Track,
    Via,
    Fill,
}

#[derive(Clone, Debug)]
struct It {
    net: String,
    layers: u64,
    g: G,
    k: K,
    who: String,
    /// footprint index for pads (pads of one footprint are still checked against each other)
    bb: [f64; 4],
}

fn gbb(g: &G) -> [f64; 4] {
    match g {
        G::Poly(v) => geom::bbox(v),
        G::Fill(v, _) => geom::bbox(v),
        G::Cap(a, b, r) => [a.0.min(b.0) - r, a.1.min(b.1) - r, a.0.max(b.0) + r, a.1.max(b.1) + r],
    }
}

/// distance between the copper of two items (0 when they touch or overlap)
fn gdist(a: &G, b: &G) -> f64 {
    match (a, b) {
        (G::Cap(p, q, r), G::Cap(s, t, u)) => (geom::seg_seg(*p, *q, *s, *t) - r - u).max(0.0),
        (G::Cap(p, q, r), G::Poly(v)) | (G::Poly(v), G::Cap(p, q, r)) => (geom::seg_poly(*p, *q, v) - r).max(0.0),
        (G::Poly(v), G::Poly(w)) => geom::poly_poly(v, w),
        (G::Fill(o, h), x) | (x, G::Fill(o, h)) => {
            // distance to the fill = distance to the outer, unless the item sits wholly inside a hole
            let d = match x {
                G::Cap(p, q, r) => (geom::seg_poly(*p, *q, o) - r).max(0.0),
                G::Poly(v) => geom::poly_poly(v, o),
                G::Fill(o2, _) => geom::poly_poly(o2, o),
            };
            if d > 0.0 {
                return d;
            }
            for hole in h {
                let inside = match x {
                    G::Cap(p, q, _) => geom::point_in_poly(*p, hole) && geom::point_in_poly(*q, hole),
                    G::Poly(v) => v.iter().all(|&pt| geom::point_in_poly(pt, hole)),
                    _ => false,
                };
                if inside {
                    // distance to the hole boundary
                    return match x {
                        G::Cap(p, q, r) => {
                            let mut m = f64::INFINITY;
                            for i in 0..hole.len() {
                                m = m.min(geom::seg_seg(*p, *q, hole[i], hole[(i + 1) % hole.len()]));
                            }
                            (m - r).max(0.0)
                        }
                        G::Poly(v) => {
                            let mut m = f64::INFINITY;
                            for i in 0..hole.len() {
                                for j in 0..v.len() {
                                    m = m.min(geom::seg_seg(v[j], v[(j + 1) % v.len()], hole[i], hole[(i + 1) % hole.len()]));
                                }
                            }
                            m
                        }
                        _ => 0.0,
                    };
                }
            }
            0.0
        }
    }
}

fn contains(g: &G, p: P) -> bool {
    match g {
        G::Poly(v) => geom::point_in_poly(p, v),
        G::Cap(a, b, r) => geom::point_seg(p, *a, *b) <= *r + 1e-9,
        G::Fill(o, h) => geom::point_in_poly(p, o) && !h.iter().any(|x| geom::point_in_poly(p, x)),
    }
}

fn anchors(it: &It) -> Vec<P> {
    match (&it.k, &it.g) {
        (K::Fill, _) => vec![],
        (K::Track, G::Cap(a, b, _)) => vec![*a, *b],
        (_, G::Cap(a, _, _)) => vec![*a],
        (_, G::Poly(v)) => {
            let bb = geom::bbox(v);
            vec![((bb[0] + bb[2]) / 2.0, (bb[1] + bb[3]) / 2.0)]
        }
        _ => vec![],
    }
}

fn touches(a: &It, b: &It) -> bool {
    if a.k == K::Fill && b.k == K::Fill {
        return false;
    }
    let (f, o) = if a.k == K::Fill { (a, b) } else if b.k == K::Fill { (b, a) } else { (a, b) };
    if f.k == K::Fill {
        return match o.k {
            K::Track => anchors(o).iter().any(|&p| contains(&f.g, p)),
            _ => gdist(&f.g, &o.g) <= 1e-9,
        };
    }
    anchors(a).iter().any(|&p| contains(&b.g, p)) || anchors(b).iter().any(|&p| contains(&a.g, p))
}

#[derive(Clone, Debug, Default, serde::Serialize)]
pub struct Report {
    pub violations: Vec<String>,
    /// missing connections per net (pad components - 1)
    pub unrouted: BTreeMap<String, usize>,
    pub unrouted_total: usize,
    /// sum over nets of (pads - 1): the connections a router must make from scratch
    pub connections: usize,
    pub n_violations: usize,
}

struct Dsu(Vec<usize>);
impl Dsu {
    fn find(&mut self, i: usize) -> usize {
        let mut i = i;
        while self.0[i] != i {
            self.0[i] = self.0[self.0[i]];
            i = self.0[i];
        }
        i
    }
    fn union(&mut self, a: usize, b: usize) {
        let (a, b) = (self.find(a), self.find(b));
        if a != b {
            self.0[a] = b;
        }
    }
}

pub struct Opts {
    pub clearance: bool,
    pub max_report: usize,
}
impl Default for Opts {
    fn default() -> Self {
        Opts { clearance: true, max_report: 50 }
    }
}

pub fn check(m: &Model) -> Report {
    check_opts(m, &Opts::default())
}

pub fn check_opts(m: &Model, o: &Opts) -> Report {
    let lidx: HashMap<&str, usize> = m.layers.iter().enumerate().map(|(i, l)| (l.name.as_str(), i)).collect();
    let all: u64 = (1u64 << m.layers.len()) - 1;
    let cls = |net: &str| -> f64 {
        let c = m.nets.get(net).map(|n| n.class.as_str()).unwrap_or("Default");
        let nc = m.netclasses.get(c).or_else(|| m.netclasses.get("Default"));
        nc.and_then(|x| x.clearance).unwrap_or(0.2).max(*m.rules.get("min_clearance").unwrap_or(&0.0))
    };
    let mut items: Vec<It> = vec![];
    // holes: (centre, radius, who)
    let mut holes: Vec<(P, f64, String, String, Option<usize>)> = vec![];
    for (fi, f) in m.footprints.iter().enumerate() {
        for (pi, p) in f.pads.iter().enumerate() {
            let mut lm = 0u64;
            for l in &p.layers {
                if let Some(&i) = lidx.get(l.as_str()) {
                    lm |= 1 << i;
                }
            }
            if p.kind == "npth" {
                if p.drill > 0.0 {
                    holes.push(((p.x, p.y), p.drill / 2.0, format!("{}.{}", f.reference, p.num), String::new(), None));
                }
                continue;
            }
            if p.drill > 0.0 {
                holes.push(((p.x, p.y), p.drill / 2.0, format!("{}.{}", f.reference, p.num), p.net.clone(), Some(items.len())));
            }
            let poly = p.poly.clone().unwrap_or_else(|| crate::board::pad_poly((p.x, p.y), p.w, p.h, p.rot, crate::board::Shape::Rect));
            let g = G::Poly(poly);
            let _ = (fi, pi);
            items.push(It { net: p.net.clone(), layers: lm, bb: gbb(&g), g, k: K::Pad, who: format!("pad {}.{}", f.reference, p.num) });
        }
    }
    let mut viol: Vec<String> = vec![];
    let minw = *m.rules.get("min_track").unwrap_or(&0.0);
    for (i, t) in m.tracks.iter().enumerate() {
        let l = match lidx.get(t.layer.as_str()) {
            Some(&l) => l,
            None => continue,
        };
        if t.w + 1e-9 < minw {
            viol.push(format!("track_width {} {:.3} < {minw}", t.net, t.w));
        }
        let g = G::Cap(t.a, t.b, t.w / 2.0);
        items.push(It { net: t.net.clone(), layers: 1 << l, bb: gbb(&g), g, k: K::Track, who: format!("track#{i} {}", t.net) });
    }
    let minvd = *m.rules.get("min_via_d").unwrap_or(&0.0);
    let mindr = *m.rules.get("min_drill").unwrap_or(&0.0);
    let minan = *m.rules.get("min_annular").unwrap_or(&0.0);
    for (i, v) in m.vias.iter().enumerate() {
        if v.d + 1e-9 < minvd || v.drill + 1e-9 < mindr || (v.d - v.drill) / 2.0 + 1e-9 < minan {
            viol.push(format!("via_size {} {}/{}", v.net, v.d, v.drill));
        }
        let (t, b) = (lidx.get(v.top.as_str()).copied().unwrap_or(0), lidx.get(v.bot.as_str()).copied().unwrap_or(m.layers.len() - 1));
        let mut lm = 0;
        for l in t.min(b)..=t.max(b) {
            lm |= 1 << l;
        }
        let g = G::Cap((v.x, v.y), (v.x, v.y), v.d / 2.0);
        holes.push(((v.x, v.y), v.drill / 2.0, format!("via#{i}"), v.net.clone(), Some(items.len())));
        items.push(It { net: v.net.clone(), layers: lm, bb: gbb(&g), g, k: K::Via, who: format!("via#{i} {}", v.net) });
    }
    let n_copper = items.len();
    for z in &m.zones {
        for (ln, ps) in &z.fills {
            if let Some(&l) = lidx.get(ln.as_str()) {
                for p in ps {
                    let g = G::Fill(p.outer.clone(), p.holes.clone());
                    items.push(It { net: z.net.clone(), layers: 1 << l, bb: gbb(&g), g, k: K::Fill, who: format!("fill {} {}", z.net, ln) });
                }
            }
        }
    }
    let _ = all;
    // spatial hash
    let cell = 1.0;
    let mut grid: HashMap<(i64, i64), Vec<usize>> = HashMap::new();
    for (i, it) in items.iter().enumerate() {
        if it.k == K::Fill {
            continue;
        }
        let [a, b, c, d] = it.bb;
        for gx in (a / cell).floor() as i64 - 1..=(c / cell).floor() as i64 + 1 {
            for gy in (b / cell).floor() as i64 - 1..=(d / cell).floor() as i64 + 1 {
                grid.entry((gx, gy)).or_default().push(i);
            }
        }
    }
    let mut cand: Vec<(usize, usize)> = vec![];
    {
        let mut seen = std::collections::HashSet::new();
        let mut keys: Vec<&(i64, i64)> = grid.keys().collect();
        keys.sort();
        for k in keys {
            let v = &grid[k];
            for x in 0..v.len() {
                for y in x + 1..v.len() {
                    let (i, j) = (v[x].min(v[y]), v[x].max(v[y]));
                    if seen.insert((i, j)) {
                        cand.push((i, j));
                    }
                }
            }
        }
        cand.sort();
    }
    // clearance
    let [ox0, oy0, ox1, oy1] = {
        let b = &m.outline;
        if let Some(p) = b.first() {
            geom::bbox(&p.outer)
        } else {
            m.outline_bbox
        }
    };
    let edge = *m.rules.get("copper_edge").unwrap_or(&0.0);
    if o.clearance {
        for it in items.iter().take(n_copper) {
            let [a, b, c, d] = it.bb;
            let dmin = (a - ox0).min(b - oy0).min(ox1 - c).min(oy1 - d);
            if dmin + 1e-6 < edge {
                viol.push(format!("copper_edge {} {:.4} < {edge}", it.who, dmin));
            }
        }
        for &(i, j) in &cand {
            let (a, b) = (&items[i], &items[j]);
            if a.layers & b.layers == 0 {
                continue;
            }
            if !a.net.is_empty() && a.net == b.net {
                continue;
            }
            let clr = cls(&a.net).max(cls(&b.net));
            if a.bb[0] - clr > b.bb[2] || b.bb[0] - clr > a.bb[2] || a.bb[1] - clr > b.bb[3] || b.bb[1] - clr > a.bb[3] {
                continue;
            }
            let d = gdist(&a.g, &b.g);
            if d + 1e-6 < clr {
                viol.push(format!("clearance {:.4} < {clr} : {} / {}", d, a.who, b.who));
            }
        }
        let hc = *m.rules.get("hole_clearance").unwrap_or(&0.0);
        let hh = *m.rules.get("hole_to_hole").unwrap_or(&0.0);
        for (hi, (c, r, who, net, owner)) in holes.iter().enumerate() {
            for (ii, it) in items.iter().take(n_copper).enumerate() {
                if (!net.is_empty() && &it.net == net) || *owner == Some(ii) {
                    continue;
                }
                let [a, b, cc, d] = it.bb;
                if c.0 + r + hc < a || c.0 - r - hc > cc || c.1 + r + hc < b || c.1 - r - hc > d {
                    continue;
                }
                let dd = gdist(&G::Cap(*c, *c, *r), &it.g);
                if dd + 1e-6 < hc {
                    viol.push(format!("hole_clearance {:.4} < {hc} : {who} / {}", dd, it.who));
                }
            }
            for (c2, r2, who2, _, _) in holes.iter().skip(hi + 1) {
                let dd = geom::dist(*c, *c2) - r - r2;
                if dd + 1e-6 < hh {
                    viol.push(format!("hole_to_hole {:.4} < {hh} : {who} / {who2}", dd));
                }
            }
        }
    }
    // courtyards (KiCad: courtyards_overlap, pth_inside_courtyard): same-side courtyard rectangles must not
    // overlap, and no plated hole may sit inside another footprint's courtyard
    if o.clearance {
        let fps = &m.footprints;
        let ov = |a: &[f64; 4], b: &[f64; 4]| a[0] < b[2] - 1e-6 && b[0] < a[2] - 1e-6 && a[1] < b[3] - 1e-6 && b[1] < a[3] - 1e-6;
        for i in 0..fps.len() {
            for j in i + 1..fps.len() {
                let (a, b) = (&fps[i], &fps[j]);
                if a.side == b.side && ov(&a.bbox, &b.bbox) {
                    viol.push(format!("courtyard_overlap {} / {}", a.reference, b.reference));
                }
            }
        }
        for (i, a) in fps.iter().enumerate() {
            for p in a.pads.iter().filter(|p| p.kind == "pth") {
                let r = p.w.max(p.h) / 2.0;
                for (j, b) in fps.iter().enumerate() {
                    let bb = &b.bbox;
                    if i != j && p.x + r > bb[0] && p.x - r < bb[2] && p.y + r > bb[1] && p.y - r < bb[3] {
                        viol.push(format!("pth_inside_courtyard {}.{} / {}", a.reference, p.num, b.reference));
                    }
                }
            }
        }
    }
    // connectivity per net
    let mut dsu = Dsu((0..items.len()).collect());
    for &(i, j) in &cand {
        let (a, b) = (&items[i], &items[j]);
        if a.net.is_empty() || a.net != b.net || a.layers & b.layers == 0 {
            continue;
        }
        if gdist(&a.g, &b.g) <= 1e-9 && touches(a, b) {
            dsu.union(i, j);
        }
    }
    // fills against everything of their net on their layer
    let mut by_net: BTreeMap<&str, Vec<usize>> = BTreeMap::new();
    for (i, it) in items.iter().enumerate() {
        if !it.net.is_empty() {
            by_net.entry(it.net.as_str()).or_default().push(i);
        }
    }
    for idx in by_net.values() {
        for &f in idx.iter().filter(|&&i| items[i].k == K::Fill) {
            for &i in idx {
                if i == f || items[i].k == K::Fill || items[i].layers & items[f].layers == 0 {
                    continue;
                }
                let bb = items[f].bb;
                let ib = items[i].bb;
                if ib[0] > bb[2] || ib[2] < bb[0] || ib[1] > bb[3] || ib[3] < bb[1] {
                    continue;
                }
                if touches(&items[f], &items[i]) {
                    dsu.union(f, i);
                }
            }
        }
    }
    let mut rep = Report::default();
    for (net, idx) in &by_net {
        let pads: Vec<usize> = idx.iter().copied().filter(|&i| items[i].k == K::Pad).collect();
        if pads.len() < 2 {
            continue;
        }
        rep.connections += pads.len() - 1;
        let mut roots: Vec<usize> = pads.iter().map(|&i| dsu.find(i)).collect();
        roots.sort();
        roots.dedup();
        if roots.len() > 1 {
            rep.unrouted.insert(net.to_string(), roots.len() - 1);
            rep.unrouted_total += roots.len() - 1;
        }
    }
    rep.n_violations = viol.len();
    viol.truncate(o.max_report);
    rep.violations = viol;
    rep
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::board::{lib, Board};

    #[test]
    fn detects_clearance_and_connectivity() {
        let mut b = Board::new("t", 2, [0.0, 0.0, 20.0, 20.0]);
        b.net("A", "Default");
        b.net("B", "Default");
        let r = lib::chip("0603", "R");
        let r1 = b.place(&r, "R1", (5.0, 10.0), 0.0, 'F');
        let r2 = b.place(&r, "R2", (15.0, 10.0), 0.0, 'F');
        b.connect(r1, "2", "A");
        b.connect(r2, "1", "A");
        b.connect(r1, "1", "B");
        b.connect(r2, "2", "B");
        let m = b.model();
        let rep = check(&m);
        assert!(rep.violations.is_empty(), "{:?}", rep.violations);
        assert_eq!(rep.unrouted_total, 2);
        let (a, c) = (b.pad(r1, "2").at, b.pad(r2, "1").at);
        b.track("A", "F.Cu", a, c, 0.2);
        let rep = check(&b.model());
        assert_eq!(rep.unrouted_total, 1);
        assert!(rep.violations.is_empty());
        // a B track crossing the A track on the same layer violates clearance
        b.track("B", "F.Cu", (10.0, 8.0), (10.0, 12.0), 0.2);
        assert!(!check(&b.model()).violations.is_empty());
    }
}
