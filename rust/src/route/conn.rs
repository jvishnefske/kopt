//! Copper connectivity on the obstacle model: union-find of a net's items (pads, kept tracks, vias, new copper),
//! touching on a shared layer (or through a hole / all-layer item). Used for router terminals, the independent
//! checkpoint re-score (unrouted count) and the explode/compact connectivity gate.

use rstar::{primitives::GeomWithData, primitives::Rectangle, RTree, AABB};
use std::collections::{BTreeMap, HashMap};

use crate::obstacles::{Item, Kind, Obstacles, Routes};

pub struct Dsu(Vec<usize>);
impl Dsu {
    pub fn new(n: usize) -> Dsu {
        Dsu((0..n).collect())
    }
    pub fn find(&mut self, mut i: usize) -> usize {
        while self.0[i] != i {
            self.0[i] = self.0[self.0[i]];
            i = self.0[i];
        }
        i
    }
    pub fn union(&mut self, a: usize, b: usize) {
        let (a, b) = (self.find(a), self.find(b));
        if a != b {
            self.0[a] = b;
        }
    }
}

fn identity(it: &Item) -> Option<String> {
    match it.kind {
        Kind::Pad => {
            let c = it.shape.centroid();
            Some(format!("pad|{}|{}|{:.4}|{:.4}", it.refd, it.tag.clone().unwrap_or_default(), c.0, c.1))
        }
        Kind::Via | Kind::New if it.refd == "newvia" || it.kind == Kind::Via => {
            let c = it.shape.centroid();
            Some(format!("via|{:.5}|{:.5}", c.0, c.1))
        }
        _ => None,
    }
}

/// KiCad's connection anchors of an item: the end points of a track (existing or new), the position of a via or
/// pad. Zone fill polygons have none.
fn anchors(it: &Item) -> Vec<crate::geom::P> {
    use crate::geom::Shape;
    if it.refd == "zone" {
        return vec![];
    }
    match (&it.kind, &it.shape) {
        (Kind::Pad, s) => vec![s.centroid()],
        (_, Shape::Point(p)) => vec![*p],
        (_, Shape::Line(v)) if !v.is_empty() => vec![v[0], *v.last().unwrap()],
        (_, s) => vec![s.centroid()],
    }
}

/// KiCad's connection rule between two copper items on a shared layer (as `audit::touches`, DESIGN-AUTOROUTER
/// sections 13 and 15): an anchor of one lies inside the other's copper. A zone fill joins a track whose end lies
/// in it and any other item whose copper overlaps it. Two tracks that only cross or overlap mid-segment are not
/// connected.
pub fn touches(a: &Item, b: &Item) -> bool {
    use crate::geom::Shape;
    const EPS: f64 = 1e-5;
    let inside = |pt: crate::geom::P, o: &Item| Shape::Point(pt).distance(&o.shape) - o.r <= EPS;
    let fill_rule = |f: &Item, o: &Item| {
        if o.refd == "zone" {
            return false;
        }
        match o.kind {
            Kind::Track | Kind::New if o.refd != "newvia" => anchors(o).iter().any(|&q| inside(q, f)),
            _ => f.shape.distance(&o.shape) - o.r <= EPS,
        }
    };
    if a.refd == "zone" {
        return fill_rule(a, b);
    }
    if b.refd == "zone" {
        return fill_rule(b, a);
    }
    anchors(a).iter().any(|&q| inside(q, b)) || anchors(b).iter().any(|&q| inside(q, a))
}

/// Components (indices into `items`) of one net's copper; only those containing a pad are returned. Items are
/// joined by KiCad's anchor rule (`touches`), so the router's count of missing connections is KiCad's.
pub fn components(items: &[&Item]) -> Vec<Vec<usize>> {
    // holes carry no copper; thermal spoke obstacles are part of a fill, not items of their own
    // copper graphics are obstacles only (`obstacles::copper_items`)
    let idx: Vec<usize> = (0..items.len()).filter(|&i| items[i].kind != Kind::Hole && !matches!(items[i].refd.as_str(), "spoke" | "graphic" | "nettie")).collect();
    let mut d = Dsu::new(items.len());
    let mut key: HashMap<String, usize> = HashMap::new();
    for &i in &idx {
        if let Some(k) = identity(items[i]) {
            match key.get(&k) {
                Some(&j) => d.union(i, j),
                None => {
                    key.insert(k, i);
                }
            }
        }
    }
    let tree = RTree::bulk_load(
        idx.iter()
            .map(|&i| {
                let (x0, y0, x1, y1) = items[i].shape.bbox();
                let r = items[i].r;
                GeomWithData::new(Rectangle::from_corners([x0 - r, y0 - r], [x1 + r, y1 + r]), i)
            })
            .collect::<Vec<_>>(),
    );
    for &i in &idx {
        let a = items[i];
        let (x0, y0, x1, y1) = a.shape.bbox();
        let r = a.r + 1e-6;
        for e in tree.locate_in_envelope_intersecting(&AABB::from_corners([x0 - r, y0 - r], [x1 + r, y1 + r])) {
            let j = e.data;
            if j <= i {
                continue;
            }
            let b = items[j];
            if a.layer != b.layer && a.layer.is_some() && b.layer.is_some() {
                continue;
            }
            if a.shape.distance(&b.shape) - a.r - b.r <= 1e-6 && touches(a, b) {
                d.union(i, j);
            }
        }
    }
    let mut comps: BTreeMap<usize, Vec<usize>> = BTreeMap::new();
    for &i in &idx {
        let r = d.find(i);
        comps.entry(r).or_default().push(i);
    }
    comps.into_values().filter(|c| c.iter().any(|&i| items[i].kind == Kind::Pad)).collect()
}

/// Items for new copper (routes) in the obstacle model's layer indexing.
pub fn route_items(obs: &Obstacles, routes: &Routes) -> Vec<Item> {
    let mut out = vec![];
    let all: Vec<usize> = (0..obs.layers.len()).collect();
    for (net, r) in routes {
        for s in &r.segs {
            if let Some(l) = obs.layer_index(&s.layer) {
                out.push(Item { shape: crate::geom::Shape::seg(s.a, s.b), r: s.w / 2.0, net: net.clone(), layer: Some(l), kind: Kind::New, refd: "new".into(), clr: None, tag: None });
            }
        }
        for v in &r.vias {
            let ls: Vec<usize> = match &v.layers {
                Some(l) => l.iter().filter_map(|x| obs.layer_index(x)).collect(),
                None => all.clone(),
            };
            for l in ls {
                out.push(Item { shape: crate::geom::Shape::Point(v.xy), r: v.d / 2.0, net: net.clone(), layer: Some(l), kind: Kind::New, refd: "newvia".into(), clr: None, tag: None });
            }
        }
    }
    out
}

/// Missing connections per net (pad components - 1) over obstacle copper + new routes.
/// `planes`: nets that own a zone on these layer indices count items on them as joined (filled plane).
pub fn unrouted(obs: &Obstacles, routes: &Routes, nets: &[String], planes: &BTreeMap<String, Vec<usize>>) -> BTreeMap<String, usize> {
    let extra = route_items(obs, routes);
    let mut by: HashMap<&str, Vec<&Item>> = HashMap::new();
    for it in obs.items.iter().chain(extra.iter()) {
        if !it.net.is_empty() {
            by.entry(it.net.as_str()).or_default().push(it);
        }
    }
    let mut out = BTreeMap::new();
    for n in nets {
        let its = match by.get(n.as_str()) {
            Some(v) => v,
            None => continue,
        };
        let comps = components(its);
        let mut k = comps.len();
        if let Some(pl) = planes.get(n) {
            // components touching a plane layer (via / THT pad / track on it) merge into one
            let on_plane = comps.iter().filter(|c| c.iter().any(|&i| its[i].layer.map(|l| pl.contains(&l)).unwrap_or(false))).count();
            if on_plane > 1 {
                k -= on_plane - 1;
            }
        }
        if k > 1 {
            out.insert(n.clone(), k - 1);
        }
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::geom::Shape;

    fn track(a: (f64, f64), b: (f64, f64)) -> Item {
        Item { shape: Shape::seg(a, b), r: 0.1, net: "N".into(), layer: Some(0), kind: Kind::Track, refd: String::new(), tag: None, clr: None }
    }
    fn pad(refd: &str, x: f64, y: f64) -> Item {
        Item { shape: Shape::Poly(vec![(x - 0.3, y - 0.3), (x + 0.3, y - 0.3), (x + 0.3, y + 0.3), (x - 0.3, y + 0.3)], vec![]), r: 0.0, net: "N".into(), layer: Some(0), kind: Kind::Pad, refd: refd.into(), tag: Some("1".into()), clr: None }
    }

    #[test]
    fn components_follow_the_anchor_rule() {
        // P1 - track A - (crossing, no shared end) - track B - P2: copper overlaps, KiCad sees two components
        let (p1, p2) = (pad("R1", 0.0, 0.0), pad("R2", 5.0, 5.0));
        let a = track((0.0, 0.0), (10.0, 0.0));
        let b = track((5.0, -3.0), (5.0, 5.0));
        let items = vec![&p1, &p2, &a, &b];
        assert_eq!(components(&items).len(), 2, "tracks crossing mid-segment are not connected");
        // B ending on A (a T junction: B's end point inside A's copper) connects them
        let b2 = track((5.0, 0.05), (5.0, 5.0));
        assert_eq!(components(&vec![&p1, &p2, &a, &b2]).len(), 1);
        // a via at the crossing joins the two tracks (its position lies in both); on another layer it does not
        let via = Item { shape: Shape::Point((5.0, 0.0)), r: 0.3, net: "N".into(), layer: Some(0), kind: Kind::Via, refd: String::new(), tag: None, clr: None };
        assert_eq!(components(&vec![&p1, &p2, &a, &b, &via]).len(), 1);
        let via1 = Item { layer: Some(1), ..via.clone() };
        assert_eq!(components(&vec![&p1, &p2, &a, &b, &via1]).len(), 2);
        // a track that passes over a pad without ending in it: the pad position lies in the track, connected
        let c = track((4.0, 5.0), (6.0, 5.0));
        let p3 = pad("R3", 4.0, 5.0);
        assert_eq!(components(&vec![&p2, &p3, &c]).len(), 1);
        // a track that only grazes a pad's corner (no anchor inside the other) is not connected
        let g = track((5.35, 4.0), (5.35, 6.0));
        let p4 = pad("R4", 5.35, 6.0);
        assert_eq!(components(&vec![&p2, &p4, &g]).len(), 2);
        // a zone fill joins a track ending in it and a pad overlapping it; a thermal spoke item joins nothing
        let fill = Item { shape: Shape::Poly(vec![(20.0, 20.0), (30.0, 20.0), (30.0, 30.0), (20.0, 30.0)], vec![]), r: 0.0, net: "N".into(), layer: Some(0), kind: Kind::Track, refd: "zone".into(), tag: None, clr: None };
        let t_in = track((10.0, 0.0), (25.0, 25.0));
        let p5 = pad("R5", 28.0, 28.0);
        assert_eq!(components(&vec![&p1, &a, &t_in, &fill, &p5]).len(), 1);
        let t_over = track((15.0, 25.0), (35.0, 25.0));
        let p6 = pad("R6", 15.0, 25.0);
        assert_eq!(components(&vec![&p6, &t_over, &fill, &p5]).len(), 2, "a track crossing a fill without ending in it");
        let spoke = Item { shape: Shape::seg((0.0, 0.0), (5.0, 5.0)), r: 0.2, net: "N".into(), layer: Some(0), kind: Kind::Track, refd: "spoke".into(), tag: None, clr: None };
        assert_eq!(components(&vec![&p1, &p2, &spoke]).len(), 2);
    }
}
