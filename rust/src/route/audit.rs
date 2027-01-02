//! Copper audit (`kopt-rs audit-copper`, docs/design/DESIGN-AUTOROUTER.md section 13): classify every existing track and via
//! by what it contributes to pad connectivity. Zone fills (model `zones[].fills`) count as connectivity.
//!
//! Per net, a graph of copper nodes: pads (one node per footprint pad, all its layers), tracks, vias and zone-fill
//! polygons (one node per polygon and layer). Two nodes of the same net are joined by KiCad's rule (`touches`: an
//! anchor of one inside the other's copper on a shared layer; fills join overlapping pads/vias and tracks whose end
//! lies inside). Fill polygons are not joined to each other directly. (Plain overlap, as in `conn::components`,
//! found cycles KiCad does not see: pruning them raised the KiCad unrouted count 930 -> 935, section 13.) Classes of a track or via:
//! - `floating`:  its copper group contains no pad;
//! - `dangling`:  removed by repeated leaf peeling: a non-pad node of degree <= 1 (it cannot lie on a pad-to-pad
//!   path), or a track with one free end whose removal does not split a pad group (a stub off a junction);
//! - `redundant`: not peeled and its removal alone keeps the pad groups (it lies on a cycle);
//! - `bridge`:    its removal splits a pad group.
//!
//! The prune set is joint, not per item: floating + dangling, then redundant items removed one at a time (each only if
//! it is still not a bridge in the already-pruned graph, followed by leaf peeling of what that exposes). Removing two
//! redundant items of one cycle could split a group; the sequential test rules that out. Order of the redundant pass:
//! preferred uuids first (e.g. foreign blockers), then vias, then tracks by decreasing length, then uuid.

use rstar::{primitives::GeomWithData, primitives::Rectangle, RTree, AABB};
use serde::{Deserialize, Serialize};
use serde_json::{json, Value};
use std::collections::{BTreeMap, BTreeSet, HashMap, HashSet, VecDeque};

use crate::geom::Shape;
use crate::model::Model;
use crate::obstacles::{pad_items, track_shape, via_layers, Kind};

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize, PartialOrd, Ord, Hash)]
#[serde(rename_all = "lowercase")]
pub enum Class {
    Floating,
    Dangling,
    Redundant,
    Bridge,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum NKind {
    Pad,
    Track,
    Via,
    Fill,
}

struct Node {
    kind: NKind,
    /// index into model.tracks / model.vias for Track / Via
    idx: usize,
    parts: Vec<(usize, Shape, f64)>,
    /// KiCad connection anchors: track end points, via and pad positions (fills: none)
    anchors: Vec<crate::geom::P>,
}

/// One audited track or via.
#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct AuditItem {
    pub uuid: String,
    /// "track" | "via"
    pub kind: String,
    pub net: String,
    pub class: Class,
    /// in the joint prune set (removal of the whole set keeps every pad group)
    pub prune: bool,
    pub zone_net: bool,
    pub locked: bool,
}

#[derive(Clone, Debug, Default, Serialize, Deserialize)]
pub struct Audit {
    pub items: Vec<AuditItem>,
}

impl Audit {
    pub fn prune_uuids(&self) -> BTreeSet<String> {
        self.items.iter().filter(|i| i.prune).map(|i| i.uuid.clone()).collect()
    }
    pub fn class_of(&self, uuid: &str) -> Option<Class> {
        self.items.iter().find(|i| i.uuid == uuid).map(|i| i.class)
    }
    /// counts {class: {tracks, vias}} over items passing `f`
    pub fn counts(&self, f: &dyn Fn(&AuditItem) -> bool) -> Value {
        let mut c: BTreeMap<String, (usize, usize)> = BTreeMap::new();
        for cl in ["floating", "dangling", "redundant", "bridge"] {
            c.insert(cl.into(), (0, 0));
        }
        let mut pr = (0usize, 0usize);
        for i in self.items.iter().filter(|i| f(i)) {
            let k = serde_json::to_value(i.class).unwrap().as_str().unwrap().to_string();
            let e = c.get_mut(&k).unwrap();
            if i.kind == "via" {
                e.1 += 1;
            } else {
                e.0 += 1;
            }
            if i.prune {
                if i.kind == "via" {
                    pr.1 += 1;
                } else {
                    pr.0 += 1;
                }
            }
        }
        let mut out = serde_json::Map::new();
        for (k, (t, v)) in c {
            out.insert(k, json!({"tracks": t, "vias": v}));
        }
        out.insert("prune".into(), json!({"tracks": pr.0, "vias": pr.1}));
        Value::Object(out)
    }
}

fn uuid_of(o: &Option<String>, kind: &str, idx: usize) -> String {
    o.clone().unwrap_or_else(|| format!("{kind}#{idx}"))
}

/// Nodes of every net (net -> nodes).
fn build_nodes(m: &Model) -> BTreeMap<String, Vec<Node>> {
    let layers = m.layer_names();
    let mut by: BTreeMap<String, Vec<Node>> = BTreeMap::new();
    for fp in &m.footprints {
        for p in &fp.pads {
            if p.net.is_empty() {
                continue;
            }
            let parts: Vec<(usize, Shape, f64)> =
                pad_items(fp, p, &layers).into_iter().filter(|it| it.kind != Kind::Hole).filter_map(|it| it.layer.map(|l| (l, it.shape, it.r))).collect();
            if parts.is_empty() {
                continue;
            }
            by.entry(p.net.clone()).or_default().push(Node { kind: NKind::Pad, idx: 0, parts, anchors: vec![(p.x, p.y)] });
        }
    }
    for (i, t) in m.tracks.iter().enumerate() {
        let Some(l) = layers.iter().position(|x| *x == t.layer) else { continue };
        by.entry(t.net.clone()).or_default().push(Node { kind: NKind::Track, idx: i, parts: vec![(l, track_shape(t), t.w / 2.0)], anchors: vec![t.a, t.b] });
    }
    for (i, v) in m.vias.iter().enumerate() {
        let parts = via_layers(&layers, &v.top, &v.bot).into_iter().map(|l| (l, Shape::Point((v.x, v.y)), v.d / 2.0)).collect();
        by.entry(v.net.clone()).or_default().push(Node { kind: NKind::Via, idx: i, parts, anchors: vec![(v.x, v.y)] });
    }
    for z in &m.zones {
        if z.net.is_empty() {
            continue;
        }
        for (ln, polys) in &z.fills {
            let Some(l) = layers.iter().position(|x| x == ln) else { continue };
            for p in polys {
                if p.outer.len() < 3 {
                    continue;
                }
                by.entry(z.net.clone()).or_default().push(Node { kind: NKind::Fill, idx: 0, parts: vec![(l, Shape::Poly(p.outer.clone(), p.holes.clone()), 0.0)], anchors: vec![] });
            }
        }
    }
    by
}

/// KiCad's connection rule (CN_CONNECTIVITY_ALGO): an anchor of one item lies inside the other's copper. A zone
/// fill joins a pad or via whose copper overlaps it, and a track whose end point lies inside it. Overlap alone (two
/// tracks crossing mid-segment) is not a connection. Checked on one shared layer.
fn touches(a: &Node, pa: (&usize, &Shape, &f64), b: &Node, pb: (&usize, &Shape, &f64)) -> bool {
    const EPS: f64 = 1e-5;
    let inside = |pt: crate::geom::P, s: &Shape, r: f64| Shape::Point(pt).distance(s) - r <= EPS;
    let fill_rule = |f: (&usize, &Shape, &f64), o: &Node, po: (&usize, &Shape, &f64)| match o.kind {
        NKind::Track => o.anchors.iter().any(|&q| inside(q, f.1, 0.0)),
        _ => f.1.distance(po.1) - po.2 <= EPS,
    };
    if a.kind == NKind::Fill {
        return fill_rule(pa, b, pb);
    }
    if b.kind == NKind::Fill {
        return fill_rule(pb, a, pa);
    }
    a.anchors.iter().any(|&q| inside(q, pb.1, *pb.2)) || b.anchors.iter().any(|&q| inside(q, pa.1, *pa.2))
}

/// Adjacency of one net's nodes (touching copper on a shared layer; fill-fill pairs skipped).
fn adjacency(nodes: &[Node]) -> Vec<Vec<usize>> {
    let mut adj: Vec<BTreeSet<usize>> = vec![BTreeSet::new(); nodes.len()];
    let mut ent = vec![];
    for (i, n) in nodes.iter().enumerate() {
        for (pi, (_, s, r)) in n.parts.iter().enumerate() {
            let (x0, y0, x1, y1) = s.bbox();
            ent.push(GeomWithData::new(Rectangle::from_corners([x0 - r, y0 - r], [x1 + r, y1 + r]), (i, pi)));
        }
    }
    let tree = RTree::bulk_load(ent);
    for (i, n) in nodes.iter().enumerate() {
        for (l, s, r) in &n.parts {
            let (x0, y0, x1, y1) = s.bbox();
            let e = r + 1e-6;
            for c in tree.locate_in_envelope_intersecting(&AABB::from_corners([x0 - e, y0 - e], [x1 + e, y1 + e])) {
                let (j, pj) = c.data;
                if j <= i || adj[i].contains(&j) {
                    continue;
                }
                let o = &nodes[j];
                if n.kind == NKind::Fill && o.kind == NKind::Fill {
                    continue;
                }
                let (lj, sj, rj) = &o.parts[pj];
                if lj != l {
                    continue;
                }
                if touches(n, (l, s, r), o, (lj, sj, rj)) {
                    adj[i].insert(j);
                    adj[j].insert(i);
                }
            }
        }
    }
    adj.into_iter().map(|s| s.into_iter().collect()).collect()
}

/// Pad groups: for each pad node, the id of the smallest pad node it reaches (alive nodes only).
fn pad_groups(nodes: &[Node], adj: &[Vec<usize>], alive: &[bool]) -> Vec<usize> {
    let mut comp = vec![usize::MAX; nodes.len()];
    for s in 0..nodes.len() {
        if !alive[s] || comp[s] != usize::MAX {
            continue;
        }
        let mut q = VecDeque::from([s]);
        comp[s] = s;
        let mut members = vec![];
        while let Some(u) = q.pop_front() {
            members.push(u);
            for &v in &adj[u] {
                if alive[v] && comp[v] == usize::MAX {
                    comp[v] = s;
                    q.push_back(v);
                }
            }
        }
        let rep = members.iter().copied().filter(|&u| nodes[u].kind == NKind::Pad).min().unwrap_or(usize::MAX);
        for u in members {
            comp[u] = rep;
        }
    }
    (0..nodes.len()).filter(|&i| nodes[i].kind == NKind::Pad).map(|i| comp[i]).collect()
}

/// true if removing `v` (alive) splits the pads that share v's component
fn splits(nodes: &[Node], adj: &[Vec<usize>], alive: &mut [bool], v: usize) -> bool {
    // pads reachable from v's neighbours, per neighbour side
    alive[v] = false;
    let mut seen: HashMap<usize, usize> = HashMap::new();
    let mut sides_with_pads = 0;
    for &s in &adj[v] {
        if !alive[s] || seen.contains_key(&s) {
            continue;
        }
        let mut q = VecDeque::from([s]);
        seen.insert(s, s);
        let mut has_pad = false;
        while let Some(u) = q.pop_front() {
            if nodes[u].kind == NKind::Pad {
                has_pad = true;
            }
            for &w in &adj[u] {
                if alive[w] && !seen.contains_key(&w) {
                    seen.insert(w, s);
                    q.push_back(w);
                }
            }
        }
        if has_pad {
            sides_with_pads += 1;
        }
    }
    alive[v] = true;
    sides_with_pads >= 2
}

/// true when one end of track `u` touches no alive node (the end hangs free)
fn free_end(m: &Model, nodes: &[Node], adj: &[Vec<usize>], alive: &[bool], u: usize) -> bool {
    if nodes[u].kind != NKind::Track {
        return false;
    }
    let t = &m.tracks[nodes[u].idx];
    let (l, _, r) = &nodes[u].parts[0];
    [t.a, t.b].iter().any(|&e| {
        let pe = Shape::Point(e);
        !adj[u].iter().any(|&w| alive[w] && nodes[w].parts.iter().any(|(lw, sw, rw)| lw == l && pe.distance(sw) - r - rw <= 1e-6))
    })
}

/// Peel leaf stubs: a non-pad node of degree <= 1, or a track with a free end whose removal does not split a pad
/// group. Repeats until nothing changes, starting from `seeds` (or all nodes). Returns the peeled nodes.
fn peel(m: &Model, nodes: &[Node], adj: &[Vec<usize>], alive: &mut [bool], seeds: Option<&[usize]>) -> Vec<usize> {
    let deg = |u: usize, alive: &[bool]| adj[u].iter().filter(|&&w| alive[w]).count();
    let mut q: VecDeque<usize> = match seeds {
        Some(s) => s.iter().copied().collect(),
        None => (0..nodes.len()).collect(),
    };
    let mut out = vec![];
    while let Some(u) = q.pop_front() {
        if !alive[u] || nodes[u].kind == NKind::Pad {
            continue;
        }
        let leaf = deg(u, alive) <= 1 || (free_end(m, nodes, adj, alive, u) && !splits(nodes, adj, alive, u));
        if !leaf {
            continue;
        }
        alive[u] = false;
        out.push(u);
        for &w in &adj[u] {
            if alive[w] {
                q.push_back(w);
            }
        }
    }
    out
}

/// Audit every track and via of the model. `prefer`: uuids tried first in the redundant prune pass.
pub fn audit(m: &Model, prefer: &HashSet<String>) -> Audit {
    let zn = m.zone_nets();
    let by = build_nodes(m);
    let mut items: Vec<AuditItem> = vec![];
    for (net, nodes) in &by {
        let adj = adjacency(nodes);
        let n = nodes.len();
        let mut class: Vec<Option<Class>> = vec![None; n];
        // floating: component without a pad
        let mut alive = vec![true; n];
        let mut comp = vec![usize::MAX; n];
        for s in 0..n {
            if comp[s] != usize::MAX {
                continue;
            }
            let mut q = VecDeque::from([s]);
            comp[s] = s;
            let mut mem = vec![];
            while let Some(u) = q.pop_front() {
                mem.push(u);
                for &v in &adj[u] {
                    if comp[v] == usize::MAX {
                        comp[v] = s;
                        q.push_back(v);
                    }
                }
            }
            if !mem.iter().any(|&u| nodes[u].kind == NKind::Pad) {
                for u in mem {
                    class[u] = Some(Class::Floating);
                    alive[u] = false;
                }
            }
        }
        let before = pad_groups(nodes, &adj, &vec![true; n]);
        for u in peel(m, nodes, &adj, &mut alive, None) {
            class[u] = Some(Class::Dangling);
        }
        // per-item bridge test on the peeled graph
        for u in 0..n {
            if class[u].is_some() || !matches!(nodes[u].kind, NKind::Track | NKind::Via) {
                continue;
            }
            class[u] = Some(if splits(nodes, &adj, &mut alive, u) { Class::Bridge } else { Class::Redundant });
        }
        // joint prune: floating + dangling, then redundant one at a time
        let mut prune = vec![false; n];
        for u in 0..n {
            if matches!(class[u], Some(Class::Floating) | Some(Class::Dangling)) {
                prune[u] = true;
            }
        }
        let uuid = |u: usize| match nodes[u].kind {
            NKind::Track => uuid_of(&m.tracks[nodes[u].idx].uuid, "track", nodes[u].idx),
            NKind::Via => uuid_of(&m.vias[nodes[u].idx].uuid, "via", nodes[u].idx),
            _ => String::new(),
        };
        let locked = |u: usize| match nodes[u].kind {
            NKind::Track => m.tracks[nodes[u].idx].locked,
            NKind::Via => m.vias[nodes[u].idx].locked,
            _ => true,
        };
        let len = |u: usize| match nodes[u].kind {
            NKind::Track => crate::geom::dist(m.tracks[nodes[u].idx].a, m.tracks[nodes[u].idx].b),
            _ => 0.0,
        };
        let mut red: Vec<usize> = (0..n).filter(|&u| class[u] == Some(Class::Redundant) && !locked(u)).collect();
        red.sort_by(|&a, &b| {
            let ka = (!prefer.contains(&uuid(a)), nodes[a].kind != NKind::Via);
            let kb = (!prefer.contains(&uuid(b)), nodes[b].kind != NKind::Via);
            ka.cmp(&kb).then(len(b).partial_cmp(&len(a)).unwrap()).then(uuid(a).cmp(&uuid(b)))
        });
        for u in red {
            if !alive[u] || splits(nodes, &adj, &mut alive, u) {
                continue;
            }
            alive[u] = false;
            prune[u] = true;
            let nb: Vec<usize> = adj[u].clone();
            for w in peel(m, nodes, &adj, &mut alive, Some(&nb)) {
                if matches!(nodes[w].kind, NKind::Track | NKind::Via) {
                    prune[w] = true;
                }
            }
        }
        // locked copper is never pruned
        for u in 0..n {
            if locked(u) {
                prune[u] = false;
            }
        }
        // invariant: the pad groups are unchanged with the prune set removed
        let keep: Vec<bool> = (0..n).map(|u| !prune[u]).collect();
        let after = pad_groups(nodes, &adj, &keep);
        assert_eq!(norm(&before), norm(&after), "audit prune changed the pad groups of net {net}");
        for u in 0..n {
            let kind = match nodes[u].kind {
                NKind::Track => "track",
                NKind::Via => "via",
                _ => continue,
            };
            items.push(AuditItem { uuid: uuid(u), kind: kind.into(), net: net.clone(), class: class[u].unwrap(), prune: prune[u], zone_net: zn.contains(net), locked: locked(u) });
        }
    }
    Audit { items }
}

/// canonical partition (group ids renumbered by first occurrence)
fn norm(g: &[usize]) -> Vec<usize> {
    let mut map: HashMap<usize, usize> = HashMap::new();
    g.iter()
        .map(|x| {
            let k = map.len();
            *map.entry(*x).or_insert(k)
        })
        .collect()
}

/// Blocker items from a diagnose.json (`nets[n].e5.blockers` uuids of foreign tracks/vias, `worst` per net).
pub fn read_blockers(d: &Value) -> (BTreeMap<String, Value>, BTreeSet<String>) {
    let mut worst: BTreeMap<String, Value> = BTreeMap::new();
    let mut all: BTreeSet<String> = BTreeSet::new();
    if let Some(nets) = d["nets"].as_object() {
        for (n, v) in nets {
            let e = &v["e5"];
            if let Some(w) = e.get("worst") {
                worst.insert(n.clone(), w.clone());
            }
            for b in e["blockers"].as_array().into_iter().flatten() {
                if let Some(u) = b["uuid"].as_str() {
                    all.insert(u.to_string());
                }
            }
        }
    }
    (worst, all)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::config::Config;
    use crate::obstacles::Obstacles;
    use crate::route::conn;
    use crate::rules::Rules;

    /// net S: pads A (5,10) and B (15,10) joined by a straight track (bridge 1); a second path A-B over a detour
    /// (a loop: both paths are redundant); a stub off B ending in a via (dangling: the via and its track);
    /// a lone track far away (floating). Net Z: two pads joined only through a zone fill and a via each.
    pub fn audit_model() -> Model {
        let pad = |num: &str, net: &str, x: f64, y: f64| {
            json!({"num": num, "net": net, "x": x, "y": y, "w": 1.0, "h": 1.0, "layers": ["F.Cu"], "type": "smd",
                   "poly": [[x-0.5,y-0.5],[x+0.5,y-0.5],[x+0.5,y+0.5],[x-0.5,y+0.5]]})
        };
        let t = |u: &str, net: &str, a: [f64; 2], b: [f64; 2]| json!({"net": net, "layer": "F.Cu", "a": a, "b": b, "w": 0.2, "uuid": u});
        let v = |u: &str, net: &str, x: f64, y: f64| json!({"net": net, "x": x, "y": y, "d": 0.6, "drill": 0.3, "top": "F.Cu", "bot": "B.Cu", "uuid": u});
        serde_json::from_value(json!({
            "layers": [{"id":0,"name":"F.Cu"},{"id":4,"name":"In1.Cu"},{"id":2,"name":"B.Cu"}],
            "rules": {"copper_edge":0.3,"hole_clearance":0.25,"hole_to_hole":0.25,"min_track":0.1},
            "netclasses": {"Default":{"clearance":0.2,"track":0.2,"via_d":0.6,"via_drill":0.3}},
            "nets": {"S":{"class":"Default"},"Z":{"class":"Default"}},
            "outline": [{"outer": [[0,0],[40,0],[40,40],[0,40]], "holes": []}], "outline_bbox": [0,0,40,40],
            "footprints": [
                {"ref":"U1","x":5,"y":10,"pads":[pad("1","S",5.0,10.0)]},
                {"ref":"U2","x":15,"y":10,"pads":[pad("1","S",15.0,10.0)]},
                {"ref":"U3","x":5,"y":30,"pads":[pad("1","Z",5.0,30.0)]},
                {"ref":"U4","x":15,"y":30,"pads":[pad("1","Z",15.0,30.0)]}
            ],
            "tracks": [
                t("bridge?", "S", [5.0,10.0], [15.0,10.0]),
                t("loop1", "S", [5.0,10.0], [5.0,14.0]),
                t("loop2", "S", [5.0,14.0], [15.0,14.0]),
                t("loop3", "S", [15.0,14.0], [15.0,10.0]),
                t("stub", "S", [15.0,10.0], [18.0,10.0]),
                t("float", "S", [30.0,5.0], [35.0,5.0]),
                t("z1", "Z", [5.0,30.0], [5.0,33.0]),
                t("z2", "Z", [15.0,30.0], [15.0,33.0])
            ],
            "vias": [v("stubvia", "S", 18.0, 10.0), v("zv1", "Z", 5.0, 33.0), v("zv2", "Z", 15.0, 33.0)],
            "zones": [{"net": "Z", "layers": ["In1.Cu"], "fills": {"In1.Cu": [{"outer": [[2.0,32.0],[18.0,32.0],[18.0,35.0],[2.0,35.0]], "holes": []}]}}]
        }))
        .unwrap()
    }

    #[test]
    fn audit_classes_stub_loop_bridge_floating_and_zone() {
        let m = audit_model();
        let a = audit(&m, &HashSet::new());
        let c = |u: &str| a.class_of(u).unwrap();
        assert_eq!(c("float"), Class::Floating);
        assert_eq!(c("stub"), Class::Dangling);
        assert_eq!(c("stubvia"), Class::Dangling);
        // the straight track and the detour form a cycle through the two pads: all redundant individually
        for u in ["bridge?", "loop1", "loop2", "loop3"] {
            assert_eq!(c(u), Class::Redundant, "{u}");
        }
        // zone net: pad - track - via - fill - via - track - pad, every item is a bridge
        for u in ["z1", "z2", "zv1", "zv2"] {
            assert_eq!(c(u), Class::Bridge, "{u}");
        }
        // joint prune: the loop keeps one path (the detour goes: tracks by decreasing length first, so the 10 mm
        // straight track is removed and the 3 detour tracks are then bridges)
        let p = a.prune_uuids();
        assert!(p.contains("float") && p.contains("stub") && p.contains("stubvia"));
        assert!(p.contains("bridge?"), "the prune set keeps the bridge? track");
        assert!(!p.contains("loop1") && !p.contains("loop2") && !p.contains("loop3"), "the prune set takes no detour track");
        assert!(!p.iter().any(|u| u.starts_with('z')));
        // removing the straight track alone turns it into a bridge in the remaining graph: the prefer list changes
        // which path survives
        let pref: HashSet<String> = ["loop2".to_string()].into_iter().collect();
        let p2 = audit(&m, &pref).prune_uuids();
        assert!(p2.contains("loop2") && p2.contains("loop1") && p2.contains("loop3") && !p2.contains("bridge?"), "with loop2 preferred the prune set is the detour");
    }

    #[test]
    fn prune_keeps_components_identical() {
        let m = audit_model();
        let a = audit(&m, &HashSet::new());
        let p = a.prune_uuids();
        let rules = Rules::new(&m, &Config::default());
        let comps = |rip: &dyn Fn(crate::obstacles::RipItem) -> bool| {
            let obs = Obstacles::new(&m, &rules, rip, true);
            let items: Vec<&crate::obstacles::Item> = obs.items.iter().filter(|i| i.net == "S").collect();
            let mut groups: Vec<Vec<String>> = conn::components(&items)
                .into_iter()
                .map(|c| {
                    let mut v: Vec<String> = c.iter().filter(|&&i| items[i].kind == Kind::Pad).map(|&i| items[i].refd.clone()).collect();
                    v.sort();
                    v.dedup();
                    v
                })
                .collect();
            groups.sort();
            groups
        };
        let before = comps(&|_| false);
        let after = comps(&|it| match it {
            crate::obstacles::RipItem::Track(t) => t.uuid.as_ref().map(|u| p.contains(u)).unwrap_or(false),
            crate::obstacles::RipItem::Via(v) => v.uuid.as_ref().map(|u| p.contains(u)).unwrap_or(false),
        });
        assert_eq!(before, vec![vec!["U1".to_string(), "U2".to_string()]]);
        assert_eq!(before, after);
        // and the router-side unrouted count is unchanged (0 for S)
        let obs = Obstacles::new(&m, &rules, &|it| match it {
            crate::obstacles::RipItem::Track(t) => t.uuid.as_ref().map(|u| p.contains(u)).unwrap_or(false),
            crate::obstacles::RipItem::Via(v) => v.uuid.as_ref().map(|u| p.contains(u)).unwrap_or(false),
        }, true);
        assert!(conn::unrouted(&obs, &Default::default(), &["S".to_string()], &BTreeMap::new()).is_empty());
    }
}
