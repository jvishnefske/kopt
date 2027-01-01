//! Facts derived from the board alone (no configuration): which copper layers are for routing, which nets are
//! routed by tracks.

use crate::model::{Model, PolyH};
use crate::route::general::{select_nets, RouteOpts};

fn ring_area(p: &[(f64, f64)]) -> f64 {
    let n = p.len();
    let mut a = 0.0;
    for i in 0..n {
        let (x0, y0) = p[i];
        let (x1, y1) = p[(i + 1) % n];
        a += x0 * y1 - x1 * y0;
    }
    a.abs() / 2.0
}

fn poly_area(p: &PolyH) -> f64 {
    ring_area(&p.outer) - p.holes.iter().map(|h| ring_area(h)).sum::<f64>()
}

/// Fraction of the board outline covered by zones (fills where present, else outlines) on each copper layer.
pub fn zone_cover(m: &Model) -> Vec<(String, f64)> {
    let board: f64 = m.outline.iter().map(poly_area).sum::<f64>().max(1e-9);
    m.layer_names()
        .into_iter()
        .map(|l| {
            let mut a = 0.0;
            for z in m.zones.iter().filter(|z| !z.net.is_empty() && !z.teardrop) {
                match z.fills.get(&l) {
                    Some(ps) if !ps.is_empty() => a += ps.iter().map(poly_area).sum::<f64>(),
                    _ if z.layers.iter().any(|x| *x == l) => a += z.outline.iter().map(poly_area).sum::<f64>(),
                    _ => {}
                }
            }
            (l, a / board)
        })
        .collect()
}

/// Copper layers for signal routing: every copper layer except planes.
///
/// With the KiCad layer types in the model (`Layer::kind`) and at least one copper layer typed other than
/// `signal` (KiCad's default, so an all-`signal` board says nothing): outer layers route; an inner `power` layer is
/// a plane unless it carries tracks; inner `signal` / `mixed` layers route even when filled (a fully ripped board
/// keeps its filled signal layers). Otherwise (older models, all-`signal` boards, `jumper` layers) the heuristic:
/// a plane is an inner layer that carries zones over at least half the board and no tracks at all (a board
/// stripped of every track then counts every inner layer over the threshold as a plane).
///
/// A layer flagged `no_route` (`[route] layers` allowlist, see `apply_route_layers`) never routes, whatever the
/// rules above say.
pub fn routing_layers(m: &Model) -> Vec<String> {
    let names = m.layer_names();
    let n = names.len();
    let cover = zone_cover(m);
    let typed = layer_types_informative(m);
    let mut out = vec![];
    for (i, (l, c)) in cover.iter().enumerate() {
        let outer = i == 0 || i + 1 == n;
        let tracks = m.tracks.iter().any(|t| &t.layer == l);
        let no_route = m.layers.iter().any(|x| &x.name == l && x.no_route);
        let route = match (typed, m.layer_type(l)) {
            _ if no_route => false,
            _ if outer || tracks => true,
            (true, Some("power")) => false,
            (true, Some("signal" | "mixed")) => true,
            _ => *c < 0.5,
        };
        if route {
            out.push(l.clone());
        }
    }
    out
}

/// `[route] layers` / `kopt route --layers`: flag every copper layer of the extracted model JSON (`raw.json`) that
/// is not in `allow` as `no_route`. Errors on a name that is not a copper layer of the board, or an empty list.
pub fn apply_route_layers(raw: &mut serde_json::Value, allow: &[String]) -> anyhow::Result<()> {
    anyhow::ensure!(!allow.is_empty(), "[route] layers / --layers: empty list (give the copper layers the router may use)");
    let layers = raw.get_mut("layers").and_then(|l| l.as_array_mut()).ok_or_else(|| anyhow::anyhow!("model has no layers"))?;
    let names: Vec<String> = layers.iter().filter_map(|l| l.get("name").and_then(|n| n.as_str()).map(String::from)).collect();
    for a in allow {
        anyhow::ensure!(names.contains(a), "[route] layers / --layers: {a:?} is not a copper layer of the board ({})", names.join(", "));
    }
    for l in layers.iter_mut() {
        let name = l.get("name").and_then(|n| n.as_str()).unwrap_or_default().to_string();
        if !allow.contains(&name) {
            l["no_route"] = serde_json::Value::Bool(true);
        }
    }
    Ok(())
}

/// The board's layer types carry information: some copper layer is typed `power` or `mixed` (KiCad's default is
/// `signal` for every layer).
pub fn layer_types_informative(m: &Model) -> bool {
    m.layers.iter().any(|l| matches!(l.kind.as_deref(), Some("power" | "mixed")))
}

/// Inner copper layers that are planes (the complement of `routing_layers` among the copper layers).
pub fn plane_layers(m: &Model) -> Vec<String> {
    let r = routing_layers(m);
    m.layer_names().into_iter().filter(|l| !r.contains(l)).collect()
}

/// How a net with >= 2 pads gets connected (`net_kinds`).
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, serde::Serialize)]
#[serde(rename_all = "snake_case")]
pub enum NetKind {
    /// no zone: tracks (`signal_nets`)
    Signal,
    /// a zone net with fill on some layer: pads join it through vias (fan-out) or tracks to the fill
    Plane,
    /// a zone net without any fill (unfilled zone, every island removed): its pads must be joined by tracks
    ZoneTracks,
}

/// Zone nets with >= 2 pads (the ones the scorer counts), sorted.
pub fn zone_nets_scored(m: &Model) -> Vec<String> {
    let pads = m.pad_counts();
    m.zone_nets().into_iter().filter(|n| pads.get(n).copied().unwrap_or(0) >= 2).collect()
}

/// Copper layers on which `net` has fill (non-teardrop zones, last-known fills), top to bottom.
pub fn fill_layers(m: &Model, net: &str) -> Vec<String> {
    m.layer_names()
        .into_iter()
        .filter(|l| m.zones.iter().any(|z| z.net == net && !z.teardrop && z.fills.get(l).map(|ps| ps.iter().any(|p| p.outer.len() >= 3 && poly_area(p) > 1e-9)).unwrap_or(false)))
        .collect()
}

/// The kind of every net with >= 2 pads (`NetKind`).
pub fn net_kinds(m: &Model) -> std::collections::BTreeMap<String, NetKind> {
    let mut out: std::collections::BTreeMap<String, NetKind> = signal_nets(m).into_iter().map(|n| (n, NetKind::Signal)).collect();
    for n in zone_nets_scored(m) {
        let k = if fill_layers(m, &n).is_empty() { NetKind::ZoneTracks } else { NetKind::Plane };
        out.insert(n, k);
    }
    out
}

/// Nearest fill of `net` to point `p` over every copper layer: (layer, distance; 0 inside the fill). None: the net
/// has no fill. A pad whose nearest fill is far (several via pitches) can only be joined by a track.
pub fn nearest_fill(m: &Model, net: &str, p: crate::geom::P) -> Option<(String, f64)> {
    use crate::geom::Shape;
    let pt = Shape::Point(p);
    let mut best: Option<(String, f64)> = None;
    for z in m.zones.iter().filter(|z| z.net == net && !z.teardrop) {
        for (l, ps) in &z.fills {
            for q in ps.iter().filter(|q| q.outer.len() >= 3) {
                let d = Shape::Poly(q.outer.clone(), q.holes.clone()).distance(&pt);
                if best.as_ref().map(|b| d < b.1).unwrap_or(true) {
                    best = Some((l.clone(), d));
                }
            }
        }
    }
    best
}

/// Nets routed with tracks: >= 2 pads, not a zone net (`general::select_nets` with the defaults).
pub fn signal_nets(m: &Model) -> Vec<String> {
    select_nets(m, &RouteOpts::default())
}

/// Every net the scorer counts: signal nets and zone nets with >= 2 pads.
pub fn scored_nets(m: &Model) -> Vec<String> {
    let pads = m.pad_counts();
    let mut v = signal_nets(m);
    v.extend(m.zone_nets().into_iter().filter(|n| pads.get(n).copied().unwrap_or(0) >= 2));
    v.sort();
    v.dedup();
    v
}

#[cfg(test)]
mod fidelity_tests {
    use super::*;
    use crate::obstacles::Obstacles;
    use crate::rules::Rules;
    use crate::zoo::fixtures;

    fn teardropped() -> Model {
        let mut m = fixtures::routed();
        m.zones = serde_json::from_value(serde_json::json!([{"net": "SIG1", "layers": ["F.Cu"], "name": "", "teardrop": true,
            "outline": [{"outer": [[10.8, 9.7], [11.6, 9.9], [11.6, 10.1], [10.8, 10.3]]}],
            "fills": {"F.Cu": [{"outer": [[10.8, 9.7], [11.6, 9.9], [11.6, 10.1], [10.8, 10.3]], "holes": []}]}}]))
        .unwrap();
        m
    }

    #[test]
    fn teardrops_are_not_zone_nets_but_obstacles() {
        let m = teardropped();
        assert!(m.zone_nets().is_empty(), "a teardrop does not make a zone net");
        assert_eq!(signal_nets(&m), vec!["SIG1".to_string()]);
        let rules = Rules::new(&m, &crate::config::Config::default());
        let obs = Obstacles::new(&m, &rules, &|_| false, true);
        assert_eq!(obs.items.iter().filter(|i| i.refd == "zone").count(), 1, "teardrop copper is an obstacle");
        // a foreign track through the teardrop is illegal
        let (ok, _) = obs.check_track((11.3, 8.0), (11.3, 12.0), 0.2, "FAST_A", "F.Cu", &rules);
        assert!(!ok);
        // ripping the net's tracks takes its teardrops along
        let ed = crate::route::general::Edits { rip_nets: vec!["SIG1".into()], rip_mode: "existing".into(), ..Default::default() };
        assert!(m.apply(&ed).zones.is_empty());
        // an edit that rips nothing keeps them
        assert_eq!(m.apply(&crate::route::general::Edits::default()).zones.len(), 1);
        // old JSON (no teardrop key) loads; the flag round-trips and is absent when false
        let s = serde_json::to_string(&m).unwrap();
        assert!(s.contains("\"teardrop\":true"));
        assert!(!serde_json::to_string(&fixtures::ball_field()).unwrap().contains("teardrop"));
    }

    #[test]
    fn layer_types_decide_routing_layers() {
        // four layers, an inner layer fully filled and no tracks anywhere (a ripped board)
        let mut m = fixtures::ball_field();
        m.layers = serde_json::from_value(serde_json::json!([{"id": 0, "name": "F.Cu"}, {"id": 1, "name": "In1.Cu"}, {"id": 2, "name": "In2.Cu"}, {"id": 3, "name": "B.Cu"}])).unwrap();
        for z in m.zones.iter_mut() {
            z.layers = vec!["In1.Cu".into(), "In2.Cu".into()];
            let f = z.fills.remove("B.Cu").unwrap();
            z.fills.insert("In1.Cu".into(), f.clone());
            z.fills.insert("In2.Cu".into(), f);
        }
        assert_eq!(routing_layers(&m), vec!["F.Cu", "B.Cu"], "no types: both filled inner layers look like planes");
        let all_signal = |m: &mut Model| m.layers.iter_mut().for_each(|l| l.kind = Some("signal".into()));
        all_signal(&mut m);
        assert_eq!(routing_layers(&m), vec!["F.Cu", "B.Cu"], "all-signal (KiCad default) says nothing");
        m.layers[2].kind = Some("power".into());
        assert_eq!(routing_layers(&m), vec!["F.Cu", "In1.Cu", "B.Cu"], "typed board: a filled signal layer still routes");
        assert_eq!(plane_layers(&m), vec!["In2.Cu"]);
        assert!(serde_json::to_string(&m.layers[2]).unwrap().contains("\"type\":\"power\""));
    }

    #[test]
    fn route_layers_allowlist_beats_the_derivation() {
        // a typed board whose inner power layer carries tracks: derived as a routing layer
        let mut m = fixtures::ball_field();
        m.layers = serde_json::from_value(serde_json::json!([{"id": 0, "name": "F.Cu"}, {"id": 1, "name": "In1.Cu", "type": "signal"},
            {"id": 2, "name": "In2.Cu", "type": "power"}, {"id": 3, "name": "B.Cu"}])).unwrap();
        m.tracks.extend(serde_json::from_value::<Vec<crate::model::Track>>(serde_json::json!([
            {"net": "GND", "layer": "In2.Cu", "a": [0.0, 0.0], "b": [1.0, 0.0], "w": 0.2, "uuid": "p1"}])).unwrap());
        assert_eq!(routing_layers(&m), vec!["F.Cu", "In1.Cu", "In2.Cu", "B.Cu"], "a power layer with tracks routes");
        // the untouched model serialises as before (no `no_route` key): board hashes hold
        assert!(!serde_json::to_string(&m.layers).unwrap().contains("no_route"));
        let mut raw = serde_json::to_value(&m).unwrap();
        apply_route_layers(&mut raw, &["F.Cu".into(), "In1.Cu".into(), "B.Cu".into()]).unwrap();
        let m2: Model = serde_json::from_value(raw).unwrap();
        assert_eq!(routing_layers(&m2), vec!["F.Cu", "In1.Cu", "B.Cu"]);
        assert_eq!(plane_layers(&m2), vec!["In2.Cu"]);
        // an outer layer can be excluded too
        let mut raw = serde_json::to_value(&m).unwrap();
        apply_route_layers(&mut raw, &["In1.Cu".into(), "B.Cu".into()]).unwrap();
        let m3: Model = serde_json::from_value(raw).unwrap();
        assert_eq!(routing_layers(&m3), vec!["In1.Cu", "B.Cu"]);
        // unknown names and an empty list are errors
        let mut raw = serde_json::to_value(&m).unwrap();
        assert!(apply_route_layers(&mut raw, &["In9.Cu".into()]).is_err());
        assert!(apply_route_layers(&mut raw, &[]).is_err());
    }

    #[test]
    fn multi_outline_pads_and_net_ties_are_conservative() {
        let mut m = fixtures::two_nets();
        // R2 pad 2 (FAST_A, at 20.825, 10) gets a second copper island 1 mm to the right on F.Cu
        let p = &mut m.footprints[1].pads[1];
        let sq = |x: f64, y: f64, h: f64| vec![(x - h, y - h), (x + h, y - h), (x + h, y + h), (x - h, y + h)];
        p.polys = Some([("F.Cu".to_string(), vec![sq(20.825, 10.0, 0.4), sq(21.825, 10.0, 0.3)])].into_iter().collect());
        let rules = Rules::new(&m, &crate::config::Config::default());
        let obs = Obstacles::new(&m, &rules, &|_| false, true);
        let (ok, _) = obs.check_track((21.825, 8.0), (21.825, 12.0), 0.2, "SIG1", "F.Cu", &rules);
        assert!(!ok, "the second island is copper too");
        // a net-tie graphic between two pads: its nets may touch it, others may not
        m.copper = vec![crate::model::CopperShape { net: String::new(), layer: "F.Cu".into(), poly: sq(15.0, 10.0, 0.2), reference: "NT1".into(), net_tie: vec!["GND".into(), "SIG1".into()] }];
        let obs = Obstacles::new(&m, &rules, &|_| false, true);
        assert!(obs.check_track((14.0, 10.0), (15.0, 10.0), 0.2, "SIG1", "F.Cu", &rules).0);
        assert!(!obs.check_track((14.0, 10.0), (15.0, 10.0), 0.2, "FAST_A", "F.Cu", &rules).0);
        // copper graphics join nothing: the unrouted count is unchanged
        let b0 = crate::zoo::Board::new(fixtures::two_nets());
        let b1 = crate::zoo::Board::new(m.clone());
        let ctx = crate::zoo::Ctx::plain(0);
        assert_eq!(crate::zoo::score::fast(&b0, &ctx).unrouted, crate::zoo::score::fast(&b1, &ctx).unrouted);
        assert_ne!(b0.hex(), b1.hex(), "copper graphics are part of the board hash");
        // a model without the new fields hashes as before (no `copper` key)
        let mut m2 = fixtures::two_nets();
        m2.features.insert("teardrop_zones".into(), 3);
        assert_eq!(crate::zoo::Board::new(m2).hex(), b0.hex(), "features are not hashed");
    }
}
