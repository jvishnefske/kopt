//! Small in-code boards for the contract test-suite and smoke runs (`kopt-rs zoo fixtures --out DIR` writes them
//! as model JSON for `zoo battle`). Generic on purpose: no names or rules of any real board.

use serde_json::{json, Value};

use crate::model::Model;

fn pad(num: &str, net: &str, x: f64, y: f64, w: f64, h: f64) -> Value {
    json!({"num": num, "net": net, "x": x, "y": y, "w": w, "h": h, "layers": ["F.Cu"], "type": "smd",
           "poly": [[x - w / 2.0, y - h / 2.0], [x + w / 2.0, y - h / 2.0], [x + w / 2.0, y + h / 2.0], [x - w / 2.0, y + h / 2.0]]})
}

fn base(size: f64, layers: &[&str], nets: &[&str], fps: Vec<Value>, tracks: Value, vias: Value, zones: Value) -> Model {
    let ls: Vec<Value> = layers.iter().enumerate().map(|(i, n)| json!({"id": i, "name": n})).collect();
    let ns: serde_json::Map<String, Value> = nets.iter().map(|n| (n.to_string(), json!({"class": "Default"}))).collect();
    serde_json::from_value(json!({
        "layers": ls,
        "rules": {"copper_edge": 0.3, "hole_clearance": 0.25, "hole_to_hole": 0.25, "min_clearance": 0.0, "min_track": 0.1, "min_via_d": 0.4, "min_drill": 0.2},
        "netclasses": {"Default": {"clearance": 0.2, "track": 0.2, "via_d": 0.6, "via_drill": 0.3}},
        "nets": ns,
        "outline": [{"outer": [[0, 0], [size, 0], [size, size], [0, size]], "holes": []}],
        "outline_bbox": [0, 0, size, size],
        "footprints": fps, "tracks": tracks, "vias": vias, "zones": zones
    }))
    .unwrap()
}

fn two_pad(r: &str, x: f64, y: f64, n1: &str, n2: &str) -> Value {
    json!({"ref": r, "x": x, "y": y, "side": "F", "bbox": [x - 1.0, y - 0.6, x + 1.0, y + 0.6],
           "courtyard": [{"outer": [[x - 1.0, y - 0.6], [x + 1.0, y - 0.6], [x + 1.0, y + 0.6], [x - 1.0, y + 0.6]]}],
           "pads": [pad("1", n1, x - 0.825, y, 0.8, 0.95), pad("2", n2, x + 0.825, y, 0.8, 0.95)]})
}

/// 30 x 30 mm, 2 layers, two resistors: SIG1 between them (unrouted), GND and FAST_A one pad each.
pub fn two_nets() -> Model {
    base(30.0, &["F.Cu", "B.Cu"], &["SIG1", "GND", "FAST_A"], vec![two_pad("R1", 10.0, 10.0, "GND", "SIG1"), two_pad("R2", 20.0, 10.0, "SIG1", "FAST_A")], json!([]), json!([]), json!([]))
}

/// 40 x 40 mm, 2 layers: six two-pin nets whose straight paths cross (needs vias or detours).
pub fn crossing() -> Model {
    crossing_n(3, 8.0)
}

/// `n` horizontal and `n` vertical two-pin nets at pitch `step` mm that all cross (a congested board for the
/// budget checks: the routers' searches are long enough for a tight budget to bind).
pub fn crossing_n(n: usize, step: f64) -> Model {
    let mut fps = vec![];
    let mut nets = vec![];
    let size = 16.0 + step * n as f64;
    for i in 0..n {
        let y = 10.0 + step * i as f64;
        let (a, b) = (format!("H{i}"), format!("V{i}"));
        fps.push(two_pad(&format!("R{}", i), 6.0, y, "", &a));
        fps.push(two_pad(&format!("R{}", 100 + i), size - 6.0, y, &a, ""));
        let x = 12.0 + step * i as f64;
        fps.push(json!({"ref": format!("C{}", i), "x": x, "y": 4.0, "side": "F", "bbox": [x - 0.6, 3.0, x + 0.6, 5.0], "pads": [pad("1", &b, x, 4.0, 0.8, 0.8)]}));
        fps.push(json!({"ref": format!("C{}", 100 + i), "x": x, "y": size - 4.0, "side": "F", "bbox": [x - 0.6, size - 5.0, x + 0.6, size - 3.0], "pads": [pad("1", &b, x, size - 4.0, 0.8, 0.8)]}));
        nets.push(a);
        nets.push(b);
    }
    let nr: Vec<&str> = nets.iter().map(|s| s.as_str()).collect();
    base(size, &["F.Cu", "B.Cu"], &nr, fps, json!([]), json!([]), json!([]))
}

/// 20 x 20 mm, 2 layers: a 4 x 4 ball field at 1.0 mm pitch; the four centre balls go to pads outside the field,
/// the outer balls are one-pad nets (obstacles). A GND plane on B.Cu with one ball on GND and a pad joined to it.
pub fn ball_field() -> Model {
    let mut balls = vec![];
    let mut nets: Vec<String> = vec!["GND".into()];
    let mut fps = vec![];
    for j in 0..4 {
        for i in 0..4 {
            let (x, y) = (8.5 + i as f64, 8.5 + j as f64);
            let inner = (1..=2).contains(&i) && (1..=2).contains(&j);
            let net = if inner { format!("S{i}{j}") } else if (i, j) == (0, 0) { "GND".into() } else { format!("B{i}{j}") };
            if !nets.contains(&net) {
                nets.push(net.clone());
            }
            let poly: Vec<[f64; 2]> = (0..12).map(|k| { let a = k as f64 * std::f64::consts::TAU / 12.0; [x + 0.2 * a.cos(), y + 0.2 * a.sin()] }).collect();
            balls.push(json!({"num": format!("{i}{j}"), "net": net, "x": x, "y": y, "w": 0.4, "h": 0.4, "layers": ["F.Cu"], "type": "smd", "poly": poly}));
            if inner {
                let (px, py) = (if i == 1 { 3.0 } else { 17.0 }, if j == 1 { 6.0 } else { 14.0 });
                fps.push(json!({"ref": format!("R{i}{j}"), "x": px, "y": py, "side": "F", "bbox": [px - 0.5, py - 0.5, px + 0.5, py + 0.5], "pads": [pad("1", &net, px, py, 0.6, 0.6)]}));
            }
        }
    }
    fps.insert(0, json!({"ref": "U1", "x": 10.0, "y": 10.0, "side": "F", "bbox": [8.0, 8.0, 12.0, 12.0], "pads": balls}));
    fps.push(json!({"ref": "C1", "x": 10.0, "y": 17.0, "side": "F", "bbox": [9.5, 16.5, 10.5, 17.5], "pads": [pad("1", "GND", 10.0, 17.0, 0.6, 0.6)]}));
    let nr: Vec<&str> = nets.iter().map(|s| s.as_str()).collect();
    let zones = json!([{"net": "GND", "layers": ["B.Cu"], "name": "G", "outline": [{"outer": [[0, 0], [20, 0], [20, 20], [0, 20]]}],
                        "fills": {"B.Cu": [{"outer": [[0.5, 0.5], [19.5, 0.5], [19.5, 19.5], [0.5, 19.5]], "holes": []}]}}]);
    base(20.0, &["F.Cu", "B.Cu"], &nr, fps, json!([]), json!([]), zones)
}

/// 40 x 40 mm, 2 layers: a GND plane on B.Cu split in two pieces by a 4 mm gap at x 20..24 (the main piece left,
/// the larger). GND pads on F.Cu: A (5, 5) with a via into the main piece, C (32, 32) with a via into the small
/// piece (only when `pad_on_small`: else the small piece is a pad-less island), B (32, 8) open, 12 mm from the main
/// piece. Split-plane landing (P1c-2): B can only join the small piece.
pub fn split_plane(pad_on_small: bool) -> Model {
    let one = |r: &str, x: f64, y: f64| json!({"ref": r, "x": x, "y": y, "side": "F", "bbox": [x - 0.5, y - 0.5, x + 0.5, y + 0.5], "pads": [pad("1", "GND", x, y, 0.6, 0.6)]});
    let mut fps = vec![one("A1", 5.0, 5.0), one("B1", 32.0, 8.0)];
    let via = |x: f64, y: f64| json!({"net": "GND", "x": x, "y": y, "d": 0.6, "drill": 0.3, "kind": "through", "top": "F.Cu", "bot": "B.Cu"});
    let mut vias = vec![via(5.0, 5.0)];
    if pad_on_small {
        fps.push(one("C1", 32.0, 32.0));
        vias.push(via(32.0, 32.0));
    }
    let zones = json!([{"net": "GND", "layers": ["B.Cu"], "name": "G", "outline": [{"outer": [[0, 0], [40, 0], [40, 40], [0, 40]]}],
                        "fills": {"B.Cu": [{"outer": [[0.5, 0.5], [20.0, 0.5], [20.0, 39.5], [0.5, 39.5]], "holes": []},
                                           {"outer": [[24.0, 0.5], [39.5, 0.5], [39.5, 39.5], [24.0, 39.5]], "holes": []}]}}]);
    base(40.0, &["F.Cu", "B.Cu"], &["GND"], fps, json!([]), json!(vias), zones)
}

/// A board with pads but no nets at all.
pub fn empty_netlist() -> Model {
    let mut m = base(10.0, &["F.Cu", "B.Cu"], &[], vec![two_pad("R1", 5.0, 5.0, "", "")], json!([]), json!([]), json!([]));
    m.nets.clear();
    m
}

/// `two_nets` with SIG1 already routed (a fully routed board).
pub fn routed() -> Model {
    let mut m = two_nets();
    m.tracks = serde_json::from_value(json!([{"net": "SIG1", "layer": "F.Cu", "a": [10.825, 10.0], "b": [19.175, 10.0], "w": 0.2, "uuid": "r1"}])).unwrap();
    m
}

/// Every fixture, by name (sorted).
pub fn all() -> Vec<(&'static str, Model)> {
    vec![("ball_field", ball_field()), ("crossing", crossing()), ("dense", crossing_n(10, 1.5)), ("empty_netlist", empty_netlist()), ("routed", routed()), ("two_nets", two_nets())]
}

/// The directory of local model JSON fixtures that some tests run on when present (`$KOPT_WORK_CORPUS`, default
/// `<repo>/work/corpus`, untracked); those tests pass vacuously without it.
#[cfg(test)]
pub fn work_corpus() -> std::path::PathBuf {
    std::env::var_os("KOPT_WORK_CORPUS").map(std::path::PathBuf::from).unwrap_or_else(|| std::path::PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../work/corpus"))
}
