//! Buses and differential pairs from an IC (TSSOP, one column used) to a connector (FPC), either around a 90
//! degree bend (nested L's with 45 degree chamfers) or straight with a lateral offset (nested jogs, the pins fan
//! from the IC pitch to the connector pitch). Obstacles: mounting holes and keep-out rule areas off the
//! reference corridor (one in the inner corner of the bend, where the short cut would go). With `bus2`, a second
//! bus between two THT headers crosses the first one and can only be finished on the other layer.

use super::{class, Params};
use crate::board::{lib, Board, ZoneDef};
use crate::geom::{self, P};
use crate::rng::Rng;
use kopt::model::{PolyH, RuleArea};

pub fn gen(p: &Params, seed: u64) -> Board {
    let m = p.u("n", 12).max(2);
    let pairs = p.u("pairs", 2).min(m / 2);
    let layers = p.u("layers", 2);
    let bend = p.b("bend", true);
    let holes = p.u("holes", 3);
    let keepouts = p.u("keepouts", 2);
    let bus2 = p.u("bus2", if layers >= 2 { 6 } else { 0 });
    let pa = p.f("pitch_a", 0.65);
    let pb = p.f("pitch_b", 0.5f64.max(pa));
    let mut rng = Rng::new(seed);
    let mut b = Board::new("bus", layers, [0.0, 0.0, 1.0, 1.0]);
    let (w, clr) = if layers <= 2 { (0.127, 0.127) } else { (0.1, 0.1) };
    let (vd, vdr) = if layers <= 2 { (0.5, 0.3) } else { (0.45, 0.2) };
    b.class("Default", class(clr, w, vd, vdr));
    let mut dc = class(clr, w, vd, vdr);
    dc.dp_width = w;
    dc.dp_gap = (pa - w).max(clr);
    dc.patterns = vec!["DP*".into()];
    b.class("DIFF", dc);

    // U1: TSSOP, only its right column carries the bus
    let rows = m.max(4);
    let u_def = lib::dual(2 * rows, pa, 5.8, pa * 0.5, 1.5, "TSSOP");
    let u1 = b.place(&u_def, "U1", (0.0, 0.0), 0.0, 'F');
    let mut right: Vec<(f64, String)> = b.fps[u1].pads.iter().filter(|x| x.at.0 > 0.0).map(|x| (x.at.1, x.num.clone())).collect();
    right.sort_by(|a, b| a.0.partial_cmp(&b.0).unwrap());
    let off = (rows - m) / 2;
    let used: Vec<(f64, String)> = right[off..off + m].to_vec();
    let xa = b.fps[u1].pads.iter().find(|x| x.num == used[0].1).unwrap().at.0;
    // nets: pairs first (adjacent), then single-ended
    let mut nets = vec![];
    for k in 0..pairs {
        nets.push(b.net(&format!("DP{k}_P"), "DIFF"));
        nets.push(b.net(&format!("DP{k}_N"), "DIFF"));
    }
    for k in 0..m - 2 * pairs {
        nets.push(b.net(&format!("BUS{k}"), "Default"));
    }
    rng.shuffle(&mut nets[2 * pairs..]);
    let j_def = lib::fpc(m, pb);
    let mut corridor: Vec<(P, P)> = vec![];
    let mut mh_at: Option<P> = None;
    if bend {
        let l1 = 3.0 + rng.range(0.0, 4.0);
        let l2 = 3.0 + rng.range(0.0, 4.0);
        let c = 1.0;
        let y0 = used[0].0;
        let yj = y0 - l2 - 1.0;
        let x0 = xa + l1 + c;
        let mid = x0 + (m - 1) as f64 * pb / 2.0;
        let jf = b.place(&j_def, "J1", (mid, yj), 180.0, 'F');
        let mut jp: Vec<(f64, String)> = b.fps[jf].pads.iter().filter(|x| x.num != "MP").map(|x| (x.at.0, x.num.clone())).collect();
        jp.sort_by(|a, b| a.0.partial_cmp(&b.0).unwrap());
        for i in 0..m {
            let net = nets[i].clone();
            b.connect(u1, &used[i].1, &net);
            b.connect(jf, &jp[i].1, &net);
            let s = b.pad(u1, &used[i].1).at;
            let e = b.pad(jf, &jp[i].1).at;
            let pts = [s, (e.0 - c, s.1), (e.0, s.1 - c), e];
            for w2 in pts.windows(2) {
                corridor.push((w2[0], w2[1]));
            }
            b.path(&net, "F.Cu", &pts, w);
        }
        // the inner corner: a mounting hole where the short cut would go
        let yi = used[0].0;
        let xi = jp[0].0;
        let at = (xi - c - 2.6, yi - 2.6);
        if at.0 > xa + 2.0 {
            mh_at = Some(at);
        }
    } else {
        let l = 6.0 + rng.range(0.0, 6.0);
        let dy = -rng.range(0.0, 3.0);
        let umax = used[m - 1].0;
        let sx: Vec<f64> = (0..m).map(|i| umax + dy - (m - 1 - i) as f64 * pb).collect();
        let xj = xa + l + (m as f64) * (pb - pa).abs() + 2.0;
        let mid = (sx[0] + sx[m - 1]) / 2.0;
        // FPC pins along local x; rotate so they run along y, mechanical pads away from U1
        let jf = b.place(&j_def, "J1", (xj, mid), 90.0, 'F');
        let mut jp: Vec<(f64, String)> = b.fps[jf].pads.iter().filter(|x| x.num != "MP").map(|x| (x.at.1, x.num.clone())).collect();
        jp.sort_by(|a, b| a.0.partial_cmp(&b.0).unwrap());
        let a = xa + 1.5;
        for i in 0..m {
            let net = nets[i].clone();
            b.connect(u1, &used[i].1, &net);
            b.connect(jf, &jp[i].1, &net);
            let s = b.pad(u1, &used[i].1).at;
            let e = b.pad(jf, &jp[i].1).at;
            let sh = s.1 - e.1;
            let pts = [s, (a, s.1), (a + sh.abs(), e.1), e];
            for w2 in pts.windows(2) {
                corridor.push((w2[0], w2[1]));
            }
            b.path(&net, "F.Cu", &pts, w);
        }
    }
    // second bus between two headers, crossing the first one (reference on the last layer)
    if bus2 > 0 && layers >= 2 {
        let hdr = lib::header(1, bus2, 2.54);
        let ys: Vec<f64> = corridor.iter().flat_map(|(a, b)| [a.1, b.1]).collect();
        let xs: Vec<f64> = corridor.iter().flat_map(|(a, b)| [a.0, b.0]).collect();
        let (ymin, ymax) = (ys.iter().cloned().fold(f64::INFINITY, f64::min), ys.iter().cloned().fold(f64::NEG_INFINITY, f64::max));
        let (xmin, xmax) = (xs.iter().cloned().fold(f64::INFINITY, f64::min), xs.iter().cloned().fold(f64::NEG_INFINITY, f64::max));
        let x0 = (xmin + xmax) / 2.0 - (bus2 as f64 - 1.0) * 1.27;
        let x0 = x0.max(xa + 2.5);
        let h1 = b.place(&hdr, "J2", (x0, ymin - 5.5), 0.0, 'F');
        let h2 = b.place(&hdr, "J3", (x0, ymax + 4.0), 0.0, 'F');
        let last = b.layer_names().last().unwrap().clone();
        for k in 0..bus2 {
            let net = b.net(&format!("X{k}"), "Default");
            let n = (k + 1).to_string();
            b.connect(h1, &n, &net);
            b.connect(h2, &n, &net);
            let (s, e) = (b.pad(h1, &n).at, b.pad(h2, &n).at);
            b.path(&net, &last, &[s, e], w);
        }
    }
    if let Some(at) = mh_at {
        if clear_of_items(&b, at, 1.1 + 0.6) {
            b.place(&lib::mounting_hole(2.2), "MH1", at, 0.0, 'F');
        }
    }
    // board
    let mut pts: Vec<P> = b.fps.iter().flat_map(|f| [(f.court[0], f.court[1]), (f.court[2], f.court[3])]).collect();
    for (a, c) in &corridor {
        pts.push(*a);
        pts.push(*c);
    }
    let bb = geom::bbox(&pts);
    let mg = 4.0;
    super::ring::shift(&mut b, (-bb[0] + mg, -bb[1] + mg));
    let size = [0.0, 0.0, (bb[2] - bb[0] + 2.0 * mg).ceil(), (bb[3] - bb[1] + 2.0 * mg).ceil()];
    b.outline = size;
    // random obstacles away from all copper of the reference
    let mut nh = b.fps.iter().filter(|f| f.reference.starts_with("MH")).count();
    let mut tries = 0;
    let hole = lib::mounting_hole(2.2);
    while nh < holes && tries < 200 {
        tries += 1;
        let at = (rng.range(3.0, size[2] - 3.0), rng.range(3.0, size[3] - 3.0));
        if clear_of(&b, at, 1.1 + 0.6) {
            nh += 1;
            b.place(&hole, &format!("MH{nh}"), at, 0.0, 'F');
        }
    }
    let mut nk = 0;
    tries = 0;
    let names = b.layer_names();
    while nk < keepouts && tries < 200 {
        tries += 1;
        let (wk, hk) = (rng.range(1.5, 4.0), rng.range(1.5, 4.0));
        let at = (rng.range(1.0, size[2] - 1.0 - wk), rng.range(1.0, size[3] - 1.0 - hk));
        let c = (at.0 + wk / 2.0, at.1 + hk / 2.0);
        if clear_of(&b, c, (wk * wk + hk * hk).sqrt() / 2.0 + 0.3) {
            nk += 1;
            let l = names[rng.below(names.len())].clone();
            b.rule_areas.push(RuleArea {
                name: format!("KEEPOUT{nk}"),
                layers: vec![l],
                outline: vec![PolyH { outer: vec![at, (at.0 + wk, at.1), (at.0 + wk, at.1 + hk), (at.0, at.1 + hk)].into_iter().map(geom::snapp).collect(), holes: vec![] }],
                no_tracks: true,
                no_vias: true,
                no_pads: false,
                no_zones: true,
                no_footprints: false,
            });
        }
    }
    if layers >= 4 {
        let o = vec![(0.0, 0.0), (size[2], 0.0), (size[2], size[3]), (0.0, size[3])];
        let g = b.net("GND", "Default");
        // a ground plane needs ground pads: the TSSOP's unused left column
        let left: Vec<String> = b.fps[u1].pads.iter().filter(|x| x.at.0 < b.fps[u1].at.0).map(|x| x.num.clone()).take(2).collect();
        for n in &left {
            b.connect(u1, n, &g);
            let pa = b.pad(u1, n).at;
            let v = (pa.0 - 1.2, pa.1);
            b.path(&g, "F.Cu", &[pa, v], w);
            b.via(&g, v, vd, vdr);
        }
        b.zones.push(ZoneDef { net: g, layers: vec![names[1].clone()], priority: 0, name: "GND_PLANE".into(), outline: o, clearance: 0.2, thermal_gap: 0.3, thermal_width: 0.3, pad_connection: 1 });
    }
    b.meta.notes.push(format!("bus of {m} ({pairs} pairs), bend {bend}, second bus {bus2}"));
    b
}

/// a disc of radius r at c keeps 0.3 mm from every pad, track and via of the board and from the board edge
pub fn clear_of(b: &Board, c: P, r: f64) -> bool {
    if !clear_of_items(b, c, r) {
        return false;
    }
    let [x0, y0, x1, y1] = b.outline;
    c.0 - r > x0 + 0.5 && c.0 + r < x1 - 0.5 && c.1 - r > y0 + 0.5 && c.1 + r < y1 - 0.5
}

/// a disc of radius r at c keeps 0.3 mm from every footprint courtyard, track and via
pub fn clear_of_items(b: &Board, c: P, r: f64) -> bool {
    let m = 0.3;
    for f in &b.fps {
        if c.0 + r + m < f.court[0] || c.0 - r - m > f.court[2] || c.1 + r + m < f.court[1] || c.1 - r - m > f.court[3] {
            continue;
        }
        return false;
    }
    for t in &b.tracks {
        if geom::point_seg(c, t.a, t.b) < r + t.w / 2.0 + m {
            return false;
        }
    }
    for v in &b.vias {
        if geom::dist(c, (v.x, v.y)) < r + v.d / 2.0 + m {
            return false;
        }
    }
    true
}
