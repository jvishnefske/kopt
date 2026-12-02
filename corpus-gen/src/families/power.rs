//! Power sections: ICs (QFN-24 with exposed pad, SOIC-8) with several supply and ground pins, a decoupling cap
//! at every supply pin, a regulator (SOT-23) with bulk caps and a THT input connector. Every supply net is a
//! zone net: GND plane, VCC plane (or VCC_A / VCC_B split planes), a VIN pour on the bottom, optionally a top
//! GND pour. The reference is the plane fan-out: a via and a short stub per SMD power pad, placed where it keeps
//! every clearance. With `signals > 0` a few signal nets between IC pins are added (feasibility unknown).

use super::{class, Params};
use crate::board::{lib, Board, Kind, ZoneDef};
use crate::geom::{self, P};
use crate::rng::Rng;

/// would a through via (diameter d, drill dr) of `net` at c, plus a stub track (width w) from `from`, keep all
/// clearances against the copper and holes already on the board?
pub fn via_fits(b: &Board, net: &str, c: P, d: f64, dr: f64, from: Option<P>, w: f64) -> bool {
    let clr_n = b.clearance(net);
    let [x0, y0, x1, y1] = b.outline;
    let edge = b.fab.copper_edge;
    if c.0 - d / 2.0 < x0 + edge || c.0 + d / 2.0 > x1 - edge || c.1 - d / 2.0 < y0 + edge || c.1 + d / 2.0 > y1 - edge {
        return false;
    }
    let via_poly = geom::circle_poly(c, d / 2.0, 16);
    let stub_ok = |poly: &[P], clr: f64| -> bool {
        match from {
            Some(f) => geom::seg_poly(f, c, poly) - w / 2.0 >= clr,
            None => true,
        }
    };
    for f in &b.fps {
        for p in &f.pads {
            if p.drill > 0.0 && geom::dist(p.at, c) - p.drill / 2.0 - dr / 2.0 < b.fab.hole_to_hole {
                return false;
            }
            if p.kind == Kind::Npth {
                if geom::dist(p.at, c) - p.drill / 2.0 - d / 2.0 < b.fab.hole_clearance {
                    return false;
                }
                continue;
            }
            if p.net == net && !p.net.is_empty() {
                continue;
            }
            let clr = clr_n.max(b.clearance(&p.net));
            if geom::poly_poly(&via_poly, &p.poly) < clr {
                return false;
            }
            if p.layers.iter().any(|l| l == "F.Cu") && !stub_ok(&p.poly, clr) {
                return false;
            }
        }
    }
    for t in &b.tracks {
        if t.net == net {
            continue;
        }
        let clr = clr_n.max(b.clearance(&t.net));
        if geom::point_seg(c, t.a, t.b) - t.w / 2.0 - d / 2.0 < clr {
            return false;
        }
        if t.layer == "F.Cu" {
            if let Some(f) = from {
                if geom::seg_seg(f, c, t.a, t.b) - t.w / 2.0 - w / 2.0 < clr {
                    return false;
                }
            }
        }
    }
    for v in &b.vias {
        let dd = geom::dist((v.x, v.y), c);
        if dd - v.drill / 2.0 - dr / 2.0 < b.fab.hole_to_hole {
            return false;
        }
        if v.net == net {
            continue;
        }
        let clr = clr_n.max(b.clearance(&v.net));
        if dd - v.d / 2.0 - d / 2.0 < clr {
            return false;
        }
        if let Some(f) = from {
            if geom::point_seg((v.x, v.y), f, c) - v.d / 2.0 - w / 2.0 < clr {
                return false;
            }
        }
    }
    true
}

/// fan out one SMD pad to a plane: try positions around the pad, nearest first
pub fn fanout(b: &mut Board, fp: usize, num: &str, d: f64, dr: f64, w: f64, prefer: P) -> bool {
    let p = b.pad(fp, num).clone();
    let r0 = p.w.max(p.h) / 2.0 + d / 2.0 + b.clearance(&p.net) + 0.05;
    let mut cands = vec![];
    for k in 0..16 {
        let a = k as f64 * std::f64::consts::TAU / 16.0;
        for s in [1.0, 1.4, 1.9, 2.5, 3.2] {
            let c = geom::snapp((p.at.0 + r0 * s * a.cos(), p.at.1 + r0 * s * a.sin()));
            let pref = geom::dist(c, geom::add(p.at, prefer));
            cands.push((pref + s, c));
        }
    }
    cands.sort_by(|a, b| a.partial_cmp(b).unwrap());
    let side = if p.layers.iter().any(|l| l == "B.Cu") { "B.Cu" } else { "F.Cu" };
    for (_, c) in cands {
        if via_fits(b, &p.net, c, d, dr, Some(p.at), w) {
            let net = p.net.clone();
            b.path(&net, side, &[p.at, c], w);
            b.via(&net, c, d, dr);
            return true;
        }
    }
    false
}

pub fn gen(p: &Params, seed: u64) -> Board {
    let layers = p.u("layers", 4).max(4);
    let ics = p.u("ics", 4);
    let split = p.b("split", false);
    let pour = p.b("pour", true);
    let signals = p.u("signals", 0);
    let mut rng = Rng::new(seed);
    let cols = (ics as f64).sqrt().ceil() as usize;
    let rows = ics.div_ceil(cols);
    let cell = 10.0;
    let (w, h) = (cols as f64 * cell + 14.0 + if split { 6.0 } else { 0.0 }, rows as f64 * cell + 6.0);
    let mut b = Board::new("power", layers, [0.0, 0.0, w, h]);
    // split planes: the boundary runs between two IC columns
    let boundary = 12.0 + (cols / 2) as f64 * cell;
    b.class("Default", class(0.127, 0.127, 0.45, 0.2));
    b.class("PWR", class(0.15, 0.25, 0.6, 0.3));
    let gnd = b.net("GND", "PWR");
    let va = b.net(if split { "VCC_A" } else { "VCC" }, "PWR");
    let vb = if split { b.net("VCC_B", "PWR") } else { va.clone() };
    let vin = b.net("VIN", "PWR");
    let qfn = lib::quad(6, 0.5, 3.9, 0.25, 0.8, Some(2.6), "QFN");
    let soic = lib::dual(8, 1.27, 5.4, 0.6, 1.55, "SOIC");
    let cap = lib::chip("0402", "C");
    let bulk = lib::chip("0805", "C");
    let mut nc = 0;
    let mut sig_pins: Vec<(usize, String)> = vec![];
    let mut fan: Vec<(usize, String, P)> = vec![];
    for i in 0..ics {
        let (cx, cy) = (12.0 + (i % cols) as f64 * cell + cell / 2.0, 3.0 + (i / cols) as f64 * cell + cell / 2.0);
        let is_q = rng.chance(0.6);
        let def = if is_q { &qfn } else { &soic };
        let rot = 90.0 * rng.below(4) as f64;
        let u = b.place(def, &format!("U{}", i + 1), (cx, cy), rot, 'F');
        let vnet = if cx < boundary { va.clone() } else { vb.clone() };
        let nums: Vec<String> = b.fps[u].pads.iter().map(|x| x.num.clone()).collect();
        let npw = if is_q { 3 } else { 2 };
        // supply pins spread around the package, ground pins next to them
        let n = if is_q { 24 } else { 8 };
        let mut used = std::collections::BTreeSet::new();
        for k in 0..npw {
            let vp = (k * n / npw + rng.below(2)) % n;
            let gp = (vp + 1) % n;
            used.insert(vp);
            used.insert(gp);
            let (vs, gs) = (nums[vp].clone(), nums[gp].clone());
            b.connect(u, &vs, &vnet);
            b.connect(u, &gs, &gnd);
            // decoupling cap just outside the supply pin
            let pa = b.pad(u, &vs).at;
            let dir = geom::sub(pa, (cx, cy));
            let l = (dir.0 * dir.0 + dir.1 * dir.1).sqrt();
            let dir = (dir.0 / l, dir.1 / l);
            let crot = if dir.0.abs() > dir.1.abs() { 90.0 } else { 0.0 };
            fan.push((u, vs, dir));
            fan.push((u, gs, dir));
            // the first spot along the pin direction whose courtyard is free
            for dist in [2.2, 3.0, 3.8, 4.6] {
                let at = (pa.0 + dir.0 * dist, pa.1 + dir.1 * dist);
                let cf = b.place(&cap, &format!("C{}", nc + 1), at, crot, 'F');
                let bb = b.fps[cf].court;
                let clash = b.fps[..cf].iter().any(|o| !(bb[2] + 0.2 < o.court[0] || o.court[2] + 0.2 < bb[0] || bb[3] + 0.2 < o.court[1] || o.court[3] + 0.2 < bb[1]));
                let inside = bb[0] > 0.8 && bb[1] > 0.8 && bb[2] < w - 0.8 && bb[3] < h - 0.8;
                let wrong_side = split && ((at.0 - boundary).signum() != (cx - boundary).signum() || (at.0 - boundary).abs() < 2.0);
                if clash || !inside || wrong_side {
                    b.fps.pop();
                    continue;
                }
                nc += 1;
                b.connect(cf, "1", &vnet);
                b.connect(cf, "2", &gnd);
                fan.push((cf, "1".into(), dir));
                fan.push((cf, "2".into(), dir));
                break;
            }
        }
        if is_q {
            let ep = nums.last().unwrap().clone();
            b.connect(u, &ep, &gnd);
            let e = b.pad(u, &ep).at;
            for (dx, dy) in [(-0.6, -0.6), (0.6, -0.6), (-0.6, 0.6), (0.6, 0.6)] {
                b.via(&gnd, (e.0 + dx, e.1 + dy), 0.45, 0.2);
            }
        }
        for (k, nm) in nums.iter().enumerate() {
            if !used.contains(&k) && k < n {
                sig_pins.push((u, nm.clone()));
            }
        }
    }
    // input: connector + regulator + bulk caps
    let j = b.place(&lib::header(1, 2, 2.54), "J1", (2.5, h / 2.0 + 1.27), 90.0, 'F');
    b.connect(j, "1", &vin);
    b.connect(j, "2", &gnd);
    let reg = b.place(&lib::sot23(), "U100", (7.5, h / 2.0), 0.0, 'F');
    b.connect(reg, "1", &gnd);
    b.connect(reg, "2", &va);
    b.connect(reg, "3", &vin);
    let c1 = b.place(&bulk, "C100", (7.5, h / 2.0 - 3.0), 0.0, 'F');
    b.connect(c1, "1", &vin);
    b.connect(c1, "2", &gnd);
    let c2 = b.place(&bulk, "C101", (7.5, h / 2.0 + 3.0), 0.0, 'F');
    b.connect(c2, "1", &va);
    b.connect(c2, "2", &gnd);
    for (f, n) in [(reg, "1"), (reg, "2"), (reg, "3"), (c1, "1"), (c1, "2"), (c2, "1"), (c2, "2")] {
        fan.push((f, n.into(), (0.0, 0.0)));
    }
    if split {
        let reg2 = b.place(&lib::sot23(), "U101", (w - 3.0, h / 2.0), 180.0, 'F');
        b.connect(reg2, "1", &gnd);
        b.connect(reg2, "2", &vb);
        b.connect(reg2, "3", &vin);
        for n in ["1", "2", "3"] {
            fan.push((reg2, n.into(), (0.0, 0.0)));
        }
    }
    // signals between IC pins of neighbouring parts
    let mut nsig = 0;
    rng.shuffle(&mut sig_pins);
    while nsig < signals && sig_pins.len() >= 2 {
        let (a, pa) = sig_pins.pop().unwrap();
        if let Some(k) = sig_pins.iter().position(|(f, _)| *f != a) {
            let (c, pc) = sig_pins.remove(k);
            nsig += 1;
            let n = b.net(&format!("SIG{nsig}"), "Default");
            b.connect(a, &pa, &n);
            b.connect(c, &pc, &n);
        }
    }
    // fan-out vias (the reference)
    let mut failed = 0;
    let mut failed_pads = vec![];
    for (f, n, dir) in &fan {
        if !fanout(&mut b, *f, n, 0.6, 0.3, 0.25, (dir.0 * 2.0, dir.1 * 2.0)) && !fanout(&mut b, *f, n, 0.45, 0.2, 0.2, (dir.0, dir.1)) {
            failed += 1;
            failed_pads.push(format!("{}.{n}", b.fps[*f].reference));
        }
    }
    let names = b.layer_names();
    let full = vec![(0.0, 0.0), (w, 0.0), (w, h), (0.0, h)];
    b.zones.push(ZoneDef { net: gnd.clone(), layers: vec![names[1].clone()], priority: 0, name: "GND_PLANE".into(), outline: full.clone(), clearance: 0.2, thermal_gap: 0.3, thermal_width: 0.3, pad_connection: 1 });
    if split {
        let l = vec![(0.0, 0.0), (boundary - 0.5, 0.0), (boundary - 0.5, h), (0.0, h)];
        let r = vec![(boundary + 0.5, 0.0), (w, 0.0), (w, h), (boundary + 0.5, h)];
        b.zones.push(ZoneDef { net: va.clone(), layers: vec![names[2].clone()], priority: 0, name: "VCC_A_PLANE".into(), outline: l, clearance: 0.2, thermal_gap: 0.3, thermal_width: 0.3, pad_connection: 1 });
        b.zones.push(ZoneDef { net: vb.clone(), layers: vec![names[2].clone()], priority: 0, name: "VCC_B_PLANE".into(), outline: r, clearance: 0.2, thermal_gap: 0.3, thermal_width: 0.3, pad_connection: 1 });
    } else {
        b.zones.push(ZoneDef { net: va.clone(), layers: vec![names[2].clone()], priority: 0, name: "VCC_PLANE".into(), outline: full.clone(), clearance: 0.2, thermal_gap: 0.3, thermal_width: 0.3, pad_connection: 1 });
    }
    // VIN: a pour on the bottom around the input; the second regulator (split) sits far away: a second pour
    // VIN: a pour on the bottom around the input (the whole bottom when a second regulator needs it too)
    let vin_x = if split { w - 0.5 } else { 11.0 };
    let vin_o = vec![(0.5, 0.5), (vin_x, 0.5), (vin_x, h - 0.5), (0.5, h - 0.5)];
    b.zones.push(ZoneDef { net: vin.clone(), layers: vec!["B.Cu".into()], priority: 1, name: "VIN_POUR".into(), outline: vin_o, clearance: 0.25, thermal_gap: 0.3, thermal_width: 0.3, pad_connection: 1 });
    if pour {
        b.zones.push(ZoneDef { net: gnd.clone(), layers: vec!["F.Cu".into()], priority: 0, name: "GND_TOP".into(), outline: full, clearance: 0.25, thermal_gap: 0.3, thermal_width: 0.3, pad_connection: 1 });
    }
    b.meta.notes.push(format!("{} power pads fanned out, {failed} found no via site {failed_pads:?}, {nsig} signals", fan.len()));
    b
}
