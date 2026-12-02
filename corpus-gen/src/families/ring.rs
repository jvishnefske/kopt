//! QFN / QFP / SOIC rings to passives and connectors. Every signal pin fans out ("pinwheel": each side shifts
//! towards one corner, so neighbouring sides never meet) to a series passive and on to a connector pin; power
//! pins drop a via to the GND (2 layers: B.Cu pour) or GND/VCC planes (4+ layers); a QFN exposed pad gets
//! via-in-pad to GND. The reference routes everything on F.Cu plus the power vias.

use super::{class, Params};
use crate::board::{lib, Board, FpDef, ZoneDef};
use crate::geom::{self, P};
use crate::rng::Rng;

pub fn gen(p: &Params, seed: u64) -> Board {
    let pkg = p.s("pkg", "qfn").to_string();
    let layers = p.u("layers", 2);
    let passives = p.b("passives", true);
    let conn = p.s("conn", "header").to_string();
    let pwr_frac = p.f("pwr_frac", 0.15);
    let mut rng = Rng::new(seed);
    let (def, pitch, pl): (FpDef, f64, f64) = match pkg.as_str() {
        "qfp" => {
            let per = p.u("per_side", 16);
            let pitch = p.f("pitch", 0.5);
            let span = (per as f64 + 3.0) * pitch + 1.6;
            (lib::quad(per, pitch, span, pitch * 0.55, 1.5, None, "QFP"), pitch, 1.5)
        }
        "soic" => {
            let n = p.u("pins", 16) / 2 * 2;
            let pitch = p.f("pitch", 1.27);
            (lib::dual(n, pitch, 5.4, pitch * 0.47, 1.55, "SOIC"), pitch, 1.55)
        }
        _ => {
            let per = p.u("per_side", 8);
            let pitch = p.f("pitch", 0.5);
            let span = (per as f64 + 1.0) * pitch + 0.4;
            let ep = (per as f64 - 2.0) * pitch;
            (lib::quad(per, pitch, span, pitch * 0.5, 0.8, if ep > 1.0 { Some(ep) } else { None }, "QFN"), pitch, 0.8)
        }
    };
    let fine = pitch <= 0.5;
    let mut b = Board::new("ring", layers, [0.0, 0.0, 1.0, 1.0]);
    let (w, clr) = if layers <= 2 { (0.127, 0.127) } else if fine { (0.09, 0.09) } else { (0.127, 0.127) };
    let (vd, vdr) = if layers <= 2 { (0.5, 0.3) } else { (0.45, 0.2) };
    b.class("Default", class(clr, w, vd, vdr));
    b.class("PWR", class(clr.max(0.127), 0.2, vd, vdr));
    let gnd = b.net("GND", "PWR");
    let vcc = if layers >= 4 { Some(b.net("VCC", "PWR")) } else { None };

    // provisional placement at the origin; everything is shifted into a board at the end
    let c0: P = (0.0, 0.0);
    let u1 = b.place(&def, "U1", c0, 0.0, 'F');
    // sides
    let mut sides: Vec<Vec<(f64, String, f64)>> = vec![vec![]; 4]; // (u, pad num, H)
    let mut ep_num = None;
    for pd in &b.fps[u1].pads {
        let d = geom::sub(pd.at, c0);
        if d.0.abs() < 1e-6 && d.1.abs() < 1e-6 {
            ep_num = Some(pd.num.clone());
            continue;
        }
        // the side follows the pad's long axis (corner pins of a SOIC are further out in y than in x)
        let s = if pd.h > pd.w {
            if d.1 < 0.0 {
                0
            } else {
                2
            }
        } else if d.0 < 0.0 {
            1
        } else {
            3
        };
        let l = geom::rot(d, -90.0 * s as f64);
        sides[s].push((l.0, pd.num.clone(), -l.1));
    }
    let mut seq = 0usize;
    let q = if passives { 1.0f64.max(pitch) } else { pitch };
    let q2 = match conn.as_str() {
        "fpc" => 0.5f64.max(q),
        _ => {
            if q > 1.0 {
                2.54
            } else {
                1.27
            }
        }
    };
    let chip = lib::chip("0402", "R");
    let pp = 0.96; // 0402 pad pitch
    let mut nconn = 0;
    let mut npass = 0;
    for (s, pins) in sides.iter_mut().enumerate() {
        if pins.is_empty() {
            continue;
        }
        pins.sort_by(|a, b| a.0.partial_cmp(&b.0).unwrap());
        let m = pins.len();
        let rot = 90.0 * s as f64;
        let h = pins[0].2;
        let g = |u: f64, v: f64| -> P { geom::add(c0, geom::rot((u, -(h + v)), rot)) };
        let umax = pins[m - 1].0;
        let via_v = pl / 2.0 + vd / 2.0 + clr + 0.03;
        let a = via_v + vd / 2.0 + clr + w / 2.0 + 0.05;
        let t: Vec<f64> = (0..m).map(|i| umax - (m - 1 - i) as f64 * q).collect();
        let d1 = a + (m - 1) as f64 * (q - pitch) + 0.8 + pp / 2.0;
        let a2 = d1 + pp / 2.0 + 0.6;
        let sx: Vec<f64> = (0..m).map(|i| t[m - 1] - (m - 1 - i) as f64 * (q2 - q)).collect();
        let sx: Vec<f64> = (0..m).map(|i| sx[m - 1] - (m - 1 - i) as f64 * q2).collect();
        let (d2_in, d2) = if passives { (a2, a2 + (m - 1) as f64 * (q2 - q) + 1.5) } else { (a, a + (m - 1) as f64 * (q2 - pitch) + 1.5) };
        // connector
        nconn += 1;
        let cref = format!("J{nconn}");
        let jf = match conn.as_str() {
            "fpc" => {
                let d = lib::fpc(m, q2);
                // FPC pins along local x, mechanical pads at +y: turn so the mechanical pads point outward
                let mid = (sx[0] + sx[m - 1]) / 2.0;
                b.place(&d, &cref, g(mid, d2), rot + 180.0, 'F')
            }
            _ => {
                let d = lib::header(1, m, q2);
                b.place(&d, &cref, g(sx[0], d2), rot, 'F')
            }
        };
        let mut cpads: Vec<(f64, String)> = b.fps[jf]
            .pads
            .iter()
            .filter(|x| x.num != "MP")
            .map(|x| {
                let l = geom::rot(geom::sub(x.at, c0), -rot);
                (l.0, x.num.clone())
            })
            .collect();
        cpads.sort_by(|a, b| a.0.partial_cmp(&b.0).unwrap());
        let mut prev_power = false;
        for i in 0..m {
            let (u, num, _) = pins[i].clone();
            // never two power vias side by side (hole to hole)
            let power = !prev_power && rng.chance(pwr_frac);
            prev_power = power;
            if power {
                let net = match &vcc {
                    Some(v) if rng.chance(0.5) => v.clone(),
                    _ => gnd.clone(),
                };
                b.connect(u1, &num, &net);
                let pa = b.pad(u1, &num).at;
                let v = g(u, via_v);
                b.path(&net, "F.Cu", &[pa, v], w);
                b.via(&net, v, vd, vdr);
                continue;
            }
            seq += 1;
            let pa = b.pad(u1, &num).at;
            let cnum = cpads[i].1.clone();
            if passives {
                npass += 1;
                let na = b.net(&format!("N{seq}A"), "Default");
                let nb = b.net(&format!("N{seq}B"), "Default");
                let rf = b.place(&chip, &format!("R{npass}"), g(t[i], d1), rot + 90.0, 'F');
                b.connect(u1, &num, &na);
                b.connect(rf, "1", &na);
                b.connect(rf, "2", &nb);
                b.connect(jf, &cnum, &nb);
                let p1 = b.pad(rf, "1").at;
                let p2 = b.pad(rf, "2").at;
                let pts = [pa, g(u, a), g(t[i], a + (u - t[i])), p1];
                b.path(&na, "F.Cu", &pts, w);
                let cp = b.pad(jf, &cnum).at;
                let pts = [p2, g(t[i], d2_in), g(sx[i], d2_in + (t[i] - sx[i])), cp];
                b.path(&nb, "F.Cu", &pts, w);
            } else {
                let na = b.net(&format!("N{seq}"), "Default");
                b.connect(u1, &num, &na);
                b.connect(jf, &cnum, &na);
                let cp = b.pad(jf, &cnum).at;
                let pts = [pa, g(u, a), g(sx[i], a + (u - sx[i])), cp];
                b.path(&na, "F.Cu", &pts, w);
            }
        }
    }
    if let Some(e) = ep_num {
        b.connect(u1, &e, &gnd);
        let ep = b.pad(u1, &e).clone();
        let k = ((ep.w - 0.6) / 1.0).floor().max(0.0) as i64;
        for i in -k / 2..=k / 2 {
            for j in -k / 2..=k / 2 {
                b.via(&gnd, (ep.at.0 + i as f64, ep.at.1 + j as f64), vd, vdr);
            }
        }
    }
    // board around the content
    let pts: Vec<P> = b.fps.iter().flat_map(|f| [(f.court[0], f.court[1]), (f.court[2], f.court[3])]).collect();
    let bb = geom::bbox(&pts);
    let m = 2.0;
    let (dx, dy) = (-bb[0] + m, -bb[1] + m);
    shift(&mut b, (dx, dy));
    let size = [0.0, 0.0, (bb[2] - bb[0] + 2.0 * m).ceil(), (bb[3] - bb[1] + 2.0 * m).ceil()];
    b.outline = size;
    let o = vec![(0.0, 0.0), (size[2], 0.0), (size[2], size[3]), (0.0, size[3])];
    if layers <= 2 {
        b.zones.push(ZoneDef { net: gnd.clone(), layers: vec!["B.Cu".into()], priority: 0, name: "GND_B".into(), outline: o, clearance: 0.2, thermal_gap: 0.3, thermal_width: 0.3, pad_connection: 1 });
    } else {
        let names = b.layer_names();
        b.zones.push(ZoneDef { net: gnd.clone(), layers: vec![names[1].clone()], priority: 0, name: "GND_PLANE".into(), outline: o.clone(), clearance: 0.2, thermal_gap: 0.3, thermal_width: 0.3, pad_connection: 1 });
        b.zones.push(ZoneDef { net: vcc.clone().unwrap(), layers: vec![names[2].clone()], priority: 0, name: "VCC_PLANE".into(), outline: o, clearance: 0.2, thermal_gap: 0.3, thermal_width: 0.3, pad_connection: 1 });
    }
    b.meta.notes.push(format!("{pkg} pitch {pitch}, {seq} signal pins, connector pitch {q2}"));
    b
}

/// translate every item of a board
pub fn shift(b: &mut Board, d: P) {
    let mv = |p: P| crate::geom::snapp(geom::add(p, d));
    for f in &mut b.fps {
        f.at = mv(f.at);
        f.court = [crate::geom::snap(f.court[0] + d.0), crate::geom::snap(f.court[1] + d.1), crate::geom::snap(f.court[2] + d.0), crate::geom::snap(f.court[3] + d.1)];
        for p in &mut f.pads {
            p.at = mv(p.at);
            for q in &mut p.poly {
                *q = mv(*q);
            }
        }
    }
    for t in &mut b.tracks {
        t.a = mv(t.a);
        t.b = mv(t.b);
    }
    for v in &mut b.vias {
        let q = mv((v.x, v.y));
        v.x = q.0;
        v.y = q.1;
    }
    for z in &mut b.zones {
        for q in &mut z.outline {
            *q = mv(*q);
        }
    }
    for r in &mut b.rule_areas {
        for o in &mut r.outline {
            for q in &mut o.outer {
                *q = mv(*q);
            }
        }
    }
}
