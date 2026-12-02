//! BGA escape. An n x n BGA (pitch 0.4-1.0) in the middle; ring k (counted from the outside) escapes on its own
//! signal layer to a test pad beyond the package. With power planes, the rings that no signal layer can take
//! are GND/VCC (checkerboard) and fan out with dog-bone vias to the plane layers; decoupling caps sit on the far
//! side under the BGA or on the same side at the corners. Partial depopulation removes the centre (no planes)
//! or random balls.
//!
//! Reference routing (certified by the checker, usually for pitch >= 0.8): ring 0 straight out on F.Cu; ring k
//! >= 1 dog-bone to the quad via, jog onto the ball-column line between the vias, straight out, and at its own
//! band jog half a pitch to a via-in-pad test pad.

use super::{class, Params};
use crate::board::{lib, Board, FpDef, Kind, PadDef, Shape, ZoneDef};
use crate::geom::P;
use crate::rng::Rng;

pub fn gen(p: &Params, seed: u64) -> Board {
    let pitch = p.f("pitch", 0.8);
    let n = p.u("n", 12).max(4);
    let layers = p.u("layers", 4).clamp(2, 12);
    let planes = p.b("planes", layers >= 4);
    let caps = p.s("caps", "none").to_string();
    let depop = p.s("depop", "none").to_string();
    let depop_frac = p.f("depop_frac", 0.1);
    let mut rng = Rng::new(seed);
    let ball = (pitch * 0.5 * 1000.0).round() / 1000.0;

    // layer roles
    let names: Vec<String> = (0..layers).map(|i| crate::board::layer_name(i, layers)).collect();
    let (sig, plane_layers): (Vec<String>, Vec<String>) = if planes && layers >= 4 {
        let (g, v) = match layers {
            4 => (1, 2),
            5 | 6 => (2, 3),
            7 | 8 => (2, layers - 3),
            _ => (2, layers - 3),
        };
        let pl = vec![names[g].clone(), names[v].clone()];
        (names.iter().filter(|x| !pl.contains(x)).cloned().collect(), pl)
    } else {
        (names.clone(), vec![])
    };
    let e = sig.len();
    let rings = n.div_ceil(2);

    let hb = (n as f64 - 1.0) / 2.0 * pitch + ball / 2.0;
    let d0 = 1.5;
    let s = 1.2;
    let ext = hb + d0 + (e.min(rings) as f64) * s + 1.5;
    let size = 2.0 * ext + 2.0;
    let c0 = (size / 2.0, size / 2.0);
    let mut b = Board::new("bga", layers, [0.0, 0.0, size, size]);
    b.class("Default", class(0.1, 0.1, 0.45, 0.2));
    b.class("BGA", class(0.09, 0.09, 0.45, 0.2));
    b.class("PWR", class(0.1, 0.15, 0.45, 0.2));
    let gnd = if planes { Some(b.net("GND", "PWR")) } else { None };
    let vcc = if planes { Some(b.net("VCC", "PWR")) } else { None };

    let ring_of = |r: usize, c: usize| r.min(c).min(n - 1 - r).min(n - 1 - c);
    let mut removed = std::collections::BTreeSet::new();
    for r in 0..n {
        for c in 0..n {
            let k = ring_of(r, c);
            let drop = match depop.as_str() {
                "center" => k >= e && !planes,
                "random" => rng.chance(depop_frac) && k > 0,
                _ => false,
            };
            if drop {
                removed.insert((r, c));
            }
        }
    }
    let keep = |r: usize, c: usize| !removed.contains(&(r, c));
    let def = lib::bga(n, pitch, ball, &keep);
    let u1 = b.place(&def, "U1", c0, 0.0, 'F');
    let pos = |r: f64, c: f64| -> P { (c0.0 + (c - (n as f64 - 1.0) / 2.0) * pitch, c0.1 + (r - (n as f64 - 1.0) / 2.0) * pitch) };
    // test pads at the ball pitch: small enough for the pitch
    let tp = lib::testpoint_tight((pitch - 0.11).min(0.45));
    let wsig = 0.09;
    let wpw = 0.15;
    let (vd, vdr) = (0.45, 0.2);
    let mut ntp = 0;
    let mut stats_sig = 0;
    for r in 0..n {
        for c in 0..n {
            if !keep(r, c) {
                continue;
            }
            let k = ring_of(r, c);
            let name = lib::ball_name(r, c);
            let (rf, cf) = (r as f64, c as f64);
            let (kf, nf) = (k as f64, n as f64);
            // (via quad, jog end, outward direction) by side
            let side = if r == k && c >= k && c + k + 1 < n {
                Some(((kf - 0.5, cf + 0.5), (kf - 1.0, cf + 1.0), (0.0, -1.0)))
            } else if c == n - 1 - k && r >= k && r + k + 1 < n {
                Some(((rf + 0.5, nf - 0.5 - kf), (rf + 1.0, nf - kf), (1.0, 0.0)))
            } else if r == n - 1 - k && c > k && c + k < n {
                Some(((nf - 0.5 - kf, cf - 0.5), (nf - kf, cf - 1.0), (0.0, 1.0)))
            } else if c == k && r > k && r + k < n {
                Some(((rf - 0.5, kf - 0.5), (rf - 1.0, kf - 1.0), (-1.0, 0.0)))
            } else {
                None
            };
            let bp = pos(rf, cf);
            if k < e {
                // signal ball
                let net = b.net(&format!("S{}", name), "BGA");
                b.connect(u1, &name, &net);
                stats_sig += 1;
                let Some((q, j, dir)) = side else { continue };
                let band = hb + d0 + kf * s; // distance of this ring's targets from the centre
                ntp += 1;
                let tref = format!("TP{ntp}");
                if k == 0 {
                    let t = b.place(&tp, &tref, if dir.0 != 0.0 { (c0.0 + dir.0 * band, bp.1) } else { (bp.0, c0.1 + dir.1 * band) }, 0.0, 'F');
                    b.connect(t, "1", &net);
                    let tpos = b.pad(t, "1").at;
                    b.path(&net, &sig[0], &[bp, tpos], wsig);
                } else {
                    let qv = pos(q.0, q.1);
                    let jp = pos(j.0, j.1);
                    let lane_end = if dir.0 != 0.0 { (c0.0 + dir.0 * band, jp.1) } else { (jp.0, c0.1 + dir.1 * band) };
                    // half-pitch jog perpendicular to the lane, then the via-in-pad target
                    let perp = if dir.0 != 0.0 { (0.0, pitch / 2.0) } else { (pitch / 2.0, 0.0) };
                    let tv = (lane_end.0 + perp.0 + dir.0 * pitch / 2.0, lane_end.1 + perp.1 + dir.1 * pitch / 2.0);
                    let t = b.place(&tp, &tref, tv, 0.0, 'F');
                    b.connect(t, "1", &net);
                    let tv = b.pad(t, "1").at;
                    b.path(&net, "F.Cu", &[bp, qv], wsig);
                    b.via(&net, qv, vd, vdr);
                    b.path(&net, &sig[k], &[qv, jp, lane_end, tv], wsig);
                    b.via(&net, tv, vd, vdr);
                }
            } else if planes {
                let net = if (r + c) % 2 == 0 { gnd.clone().unwrap() } else { vcc.clone().unwrap() };
                b.connect(u1, &name, &net);
                let q = match side {
                    Some((q, _, _)) => q,
                    None => (kf - 0.5, kf + 0.5),
                };
                let qv = pos(q.0, q.1);
                b.path(&net, "F.Cu", &[bp, qv], wpw);
                b.via(&net, qv, vd, vdr);
            }
        }
    }
    if planes {
        let o = vec![(0.0, 0.0), (size, 0.0), (size, size), (0.0, size)];
        for (i, l) in plane_layers.iter().enumerate() {
            let net = if i == 0 { gnd.clone().unwrap() } else { vcc.clone().unwrap() };
            b.zones.push(ZoneDef { net: net.clone(), layers: vec![l.clone()], priority: 0, name: format!("{net}_PLANE"), outline: o.clone(), clearance: 0.15, thermal_gap: 0.2, thermal_width: 0.25, pad_connection: 1 });
        }
        // decoupling
        let mut nc = 0;
        if caps == "far" {
            // 2-pad caps on the far side at ball sites of the power region, connected to the balls' vias
            let cdef = FpDef {
                lib_id: format!("corpus:C_bga_P{pitch}"),
                value: "100n".into(),
                pads: vec![
                    PadDef { num: "1".into(), at: (-pitch / 2.0, 0.0), w: 0.3, h: 0.3, rot: 0.0, shape: Shape::Rect, kind: Kind::Smd, drill: 0.0 },
                    PadDef { num: "2".into(), at: (pitch / 2.0, 0.0), w: 0.3, h: 0.3, rot: 0.0, shape: Shape::Rect, kind: Kind::Smd, drill: 0.0 },
                ],
                court_margin: 0.05,
                tht: false,
            };
            let mut r = e;
            while r + e < n {
                let mut c = e;
                while c + 1 + e < n {
                    if keep(r, c) && keep(r, c + 1) && ring_of(r, c) >= e && ring_of(r, c + 1) >= e {
                        nc += 1;
                        let at = pos(r as f64, c as f64 + 0.5);
                        let f = b.place(&cdef, &format!("C{nc}"), at, 0.0, 'B');
                        for (num, cc) in [("1", c), ("2", c + 1)] {
                            let net = if (r + cc) % 2 == 0 { gnd.clone().unwrap() } else { vcc.clone().unwrap() };
                            b.connect(f, num, &net);
                            // the via of that ball
                            let pa = b.pad(f, num).at;
                            let via = b.vias.iter().filter(|v| v.net == net).map(|v| (v.x, v.y)).min_by(|a, bb| {
                                crate::geom::dist(*a, pa).partial_cmp(&crate::geom::dist(*bb, pa)).unwrap()
                            });
                            if let Some(v) = via {
                                if crate::geom::dist(v, pa) < pitch {
                                    b.path(&net, "B.Cu", &[v, pa], wpw);
                                }
                            }
                        }
                    }
                    c += 3;
                }
                r += 2;
            }
        } else if caps == "same" {
            let cdef = lib::chip("0402", "C");
            for (sx, sy) in [(-1.0, -1.0), (1.0, -1.0), (1.0, 1.0), (-1.0, 1.0)] {
                for j in 0..2 {
                    nc += 1;
                    let at = (c0.0 + sx * (hb + 1.2 + j as f64 * 1.6), c0.1 + sy * (hb + 1.2));
                    let f = b.place(&cdef, &format!("C{nc}"), at, 90.0, 'F');
                    for (num, net) in [("1", gnd.clone().unwrap()), ("2", vcc.clone().unwrap())] {
                        b.connect(f, num, &net);
                        let pa = b.pad(f, num).at;
                        let v = (pa.0 + sx * 0.75, pa.1);
                        b.path(&net, "F.Cu", &[pa, v], 0.2);
                        b.via(&net, v, vd, vdr);
                    }
                }
            }
        }
        b.meta.notes.push(format!("{nc} decoupling caps ({caps})"));
    }
    b.meta.notes.push(format!("{stats_sig} signal balls, {e} signal layers, {} balls removed", removed.len()));
    let _ = rings;
    b
}
