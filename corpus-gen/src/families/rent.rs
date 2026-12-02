//! Random netlists with Rent-style locality. Mixed parts (0402/0603/0805 chips, SOT-23, SOIC-8/14, TSSOP-20,
//! QFN-24, THT pin headers) are placed without overlap at random rotations (a few passives on the bottom on 4+
//! layers). Nets come from recursive bisection of the placement: a block of G parts gets round(k * G^rent) nets
//! across its two halves, so a low exponent gives local netlists and a high one global ones. GND (and VCC on
//! 4+ layers) are zone nets: B.Cu pour on 2 layers, inner planes otherwise. Feasibility is unknown.

use super::{class, Params};
use crate::board::{lib, Board, FpDef, ZoneDef};
use crate::geom::P;
use crate::rng::Rng;

pub fn gen(p: &Params, seed: u64) -> Board {
    let parts = p.u("parts", 30);
    let layers = p.u("layers", 2);
    let rent = p.f("rent", 0.6);
    let tht = p.f("tht", 0.1);
    let density = p.f("density", 0.25);
    let mut rng = Rng::new(seed);
    let mut lib_parts: Vec<(FpDef, &str, f64)> = vec![
        (lib::chip("0402", "R"), "R", 4.0),
        (lib::chip("0402", "C"), "C", 4.0),
        (lib::chip("0603", "R"), "R", 2.0),
        (lib::chip("0805", "C"), "C", 1.0),
        (lib::sot23(), "Q", 1.0),
        (lib::dual(8, 1.27, 5.4, 0.6, 1.55, "SOIC"), "U", 1.0),
        (lib::dual(14, 1.27, 5.4, 0.6, 1.55, "SOIC"), "U", 0.5),
        (lib::dual(20, 0.65, 5.8, 0.4, 1.5, "TSSOP"), "U", 0.5),
        (lib::quad(6, 0.5, 3.9, 0.25, 0.8, Some(2.6), "QFN"), "U", 0.5),
    ];
    let hdr: Vec<FpDef> = vec![lib::header(1, 4, 2.54), lib::header(2, 5, 2.54), lib::header(1, 6, 2.54)];
    let total_w: f64 = lib_parts.iter().map(|x| x.2).sum();
    // board area from the parts' courtyards and the density
    let mut chosen: Vec<(FpDef, String)> = vec![];
    let mut cnt: std::collections::BTreeMap<String, usize> = Default::default();
    for _ in 0..parts {
        let def = if rng.chance(tht) {
            (hdr[rng.below(hdr.len())].clone(), "J")
        } else {
            let mut x = rng.f64() * total_w;
            let mut pick = 0;
            for (i, e) in lib_parts.iter().enumerate() {
                if x < e.2 {
                    pick = i;
                    break;
                }
                x -= e.2;
            }
            (lib_parts[pick].0.clone(), lib_parts[pick].1)
        };
        let c = cnt.entry(def.1.to_string()).or_default();
        *c += 1;
        chosen.push((def.0, format!("{}{}", def.1, c)));
    }
    lib_parts.clear();
    let area: f64 = chosen.iter().map(|(d, _)| fp_area(d)).sum();
    let side = (area / density).sqrt().max(10.0);
    let (w, h) = ((side * 1.25).ceil(), (side * 0.8).ceil());
    let mut b = Board::new("rent", layers, [0.0, 0.0, w, h]);
    let (tw, clr) = if layers <= 2 { (0.15, 0.15) } else { (0.127, 0.127) };
    let (vd, vdr) = if layers <= 2 { (0.6, 0.3) } else { (0.45, 0.2) };
    b.class("Default", class(clr, tw, vd, vdr));
    b.class("PWR", class(0.2, 0.3, 0.6, 0.3));
    // placement: largest first, random positions, courtyard rectangles must not overlap
    chosen.sort_by(|a, b| fp_area(&b.0).partial_cmp(&fp_area(&a.0)).unwrap().then(a.1.cmp(&b.1)));
    let mut placed: Vec<usize> = vec![];
    let mut boxes: Vec<[f64; 4]> = vec![];
    for (def, r) in &chosen {
        for _ in 0..400 {
            let rot = 90.0 * rng.below(4) as f64;
            let side_b = layers >= 4 && !def.tht && def.pads.len() == 2 && rng.chance(0.15);
            let at: P = (rng.range(2.0, w - 2.0), rng.range(2.0, h - 2.0));
            let idx = b.place(def, r, at, rot, if side_b { 'B' } else { 'F' });
            let bb = b.fps[idx].court;
            let inside = bb[0] > 1.0 && bb[1] > 1.0 && bb[2] < w - 1.0 && bb[3] < h - 1.0;
            let sideb = b.fps[idx].side;
            let clash = boxes.iter().zip(&placed).any(|(o, &pi)| {
                let same_side = b.fps[pi].side == sideb || b.fps[pi].tht || def.tht;
                same_side && !(bb[2] + 0.2 < o[0] || o[2] + 0.2 < bb[0] || bb[3] + 0.2 < o[1] || o[3] + 0.2 < bb[1])
            });
            if inside && !clash {
                placed.push(idx);
                boxes.push(bb);
                break;
            }
            b.fps.pop();
        }
    }
    // pins
    let gnd = b.net("GND", "PWR");
    let vcc = if layers >= 4 { Some(b.net("VCC", "PWR")) } else { None };
    let mut free: Vec<Vec<String>> = vec![];
    for fi in 0..b.fps.len() {
        let nums: Vec<String> = b.fps[fi].pads.iter().filter(|x| x.kind != crate::board::Kind::Npth && x.num != "MP").map(|x| x.num.clone()).collect();
        let mut nums = nums;
        nums.dedup();
        // one ground pin per multi-pin part, some on passives; a supply pin on ICs
        let ic = nums.len() > 3;
        if ic || rng.chance(0.3) {
            let k = nums.len() - 1;
            let g = nums.remove(if ic { k } else { rng.below(nums.len()) });
            b.connect(fi, &g, &gnd);
        }
        if ic {
            if let Some(v) = &vcc {
                let g = nums.remove(nums.len() / 2);
                b.connect(fi, &g, v);
            }
        }
        rng.shuffle(&mut nums);
        free.push(nums);
    }
    // recursive bisection netlist
    let mut order: Vec<usize> = (0..b.fps.len()).collect();
    let mut netn = 0;
    let pins_per = free.iter().map(|v| v.len()).sum::<usize>() as f64 / free.len().max(1) as f64;
    let kk = pins_per * 0.5;
    bisect(&mut b, &mut order[..], 0, rent, kk, &mut free, &mut rng, &mut netn);
    // leftovers: join some to a near neighbour's free pin
    let pos: Vec<P> = b.fps.iter().map(|f| f.at).collect();
    for fi in 0..b.fps.len() {
        while let Some(pn) = free[fi].pop() {
            if !rng.chance(0.5) {
                continue;
            }
            let mut best: Option<(f64, usize)> = None;
            for fj in 0..b.fps.len() {
                if fj != fi && !free[fj].is_empty() {
                    let d = crate::geom::dist(pos[fi], pos[fj]);
                    if best.map_or(true, |x| d < x.0) {
                        best = Some((d, fj));
                    }
                }
            }
            if let Some((_, fj)) = best {
                let q = free[fj].pop().unwrap();
                netn += 1;
                let n = b.net(&format!("N{netn}"), "Default");
                b.connect(fi, &pn, &n);
                b.connect(fj, &q, &n);
            }
        }
    }
    let o = vec![(0.0, 0.0), (w, 0.0), (w, h), (0.0, h)];
    let names = b.layer_names();
    if layers <= 2 {
        b.zones.push(ZoneDef { net: gnd.clone(), layers: vec!["B.Cu".into()], priority: 0, name: "GND_B".into(), outline: o, clearance: 0.25, thermal_gap: 0.3, thermal_width: 0.3, pad_connection: 1 });
    } else {
        b.zones.push(ZoneDef { net: gnd.clone(), layers: vec![names[1].clone()], priority: 0, name: "GND_PLANE".into(), outline: o.clone(), clearance: 0.25, thermal_gap: 0.3, thermal_width: 0.3, pad_connection: 1 });
        b.zones.push(ZoneDef { net: vcc.clone().unwrap(), layers: vec![names[2].clone()], priority: 0, name: "VCC_PLANE".into(), outline: o, clearance: 0.25, thermal_gap: 0.3, thermal_width: 0.3, pad_connection: 1 });
    }
    b.meta.notes.push(format!("{} parts placed of {parts}, {netn} signal nets, rent {rent}", b.fps.len()));
    b
}

fn fp_area(d: &FpDef) -> f64 {
    let pts: Vec<P> = d.pads.iter().flat_map(|p| [(p.at.0 - p.w / 2.0, p.at.1 - p.h / 2.0), (p.at.0 + p.w / 2.0, p.at.1 + p.h / 2.0)]).collect();
    let bb = crate::geom::bbox(&pts);
    (bb[2] - bb[0] + 2.0 * d.court_margin + 0.4) * (bb[3] - bb[1] + 2.0 * d.court_margin + 0.4)
}

#[allow(clippy::too_many_arguments)]
fn bisect(b: &mut Board, set: &mut [usize], depth: usize, rent: f64, k: f64, free: &mut [Vec<String>], rng: &mut Rng, netn: &mut usize) {
    if set.len() < 2 {
        return;
    }
    let axis = depth % 2;
    set.sort_by(|&x, &y| {
        let (a, c) = (b.fps[x].at, b.fps[y].at);
        let (u, v) = if axis == 0 { (a.0, c.0) } else { (a.1, c.1) };
        u.partial_cmp(&v).unwrap().then(x.cmp(&y))
    });
    let mid = set.len() / 2;
    let g = set.len() as f64;
    let cut = (k * g.powf(rent)).round() as usize;
    let (l, r) = set.split_at_mut(mid);
    for _ in 0..cut {
        let lf: Vec<usize> = l.iter().copied().filter(|&i| !free[i].is_empty()).collect();
        let rf: Vec<usize> = r.iter().copied().filter(|&i| !free[i].is_empty()).collect();
        if lf.is_empty() || rf.is_empty() {
            break;
        }
        let a = *rng.pick(&lf);
        let c = *rng.pick(&rf);
        let pa = free[a].pop().unwrap();
        let pc = free[c].pop().unwrap();
        *netn += 1;
        let n = b.net(&format!("N{netn}"), "Default");
        b.connect(a, &pa, &n);
        b.connect(c, &pc, &n);
        // multi-pin nets now and then
        if rng.chance(0.15) {
            let all: Vec<usize> = lf.iter().chain(rf.iter()).copied().filter(|&i| !free[i].is_empty()).collect();
            if !all.is_empty() {
                let e = *rng.pick(&all);
                let pe = free[e].pop().unwrap();
                b.connect(e, &pe, &n);
            }
        }
    }
    bisect(b, l, depth + 1, rent, k, free, rng, netn);
    bisect(b, r, depth + 1, rent, k, free, rng, netn);
}
