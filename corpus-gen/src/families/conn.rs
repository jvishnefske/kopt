//! Connector fields and memory-style point-to-point.
//!
//! `mode=field`: pairs of facing connectors (2xN 2.54 mm THT headers or 0.5 mm FPCs) wired pin to pin. With
//! `scramble=0` the mapping is order-preserving and the reference runs straight lanes (header far-row pins jog
//! between the columns); `scramble>0` swaps that fraction of the assignments (crossings: needs layers, unknown).
//!
//! `mode=flyby`: a DDR-like topology: a controller BGA, `mems` memory BGAs (x8, 78-ball style with the middle
//! columns depopulated) in a row; address/command nets daisy-chain controller -> mem1 -> ... -> a termination
//! resistor to VTT; each memory has its own byte lane (8 DQ, DM, DQS pair) point to point to the controller.
//! GND / VDD planes, VTT pour. Feasibility unknown.

use super::{class, Params};
use crate::board::{lib, Board, ZoneDef};
use crate::geom::{self, P};
use crate::rng::Rng;

pub fn gen(p: &Params, seed: u64) -> Board {
    match p.s("mode", "field") {
        "flyby" => flyby(p, seed),
        _ => field(p, seed),
    }
}

fn field(p: &Params, seed: u64) -> Board {
    let kind = p.s("kind", "header").to_string();
    let pins = p.u("pins", 10);
    let pairs = p.u("pairs", 2).max(1);
    let layers = p.u("layers", 2);
    let scramble = p.f("scramble", 0.0);
    let gap = p.f("gap", 15.0);
    let mut rng = Rng::new(seed);
    let mut b = Board::new("conn", layers, [0.0, 0.0, 1.0, 1.0]);
    let (w, clr) = (0.15, 0.15);
    b.class("Default", class(clr, w, if layers <= 2 { 0.6 } else { 0.45 }, if layers <= 2 { 0.3 } else { 0.2 }));
    let mut x = 0.0;
    let mut nn = 0;
    let mut nref = 0;
    for k in 0..pairs {
        let (da, width) = match kind.as_str() {
            "fpc" => (lib::fpc(pins, 0.5), pins as f64 * 0.5 + 4.0),
            _ => (lib::header(2, pins, 2.54), pins as f64 * 2.54 + 2.0),
        };
        let (a, c) = if kind == "fpc" {
            // A on top with mechanical pads up, B below with mechanical pads down
            nref += 2;
            (b.place(&da, &format!("J{}", nref - 1), (x + width / 2.0, 0.0), 180.0, 'F'), b.place(&da, &format!("J{nref}"), (x + width / 2.0, gap), 0.0, 'F'))
        } else {
            nref += 2;
            (b.place(&da, &format!("J{}", nref - 1), (x, 0.0), 0.0, 'F'), b.place(&da, &format!("J{nref}"), (x, gap), 0.0, 'F'))
        };
        let pa: Vec<(String, P)> = b.fps[a].pads.iter().filter(|q| q.num != "MP").map(|q| (q.num.clone(), q.at)).collect();
        let pc: Vec<(String, P)> = b.fps[c].pads.iter().filter(|q| q.num != "MP").map(|q| (q.num.clone(), q.at)).collect();
        // order-preserving mapping: same column, near row <-> near row, far row <-> far row
        let mut map: Vec<(usize, usize)> = vec![];
        for (i, (_, ap)) in pa.iter().enumerate() {
            let near_a = pa.iter().any(|(_, q)| (q.0 - ap.0).abs() < 1e-6 && q.1 > ap.1 + 1e-6);
            let j = pc
                .iter()
                .position(|(_, q)| {
                    let near_c = pc.iter().any(|(_, r)| (r.0 - q.0).abs() < 1e-6 && r.1 < q.1 - 1e-6);
                    (q.0 - ap.0).abs() < 1e-6 && (near_a == near_c || kind == "fpc")
                })
                .unwrap();
            map.push((i, j));
        }
        let mut targets: Vec<usize> = map.iter().map(|x| x.1).collect();
        let swaps = (scramble * map.len() as f64).round() as usize;
        for _ in 0..swaps {
            let (i, j) = (rng.below(targets.len()), rng.below(targets.len()));
            targets.swap(i, j);
        }
        for (i, &j) in targets.iter().enumerate() {
            nn += 1;
            let net = b.net(&format!("C{k}_{nn}"), "Default");
            b.connect(a, &pa[i].0, &net);
            b.connect(c, &pc[j].0, &net);
            if swaps == 0 {
                let (s, e) = (pa[i].1, pc[j].1);
                let far_a = pa.iter().any(|(_, q)| (q.0 - s.0).abs() < 1e-6 && q.1 > s.1 + 1e-6);
                if kind == "fpc" || !far_a {
                    b.path(&net, "F.Cu", &[s, e], w);
                } else {
                    let h = 1.27;
                    b.path(&net, "F.Cu", &[s, (s.0 + h, s.1 + h), (e.0 + h, e.1 - h), e], w);
                }
            }
        }
        x += width + 3.0;
    }
    if scramble > 0.0 {
        b.tracks.clear();
    }
    let pts: Vec<P> = b.fps.iter().flat_map(|f| [(f.court[0], f.court[1]), (f.court[2], f.court[3])]).collect();
    let bb = geom::bbox(&pts);
    let m = 3.0;
    super::ring::shift(&mut b, (-bb[0] + m, -bb[1] + m));
    b.outline = [0.0, 0.0, (bb[2] - bb[0] + 2.0 * m).ceil(), (bb[3] - bb[1] + 2.0 * m).ceil()];
    b.meta.notes.push(format!("{pairs} connector pairs of {pins} ({kind}), scramble {scramble}"));
    b
}

fn flyby(p: &Params, seed: u64) -> Board {
    let mems = p.u("mems", 2).max(1);
    let addr = p.u("addr", 16);
    let layers = p.u("layers", 6).max(4);
    let mut rng = Rng::new(seed);
    let pitch = 0.8;
    let ball = 0.4;
    let mut b = Board::new("flyby", layers, [0.0, 0.0, 1.0, 1.0]);
    b.class("Default", class(0.1, 0.1, 0.45, 0.2));
    b.class("DDR", class(0.09, 0.09, 0.45, 0.2));
    b.class("PWR", class(0.1, 0.2, 0.45, 0.2));
    let gnd = b.net("GND", "PWR");
    let vdd = b.net("VDD", "PWR");
    let vtt = b.net("VTT", "PWR");
    let cn = 14;
    let ctrl = lib::bga(cn, pitch, ball, &|_, _| true);
    let u1 = b.place(&ctrl, "U1", (0.0, 0.0), 0.0, 'F');
    let mem = lib::bga_rect(13, 9, pitch, ball, &|_, c| !(3..=5).contains(&c));
    let mut mf = vec![];
    for k in 0..mems {
        mf.push(b.place(&mem, &format!("U{}", k + 2), (14.0 + k as f64 * 11.0, 0.0), 0.0, 'F'));
    }
    // controller balls: outer three rings carry signals (shuffled), the rest power
    let mut sig_balls: Vec<String> = vec![];
    let mut pwr_balls: Vec<(String, usize)> = vec![];
    for (r, c) in (0..cn).flat_map(|r| (0..cn).map(move |c| (r, c))) {
        let k = r.min(c).min(cn - 1 - r).min(cn - 1 - c);
        let n = lib::ball_name(r, c);
        if k < 3 {
            sig_balls.push(n);
        } else {
            pwr_balls.push((n, r + c));
        }
    }
    // keep the controller's signal balls on the memory side first
    let x_of = |b: &Board, f: usize, n: &str| b.pad(f, n).at.0;
    sig_balls.sort_by(|a, c| x_of(&b, u1, c).partial_cmp(&x_of(&b, u1, a)).unwrap().then(a.cmp(c)));
    for (n, rc) in &pwr_balls {
        b.connect(u1, n, if rc % 2 == 0 { &gnd } else { &vdd });
    }
    let mut mem_free: Vec<Vec<String>> = vec![];
    for &f in &mf {
        let mut names: Vec<String> = b.fps[f].pads.iter().map(|x| x.num.clone()).collect();
        rng.shuffle(&mut names);
        // a sixth of the balls are power
        let np = names.len() / 6;
        for (i, n) in names.drain(..np).enumerate() {
            b.connect(f, &n, if i % 2 == 0 { &gnd } else { &vdd });
        }
        mem_free.push(names);
    }
    let mut ci = 0;
    let tr = lib::chip("0402", "R");
    let mut nr = 0;
    let last = *mf.last().unwrap();
    let lx = b.fps[last].court[2] + 1.5;
    let cmd = addr + 6;
    for a in 0..cmd {
        if ci >= sig_balls.len() {
            break;
        }
        let net = b.net(&if a < addr { format!("A{a}") } else { format!("CMD{}", a - addr) }, "DDR");
        b.connect(u1, &sig_balls[ci], &net);
        ci += 1;
        for (k, &f) in mf.iter().enumerate() {
            if let Some(n) = mem_free[k].pop() {
                b.connect(f, &n, &net);
            }
        }
        nr += 1;
        let r = b.place(&tr, &format!("R{nr}"), (lx + 1.0 + (a % 2) as f64 * 2.0, -9.0 + a as f64 * 0.8), 0.0, 'F');
        b.connect(r, "1", &net);
        b.connect(r, "2", &vtt);
    }
    for (k, &f) in mf.iter().enumerate() {
        let mut lane: Vec<String> = (0..8).map(|i| format!("DQ{}", k * 8 + i)).collect();
        lane.push(format!("DM{k}"));
        lane.push(format!("DQS{k}_P"));
        lane.push(format!("DQS{k}_N"));
        for l in lane {
            if ci >= sig_balls.len() {
                break;
            }
            let Some(n) = mem_free[k].pop() else { break };
            let net = b.net(&l, "DDR");
            b.connect(u1, &sig_balls[ci], &net);
            ci += 1;
            b.connect(f, &n, &net);
        }
    }
    let pts: Vec<P> = b.fps.iter().flat_map(|f| [(f.court[0], f.court[1]), (f.court[2], f.court[3])]).collect();
    let bb = geom::bbox(&pts);
    let m = 4.0;
    super::ring::shift(&mut b, (-bb[0] + m, -bb[1] + m));
    let (w, h) = ((bb[2] - bb[0] + 2.0 * m).ceil(), (bb[3] - bb[1] + 2.0 * m).ceil());
    b.outline = [0.0, 0.0, w, h];
    let names = b.layer_names();
    let full = vec![(0.0, 0.0), (w, 0.0), (w, h), (0.0, h)];
    let (gl, vl) = if layers >= 6 { (2, 3) } else { (1, 2) };
    b.zones.push(ZoneDef { net: gnd, layers: vec![names[gl].clone()], priority: 0, name: "GND_PLANE".into(), outline: full.clone(), clearance: 0.15, thermal_gap: 0.2, thermal_width: 0.25, pad_connection: 1 });
    b.zones.push(ZoneDef { net: vdd, layers: vec![names[vl].clone()], priority: 0, name: "VDD_PLANE".into(), outline: full, clearance: 0.15, thermal_gap: 0.2, thermal_width: 0.25, pad_connection: 1 });
    let tx = b.fps.iter().filter(|f| f.reference.starts_with('R')).map(|f| f.court[0]).fold(f64::INFINITY, f64::min) - 0.5;
    let vtt_o = vec![(tx, 0.5), (w - 0.5, 0.5), (w - 0.5, h - 0.5), (tx, h - 0.5)];
    b.zones.push(ZoneDef { net: vtt, layers: vec!["B.Cu".into()], priority: 1, name: "VTT_POUR".into(), outline: vtt_o, clearance: 0.2, thermal_gap: 0.2, thermal_width: 0.25, pad_connection: 1 });
    b.meta.notes.push(format!("controller + {mems} memories, {cmd} fly-by nets, {} byte lanes", mems));
    b
}
