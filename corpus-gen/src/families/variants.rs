//! Pre-routed start states derived from a board with a certified reference.
//!
//! - `partial`: a seeded fraction of the nets keeps its reference copper (part of it locked), the rest is
//!   ripped. Feasible = known (the reference completes it).
//! - `congested` (lattice family): locked blocker nets fill the lattice space the reference leaves free, and a
//!   fraction of the nets is pre-routed along unlocked *detours* that run through other nets' reference
//!   corridors; finishing the board needs ripping the detours. Feasible = known (rip + reference).

use super::lattice::{self, grow_net, noise_field, Lattice};
use super::{finish, Gen, Params};
use crate::board::Board;
use crate::check;
use crate::rng::Rng;

pub fn partial(g: &Gen, frac: f64, locked_frac: f64, seed: u64) -> Option<Gen> {
    let r = g.reference.as_ref()?;
    let mut rng = Rng::new(seed).fork("partial");
    let mut nets: Vec<String> = r.used_nets();
    nets.sort();
    rng.shuffle(&mut nets);
    let k = (frac * nets.len() as f64).round() as usize;
    let keep: std::collections::BTreeSet<String> = nets[..k].iter().cloned().collect();
    let lock: std::collections::BTreeSet<String> = nets[..(locked_frac * k as f64).round() as usize].iter().cloned().collect();
    let mut start = r.clone();
    start.tracks.retain(|t| keep.contains(&t.net));
    start.vias.retain(|v| keep.contains(&v.net));
    for t in &mut start.tracks {
        t.locked = lock.contains(&t.net);
    }
    for v in &mut start.vias {
        v.locked = lock.contains(&v.net);
    }
    let mut reference = r.clone();
    for t in &mut reference.tracks {
        t.locked = lock.contains(&t.net);
    }
    for v in &mut reference.vias {
        v.locked = lock.contains(&v.net);
    }
    start.meta.feasible = "known".into();
    start.meta.notes.push(format!("partial: {k} of {} nets pre-routed ({} locked)", nets.len(), lock.len()));
    let check_start = check::check(&start.model());
    let check_ref = Some(check::check(&reference.model()));
    Some(Gen { start, reference: Some(reference), check_start, check_ref })
}

/// lattice board plus locked blockers and unlocked detours
pub fn congested(p: &Params, seed: u64) -> Gen {
    let (_, mut lat) = lattice::gen(p, seed);
    let s = lattice::spec(p);
    let mut rng = Rng::new(seed).fork("congested");
    let noise = noise_field(&mut rng.fork("noise"), &lat, s.noise);
    let n_ref = lat.nets.len();
    // locked blockers in the remaining free space (short nets)
    let bl = p.u("blockers", n_ref / 3);
    let bs = lattice::Spec { dmin: 3, dmax: 12, multi: 0.0, ..lattice::spec(p) };
    let mut made = 0;
    let mut fails = 0;
    while made < bl && fails < 3 * bl + 10 {
        if grow_net(&mut lat, &mut rng, &bs, &noise, &format!("BLK{}", made + 1), true) {
            made += 1;
        } else {
            fails += 1;
        }
    }
    let reference = lattice::to_board(&lat, &s, "lattice-congested");
    // detours: rebuild an occupancy with pads + blockers only, route chosen nets through other nets' corridors
    let det_frac = p.f("detours", 0.3);
    let mut order: Vec<usize> = (0..n_ref).collect();
    rng.shuffle(&mut order);
    let nd = (det_frac * n_ref as f64).round() as usize;
    let mut occ = Lattice { occ: vec![vec![0; lat.nx * lat.ny]; lat.nl], bulky: vec![0; lat.nx * lat.ny], ..lat.clone() };
    for (i, n) in lat.nets.iter().enumerate() {
        let id = i as u32 + 1;
        for &pn in &n.pads {
            occ.bulky[pn] = id;
            occ.occ[0][pn] = id;
        }
        if n.locked {
            for path in &n.paths {
                occ.commit(id, path);
            }
        }
    }
    // reference cells of every non-blocker net: detours are drawn towards them
    let mut refcell = vec![vec![0u32; lat.nx * lat.ny]; lat.nl];
    for l in 0..lat.nl {
        for c in 0..lat.nx * lat.ny {
            let o = lat.occ[l][c];
            if o != 0 && !lat.nets[o as usize - 1].locked {
                refcell[l][c] = o;
            }
        }
    }
    let mut start = reference.clone();
    start.tracks.retain(|t| t.locked);
    start.vias.retain(|v| v.locked);
    let mut detoured = 0;
    let mut det_b = Board::new("tmp", s.layers, [0.0, 0.0, s.w, s.h]);
    for &i in order.iter().take(nd) {
        let id = i as u32 + 1;
        let net = lat.nets[i].clone();
        if net.pads.len() != 2 {
            continue;
        }
        let (a, bn) = (net.pads[0], net.pads[1]);
        let occ_ref = &occ;
        let refc = &refcell;
        let allow = |m: usize, l: usize| -> Option<f64> {
            let o = occ_ref.occ[l][m];
            if o != 0 && o != id {
                return None;
            }
            if occ_ref.pads[m] != 0 && (occ_ref.pads[m] != id || l != 0) {
                return None;
            }
            let r = refc[l][m];
            // cheap through foreign reference corridors, dearer through own / free space
            Some(if r != 0 && r != id { -0.6 } else { 0.0 })
        };
        let goal = |m: usize, l: usize| m == bn && l == 0;
        let h0 = |_m: usize| 0.0;
        if let Some(path) = occ.search(id, (a, 0), &goal, &h0, &noise, 3.0, &allow) {
            // must differ from the reference path (otherwise it is just a pre-routed net)
            if net.paths[0] == path {
                continue;
            }
            occ.commit(id, &path);
            lattice::emit_path(&mut det_b, &occ, &net.name, &path, lattice::TRACK, lattice::via_for(s.layers).0, lattice::via_for(s.layers).1, false);
            detoured += 1;
        }
    }
    start.tracks.extend(det_b.tracks.drain(..));
    start.vias.extend(det_b.vias.drain(..));
    start.meta.notes.push(format!("congested: {made} locked blocker nets, {detoured} unlocked detours through other corridors"));
    let mut g = finish(reference, true);
    // finish() put only locked copper into the start state; replace it by ours (blockers + detours)
    let feas = g.start.meta.feasible.clone();
    start.meta.feasible = feas;
    start.meta.notes.extend(g.start.meta.notes.drain(..));
    g.check_start = check::check(&start.model());
    g.start = start;
    g
}
