//! Route-first random boards ("feasible by construction"). Nets are grown one by one on a routing lattice
//! (pitch g, every layer): a random pad pair (or triple) at a controlled distance is joined by a noisy A* path
//! through free lattice nodes, vias where the path changes layer. The lattice pitch is chosen so any two items
//! of different nets on neighbouring nodes keep the class clearance, and pads / vias ("bulky" items) are never
//! orthogonal neighbours. The routing is then the reference and the start state has it ripped.
//!
//! The same lattice router builds the congested variants (`variants.rs`): locked blocker nets in the space the
//! reference leaves free, and unlocked detours of some nets that run through other nets' reference corridors.

use std::cmp::Ordering;
use std::collections::{BinaryHeap, HashMap};

use super::{class, Params};
use crate::board::{lib, Board};
use crate::geom::P;
use crate::rng::Rng;

pub const G: f64 = 0.5;

#[derive(Clone)]
pub struct Lattice {
    pub nx: usize,
    pub ny: usize,
    pub nl: usize,
    pub x0: f64,
    pub y0: f64,
    /// track occupancy per layer: net index + 1 (0 = free)
    pub occ: Vec<Vec<u32>>,
    /// bulky item (pad or via) per node: net index + 1
    pub bulky: Vec<u32>,
    pub pads: Vec<u32>,
    /// per net: pad nodes and routed paths (node, layer) sequences
    pub nets: Vec<NetL>,
}

#[derive(Clone, Default)]
pub struct NetL {
    pub name: String,
    pub pads: Vec<usize>,
    pub paths: Vec<Vec<(usize, usize)>>,
    pub locked: bool,
}

#[derive(PartialEq)]
struct St(f64, usize, usize);
impl Eq for St {}
impl PartialOrd for St {
    fn partial_cmp(&self, o: &Self) -> Option<Ordering> {
        Some(self.cmp(o))
    }
}
impl Ord for St {
    fn cmp(&self, o: &Self) -> Ordering {
        o.0.partial_cmp(&self.0).unwrap_or(Ordering::Equal).then_with(|| o.1.cmp(&self.1)).then_with(|| o.2.cmp(&self.2))
    }
}

impl Lattice {
    pub fn new(w: f64, h: f64, nl: usize, margin: f64) -> Lattice {
        let nx = ((w - 2.0 * margin) / G).floor() as usize + 1;
        let ny = ((h - 2.0 * margin) / G).floor() as usize + 1;
        Lattice { nx, ny, nl, x0: margin, y0: margin, occ: vec![vec![0; nx * ny]; nl], bulky: vec![0; nx * ny], pads: vec![0; nx * ny], nets: vec![] }
    }
    pub fn xy(&self, n: usize) -> P {
        (self.x0 + (n % self.nx) as f64 * G, self.y0 + (n / self.nx) as f64 * G)
    }
    fn nb4(&self, n: usize) -> impl Iterator<Item = usize> + '_ {
        let (i, j) = (n % self.nx, n / self.nx);
        let mut v = Vec::with_capacity(4);
        if i > 0 {
            v.push(n - 1);
        }
        if i + 1 < self.nx {
            v.push(n + 1);
        }
        if j > 0 {
            v.push(n - self.nx);
        }
        if j + 1 < self.ny {
            v.push(n + self.nx);
        }
        v.into_iter()
    }
    /// a pad or via of net `id` may sit at node n
    pub fn bulky_ok(&self, n: usize, id: u32, layers: std::ops::RangeInclusive<usize>) -> bool {
        if self.bulky[n] != 0 && self.bulky[n] != id {
            return false;
        }
        for l in layers {
            if self.occ[l][n] != 0 && self.occ[l][n] != id {
                return false;
            }
        }
        self.nb4(n).all(|m| self.bulky[m] == 0 || self.bulky[m] == id)
    }
    /// A* from `src` (node, layer) to any state in `goal`; `cost(n, l)` extra per node (None = blocked)
    pub fn search(&self, id: u32, src: (usize, usize), goal: &dyn Fn(usize, usize) -> bool, h: &dyn Fn(usize) -> f64, noise: &[f64], via_cost: f64, allow: &dyn Fn(usize, usize) -> Option<f64>) -> Option<Vec<(usize, usize)>> {
        let ns = self.nx * self.ny;
        let mut dist: HashMap<(usize, usize), f64> = HashMap::new();
        let mut prev: HashMap<(usize, usize), (usize, usize)> = HashMap::new();
        let mut pq = BinaryHeap::new();
        dist.insert(src, 0.0);
        pq.push(St(h(src.0), src.0, src.1));
        let mut pops = 0;
        while let Some(St(_, n, l)) = pq.pop() {
            pops += 1;
            if pops > 200_000 {
                return None;
            }
            let d = dist[&(n, l)];
            if (n, l) != src && goal(n, l) {
                let mut path = vec![(n, l)];
                let mut c = (n, l);
                while let Some(&p) = prev.get(&c) {
                    path.push(p);
                    c = p;
                }
                path.reverse();
                return Some(path);
            }
            let mut moves: Vec<((usize, usize), f64)> = vec![];
            for m in self.nb4(n) {
                if let Some(extra) = allow(m, l) {
                    moves.push(((m, l), 1.0 + noise[l * ns + m] + extra));
                }
            }
            // layer change: through via at n
            if self.nl > 1 && self.bulky_ok(n, id, 0..=self.nl - 1) && self.pads[n] == 0 {
                for l2 in 0..self.nl {
                    if l2 != l && allow(n, l2).is_some() {
                        moves.push(((n, l2), via_cost));
                    }
                }
            }
            for (s, c) in moves {
                let nd = d + c;
                if dist.get(&s).map_or(true, |&x| nd < x - 1e-12) {
                    dist.insert(s, nd);
                    prev.insert(s, (n, l));
                    pq.push(St(nd + h(s.0), s.0, s.1));
                }
            }
        }
        None
    }
    pub fn commit(&mut self, id: u32, path: &[(usize, usize)]) {
        for w in path.windows(2) {
            let (a, b) = (w[0], w[1]);
            if a.0 == b.0 && a.1 != b.1 {
                self.bulky[a.0] = id;
                for l in 0..self.nl {
                    self.occ[l][a.0] = id;
                }
            }
        }
        for &(n, l) in path {
            self.occ[l][n] = id;
        }
    }
    pub fn manhattan(&self, a: usize, b: usize) -> usize {
        let (ai, aj) = (a % self.nx, a / self.nx);
        let (bi, bj) = (b % self.nx, b / self.nx);
        ai.abs_diff(bi) + aj.abs_diff(bj)
    }
}

/// emit a lattice path as tracks + vias (collinear steps merged)
pub fn emit_path(b: &mut Board, lat: &Lattice, net: &str, path: &[(usize, usize)], w: f64, vd: f64, vdr: f64, locked: bool) {
    let names = b.layer_names();
    let mut i = 0;
    while i + 1 < path.len() {
        let (n, l) = path[i];
        if path[i + 1].0 == n {
            // layer change; one via per node
            if !b.vias.iter().any(|v| (v.x, v.y) == crate::geom::snapp(lat.xy(n))) {
                b.via(net, lat.xy(n), vd, vdr);
                if locked {
                    b.vias.last_mut().unwrap().locked = true;
                }
            }
            i += 1;
            continue;
        }
        // run of moves on layer l in one direction
        let mut j = i + 1;
        let d0 = path[i + 1].0 as i64 - n as i64;
        while j + 1 < path.len() && path[j + 1].1 == l && path[j + 1].0 as i64 - path[j].0 as i64 == d0 {
            j += 1;
        }
        b.track(net, &names[l], lat.xy(n), lat.xy(path[j].0), w);
        if locked {
            b.tracks.last_mut().unwrap().locked = true;
        }
        i = j;
    }
}

pub struct Spec {
    pub w: f64,
    pub h: f64,
    pub layers: usize,
    pub nets: usize,
    pub multi: f64,
    pub dmin: usize,
    pub dmax: usize,
    pub noise: f64,
}

pub fn spec(p: &Params) -> Spec {
    Spec {
        w: p.f("w", 20.0),
        h: p.f("h", 15.0),
        layers: p.u("layers", 2),
        nets: p.u("nets", 30),
        multi: p.f("multi", 0.15),
        dmin: p.u("dmin", 6),
        dmax: p.u("dmax", 30),
        noise: p.f("noise", 0.6),
    }
}

pub const TRACK: f64 = 0.127;
pub const CLR: f64 = 0.127;
pub const VIA: (f64, f64) = (0.45, 0.2);
/// via size by layer count (2 layers: JLC's 0.5/0.3 minimum)
pub fn via_for(layers: usize) -> (f64, f64) {
    if layers <= 2 {
        (0.5, 0.3)
    } else {
        VIA
    }
}

/// place a pad and route one net (2 or 3 pads); returns false (and leaves the lattice unchanged) on failure
pub fn grow_net(lat: &mut Lattice, rng: &mut Rng, s: &Spec, noise: &[f64], name: &str, locked: bool) -> bool {
    let id = lat.nets.len() as u32 + 1;
    let ns = lat.nx * lat.ny;
    let free_pad = |lat: &Lattice, n: usize| lat.pads[n] == 0 && lat.bulky_ok(n, id, 0..=0) && (0..lat.nl).all(|l| lat.occ[l][n] == 0 || lat.occ[l][n] == id);
    for _try in 0..20 {
        let a = rng.below(ns);
        if !free_pad(lat, a) {
            continue;
        }
        let mut cands = vec![];
        for _ in 0..60 {
            let b = rng.below(ns);
            let d = lat.manhattan(a, b);
            if d >= s.dmin && d <= s.dmax && free_pad(lat, b) && lat.manhattan(a, b) > 1 {
                cands.push(b);
                break;
            }
        }
        let Some(&bn) = cands.first() else { continue };
        let mut trial = lat.clone();
        trial.pads[a] = id;
        trial.bulky[a] = id;
        trial.occ[0][a] = id;
        trial.pads[bn] = id;
        trial.bulky[bn] = id;
        trial.occ[0][bn] = id;
        let (tx, ty) = (bn % lat.nx, bn / lat.nx);
        let nx = lat.nx;
        let allow = |m: usize, l: usize| -> Option<f64> {
            let o = trial.occ[l][m];
            if o != 0 && o != id {
                return None;
            }
            if l != 0 && trial.pads[m] == id {
                return None;
            }
            if trial.pads[m] != 0 && trial.pads[m] != id {
                return None;
            }
            Some(0.0)
        };
        let h = |m: usize| ((m % nx).abs_diff(tx) + (m / nx).abs_diff(ty)) as f64;
        let goal = |m: usize, l: usize| m == bn && l == 0;
        let Some(path) = trial.search(id, (a, 0), &goal, &h, noise, 4.0, &allow) else { continue };
        trial.commit(id, &path);
        let mut net = NetL { name: name.into(), pads: vec![a, bn], paths: vec![path], locked };
        // optional third pad joined to the tree
        if rng.chance(s.multi) {
            for _ in 0..30 {
                let c = rng.below(ns);
                let d = lat.manhattan(a, c).min(lat.manhattan(bn, c));
                if d < 3 || d > s.dmax || !free_pad(&trial, c) {
                    continue;
                }
                let mut t2 = trial.clone();
                t2.pads[c] = id;
                t2.bulky[c] = id;
                t2.occ[0][c] = id;
                let allow2 = |m: usize, l: usize| -> Option<f64> {
                    let o = t2.occ[l][m];
                    if o != 0 && o != id {
                        return None;
                    }
                    if t2.pads[m] != 0 && (t2.pads[m] != id || l != 0) {
                        return None;
                    }
                    Some(0.0)
                };
                let occ_snapshot = trial.occ.clone();
                let goal2 = |m: usize, l: usize| occ_snapshot[l][m] == id && m != c;
                let h0 = |_m: usize| 0.0;
                if let Some(p2) = t2.search(id, (c, 0), &goal2, &h0, noise, 4.0, &allow2) {
                    t2.commit(id, &p2);
                    trial = t2;
                    net.pads.push(c);
                    net.paths.push(p2);
                    break;
                }
            }
        }
        *lat = trial;
        lat.nets.push(net);
        return true;
    }
    false
}

pub fn noise_field(rng: &mut Rng, lat: &Lattice, amp: f64) -> Vec<f64> {
    (0..lat.nl * lat.nx * lat.ny).map(|_| rng.f64() * amp).collect()
}

/// lattice -> board (pads as test points, nets, routing); routing of `skip` nets is not emitted
pub fn to_board(lat: &Lattice, s: &Spec, name: &str) -> Board {
    let mut b = Board::new(name, s.layers, [0.0, 0.0, s.w, s.h]);
    let via = via_for(s.layers);
    b.class("Default", class(CLR, TRACK, via.0, via.1));
    let tp = lib::testpoint_tight(0.45);
    let mut k = 0;
    for nl in &lat.nets {
        let net = b.net(&nl.name, "Default");
        for &pn in &nl.pads {
            k += 1;
            let f = b.place(&tp, &format!("TP{k}"), lat.xy(pn), 0.0, 'F');
            b.connect(f, "1", &net);
            if nl.locked {
                b.fps[f].locked = true;
            }
        }
        for path in &nl.paths {
            emit_path(&mut b, lat, &net, path, TRACK, via.0, via.1, nl.locked);
        }
    }
    b
}

pub fn gen(p: &Params, seed: u64) -> (Board, Lattice) {
    let s = spec(p);
    let mut rng = Rng::new(seed);
    let mut lat = Lattice::new(s.w, s.h, s.layers.max(1), 1.0);
    let noise = noise_field(&mut rng.fork("noise"), &lat, s.noise);
    let mut fails = 0;
    let mut i = 0;
    while lat.nets.len() < s.nets && fails < 3 * s.nets + 20 {
        if grow_net(&mut lat, &mut rng, &s, &noise, &format!("N{}", i + 1), false) {
            i += 1;
        } else {
            fails += 1;
        }
    }
    let mut b = to_board(&lat, &s, "lattice");
    b.meta.notes.push(format!("{} nets grown on a {}x{}x{} lattice, {} attempts failed", lat.nets.len(), lat.nx, lat.ny, lat.nl, fails));
    (b, lat)
}
