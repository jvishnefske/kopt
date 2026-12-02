//! The accordion / trombone tuner of `kopt tune` (Rust port of `scripts/rex_complete/b5b/tune.py` and
//! `viatromb.py`, lessons E62-E65 and E69).
//!
//! Every member to tune has a target length (`rules::targets`). Members take turns (round robin, at most
//! `turn_cap` mm per turn, the neediest first) so that neighbours share the free space of a corridor:
//! * **accordion**: on a straight track of the member's measured path (allowed layers, `end_margin` from its ends)
//!   N legs at pitch `w + gap` alternate between +a and -b of the track line (one-sided when one side has no room);
//!   gain = a + (N-2)(a+b) + last leg, the amplitudes scaled to the exact need. The room on each side is found
//!   with the exact obstacle model: the track's own width plus the board clearance to every other net's copper
//!   (+ `margin` away from the track line), holes with the hole clearance, and `own_clearance` to the net's own
//!   other copper (no T shortcut, E65);
//! * **coupled pair**: two parallel path tracks of a differential pair are meandered together (centre line
//!   accordion, P and N offset by half the pair pitch, mitred), the rest of each side tuned as a single;
//! * **via trombone**: where no accordion fits, a short track V -> Q from a via is replaced by V -> A -> B -> Q
//!   into free space (8 directions, h solved for the need);
//! * **unzig** (shorten): runs of >= 4 short alternating segments (old 45-degree sawtooth tuning) become one
//!   straight segment when that is clear, freeing corridor before tuning.
//!
//! Every move is re-measured with the length model: a move whose measured gain differs from its geometric gain (a
//! shortcut through touching own copper) is undone.
use regex::Regex;
use serde::Serialize;
use std::collections::{BTreeMap, BTreeSet};

use super::rules::{Member, Target};
use crate::config::{net_match, rx, Config, TuneCfg};
use crate::geom::{dist, offset_polyline, polyline_length, snap_pt, Shape, P};
use crate::length::{LengthModel, Opts};
use crate::model::{Model, Track};
use crate::obstacles::{same_copper, zone_items, Item, Kind, Obstacles, TOL};
use crate::rules::Rules;

/// sampling step along a track (mm)
const STEP: f64 = 0.05;
/// new copper this close to the old track line is checked without `margin` (it is where the old copper was)
const NEAR_LINE: f64 = 0.06;
/// smallest leg height worth a leg
const MIN_LEG: f64 = 0.12;
/// a member is done when within this of its target
pub const DONE: f64 = 0.002;

/// One member to tune.
#[derive(Clone, Debug, Serialize)]
pub struct Job {
    pub group: String,
    pub net: String,
    /// the measured pieces: (net, from pad, to pad); one per net of a series chain
    pub segs: Vec<(String, String, String)>,
    pub target: f64,
    pub start: f64,
    pub length: f64,
    pub mate: Option<String>,
    /// accordions / pair meanders / trombones / unzigs applied
    pub moves: BTreeMap<String, usize>,
}

impl Job {
    pub fn need(&self) -> f64 {
        self.target - self.length
    }
}

/// A clearance item of the local model: copper `shape` of radius `r` that new copper's centre line must keep
/// `need` from.
#[derive(Clone, Debug)]
struct Local {
    shape: Shape,
    r: f64,
    need: f64,
    bbox: (f64, f64, f64, f64),
}

type BBox = (f64, f64, f64, f64);

fn bbox_hit(a: BBox, b: BBox) -> bool {
    a.0 <= b.2 && b.0 <= a.2 && a.1 <= b.3 && b.1 <= a.3
}

fn seg_bbox(a: P, b: P, r: f64) -> BBox {
    (a.0.min(b.0) - r, a.1.min(b.1) - r, a.0.max(b.0) + r, a.1.max(b.1) + r)
}

type TKey = (String, i64, i64, i64, i64);

fn key(t: &Track) -> TKey {
    let q = |v: f64| (v * 1e4).round() as i64;
    (t.layer.clone(), q(t.a.0), q(t.a.1), q(t.b.0), q(t.b.1))
}

/// An accordion candidate on one track.
struct Cand {
    score: f64,
    ti: usize,
    i: usize,
    n: usize,
    hr: f64,
    hl: f64,
    g: f64,
    s: f64,
    d: P,
    nrm: P,
    ts: Vec<f64>,
}

/// The tuner over a working copy of the board model.
pub struct Tuner<'a> {
    pub m: Model,
    cfg: &'a TuneCfg,
    rules: Rules,
    obs: Option<Obstacles>,
    layers: BTreeSet<String>,
    yield_re: Regex,
    pad_hit: crate::length::PadHit,
    /// new copper of this round, as obstacles for the other nets (the obstacle model is rebuilt per round)
    extra: Vec<Item>,
    /// tracks found without room for an accordion, per round
    blocked: BTreeSet<TKey>,
    pub log: Vec<String>,
    pub jobs: Vec<Job>,
    window: BBox,
}

impl<'a> Tuner<'a> {
    /// Jobs: the members of `groups` that have a target (a net branching to several far ends is not tuned).
    pub fn new(m: Model, cfg: &'a TuneCfg, full: &Config, members: &[Member], targets: &[Target], groups: &BTreeSet<String>, pad_hit: crate::length::PadHit) -> anyhow::Result<Tuner<'a>> {
        let rules = Rules::new(&m, full);
        let mut layers = BTreeSet::new();
        for l in &m.layers {
            if cfg.layers.is_empty() || cfg.layers.iter().any(|x| x == &l.name || x == &l.user) {
                layers.insert(l.name.clone());
            }
        }
        anyhow::ensure!(!layers.is_empty(), "tune.layers {:?}: no copper layer of the board", cfg.layers);
        let yield_re = rx(cfg.yield_zones.as_deref().unwrap_or("GND"))?;
        let mut jobs = vec![];
        for t in targets.iter().filter(|t| groups.contains(&t.group)) {
            let Some(mm) = members.iter().find(|m| m.net == t.net && m.group == t.group && m.to_ref.as_deref() == Some(t.to_ref.as_str())) else { continue };
            if members.iter().filter(|x| x.net == t.net && x.group == t.group).count() > 1 {
                continue;
            }
            let segs: Vec<(String, String, String)> = mm.segs.iter().map(|s| (s.net.clone(), s.from.clone(), s.to.clone())).collect();
            jobs.push(Job { group: t.group.clone(), net: t.net.clone(), segs, target: t.target, start: t.length, length: t.length, mate: t.mate.clone(), moves: BTreeMap::new() });
        }
        // the window of the work: the tuned nets' copper + the largest amplitude + 3 mm
        let mut w = (f64::INFINITY, f64::INFINITY, f64::NEG_INFINITY, f64::NEG_INFINITY);
        let nets: BTreeSet<&str> = jobs.iter().flat_map(|j| j.segs.iter().map(|s| s.0.as_str())).collect();
        for t in m.tracks.iter().filter(|t| nets.contains(t.net.as_str())) {
            let b = seg_bbox(t.a, t.b, 0.0);
            w = (w.0.min(b.0), w.1.min(b.1), w.2.max(b.2), w.3.max(b.3));
        }
        let pad = cfg.amplitude + 3.0;
        let window = (w.0 - pad, w.1 - pad, w.2 + pad, w.3 + pad);
        Ok(Tuner { m, cfg, rules, obs: None, layers, yield_re, pad_hit, extra: vec![], blocked: BTreeSet::new(), log: vec![], jobs, window })
    }

    fn say(&mut self, s: String) {
        self.log.push(s);
    }

    /// The obstacle model of the window (rebuilt each round from the working model): pads, tracks, vias, holes,
    /// copper graphics, teardrops and the fills of the zones that do not yield (`yield_zones`: refilled around
    /// new copper).
    fn rebuild(&mut self) {
        let wb = self.window;
        let mut wm = self.m.clone();
        wm.tracks.retain(|t| bbox_hit(seg_bbox(t.a, t.b, t.w), wb));
        wm.vias.retain(|v| bbox_hit(seg_bbox((v.x, v.y), (v.x, v.y), v.d), wb));
        wm.footprints.retain(|f| f.pads.iter().any(|p| bbox_hit(seg_bbox((p.x, p.y), (p.x, p.y), p.w.max(p.h)), wb)));
        let yr = self.yield_re.clone();
        let fills = zone_items(&wm, &wm.layer_names(), &|z| !z.teardrop && !net_match(&yr, &z.net));
        wm.zones.retain(|z| z.teardrop);
        let mut obs = Obstacles::new(&wm, &self.rules, &|_| false, true);
        obs.add(fills.into_iter().filter(|it| bbox_hit(it.shape.bbox(), wb)).collect());
        self.obs = Some(obs);
        self.extra.clear();
        self.blocked.clear();
    }

    fn obs(&self) -> &Obstacles {
        self.obs.as_ref().expect("rebuilt")
    }

    /// Other nets' copper near `bb` on `layer` (and holes) as clearance items for new copper of `net` (width
    /// `w`); nets in `skip` are left out (a pair: both sides move).
    fn others(&self, net: &str, skip: &[&str], layer: &str, w: f64, bb: BBox) -> Vec<Local> {
        let obs = self.obs();
        let Some(li) = obs.layer_index(layer) else { return vec![] };
        let reach = w / 2.0 + obs.max_clr + self.cfg.margin + 0.05;
        let bbr = (bb.0 - reach, bb.1 - reach, bb.2 + reach, bb.3 + reach);
        let mut out = vec![];
        for it in obs.items.iter().chain(self.extra.iter()) {
            let on = it.kind == Kind::Hole || it.layer == Some(li);
            if !on || same_copper(it, net) || skip.iter().any(|s| it.net == *s) {
                continue;
            }
            let b = it.shape.bbox();
            let b = (b.0 - it.r, b.1 - it.r, b.2 + it.r, b.3 + it.r);
            if !bbox_hit(b, bbr) {
                continue;
            }
            let c = if it.kind == Kind::Hole { obs.hole_clearance.max(it.clr.unwrap_or(0.0)) } else { self.rules.clr(net, &it.net).max(it.clr.unwrap_or(0.0)) };
            out.push(Local { shape: it.shape.clone(), r: it.r, need: w / 2.0 + c, bbox: b });
        }
        out
    }

    /// The nets' own copper on `layer` near `bb`, except the tracks in `except`.
    fn own(&self, nets: &[&str], layer: &str, except: &[&Track], bb: BBox) -> Vec<Local> {
        let reach = self.cfg.own_clearance + 1.0;
        let bbr = (bb.0 - reach, bb.1 - reach, bb.2 + reach, bb.3 + reach);
        let need = self.cfg.own_clearance;
        let mut out = vec![];
        let ex: Vec<TKey> = except.iter().map(|t| key(t)).collect();
        for t in self.m.tracks.iter().filter(|t| nets.contains(&t.net.as_str()) && t.layer == layer) {
            if ex.contains(&key(t)) {
                continue;
            }
            let b = seg_bbox(t.a, t.b, t.w / 2.0);
            if bbox_hit(b, bbr) {
                out.push(Local { shape: crate::obstacles::track_shape(t), r: t.w / 2.0, need, bbox: b });
            }
        }
        for v in self.m.vias.iter().filter(|v| nets.contains(&v.net.as_str())) {
            let b = seg_bbox((v.x, v.y), (v.x, v.y), v.d / 2.0);
            if bbox_hit(b, bbr) {
                out.push(Local { shape: Shape::Point((v.x, v.y)), r: v.d / 2.0, need, bbox: b });
            }
        }
        for f in &self.m.footprints {
            for p in f.pads.iter().filter(|p| nets.contains(&p.net.as_str()) && p.layers.iter().any(|l| l == layer)) {
                for o in crate::length::pad_outlines(p, layer) {
                    let b = crate::geom::bbox_of(&o);
                    if bbox_hit(b, bbr) {
                        out.push(Local { shape: Shape::Poly(o, vec![]), r: 0.0, need, bbox: b });
                    }
                }
            }
        }
        out
    }

    /// Where the net's own copper joins track `t` in its interior (a T junction, a via or pad on its middle), as
    /// distances from `t.a`: a meander must not span them (the joined copper would be cut off).
    fn junctions(&self, t: &Track) -> Vec<f64> {
        let l = dist(t.a, t.b);
        let mut out = vec![];
        let mut on = |q: P, reach: f64| {
            let (dx, dy) = (t.b.0 - t.a.0, t.b.1 - t.a.1);
            let s = if l > 0.0 { (((q.0 - t.a.0) * dx + (q.1 - t.a.1) * dy) / (l * l)).clamp(0.0, 1.0) } else { 0.0 };
            let d = (q.0 - t.a.0 - s * dx).hypot(q.1 - t.a.1 - s * dy);
            if d < reach && s * l > 1e-3 && s * l < l - 1e-3 {
                out.push(s * l);
            }
        };
        for u in self.m.tracks.iter().filter(|u| u.net == t.net && u.layer == t.layer) {
            if key(u) == key(t) {
                continue;
            }
            for q in [u.a, u.b] {
                on(q, t.w.max(u.w) / 2.0);
            }
        }
        for v in self.m.vias.iter().filter(|v| v.net == t.net) {
            on((v.x, v.y), v.d / 2.0 + t.w / 2.0);
        }
        for f in &self.m.footprints {
            for p in f.pads.iter().filter(|p| p.net == t.net && p.layers.iter().any(|x| x == &t.layer)) {
                on((p.x, p.y), p.w.max(p.h) / 2.0 + t.w / 2.0);
            }
        }
        out
    }

    /// `own` without the copper the new piece connects to at `ends` (a pad or via at a track end): touching it
    /// there is the connection, a shortcut elsewhere is caught by the re-measure.
    fn own_off(mut own: Vec<Local>, ends: &[P]) -> Vec<Local> {
        own.retain(|it| ends.iter().all(|e| Shape::Point(*e).distance(&it.shape) - it.r > 1e-3));
        own
    }

    fn clear(s: &Shape, sb: BBox, list: &[Local], extra: f64) -> bool {
        list.iter().all(|it| {
            let k = it.need + extra;
            !bbox_hit(sb, (it.bbox.0 - k, it.bbox.1 - k, it.bbox.2 + k, it.bbox.3 + k)) || s.distance(&it.shape) - it.r >= k - 1e-9
        })
    }

    /// Is the leg from the line point `o` along unit `n` to height h clear (others exact from the line; + margin
    /// and the own clearance beyond NEAR_LINE)?
    fn leg_ok(&self, o: P, n: P, h: f64, oth: &[Local], own: &[Local]) -> bool {
        let p = |u: f64| (o.0 + n.0 * u, o.1 + n.1 * u);
        if !Self::clear(&Shape::seg(o, p(h)), seg_bbox(o, p(h), 0.0), oth, 0.0) {
            return false;
        }
        if h > NEAR_LINE {
            let f = Shape::seg(p(NEAR_LINE), p(h));
            let fb = seg_bbox(p(NEAR_LINE), p(h), 0.0);
            if !Self::clear(&f, fb, oth, self.cfg.margin) || !Self::clear(&f, fb, own, 0.0) {
                return false;
            }
        }
        true
    }

    /// Room (leg height) at line point `o` towards `n` (0 .. amplitude, 0.01 mm resolution).
    fn room(&self, o: P, n: P, oth: &[Local], own: &[Local]) -> f64 {
        let amp = self.cfg.amplitude;
        if self.leg_ok(o, n, amp, oth, own) {
            return amp;
        }
        let (mut lo, mut hi) = (0.0, amp);
        while hi - lo > 0.01 {
            let mid = (lo + hi) / 2.0;
            if self.leg_ok(o, n, mid, oth, own) {
                lo = mid;
            } else {
                hi = mid;
            }
        }
        lo
    }

    /// Exact check of new copper (segments of width `w` on `layer` for `net`): the board rules everywhere
    /// (obstacle model + this round's new copper), + margin and the own clearance where it is `far` from the old
    /// line. Nets in `skip` are checked by the caller (a pair's other side).
    #[allow(clippy::too_many_arguments)]
    fn verify(&self, net: &str, skip: &[&str], layer: &str, w: f64, segs: &[(P, P)], far: &dyn Fn(P) -> bool, own: &[Local]) -> bool {
        let obs = self.obs();
        for &(a, b) in segs {
            let (ok, bad) = obs.check_track(a, b, w, net, layer, &self.rules);
            if !ok && (bad.is_empty() || !bad.iter().all(|it| skip.contains(&it.net.as_str()))) {
                return false;
            }
            let bb = seg_bbox(a, b, 0.0);
            let oth = self.others(net, skip, layer, w, bb);
            if !Self::clear(&Shape::seg(a, b), bb, &oth, 0.0) {
                return false;
            }
            // pieces away from the old line (sampled at 0.01 mm) get the margin and the own clearance
            let n = ((dist(a, b) / 0.01).ceil() as usize).max(1);
            let mut run: Option<P> = None;
            let mut pieces = vec![];
            for k in 0..=n {
                let p = (a.0 + (b.0 - a.0) * k as f64 / n as f64, a.1 + (b.1 - a.1) * k as f64 / n as f64);
                if far(p) {
                    if run.is_none() {
                        run = Some(p);
                    }
                    if k == n {
                        pieces.push((run.take().expect("set"), p));
                    }
                } else if let Some(s) = run.take() {
                    pieces.push((s, p));
                }
            }
            for (p, q) in pieces {
                let s = Shape::seg(p, q);
                let sb = seg_bbox(p, q, 0.0);
                if !Self::clear(&s, sb, &oth, self.cfg.margin) || !Self::clear(&s, sb, own, 0.0) {
                    return false;
                }
            }
        }
        true
    }

    /// Length of a job on the working model, with the model tracks of its path (in path order).
    fn measure(&self, j: &Job) -> (Option<f64>, Vec<usize>) {
        let lm = LengthModel::new(&self.m, Opts { pad_hit: self.pad_hit });
        let mut total = 0.0;
        let mut tracks = vec![];
        for (net, a, b) in &j.segs {
            let (Some(pa), Some(pb)) = (lm.find_pad(a), lm.find_pad(b)) else { return (None, vec![]) };
            match lm.path(net, pa, pb) {
                Some(p) => {
                    total += p.length;
                    tracks.extend(p.tracks);
                }
                None => return (None, vec![]),
            }
        }
        (Some(total), tracks)
    }

    fn add_extra(&mut self, net: &str, layer: &str, w: f64, pts: &[P]) {
        let Some(li) = self.obs().layer_index(layer) else { return };
        for s in pts.windows(2) {
            self.extra.push(Item { shape: Shape::seg(s[0], s[1]), r: w / 2.0, net: net.to_string(), layer: Some(li), kind: Kind::New, refd: "tune".into(), tag: None, clr: None });
        }
    }

    /// Replace the tracks `edits` (track indices -> polylines through their ends), re-measure `jobs`; undo when a
    /// measured gain differs from the geometric one by more than 1 um (a shortcut). The measured gains.
    fn commit(&mut self, jobs: &[usize], edits: Vec<(Vec<usize>, Vec<P>)>, expect: &[f64]) -> Option<Vec<f64>> {
        let snapshot = self.m.tracks.clone();
        let mut drop: Vec<usize> = edits.iter().flat_map(|e| e.0.iter().copied()).collect();
        drop.sort_unstable_by(|a, b| b.cmp(a));
        drop.dedup();
        let tmpl: Vec<Track> = edits.iter().map(|e| self.m.tracks[e.0[0]].clone()).collect();
        for k in drop {
            self.m.tracks.remove(k);
        }
        for (t, (_, pts)) in tmpl.iter().zip(edits.iter()) {
            for w in pts.windows(2) {
                if dist(w[0], w[1]) > 1e-6 {
                    self.m.tracks.push(Track { net: t.net.clone(), layer: t.layer.clone(), a: w[0], b: w[1], w: t.w, locked: false, uuid: None, mid: None });
                }
            }
        }
        let mut gains = vec![];
        for (k, &ji) in jobs.iter().enumerate() {
            let g = self.measure(&self.jobs[ji]).0.map(|l| l - self.jobs[ji].length);
            match g {
                Some(g) if (g - expect[k]).abs() <= 1e-3 => gains.push(g),
                _ => {
                    let msg = format!("    undo {}: measured gain {:?} != {:.4} (a shortcut through touching copper)", crate::config::short_net(&self.jobs[ji].net), g, expect[k]);
                    self.m.tracks = snapshot;
                    self.say(msg);
                    return None;
                }
            }
        }
        for (k, &ji) in jobs.iter().enumerate() {
            self.jobs[ji].length += gains[k];
        }
        for (t, (_, pts)) in tmpl.iter().zip(edits.iter()) {
            self.add_extra(&t.net, &t.layer, t.w, pts);
        }
        Some(gains)
    }

    // ------------------------------------------------------------------ accordion

    /// Length added by N legs alternating +a / -b (the first to +a), back to the line at the end.
    pub fn gain(a: f64, b: f64, n: usize) -> f64 {
        let (mut g, mut lev) = (0.0, 0.0);
        for k in 1..n {
            let nxt = if k % 2 == 1 { a } else { -b };
            g += (nxt - lev).abs();
            lev = nxt;
        }
        g + lev.abs()
    }

    /// Meander points from line point `o` (direction `d`, normal `nrm` times `side`), without the line's ends.
    #[allow(clippy::too_many_arguments)]
    fn meander(o: P, d: P, nrm: P, t0: f64, s: f64, n: usize, a: f64, b: f64, side: f64) -> Vec<P> {
        let mut pts = vec![(t0, 0.0)];
        for k in 1..n {
            let nxt = if k % 2 == 1 { a } else { -b };
            let t = t0 + (k - 1) as f64 * s;
            pts.push((t, nxt));
            pts.push((t + s, nxt));
        }
        pts.push((t0 + (n - 1) as f64 * s, 0.0));
        let mut out: Vec<P> = vec![];
        for (t, u) in pts {
            let u = u * side;
            let p = (o.0 + t * d.0 + u * nrm.0, o.1 + t * d.1 + u * nrm.1);
            if out.last().map(|q| dist(*q, p) > 1e-6).unwrap_or(true) {
                out.push(p);
            }
        }
        out
    }

    /// The best window of legs (pitch `ks` samples): ranked by min(gain, need), then fewer legs, then nearer
    /// `toward`. Returns (score, i, N, hR, hL, gain).
    fn best_window(&self, ts: &[f64], r_r: &[f64], r_l: &[f64], ks: usize, need: f64, toward: f64) -> Option<(f64, usize, usize, f64, f64, f64)> {
        type Best = ((f64, i64, f64), usize, usize, f64, f64, f64);
        let mut best: Option<Best> = None;
        let n = ts.len();
        for i in 0..n {
            let (mut hr, mut hl) = (f64::INFINITY, f64::INFINITY);
            let mut seen = i;
            hr = hr.min(r_r[i]);
            hl = hl.min(r_l[i]);
            for nl in 2..60 {
                let last = i + (nl - 1) * ks;
                if last >= n {
                    break;
                }
                for k in seen..=last {
                    hr = hr.min(r_r[k]);
                    hl = hl.min(r_l[k]);
                }
                seen = last;
                let a = if hr < MIN_LEG { 0.0 } else { hr.min(self.cfg.amplitude) };
                let b = if hl < MIN_LEG { 0.0 } else { hl.min(self.cfg.amplitude) };
                if a == 0.0 && b == 0.0 {
                    break;
                }
                let (x, y) = if a >= b { (a, b) } else { (b, a) };
                let g = Self::gain(x, y, nl);
                if g <= 1e-6 {
                    continue;
                }
                let kk = (g.min(need), -(nl as i64), -(ts[i] - toward).abs());
                if best.as_ref().map(|b| kk > b.0).unwrap_or(true) {
                    best = Some((kk, i, nl, a, b, g));
                }
                if g >= need {
                    break;
                }
            }
        }
        best.map(|(k, i, n, a, b, g)| (k.0, i, n, a, b, g))
    }

    /// The accordion candidate on track `ti` (None: no room).
    fn accordion_cand(&self, ti: usize, need: f64) -> Option<Cand> {
        let t = &self.m.tracks[ti];
        if t.mid.is_some() || !self.layers.contains(&t.layer) || self.blocked.contains(&key(t)) {
            return None;
        }
        let l = dist(t.a, t.b);
        let em = self.cfg.end_margin;
        if l < 2.0 * em + 0.45 {
            return None;
        }
        let d = ((t.b.0 - t.a.0) / l, (t.b.1 - t.a.1) / l);
        let nrm = (-d.1, d.0);
        let ts: Vec<f64> = (0..).map(|k| em + k as f64 * STEP).take_while(|x| *x <= l - em + 1e-9).collect();
        if ts.len() < 3 {
            return None;
        }
        let bb = seg_bbox(t.a, t.b, self.cfg.amplitude + 0.5);
        let oth = self.others(&t.net, &[], &t.layer, t.w, bb);
        let own = Self::own_off(self.own(&[t.net.as_str()], &t.layer, &[t], bb), &[t.a, t.b]);
        let at = |x: f64| (t.a.0 + d.0 * x, t.a.1 + d.1 * x);
        let js = self.junctions(t);
        let free = |x: f64| js.iter().all(|j| (x - j).abs() >= em);
        let r_r: Vec<f64> = ts.iter().map(|&x| if free(x) { self.room(at(x), nrm, &oth, &own) } else { 0.0 }).collect();
        let r_l: Vec<f64> = ts.iter().map(|&x| if free(x) { self.room(at(x), (-nrm.0, -nrm.1), &oth, &own) } else { 0.0 }).collect();
        let ks = (((t.w + self.cfg.gap) / STEP) - 1e-9).ceil() as usize;
        let toward = match self.cfg.toward {
            Some(p) => (p[0] - t.a.0) * d.0 + (p[1] - t.a.1) * d.1,
            None => l / 2.0,
        };
        let (score, i, n, hr, hl, g) = self.best_window(&ts, &r_r, &r_l, ks, need, toward)?;
        Some(Cand { score, ti, i, n, hr, hl, g, s: ks as f64 * STEP, d, nrm, ts })
    }

    /// One accordion on the path of job `ji` adding at most `need`; the measured gain (0: none fitted).
    fn move_single(&mut self, ji: usize, need: f64) -> f64 {
        let (_, path) = self.measure(&self.jobs[ji]);
        let mut cands: Vec<Cand> = vec![];
        for &ti in &path {
            match self.accordion_cand(ti, need) {
                Some(c) => cands.push(c),
                None => {
                    let k = key(&self.m.tracks[ti]);
                    self.blocked.insert(k);
                }
            }
        }
        cands.sort_by(|a, b| b.score.total_cmp(&a.score));
        for c in cands.into_iter().take(4) {
            let t = self.m.tracks[c.ti].clone();
            let (mut a, mut b, side) = if c.hr >= c.hl { (c.hr, c.hl, 1.0) } else { (c.hl, c.hr, -1.0) };
            let k = (need / c.g).min(1.0);
            a *= k;
            b *= k;
            let off = |z: P| ((z.0 - t.a.0) * c.nrm.0 + (z.1 - t.a.1) * c.nrm.1).abs();
            for _ in 0..8 {
                let mut full = vec![t.a];
                full.extend(Self::meander(t.a, c.d, c.nrm, c.ts[c.i], c.s, c.n, a, b, side).into_iter().map(snap_pt));
                full.push(t.b);
                let segs: Vec<(P, P)> = full.windows(2).filter(|w| dist(w[0], w[1]) > 1e-6 && (off(w[0]) > 1e-6 || off(w[1]) > 1e-6)).map(|w| (w[0], w[1])).collect();
                let bb = seg_bbox(t.a, t.b, self.cfg.amplitude + 0.5);
                let own = Self::own_off(self.own(&[t.net.as_str()], &t.layer, &[&t], bb), &[t.a, t.b]);
                let far = |z: P| off(z) >= NEAR_LINE;
                if self.verify(&t.net, &[], &t.layer, t.w, &segs, &far, &own) {
                    let geo = polyline_length(&full) - dist(t.a, t.b);
                    let at = full[1];
                    if let Some(gs) = self.commit(&[ji], vec![(vec![c.ti], full)], &[geo]) {
                        self.say(format!("  {} {} N={} a={a:.3} b={b:.3} +{:.4} at ({:.2},{:.2})", crate::config::short_net(&t.net), t.layer, c.n, gs[0], at.0, at.1));
                        *self.jobs[ji].moves.entry("accordion".into()).or_insert(0) += 1;
                        return gs[0];
                    }
                    break;
                }
                a *= 0.85;
                b *= 0.85;
                if a + b < 0.05 {
                    break;
                }
            }
            self.blocked.insert(key(&t));
        }
        0.0
    }

    // ------------------------------------------------------------------ coupled pair

    /// One coupled meander on parallel path tracks of the pair (jobs `jp`, `jn`); the measured gains.
    fn move_pair(&mut self, jp: usize, jn: usize, need: f64) -> Option<(f64, f64)> {
        let (_, pp) = self.measure(&self.jobs[jp]);
        let (_, pn) = self.measure(&self.jobs[jn]);
        let (np, nn) = (self.jobs[jp].net.clone(), self.jobs[jn].net.clone());
        let em = self.cfg.end_margin;
        // (score, ia, ib, window, centre origin, e)
        let mut best: Option<(f64, usize, usize, Cand, P, f64)> = None;
        for &ia in &pp {
            let a = &self.m.tracks[ia];
            if a.mid.is_some() || !self.layers.contains(&a.layer) {
                continue;
            }
            let lp = dist(a.a, a.b);
            if lp < 1.0 {
                continue;
            }
            let d = ((a.b.0 - a.a.0) / lp, (a.b.1 - a.a.1) / lp);
            let nrm = (-d.1, d.0);
            for &ib in &pn {
                let b = &self.m.tracks[ib];
                if b.layer != a.layer || b.mid.is_some() {
                    continue;
                }
                let ln = dist(b.a, b.b);
                if ln < 1.0 {
                    continue;
                }
                let dn = ((b.b.0 - b.a.0) / ln, (b.b.1 - b.a.1) / ln);
                if ((d.0 * dn.0 + d.1 * dn.1).abs() - 1.0).abs() > 1e-7 {
                    continue;
                }
                let proj = |p: P| ((p.0 - a.a.0) * nrm.0 + (p.1 - a.a.1) * nrm.1, (p.0 - a.a.0) * d.0 + (p.1 - a.a.1) * d.1);
                let (e1, ta) = proj(b.a);
                let (e2, tb) = proj(b.b);
                if (e1 - e2).abs() > 0.002 || !(0.12 < e1.abs() && e1.abs() < 1.0) {
                    continue;
                }
                let (lo, hi) = (ta.min(tb).max(0.0), ta.max(tb).min(lp));
                if hi - lo < 2.0 * em + 0.8 {
                    continue;
                }
                let e = e1;
                let c = (a.a.0 + nrm.0 * e / 2.0, a.a.1 + nrm.1 * e / 2.0);
                let ts: Vec<f64> = (0..).map(|k| lo + em + k as f64 * STEP).take_while(|x| *x <= hi - em + 1e-9).collect();
                if ts.len() < 3 {
                    continue;
                }
                // the centre line carries both: its "width" is the pair's outer width
                let w = a.w.max(b.w) + e.abs();
                let bb = seg_bbox(a.a, a.b, self.cfg.amplitude + 1.5);
                let oth = self.others(&np, &[nn.as_str()], &a.layer, w, bb);
                let own = Self::own_off(self.own(&[np.as_str(), nn.as_str()], &a.layer, &[a, b], bb), &[a.a, a.b, b.a, b.b]);
                let at = |x: f64| (c.0 + d.0 * x, c.1 + d.1 * x);
                // junctions of either side, in the P track's parameter (the centre line runs along it)
                let mut js = self.junctions(a);
                js.extend(self.junctions(b).into_iter().map(|x| {
                    let p = if (b.b.0 - b.a.0) * d.0 + (b.b.1 - b.a.1) * d.1 >= 0.0 { (b.a.0 + d.0 * x, b.a.1 + d.1 * x) } else { (b.a.0 - d.0 * x, b.a.1 - d.1 * x) };
                    (p.0 - a.a.0) * d.0 + (p.1 - a.a.1) * d.1
                }));
                let free = |x: f64| js.iter().all(|j| (x - j).abs() >= em);
                let r_r: Vec<f64> = ts.iter().map(|&x| if free(x) { self.room(at(x), nrm, &oth, &own) } else { 0.0 }).collect();
                let r_l: Vec<f64> = ts.iter().map(|&x| if free(x) { self.room(at(x), (-nrm.0, -nrm.1), &oth, &own) } else { 0.0 }).collect();
                let ks = (((e.abs() + a.w + self.cfg.gap) / STEP) - 1e-9).ceil() as usize;
                let toward = match self.cfg.toward {
                    Some(p) => (p[0] - c.0) * d.0 + (p[1] - c.1) * d.1,
                    None => (lo + hi) / 2.0,
                };
                if let Some((score, i, n, hr, hl, g)) = self.best_window(&ts, &r_r, &r_l, ks, need, toward) {
                    if best.as_ref().map(|x| score > x.0).unwrap_or(true) {
                        best = Some((score, ia, ib, Cand { score, ti: ia, i, n, hr, hl, g, s: ks as f64 * STEP, d, nrm, ts }, c, e));
                    }
                }
            }
        }
        let (_, ia, ib, cd, c, e) = best?;
        let (a_t, b_t) = (self.m.tracks[ia].clone(), self.m.tracks[ib].clone());
        let (mut a, mut b, side) = if cd.hr >= cd.hl { (cd.hr, cd.hl, 1.0) } else { (cd.hl, cd.hr, -1.0) };
        let k = (need / cd.g).min(1.0);
        a *= k;
        b *= k;
        let lead = 0.2;
        let (d, nrm) = (cd.d, cd.nrm);
        for _ in 0..8 {
            let mut cl = vec![(c.0 + (cd.ts[cd.i] - lead) * d.0, c.1 + (cd.ts[cd.i] - lead) * d.1)];
            cl.extend(Self::meander(c, d, nrm, cd.ts[cd.i], cd.s, cd.n, a, b, side));
            let tend = cd.ts[cd.i] + (cd.n - 1) as f64 * cd.s + lead;
            cl.push((c.0 + tend * d.0, c.1 + tend * d.1));
            // offset_polyline: + is the left normal of travel = nrm (travel along d); P is at -e/2, N at +e/2
            let orient = |poly: Vec<P>, t: &Track| -> Vec<P> {
                let along = |p: P| (p.0 - t.a.0) * d.0 + (p.1 - t.a.1) * d.1;
                let tdir = (t.b.0 - t.a.0) * d.0 + (t.b.1 - t.a.1) * d.1;
                let mut v: Vec<P> = poly.into_iter().map(snap_pt).collect();
                if (along(v[v.len() - 1]) < along(v[0])) != (tdir < 0.0) {
                    v.reverse();
                }
                v.insert(0, t.a);
                v.push(t.b);
                v
            };
            let fp = orient(offset_polyline(&cl, -e / 2.0), &a_t);
            let fnn = orient(offset_polyline(&cl, e / 2.0), &b_t);
            let off_c = |z: P| ((z.0 - c.0) * nrm.0 + (z.1 - c.1) * nrm.1).abs();
            let far = |z: P| (off_c(z) - e.abs() / 2.0).abs() >= NEAR_LINE;
            let segs = |f: &Vec<P>| -> Vec<(P, P)> { f.windows(2).filter(|w| dist(w[0], w[1]) > 1e-6 && (far(w[0]) || far(w[1]))).map(|w| (w[0], w[1])).collect() };
            let bb = seg_bbox(a_t.a, a_t.b, self.cfg.amplitude + 1.5);
            let ownp = Self::own_off(self.own(&[np.as_str()], &a_t.layer, &[&a_t], bb), &[a_t.a, a_t.b]);
            let ownn = Self::own_off(self.own(&[nn.as_str()], &b_t.layer, &[&b_t], bb), &[b_t.a, b_t.b]);
            // P vs N: the board clearance between the new polylines (the pair pitch by construction; mitres checked)
            let c_pn = self.rules.clr(&np, &nn);
            let gap_ok = |x: &Vec<P>, y: &Vec<P>| segs(x).iter().all(|(p, q)| y.windows(2).all(|w| Shape::seg(*p, *q).distance(&Shape::seg(w[0], w[1])) - a_t.w / 2.0 - b_t.w / 2.0 >= c_pn - TOL));
            let ok = gap_ok(&fp, &fnn) && gap_ok(&fnn, &fp) && self.verify(&np, &[nn.as_str()], &a_t.layer, a_t.w, &segs(&fp), &far, &ownp) && self.verify(&nn, &[np.as_str()], &b_t.layer, b_t.w, &segs(&fnn), &far, &ownn);
            if ok {
                let gp = polyline_length(&fp) - dist(a_t.a, a_t.b);
                let gn = polyline_length(&fnn) - dist(b_t.a, b_t.b);
                let gs = self.commit(&[jp, jn], vec![(vec![ia], fp), (vec![ib], fnn)], &[gp, gn])?;
                self.say(format!("  pair {} {} N={} a={a:.3} b={b:.3} +{:.4}/{:.4}", crate::config::short_net(&np), a_t.layer, cd.n, gs[0], gs[1]));
                *self.jobs[jp].moves.entry("pair".into()).or_insert(0) += 1;
                *self.jobs[jn].moves.entry("pair".into()).or_insert(0) += 1;
                return Some((gs[0], gs[1]));
            }
            a *= 0.85;
            b *= 0.85;
            if a + b < 0.15 {
                break;
            }
        }
        None
    }

    // ------------------------------------------------------------------ via trombone

    /// A trombone off a via: a path track V -> Q of the job (V at one of its vias) becomes V -> A -> B -> Q.
    fn move_viatromb(&mut self, ji: usize, need: f64) -> f64 {
        let (_, path) = self.measure(&self.jobs[ji]);
        let nets: Vec<String> = self.jobs[ji].segs.iter().map(|s| s.0.clone()).collect();
        let vias: Vec<P> = self.m.vias.iter().filter(|v| nets.contains(&v.net)).map(|v| (v.x, v.y)).collect();
        let mut best: Option<(f64, usize, Vec<P>)> = None; // (min(g, need), track, V A B Q)
        for &ti in &path {
            let t = self.m.tracks[ti].clone();
            if t.mid.is_some() || !self.layers.contains(&t.layer) || !self.junctions(&t).is_empty() {
                continue;
            }
            for (v, q) in [(t.a, t.b), (t.b, t.a)] {
                if !vias.iter().any(|x| dist(*x, v) < 1e-3) {
                    continue;
                }
                let bb = seg_bbox(v, q, self.cfg.amplitude + 1.0);
                let oth = self.others(&t.net, &[], &t.layer, t.w, bb);
                let own = Self::own_off(self.own(&[t.net.as_str()], &t.layer, &[&t], bb), &[v, q]);
                let base = dist(q, v);
                for k in 0..8 {
                    let ang = k as f64 * std::f64::consts::FRAC_PI_4;
                    let u = (ang.cos(), ang.sin());
                    for sg in [1.0, -1.0] {
                        let wv = (-u.1 * sg, u.0 * sg);
                        for s in [0.4, 0.5, 0.6] {
                            let pts = |h: f64| -> [P; 4] {
                                let a = (v.0 + h * u.0, v.1 + h * u.1);
                                [v, a, (a.0 + s * wv.0, a.1 + s * wv.1), q]
                            };
                            let gain = |h: f64| {
                                let p = pts(h);
                                dist(p[0], p[1]) + dist(p[1], p[2]) + dist(p[2], p[3]) - base
                            };
                            let hmax = self.cfg.amplitude.max(0.2);
                            if gain(0.15) > need + 1e-9 {
                                continue;
                            }
                            // the h reaching the need (gain grows with h), else the largest
                            let h = if gain(hmax) <= need {
                                hmax
                            } else {
                                let (mut lo, mut hi) = (0.15, hmax);
                                for _ in 0..60 {
                                    let m = (lo + hi) / 2.0;
                                    if gain(m) < need {
                                        lo = m;
                                    } else {
                                        hi = m;
                                    }
                                }
                                hi
                            };
                            let p = pts(h).map(snap_pt);
                            let p = [v, p[1], p[2], q];
                            let g = dist(p[0], p[1]) + dist(p[1], p[2]) + dist(p[2], p[3]) - base;
                            if g <= 0.01 {
                                continue;
                            }
                            let score = g.min(need);
                            if best.as_ref().map(|b| score <= b.0 + 1e-9).unwrap_or(false) {
                                continue;
                            }
                            // the return leg keeps off the outgoing one
                            if base > 1e-9 && Shape::seg(p[2], p[3]).distance(&Shape::seg(p[0], p[1])) < (2.0 * t.w).max(0.2) {
                                continue;
                            }
                            let segs: Vec<(P, P)> = p.windows(2).filter(|w| dist(w[0], w[1]) > 1e-6).map(|w| (w[0], w[1])).collect();
                            let far = |z: P| dist(z, v) > 0.45 && dist(z, q) > 0.3;
                            if !self.verify(&t.net, &[], &t.layer, t.w, &segs, &far, &own) {
                                continue;
                            }
                            let _ = &oth;
                            best = Some((score, ti, p.to_vec()));
                        }
                    }
                }
            }
        }
        let Some((_, ti, pts)) = best else { return 0.0 };
        let t = self.m.tracks[ti].clone();
        let mut full = pts.clone();
        if dist(full[0], t.a) > 1e-6 {
            full.reverse();
        }
        let geo = polyline_length(&full) - dist(t.a, t.b);
        match self.commit(&[ji], vec![(vec![ti], full)], &[geo]) {
            Some(g) => {
                self.say(format!("  viatromb {} {} +{:.4} at ({:.2},{:.2})", crate::config::short_net(&t.net), t.layer, g[0], pts[0].0, pts[0].1));
                *self.jobs[ji].moves.entry("viatromb".into()).or_insert(0) += 1;
                g[0]
            }
            None => 0.0,
        }
    }

    // ------------------------------------------------------------------ unzig (shorten)

    /// Old sawtooth tuning on the job's path (>= 4 consecutive segments shorter than 0.4 mm with alternating
    /// turns) becomes one straight segment where that is clear; the length removed.
    fn unzig(&mut self, ji: usize) -> f64 {
        let mut lost = 0.0;
        'again: loop {
            let (_, path) = self.measure(&self.jobs[ji]);
            for run in self.chains(&path) {
                let Some((a, b)) = self.zig_run(&run) else { continue };
                let pts = self.chain_points(&run);
                let (pa, pb) = (pts[a], pts[b]);
                let tmpl = self.m.tracks[run[a]].clone();
                // no other copper of the net may join the run between its ends (it would be cut off)
                // (an end of another track, or a via, on the run anywhere but at its two ends)
                let inner = &pts[a + 1..b];
                let on_run = |q: P, r: f64| dist(q, pa) > 1e-3 && dist(q, pb) > 1e-3 && pts[a..=b].windows(2).any(|w| crate::geom::pseg(q, w[0], w[1]) < r);
                let joined = self.m.tracks.iter().enumerate().any(|(k, u)| u.net == tmpl.net && u.layer == tmpl.layer && !run[a..b].contains(&k) && (on_run(u.a, (u.w + tmpl.w) / 2.0) || on_run(u.b, (u.w + tmpl.w) / 2.0)))
                    || self.m.vias.iter().any(|v| v.net == tmpl.net && (inner.iter().any(|p| dist(*p, (v.x, v.y)) < v.d / 2.0) || on_run((v.x, v.y), v.d / 2.0)));
                if joined {
                    continue;
                }
                let bb = seg_bbox(pa, pb, 0.5);
                let oth = self.others(&tmpl.net, &[], &tmpl.layer, tmpl.w, bb);
                let ok = Self::clear(&Shape::seg(pa, pb), seg_bbox(pa, pb, 0.0), &oth, self.cfg.margin) && self.obs().check_track(pa, pb, tmpl.w, &tmpl.net, &tmpl.layer, &self.rules).0;
                if !ok {
                    continue;
                }
                let old: f64 = run[a..b].iter().map(|&k| crate::length::track_length(&self.m.tracks[k])).sum();
                let geo = dist(pa, pb) - old;
                if self.commit(&[ji], vec![(run[a..b].to_vec(), vec![pa, pb])], &[geo]).is_some() {
                    self.say(format!("  unzig {} {} {} segs, {:.4} mm", crate::config::short_net(&tmpl.net), tmpl.layer, b - a, geo));
                    lost -= geo;
                    *self.jobs[ji].moves.entry("unzig".into()).or_insert(0) += 1;
                    continue 'again;
                }
            }
            break;
        }
        lost
    }

    /// The path split into chains of consecutive tracks on one layer that share their ends.
    fn chains(&self, path: &[usize]) -> Vec<Vec<usize>> {
        let mut out: Vec<Vec<usize>> = vec![];
        for &k in path {
            let t = &self.m.tracks[k];
            let joins = out.last().and_then(|c| c.last()).map(|&p| {
                let u = &self.m.tracks[p];
                u.layer == t.layer && [u.a, u.b].iter().any(|x| dist(*x, t.a) < 1e-3 || dist(*x, t.b) < 1e-3)
            });
            if joins == Some(true) {
                out.last_mut().expect("some").push(k);
            } else {
                out.push(vec![k]);
            }
        }
        out
    }

    /// The points of a chain (len + 1).
    fn chain_points(&self, run: &[usize]) -> Vec<P> {
        let t0 = &self.m.tracks[run[0]];
        if run.len() == 1 {
            return vec![t0.a, t0.b];
        }
        let t1 = &self.m.tracks[run[1]];
        let start = if dist(t0.b, t1.a) < 1e-3 || dist(t0.b, t1.b) < 1e-3 { t0.a } else { t0.b };
        let mut pts = vec![start];
        let mut cur = start;
        for &k in run {
            let t = &self.m.tracks[k];
            let nxt = if dist(t.a, cur) < 1e-3 { t.b } else { t.a };
            pts.push(nxt);
            cur = nxt;
        }
        pts
    }

    /// The first sawtooth run [a, b) of a chain.
    fn zig_run(&self, run: &[usize]) -> Option<(usize, usize)> {
        if run.len() < 4 {
            return None;
        }
        let pts = self.chain_points(run);
        let turn = |i: usize| -> f64 {
            let (p0, p1, p2) = (pts[i - 1], pts[i], pts[i + 1]);
            let c = (p1.0 - p0.0) * (p2.1 - p1.1) - (p1.1 - p0.1) * (p2.0 - p1.0);
            if c.abs() < 1e-12 {
                0.0
            } else {
                c.signum()
            }
        };
        let mut i = 0;
        while i < run.len() {
            let mut j = i;
            while j < run.len() && dist(pts[j], pts[j + 1]) < 0.4 && self.m.tracks[run[j]].mid.is_none() {
                if j > i && turn(j) == 0.0 {
                    break;
                }
                if j > i + 1 && turn(j) == turn(j - 1) {
                    break;
                }
                j += 1;
            }
            if j - i >= 4 {
                return Some((i, j));
            }
            i = j.max(i + 1);
        }
        None
    }

    // ------------------------------------------------------------------ the loop

    /// Round robin until every job is within [`DONE`] of its target or nothing fits any more.
    pub fn run(&mut self) {
        for ji in 0..self.jobs.len() {
            if let (Some(l), _) = self.measure(&self.jobs[ji]) {
                self.jobs[ji].length = l;
                self.jobs[ji].start = l;
            }
        }
        if self.cfg.unzig {
            self.rebuild();
            for ji in 0..self.jobs.len() {
                if self.jobs[ji].need() > DONE {
                    self.unzig(ji);
                }
            }
        }
        // differential pairs with both sides tuned
        let mut pairs = vec![];
        if self.cfg.pair != "single" {
            for (i, j) in self.jobs.iter().enumerate() {
                if let Some(k) = j.mate.as_ref().and_then(|m| self.jobs.iter().position(|x| &x.net == m)) {
                    if i < k {
                        pairs.push((i, k));
                    }
                }
            }
        }
        let mut no_pair: BTreeSet<(usize, usize)> = BTreeSet::new();
        for round in 0..self.cfg.rounds {
            self.rebuild();
            let mut progress = false;
            for &(p, n) in &pairs {
                let need = self.jobs[p].need().min(self.jobs[n].need());
                if need <= DONE || no_pair.contains(&(p, n)) {
                    continue;
                }
                match self.move_pair(p, n, need.min(self.cfg.turn_cap)) {
                    Some(_) => progress = true,
                    None => {
                        no_pair.insert((p, n));
                    }
                }
            }
            let mut order: Vec<usize> = (0..self.jobs.len()).filter(|&j| self.jobs[j].need() > DONE).collect();
            order.sort_by(|&a, &b| self.jobs[b].need().total_cmp(&self.jobs[a].need()));
            for ji in order {
                let need = self.jobs[ji].need();
                if self.cfg.pair == "coupled" && pairs.iter().any(|&(p, n)| (p == ji || n == ji) && !no_pair.contains(&(p, n))) && self.jobs[ji].mate.as_ref().map(|m| self.jobs.iter().any(|x| &x.net == m && x.need() > DONE)).unwrap_or(false) {
                    continue;
                }
                let mut g = self.move_single(ji, need.min(self.cfg.turn_cap));
                if g <= 0.0 && self.cfg.viatromb {
                    g = self.move_viatromb(ji, need.min(self.cfg.turn_cap));
                }
                if g > 0.0 {
                    progress = true;
                }
            }
            let left: Vec<String> = self.jobs.iter().filter(|j| j.need() > DONE).map(|j| format!("{} {:.3}", crate::config::short_net(&j.net), j.need())).collect();
            self.say(format!("round {round}: {} left{}{}", left.len(), if left.is_empty() { "" } else { ": " }, left.join(", ")));
            if !progress || left.is_empty() {
                break;
            }
        }
    }

    /// Run one round's set-up (tests).
    #[cfg(test)]
    fn ready(&mut self) {
        self.rebuild();
    }
}

/// Before the write-back: a raw track the tuner removed that new copper runs straight over (an old piece on the line
/// of an unzig) would be kept by the write-back as covered, and its ends dangle. Split the covering new track at the
/// raw track's ends, so the raw track is on the board again exactly (kept by its key) and the rest is new.
pub fn align_to_raw(raw: &Model, out: &mut Model) {
    let have: BTreeSet<TKey> = out.tracks.iter().map(key).collect();
    let on = |p: P, t: &Track| crate::geom::pseg(p, t.a, t.b) < 1e-6;
    for r in raw.tracks.iter().filter(|r| r.mid.is_none() && !have.contains(&key(r))) {
        let Some(i) = out.tracks.iter().position(|t| t.mid.is_none() && t.net == r.net && t.layer == r.layer && (t.w - r.w).abs() < 1e-9 && on(r.a, t) && on(r.b, t)) else { continue };
        let t = out.tracks.remove(i);
        let along = |p: P| (p.0 - t.a.0) * (t.b.0 - t.a.0) + (p.1 - t.a.1) * (t.b.1 - t.a.1);
        let (p, q) = if along(r.a) <= along(r.b) { (r.a, r.b) } else { (r.b, r.a) };
        for (a, b) in [(t.a, p), (q, t.b)] {
            if dist(a, b) > 1e-6 {
                out.tracks.push(Track { a, b, uuid: None, ..t.clone() });
            }
        }
        out.tracks.push(r.clone());
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::length::tests::{ball, base, fp, tr, via};
    use crate::tune::rules::{measure, targets, Compiled};

    /// Two nets U1 -> U2 on F.Cu, 0.5 mm apart, a third (other) net 1.2 mm above the first.
    fn board() -> Model {
        let mut m = base();
        m.rules.insert("min_clearance".into(), 0.09);
        m.rules.insert("hole_clearance".into(), 0.2);
        m.footprints = vec![
            fp("U1", "", vec![ball("S1", "1", 0.0, 0.0, 0.35, "F.Cu"), ball("S2", "2", 0.0, -0.5, 0.35, "F.Cu")]),
            fp("U2", "", vec![ball("S1", "1", 20.0, 0.0, 0.35, "F.Cu"), ball("S2", "2", 22.0, -0.5, 0.35, "F.Cu")]),
        ];
        m.tracks = vec![tr("S1", "F.Cu", (0.0, 0.0), (20.0, 0.0), 0.1), tr("S2", "F.Cu", (0.0, -0.5), (22.0, -0.5), 0.1), tr("X", "F.Cu", (-5.0, 1.2), (30.0, 1.2), 0.1)];
        m.outline_bbox = [-10.0, -10.0, 40.0, 10.0];
        m
    }

    fn tuner<'a>(m: Model, cfg: &'a Config, groups: &[&str]) -> Tuner<'a> {
        let c = Compiled::new(&cfg.length).unwrap();
        let lm = LengthModel::new(&m, Opts::default());
        let ms = measure(&lm, &c);
        let (ts, _) = targets(&c, &ms, &cfg.tune, None);
        let gs: BTreeSet<String> = groups.iter().map(|s| s.to_string()).collect();
        Tuner::new(m, &cfg.tune, cfg, &ms, &ts, &gs, crate::length::PadHit::Auto).unwrap()
    }

    #[test]
    fn accordion_reaches_the_target_with_clearance_and_exact_length() {
        let cfg = Config::parse("[[length.group]]\nname = 'g'\nnets = 'S\\d'\nmatch = 0.1\n").unwrap();
        let mut tu = tuner(board(), &cfg, &["g"]);
        let target = tu.jobs.iter().find(|j| j.net == "S1").unwrap().target;
        assert!(target > 21.9, "{target}");
        tu.run();
        let j = tu.jobs.iter().find(|j| j.net == "S1").unwrap();
        assert!((j.length - target).abs() <= DONE, "{:?}\n{}", j, tu.log.join("\n"));
        // the model agrees
        let lm2 = LengthModel::new(&tu.m, Opts::default());
        let l = lm2.path("S1", lm2.find_pad("U1.1").unwrap(), lm2.find_pad("U2.1").unwrap()).unwrap().length;
        assert!((l - j.length).abs() < 1e-6);
        // every new S1 track keeps the clearance (+ margin) to the other nets
        for t in tu.m.tracks.iter().filter(|t| t.net == "S1") {
            for o in tu.m.tracks.iter().filter(|o| o.net != "S1") {
                let d = Shape::seg(t.a, t.b).distance(&Shape::seg(o.a, o.b)) - t.w / 2.0 - o.w / 2.0;
                assert!(d >= 0.09 - 1e-6, "{t:?} vs {o:?}: {d}");
            }
        }
        // S2, 0.5 mm below, leaves no room for a leg: the meander went up, below X
        assert!(tu.m.tracks.iter().filter(|t| t.net == "S1").all(|t| t.a.1 > -0.05 && t.a.1 < 1.2 - 0.05 - 0.09 - 0.05 + 1e-9), "{}", tu.log.join("\n"));
    }

    #[test]
    fn viatromb_off_a_via() {
        let mut m = board();
        // S1 drops through a via at x 19 to B.Cu for its last mm
        m.tracks[0] = tr("S1", "F.Cu", (0.0, 0.0), (19.0, 0.0), 0.1);
        m.tracks.push(tr("S1", "B.Cu", (19.0, 0.0), (20.0, 0.0), 0.1));
        m.footprints[1].pads[0].layers = vec!["B.Cu".into()];
        m.vias.push(via("S1", 19.0, 0.0));
        let cfg = Config::parse("[[length.group]]\nname = 'g'\nnets = 'S1'\ntarget = 22.0\n[tune]\nlayers = ['B.Cu']\n").unwrap();
        let mut tu = tuner(m, &cfg, &["g"]);
        let start = tu.jobs[0].length;
        tu.ready();
        let g = tu.move_viatromb(0, 0.3);
        assert!((g - 0.3).abs() < 1e-3, "{g}\n{}", tu.log.join("\n"));
        assert!((tu.jobs[0].length - start - g).abs() < 1e-9);
    }

    #[test]
    fn unzig_straightens_sawtooth() {
        let mut m = board();
        // S1 with a 45-degree sawtooth between x 5 and 7 (8 segments)
        let mut pts = vec![(0.0, 0.0), (5.0, 0.0)];
        for k in 0..8 {
            pts.push((5.0 + 0.25 * (k + 1) as f64, if k % 2 == 0 { 0.25 } else { 0.0 }));
        }
        pts.push((20.0, 0.0));
        m.tracks.remove(0);
        for w in pts.windows(2) {
            m.tracks.push(tr("S1", "F.Cu", w[0], w[1], 0.1));
        }
        let cfg = Config::parse("[[length.group]]\nname = 'g'\nnets = 'S1'\ntarget = 30\n").unwrap();
        let mut tu = tuner(m, &cfg, &["g"]);
        let before = tu.jobs[0].length;
        tu.ready();
        let lost = tu.unzig(0);
        assert!(lost > 0.5, "{lost} {}", tu.log.join("\n"));
        assert!((tu.jobs[0].length - (before - lost)).abs() < 1e-9);
        assert!((tu.jobs[0].length - 20.0).abs() < 1e-9, "straight now: {}", tu.jobs[0].length);
    }

    #[test]
    fn coupled_pair_keeps_pitch_and_reaches_one_target() {
        let mut m = base();
        m.rules.insert("min_clearance".into(), 0.09);
        m.footprints = vec![
            fp("U1", "", vec![ball("CK_P", "1", 0.0, 0.0, 0.3, "F.Cu"), ball("CK_N", "2", 0.0, 0.25, 0.3, "F.Cu")]),
            fp("U2", "", vec![ball("CK_P", "1", 20.0, 0.0, 0.3, "F.Cu"), ball("CK_N", "2", 20.0, 0.25, 0.3, "F.Cu")]),
        ];
        m.tracks = vec![tr("CK_P", "F.Cu", (0.0, 0.0), (20.0, 0.0), 0.1), tr("CK_N", "F.Cu", (0.0, 0.25), (20.0, 0.25), 0.1)];
        m.outline_bbox = [-10.0, -10.0, 40.0, 10.0];
        let cfg = Config::parse("[[length.group]]\nname = 'clk'\nnets = 'CK_[PN]'\ntarget = 21.0\npair_match = 0.127\n").unwrap();
        let mut tu = tuner(m, &cfg, &["clk"]);
        tu.run();
        let (p, n) = (&tu.jobs[0], &tu.jobs[1]);
        assert!(p.moves.contains_key("pair"), "{:?}\n{}", p.moves, tu.log.join("\n"));
        assert!((p.length - 21.0).abs() <= DONE && (n.length - 21.0).abs() <= DONE, "{} {}\n{}", p.length, n.length, tu.log.join("\n"));
        // P and N never closer than the clearance
        for t in tu.m.tracks.iter().filter(|t| t.net == "CK_P") {
            for o in tu.m.tracks.iter().filter(|o| o.net == "CK_N") {
                let d = Shape::seg(t.a, t.b).distance(&Shape::seg(o.a, o.b)) - 0.1;
                assert!(d >= 0.09 - 1e-6, "{t:?} {o:?} {d}");
            }
        }
    }

    #[test]
    fn gain_formula() {
        assert!((Tuner::gain(1.0, 0.0, 2) - 2.0).abs() < 1e-12);
        assert!((Tuner::gain(1.0, 0.5, 3) - (1.0 + 1.5 + 0.5)).abs() < 1e-12);
        assert!((Tuner::gain(1.0, 1.0, 4) - (1.0 + 2.0 + 2.0 + 1.0)).abs() < 1e-12);
    }
}
