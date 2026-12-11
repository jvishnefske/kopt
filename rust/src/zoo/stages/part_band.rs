//! `rubber-band-parts`: rubber banding of the components after routing (a `Post` stage; `kopt route
//! --rubber-band-parts`, options in `[place]`).
//!
//! `rubber-band` pulls the new tracks taut between their stops; the pads are stops, so a part that sits a little
//! off stays there and its tracks stay longer than they need to be. This stage lets the movable parts slide: each
//! one moves toward the place that shortens the tracks on its pads and its critical loops, and the tracks that end
//! on its pads follow (their end moves with the pad, the other end stays: the track is re-drawn straight between
//! them). `kopt route` runs `rubber-band` again afterwards, which pulls the chains taut around the new pad places.
//!
//! **Who moves.** As `place-opt` (`crate::placement`: unlocked, surface-mount, matching `[place] movable`, legal
//! where it is, not an edge connector, inside a closed board outline), with these differences: a part may carry
//! tracks, when every track that touches one of its pads ends on that pad, is straight, unlocked, and was made by
//! this run (its uuid is the content-derived one, as `post_opt` tells new copper from the input's);
//! `[place] band_input_copper = true` lets it drag input tracks too. A part with a via on a pad, with a track
//! running across a pad, or on a differential pair stays. Translations only, at most `[place] band_max_move`
//! (default: the smaller of `max_move` and 1 mm) from where the part is.
//!
//! **Cost of a slide.** The length change of the tracks on its pads, plus `wirelength_weight x` the HPWL change of
//! its nets, plus the change of its critical loops (`placement::loops`). Only slides that lower it are tried.
//!
//! **A slide is a checked transaction.** The part at its new place passes `place-opt`'s exact legality
//! (courtyards, pad clearances to all copper, board perimeter, keepouts), the re-drawn tracks pass the obstacle
//! model's track check (clearance to every pad, track, via and hole, copper-to-edge distance, keepouts) and keep
//! their clearance to every part and track this stage may move, and no track collapses to a point. Connectivity
//! holds by construction: a track end that was on a pad is on the same spot of that pad afterwards, nothing else
//! of the net changes. As a safety net the arena's legality guard and the fast scorer run on the result: any
//! illegal new copper or any net with more missing connections returns the input.
//!
//! Deterministic: no randomness, no threads, ordered containers.

use std::collections::{BTreeMap, BTreeSet};

use crate::geom::{dist, P};
use crate::model::{Footprint, Model, Track};
use crate::obstacles::{pad_items, track_shape, Item};
use crate::placement::{item_box, items_clash, on_pad, posed, posed_points, reach, stable, track_item, PlaceParams, Placed, Pose, World};
use crate::rules::Rules;
use crate::zoo::canon::track_uuid;
use crate::zoo::registry::Registry;
use crate::zoo::stages::place_opt::{anchor_moves, anchors, clip, over_zones, DIRS, TRIES};
use crate::zoo::stages::spread::{bx_gap, fp_box, Bx, TOL};
use crate::zoo::{cost_units, guard, score, Board, Ctx, Kind, Stage};

/// The `rubber-band-parts` stage. `limit`: a tighter bound on the slide than `[place] band_max_move` (what a
/// `place-opt` of the same run left of `[place] max_move`).
pub struct PartBand {
    pub name: String,
    pub limit: Option<f64>,
}

impl Default for PartBand {
    fn default() -> Self {
        PartBand { name: "rubber-band-parts".into(), limit: None }
    }
}

pub fn register(r: &mut Registry) {
    r.stage(PartBand::default(), "post: rubber-band the components: movable parts slide to shorten the new tracks on their pads and their critical loops, the tracks follow; every slide a checked transaction, never worse");
}

impl Stage for PartBand {
    fn name(&self) -> &str {
        &self.name
    }
    fn kind(&self) -> Kind {
        Kind::Post
    }
    fn run(&self, b: &Board, ctx: &Ctx) -> anyhow::Result<Board> {
        let mut p = PlaceParams::new(&ctx.cfg)?;
        p.max_move = p.band_max_move.min(self.limit.unwrap_or(f64::INFINITY));
        band(b, ctx, &p, &self.name)
    }
}

/// A track end on a pad of a footprint: (track index, 0 = its `a` end / 1 = its `b` end, pad index).
type Att = (usize, u8, usize);

struct Eng<'a> {
    ctx: &'a Ctx,
    p: &'a PlaceParams,
    rules: &'a Rules,
    w: World,
    cur: Vec<Footprint>,
    items: Vec<Vec<Item>>,
    bx: Vec<Bx>,
    pts: Vec<Vec<P>>,
    pose: Vec<Pose>,
    tryable: Vec<bool>,
    /// current geometry of every track of the board (only the dynamic ones change)
    tracks: Vec<Track>,
    /// the tracks this stage may re-draw (not in the static obstacles): index -> its clearance item now
    dynamic: BTreeMap<usize, Item>,
    att: Vec<Vec<Att>>,
    layer_of: Vec<Option<usize>>,
    reserve: u64,
    accepted: usize,
    /// why slides were refused: the part's placement, a collapsed track, a track against fixed copper / edge /
    /// keepouts, a track or pad against something else that may move
    refused: [usize; 4],
}

fn track_len(t: &Track) -> f64 {
    dist(t.a, t.b)
}

impl<'a> Eng<'a> {
    fn live(&self) -> bool {
        !self.ctx.budget.exhausted() && self.ctx.budget.remaining() > self.reserve
    }

    /// The tracks on the pads of footprint `i` when it is `f`: each end on a pad follows that pad. None when one
    /// collapses to a point.
    fn dragged(&self, i: usize, f: &Footprint) -> Option<Vec<(usize, Track)>> {
        let mut out: BTreeMap<usize, Track> = BTreeMap::new();
        for &(ti, end, pi) in &self.att[i] {
            let d = (f.pads[pi].x - self.cur[i].pads[pi].x, f.pads[pi].y - self.cur[i].pads[pi].y);
            let t = out.entry(ti).or_insert_with(|| self.tracks[ti].clone());
            let q = if end == 0 { &mut t.a } else { &mut t.b };
            *q = (stable(q.0 + d.0), stable(q.1 + d.1));
        }
        if out.values().any(|t| dist(t.a, t.b) < 1e-6) {
            return None;
        }
        Some(out.into_iter().collect())
    }

    /// Cost change of footprint `i` sliding to `pose` (module doc); None when it may not go there.
    fn delta(&self, i: usize, pose: Pose) -> Option<f64> {
        self.ctx.budget.spend(1 + 2 * self.att[i].len() as u64 + 4 * self.w.cost.fp_nets[i].len() as u64 + 8 * self.w.cost.fp_loops[i].len() as u64);
        let f0 = &self.w.f0[i];
        let cand = posed_points(f0, pose);
        let mut x = self.w.cost.delta(i, &self.pts, &cand);
        // the tracks on its pads, with the fast pad positions
        let mut seen: BTreeMap<usize, (P, P)> = BTreeMap::new();
        for &(ti, end, pi) in &self.att[i] {
            let d = (cand[pi].0 - self.pts[i][pi].0, cand[pi].1 - self.pts[i][pi].1);
            let e = seen.entry(ti).or_insert((self.tracks[ti].a, self.tracks[ti].b));
            if end == 0 {
                e.0 = (e.0 .0 + d.0, e.0 .1 + d.1);
            } else {
                e.1 = (e.1 .0 + d.0, e.1 .1 + d.1);
            }
        }
        for (ti, (a, b)) in seen {
            x += dist(a, b) - track_len(&self.tracks[ti]);
        }
        Some(x)
    }

    /// Slide footprint `i` to `pose` when the transaction is legal (module doc).
    fn accept(&mut self, i: usize, pose: Pose) -> bool {
        let f = posed(&self.w.f0[i], pose, &self.w.cu);
        let its = self.w.items_of(&f);
        let (ok, work) = self.w.legal(i, &f, &its, &Placed { cur: &self.cur, items: &self.items, bx: &self.bx }, self.rules);
        self.ctx.budget.spend(work);
        if !ok {
            self.refused[0] += 1;
            return false;
        }
        let Some(new_t) = self.dragged(i, &f) else {
            self.refused[1] += 1;
            return false;
        };
        let mine: BTreeSet<usize> = new_t.iter().map(|x| x.0).collect();
        let reach = self.w.obs.max_clr + 2.0 * TOL;
        self.ctx.budget.spend((its.len() + new_t.len() + 1) as u64 * (self.dynamic.len() as u64 / 8 + 1));
        // the part's pads against the other tracks this stage may move
        for it in &its {
            let b = item_box(it);
            if self.dynamic.iter().any(|(ti, d)| !mine.contains(ti) && bx_gap(b, item_box(d)) <= reach && items_clash(it, d, self.rules)) {
                self.refused[3] += 1;
                return false;
            }
        }
        let mut new_items: Vec<(usize, Item)> = vec![];
        for (ti, t) in &new_t {
            let Some(l) = self.layer_of[*ti] else { return false };
            // against everything that never moves: copper, holes, board edge, keepouts
            if !self.w.obs.check_track(t.a, t.b, t.w, &t.net, &t.layer, self.rules).0 {
                self.refused[2] += 1;
                return false;
            }
            let ni = track_item(t, l);
            let b = item_box(&ni);
            // against the movable parts' pads (this part's at its new place) and the other movable tracks
            for j in (0..self.cur.len()).filter(|&j| self.w.mov[j]) {
                let pads: &[Item] = if j == i { &its } else { &self.items[j] };
                if bx_gap(b, if j == i { fp_box(&f, &self.w.cu) } else { self.bx[j] }) <= reach && pads.iter().any(|pd| items_clash(&ni, pd, self.rules)) {
                    self.refused[3] += 1;
                    return false;
                }
            }
            if self.dynamic.iter().any(|(tj, d)| !mine.contains(tj) && bx_gap(b, item_box(d)) <= reach && items_clash(&ni, d, self.rules)) {
                self.refused[3] += 1;
                return false;
            }
            new_items.push((*ti, ni));
        }
        // the re-drawn tracks against each other
        for a in 0..new_items.len() {
            for b in a + 1..new_items.len() {
                if items_clash(&new_items[a].1, &new_items[b].1, self.rules) {
                    self.refused[3] += 1;
                    return false;
                }
            }
        }
        for ((ti, t), (_, it)) in new_t.into_iter().zip(new_items) {
            self.tracks[ti] = t;
            self.dynamic.insert(ti, it);
        }
        self.bx[i] = fp_box(&f, &self.w.cu);
        self.pts[i] = f.pads.iter().map(|p| (p.x, p.y)).chain(std::iter::once((f.x, f.y))).collect();
        self.items[i] = its;
        self.cur[i] = f;
        self.pose[i] = pose;
        true
    }

    /// The direction the tracks on the pads of footprint `i` pull it in (unit vector; None without tracks or
    /// when they balance).
    fn pull(&self, i: usize) -> Option<P> {
        let mut v = (0.0, 0.0);
        for &(ti, end, _) in &self.att[i] {
            let t = &self.tracks[ti];
            let (from, to) = if end == 0 { (t.a, t.b) } else { (t.b, t.a) };
            let l = dist(from, to);
            if l > 1e-9 {
                v = (v.0 + (to.0 - from.0) / l, v.1 + (to.1 - from.1) / l);
            }
        }
        let l = v.0.hypot(v.1);
        (l > 1e-6).then(|| (v.0 / l, v.1 / l))
    }

    /// One pass over the parts. Returns the number of accepted slides.
    fn pass(&mut self) -> usize {
        let mut order: Vec<(f64, usize)> = (0..self.cur.len()).filter(|&i| self.tryable[i]).map(|i| (self.att[i].iter().map(|a| track_len(&self.tracks[a.0])).sum::<f64>() + self.w.cost.share(i, &self.pts), i)).collect();
        order.sort_by(|a, b| b.0.total_cmp(&a.0).then_with(|| self.w.f0[a.1].reference.cmp(&self.w.f0[b.1].reference)).then(a.1.cmp(&b.1)));
        let mut n_acc = 0;
        for (_, i) in order {
            if !self.live() {
                break;
            }
            let cur = self.pose[i];
            let step = self.p.step;
            let mut cands: Vec<Pose> = vec![];
            let mut dirs: Vec<P> = self.pull(i).into_iter().collect();
            dirs.extend(DIRS);
            for m in [1.0, 0.5, 0.25] {
                cands.extend(dirs.iter().map(|d| Pose { d: (cur.d.0 + d.0 * step * m, cur.d.1 + d.1 * step * m), k: 0 }));
            }
            let an = anchors(&self.w, i, &self.pts);
            for dv in anchor_moves(&self.w.f0[i], 0, &an) {
                for t in [1.0, 0.5, 0.25] {
                    cands.push(Pose { d: (cur.d.0 + t * (dv.0 - cur.d.0), cur.d.1 + t * (dv.1 - cur.d.1)), k: 0 });
                }
            }
            let mut scored: Vec<(f64, usize, Pose)> = vec![];
            for (ci, c) in cands.into_iter().enumerate() {
                let Some(pose) = self.w.edge_move(i, Pose { d: clip(c.d, reach(self.p.max_move)), k: 0 }) else { continue };
                if pose == cur {
                    continue;
                }
                if let Some(x) = self.delta(i, pose).filter(|x| *x < -1e-9) {
                    scored.push((x, ci, pose));
                }
            }
            scored.sort_by(|a, b| a.0.total_cmp(&b.0).then(a.1.cmp(&b.1)));
            for (_, _, pose) in scored.into_iter().take(TRIES) {
                if !self.live() {
                    break;
                }
                if self.accept(i, pose) {
                    n_acc += 1;
                    break;
                }
            }
        }
        self.accepted += n_acc;
        n_acc
    }
}

/// The tracks a stage may drag (`own`), the track ends on pads per footprint, and the footprints held by copper
/// the stage cannot drag along (a track across a pad without an end on it).
fn attachments(m: &Model, cu: &[String], own: &dyn Fn(&Track) -> bool) -> (Vec<Vec<Att>>, Vec<bool>) {
    let mut by_net: BTreeMap<&str, Vec<usize>> = BTreeMap::new();
    for (i, t) in m.tracks.iter().enumerate() {
        by_net.entry(t.net.as_str()).or_default().push(i);
    }
    let mut att = vec![vec![]; m.footprints.len()];
    let mut held = vec![false; m.footprints.len()];
    for (fi, f) in m.footprints.iter().enumerate() {
        for (pi, pd) in f.pads.iter().enumerate() {
            if pd.net.is_empty() {
                continue;
            }
            for it in pad_items(f, pd, cu) {
                let Some(l) = it.layer else { continue };
                for &ti in by_net.get(pd.net.as_str()).into_iter().flatten() {
                    let t = &m.tracks[ti];
                    if t.layer != cu[l] || track_shape(t).distance(&it.shape) > t.w / 2.0 + it.r + TOL {
                        continue;
                    }
                    let ends: Vec<u8> = [(0u8, t.a), (1u8, t.b)].into_iter().filter(|(_, q)| on_pad(&it, *q)).map(|x| x.0).collect();
                    if ends.is_empty() || !own(t) {
                        // it touches the pad without ending on it, or it is not ours to move
                        held[fi] = true;
                    }
                    for e in ends {
                        if !att[fi].contains(&(ti, e, pi)) && !att[fi].iter().any(|a: &Att| a.0 == ti && a.1 == e) {
                            att[fi].push((ti, e, pi));
                        }
                    }
                }
            }
        }
    }
    (att, held)
}

/// Attempts of the never-worse loop (hold the parts of nets that got worse, slide again).
const ATTEMPTS: usize = 4;

/// The component rubber band of `b` (module doc).
pub fn band(b: &Board, ctx: &Ctx, p: &PlaceParams, name: &str) -> anyhow::Result<Board> {
    let mut held: BTreeSet<usize> = BTreeSet::new();
    for attempt in 0..ATTEMPTS {
        let (out, hold) = band_once(b, ctx, p, name, &held, attempt)?;
        if let Some(out) = out {
            return Ok(out);
        }
        let before = held.len();
        held.extend(hold);
        if held.len() == before {
            break;
        }
    }
    Ok(b.clone())
}

/// One attempt with the footprints `hold` kept in place: the result, or (when a net came out worse) the parts to
/// hold next time.
fn band_once(b: &Board, ctx: &Ctx, p: &PlaceParams, name: &str, hold: &BTreeSet<usize>, attempt: usize) -> anyhow::Result<(Option<Board>, Vec<usize>)> {
    let done = |x: &Board| Ok((Some(x.clone()), vec![]));
    let m = b.model();
    if m.footprints.is_empty() || p.max_move <= 0.0 || p.rounds == 0 {
        return done(b);
    }
    // the obstacle build, the legality guard's and the two fast scores
    let reserve = 6 * cost_units(b) + 1000;
    if ctx.budget.remaining() <= reserve + cost_units(b) {
        ctx.event(name, "band", serde_json::json!({"attempt": attempt, "why": "no budget", "kept": false}));
        return done(b);
    }
    let rules = ctx.rules(b);
    let cu = m.layer_names();
    let mut uc: BTreeMap<&str, usize> = BTreeMap::new();
    for u in m.tracks.iter().filter_map(|t| t.uuid.as_deref()) {
        *uc.entry(u).or_default() += 1;
    }
    let own = |t: &Track| !t.locked && t.mid.is_none() && t.uuid.as_deref().map(|u| uc.get(u) == Some(&1)).unwrap_or(false) && (p.band_input_copper || t.uuid.as_deref() == Some(track_uuid(t).as_str()));
    let (att, held) = attachments(m, &cu, &own);
    let attached: BTreeSet<usize> = att.iter().flatten().map(|a| a.0).filter(|&ti| own(&m.tracks[ti])).collect();
    let w = World::new(m, &rules, &ctx.cfg, p, &own, &|ti| attached.contains(&ti))?;
    ctx.budget.spend(cost_units(b));
    let n = m.footprints.len();
    // differential pairs keep their skew: their parts stay
    let names: Vec<String> = m.nets.keys().cloned().collect();
    let pair_nets: BTreeSet<String> = crate::route::diffpair::detect(&names).into_iter().flat_map(|(a, b)| [a, b]).collect();
    let on_pair = |f: &Footprint| f.pads.iter().any(|pd| pair_nets.contains(&pd.net));
    let cur = w.f0.clone();
    let items: Vec<Vec<Item>> = cur.iter().map(|f| w.items_of(f)).collect();
    let layer_of: Vec<Option<usize>> = m.tracks.iter().map(|t| cu.iter().position(|l| *l == t.layer)).collect();
    let dynamic: BTreeMap<usize, Item> = attached.iter().filter_map(|&ti| layer_of[ti].map(|l| (ti, track_item(&m.tracks[ti], l)))).collect();
    let tryable: Vec<bool> = (0..n).map(|i| w.mov[i] && !held[i] && !hold.contains(&i) && !on_pair(&m.footprints[i])).collect();
    let mut e = Eng { ctx, p, rules: &rules, bx: w.box0.clone(), pts: crate::placement::model_points(m), w, cur, items, pose: vec![Pose::default(); n], tryable, tracks: m.tracks.clone(), dynamic, att, layer_of, reserve, accepted: 0, refused: [0; 4] };
    // a part that the stage holds (but `World` would let move) is checked as a moving part, and never moves
    for i in 0..n {
        if e.tryable[i] {
            let (ok, work) = e.w.legal(i, &e.cur[i], &e.items[i], &Placed { cur: &e.cur, items: &e.items, bx: &e.bx }, &rules);
            ctx.budget.spend(work);
            e.tryable[i] = ok;
        }
    }
    let tryable = e.tryable.iter().filter(|&&x| x).count();
    let len0: f64 = e.dynamic.keys().map(|&ti| track_len(&m.tracks[ti])).sum();
    for _ in 0..p.rounds {
        if !e.live() || e.pass() == 0 {
            break;
        }
    }
    let moved: Vec<usize> = (0..n).filter(|&i| !e.pose[i].is_start()).collect();
    let len1: f64 = e.dynamic.keys().map(|&ti| track_len(&e.tracks[ti])).sum();
    let r3 = |v: f64| (v * 1000.0).round() / 1000.0 + 0.0;
    let mut kv = serde_json::json!({"attempt": attempt, "budget_left": !e.ctx.budget.exhausted() && e.ctx.budget.remaining() > reserve, "tryable": tryable, "movable_tracks": e.dynamic.len(), "moved": moved.len(), "slides": e.accepted,
        "total_mm": r3(moved.iter().map(|&i| e.pose[i].dist()).sum::<f64>()), "max_mm": r3(moved.iter().map(|&i| e.pose[i].dist()).fold(0.0, f64::max)),
        "track_mm": [r3(len0), r3(len1)], "outline_closed": e.w.per.closed(), "kept": false,
        "refused": {"placement": e.refused[0], "collapsed": e.refused[1], "fixed_copper": e.refused[2], "moving_copper": e.refused[3]}});
    if moved.is_empty() {
        ctx.event(name, "band", kv);
        return done(b);
    }
    let changed: Vec<usize> = e.dynamic.keys().copied().filter(|&ti| (e.tracks[ti].a, e.tracks[ti].b) != (m.tracks[ti].a, m.tracks[ti].b)).collect();
    let out = b.with_model(|mm| {
        for &i in &moved {
            mm.footprints[i] = e.cur[i].clone();
        }
        for &ti in &changed {
            let mut t = e.tracks[ti].clone();
            t.uuid = None;
            t.uuid = Some(track_uuid(&t));
            mm.tracks[ti] = t;
        }
    });
    // safety net: the arena's legality guard on the re-drawn tracks, and no net with more missing connections
    let (_, illegal) = guard::legality(b, &out, &ctx.rules(&out));
    let s_in = score::fast(b, ctx);
    let s_out = score::fast(&out, ctx);
    let worse: BTreeSet<&String> = s_out.per_net.iter().filter(|(n, u)| **u > s_in.per_net.get(*n).copied().unwrap_or(0)).map(|x| x.0).collect();
    let ok = illegal.is_empty() && worse.is_empty() && s_out.unrouted <= s_in.unrouted;
    kv["kept"] = serde_json::json!(ok);
    kv["illegal"] = serde_json::json!(illegal.len());
    kv["worse_nets"] = serde_json::json!(worse.len());
    kv["tracks_redrawn"] = serde_json::json!(changed.len());
    ctx.event(name, "band", kv);
    if ok {
        return Ok((Some(out), vec![]));
    }
    // the parts of the worse nets; when none of them moved, a moved part cut one of their zone fills
    let mut next: Vec<usize> = moved.iter().copied().filter(|&i| m.footprints[i].pads.iter().any(|pd| worse.contains(&pd.net))).collect();
    if next.is_empty() {
        let moves: Vec<(usize, Pose)> = moved.iter().map(|&i| (i, e.pose[i])).collect();
        next = over_zones(m, &worse, &moves);
    }
    Ok((None, next))
}

// ------------------------------------------------------------------------------------------------ tests

#[cfg(test)]
mod tests {
    use super::*;
    use crate::model::Model;
    use crate::placement::loops::tests::{board, multi, two};
    use crate::zoo::stages::place_opt::tests::{assert_placement_legal, by_ref, cfg};
    use crate::zoo::{fixtures, Budget, MemSink};
    use serde_json::json;
    use std::sync::Arc;

    fn run_with(m: Model, c: crate::config::Config) -> (Board, Board, serde_json::Value) {
        let b = Board::new(m);
        let sink = Arc::new(MemSink::default());
        let mut ctx = Ctx::new(c, 0, Budget::new(200_000_000, None));
        ctx.log = sink.clone();
        let out = PartBand::default().run(&b, &ctx).unwrap();
        let ev = sink.0.lock().unwrap().last().map(|e| e["kv"].clone()).unwrap_or(json!(null));
        (b, out, ev)
    }

    fn tr(net: &str, a: P, b: P) -> serde_json::Value {
        json!({"net": net, "layer": "F.Cu", "a": [a.0, a.1], "b": [b.0, b.1], "w": 0.2})
    }

    /// U1 and U2 20 mm apart on one line; R1 between them, 3 mm off the line, with a straight track from each of
    /// its pads to the IC pads (a V shape: the taut place of R1 is on the line).
    fn vee(off: f64) -> Model {
        let mut m = board(vec![multi("U1", "A", 10.0, 20.0, &[("1", "N1", "")]), multi("U2", "B", 30.0, 20.0, &[("1", "N2", "")]), two("R1", "22R", 20.0, 20.0 + off, "N1", "N2")]);
        m.tracks = serde_json::from_value(json!([tr("N1", (10.0, 20.0), (19.5, 20.0 + off)), tr("N2", (20.5, 20.0 + off), (30.0, 20.0))])).unwrap();
        m
    }

    fn total_len(m: &Model) -> f64 {
        m.tracks.iter().map(track_len).sum()
    }

    /// every track end that was on a pad is still on a pad of its net
    fn ends_on_pads(m: &Model) -> bool {
        let cu = m.layer_names();
        m.tracks.iter().all(|t| {
            [t.a, t.b].iter().all(|&q| m.footprints.iter().any(|f| f.pads.iter().filter(|p| p.net == t.net).any(|p| pad_items(f, p, &cu).iter().any(|it| on_pad(it, q)))))
        })
    }

    fn unrouted(b: &Board) -> usize {
        score::fast(b, &Ctx::plain(0)).unrouted
    }

    #[test]
    fn a_part_slides_taut_and_its_tracks_follow() {
        let (b, out, ev) = run_with(vee(3.0), cfg("[place]\nband_max_move = 5\nmovable = 'R.*'\n"));
        assert_ne!(out.hash(), b.hash(), "{ev}");
        let (r0, r1) = (by_ref(b.model(), "R1"), by_ref(out.model(), "R1"));
        assert!((r1.y - 20.0).abs() < 0.3 && (r0.y - 23.0).abs() < 1e-9, "R1 y {} -> {}", r0.y, r1.y);
        let (l0, l1) = (total_len(b.model()), total_len(out.model()));
        assert!(l1 < l0 - 0.8 && l1 < 19.2, "track length {l0} -> {l1}");
        assert_eq!(out.model().tracks.len(), 2);
        assert!(ends_on_pads(out.model()), "{:?}", out.model().tracks);
        assert_eq!((unrouted(&b), unrouted(&out)), (0, 0));
        assert_placement_legal(out.model());
        let (_, illegal) = guard::legality(&b, &out, &Ctx::plain(0).rules(&out));
        assert!(illegal.is_empty(), "{illegal:?}");
        assert_eq!((ev["kept"].as_bool(), ev["moved"].as_u64(), ev["tracks_redrawn"].as_u64()), (Some(true), Some(1), Some(2)));
        assert!(ev["track_mm"][1].as_f64().unwrap() < ev["track_mm"][0].as_f64().unwrap());
        // only R1 moved, it did not turn, and no further than band_max_move
        assert!(b.model().footprints.iter().zip(&out.model().footprints).all(|(x, y)| x.reference == "R1" || (x.x, x.y) == (y.x, y.y)));
        assert!(r1.rot == r0.rot && (r1.x - r0.x).hypot(r1.y - r0.y) <= 5.0 + 1e-6);
        // the write-back: one move, the two old tracks ripped, two new ones
        let (ed, _) = crate::zoo::writeback::writeback(b.model(), out.model());
        assert_eq!((ed.moves.len(), ed.rip_uuids.len(), ed.routes.values().map(|r| r.segs.len()).sum::<usize>()), (1, 2, 2));
        assert_eq!(crate::zoo::writeback::check(b.model(), out.model(), &ed)["moved"], json!(0));
    }

    #[test]
    fn band_max_move_bounds_the_slide() {
        let (b, out, _) = run_with(vee(3.0), cfg("[place]\nband_max_move = 0.75\nmovable = 'R.*'\n"));
        let (r0, r1) = (by_ref(b.model(), "R1"), by_ref(out.model(), "R1"));
        let d = (r1.x - r0.x).hypot(r1.y - r0.y);
        assert!(d > 0.5 && d <= 0.75 + 1e-6, "{d}");
        assert!(ends_on_pads(out.model()));
        // the default is the smaller of [place] max_move (here the gate's 1.0) and 1 mm
        let (b, out, _) = run_with(vee(3.0), cfg("[place]\nmovable = 'R.*'\n"));
        let d = (by_ref(out.model(), "R1").y - by_ref(b.model(), "R1").y).abs();
        assert!(d > 0.5 && d <= 1.0 + 1e-6, "{d}");
        // band_max_move 0: off
        let (b, out, _) = run_with(vee(3.0), cfg("[place]\nband_max_move = 0\nmovable = 'R.*'\n"));
        assert_eq!(out.hex(), b.hex());
    }

    #[test]
    fn input_copper_holds_a_part_unless_opted_in() {
        // the same tracks as input copper (KiCad uuids)
        let mut m = vee(3.0);
        for (i, t) in m.tracks.iter_mut().enumerate() {
            t.uuid = Some(format!("00000000-0000-4000-8000-00000000000{i}"));
        }
        let (b, out, ev) = run_with(m.clone(), cfg("[place]\nband_max_move = 5\nmovable = 'R.*'\n"));
        assert_eq!(out.hex(), b.hex(), "input copper is not touched");
        assert_eq!(ev["tryable"], json!(0));
        let (b, out, _) = run_with(m, cfg("[place]\nband_max_move = 5\nmovable = 'R.*'\nband_input_copper = true\n"));
        assert!(total_len(out.model()) < total_len(b.model()) - 0.8);
        assert!(ends_on_pads(out.model()));
        assert_eq!(unrouted(&out), 0);
    }

    #[test]
    fn vias_through_tracks_locked_and_pair_parts_stay() {
        let c = || cfg("[place]\nband_max_move = 5\nmovable = 'R.*'\n");
        // a via on a pad
        let mut m = vee(3.0);
        m.vias = serde_json::from_value(json!([{"net": "N1", "x": 19.5, "y": 23.0, "d": 0.6, "drill": 0.3, "top": "F.Cu", "bot": "B.Cu"}])).unwrap();
        let (b, out, _) = run_with(m, c());
        assert_eq!(out.hex(), b.hex(), "a via on the pad holds the part");
        // a track that runs across the pad without ending on it
        let mut m = vee(3.0);
        m.tracks = serde_json::from_value(json!([tr("N1", (19.5, 21.0), (19.5, 25.0)), tr("N2", (20.5, 23.0), (30.0, 20.0))])).unwrap();
        let (b, out, _) = run_with(m, c());
        assert_eq!(by_ref(out.model(), "R1").y, by_ref(b.model(), "R1").y);
        // a locked track, and a locked part
        let mut m = vee(3.0);
        m.tracks[0].locked = true;
        let (b, out, _) = run_with(m, c());
        assert_eq!(out.hex(), b.hex());
        let mut m = vee(3.0);
        m.footprints.iter_mut().find(|f| f.reference == "R1").unwrap().locked = true;
        let (b, out, _) = run_with(m, c());
        assert_eq!(out.hex(), b.hex());
        // a part on a differential pair keeps its place (skew)
        let mut m = board(vec![multi("U1", "A", 10.0, 20.0, &[("1", "USB_P", "")]), multi("U2", "B", 30.0, 20.0, &[("1", "USB_P_R", "")]), two("R1", "22R", 20.0, 23.0, "USB_P", "USB_P_R"), multi("U3", "C", 10.0, 40.0, &[("1", "USB_N", "")])]);
        m.tracks = serde_json::from_value(json!([tr("USB_P", (10.0, 20.0), (19.5, 23.0)), tr("USB_P_R", (20.5, 23.0), (30.0, 20.0))])).unwrap();
        let (b, out, ev) = run_with(m, c());
        assert_eq!(out.hex(), b.hex(), "{ev}");
    }

    #[test]
    fn slides_keep_clearance_to_what_is_in_the_way() {
        // a foreign pad on the straight line between the ICs, right where R1's taut place would be
        let mut m = vee(3.0);
        let x: Footprint = serde_json::from_value(json!({"ref": "X1", "x": 20.0, "y": 20.2, "side": "F", "locked": true, "bbox": [18.5, 19.2, 21.5, 21.2],
            "courtyard": [{"outer": [[18.5, 19.2], [21.5, 19.2], [21.5, 21.2], [18.5, 21.2]]}],
            "pads": [{"num": "1", "net": "", "x": 20.0, "y": 20.2, "w": 2.6, "h": 1.6, "layers": ["F.Cu"], "type": "smd", "poly": [[18.7, 19.4], [21.3, 19.4], [21.3, 21.0], [18.7, 21.0]]}]})).unwrap();
        m.footprints.push(x);
        let (b, out, ev) = run_with(m, cfg("[place]\nband_max_move = 5\nmovable = 'R.*'\n"));
        assert_ne!(out.hex(), b.hex(), "{ev}");
        assert_placement_legal(out.model());
        assert!(total_len(out.model()) < total_len(b.model()));
        assert!(ev["refused"]["placement"].as_u64().unwrap() + ev["refused"]["fixed_copper"].as_u64().unwrap() > 0, "{ev}");
        // independent clearance check of the re-drawn tracks against the foreign pad (clearance 0.2, half width 0.1)
        let pad = crate::geom::Shape::Poly(vec![(18.7, 19.4), (21.3, 19.4), (21.3, 21.0), (18.7, 21.0)], vec![]);
        for t in &out.model().tracks {
            assert!(crate::geom::Shape::seg(t.a, t.b).distance(&pad) - 0.1 >= 0.2 - 1e-6, "{t:?}");
        }
        assert!(ends_on_pads(out.model()));
        assert_eq!(unrouted(&out), 0);
    }

    #[test]
    fn a_bypass_capacitor_slides_toward_its_pin_with_its_track() {
        // C1 is routed to its IC's supply pin from 2.5 mm away; the loop cost and the track both pull it in
        let mut m = board(vec![multi("U1", "MCU", 20.0, 20.0, &[("1", "+3V3", ""), ("2", "GND", "")]), two("C1", "100n", 20.5, 23.5, "+3V3", "GND")]);
        m.tracks = serde_json::from_value(json!([tr("+3V3", (20.0, 20.0), (20.0, 23.5))])).unwrap();
        let (b, out, ev) = run_with(m, cfg("[place]\nband_max_move = 3\n"));
        let (c0, c1) = (by_ref(b.model(), "C1"), by_ref(out.model(), "C1"));
        assert!(c1.y < c0.y - 1.5, "C1 y {} -> {} ({ev})", c0.y, c1.y);
        assert_placement_legal(out.model());
        assert!(ends_on_pads(out.model()) && unrouted(&out) == unrouted(&b));
        assert!(total_len(out.model()) < 1.7);
    }

    #[test]
    fn deterministic_and_never_worse_on_fixtures() {
        let c = || cfg("[place]\nband_max_move = 5\nmovable = '.*'\n");
        let (_, a, _) = run_with(vee(3.0), c());
        let (_, b2, _) = run_with(vee(3.0), c());
        assert_eq!(a.hex(), b2.hex());
        let pool = rayon::ThreadPoolBuilder::new().num_threads(3).build().unwrap();
        let d = pool.install(|| run_with(vee(3.0), c()).1);
        assert_eq!(a.hex(), d.hex());
        for (n, m) in fixtures::all() {
            let (b, out, _) = run_with(m, c());
            let ctx = Ctx::plain(0);
            let (s0, s1) = (score::fast(&b, &ctx), score::fast(&out, &ctx));
            assert!(s1.per_net.iter().all(|(k, u)| *u <= s0.per_net.get(k).copied().unwrap_or(0)), "{n}: a net got worse");
            assert_placement_legal(out.model());
            let (_, illegal) = guard::legality(&b, &out, &ctx.rules(&out));
            assert!(illegal.is_empty(), "{n}: {illegal:?}");
        }
        // a tiny budget returns the input
        let b = Board::new(vee(3.0));
        let out = PartBand::default().run(&b, &Ctx::new(c(), 0, Budget::new(1000, None))).unwrap();
        assert_eq!(out.hex(), b.hex());
    }
}
