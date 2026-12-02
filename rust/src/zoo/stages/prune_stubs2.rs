//! `prune-stubs2` (Post): removes unused fan-out stubs and vias **by geometry**, not by uuid tags, so a stub that
//! the canonical form split or merged (another track ending on its middle, collinear pieces joined) is still found.
//!
//! Per net, the copper items (pads, own-net fills, tracks, vias) and KiCad's connection rule between them
//! (`conn::touches` on a shared layer) form a graph. A *candidate* is an unlocked track that touches at most one
//! item or has a free end (an end that lies in no other copper of its net and that no other track end of the net
//! reaches; short jogs of a stub lie inside each other's copper, so "touches one item" finds stubs that KiCad's own
//! dangling test does not), or an unlocked via whose contacts are all on one layer (it joins nothing across layers:
//! KiCad's `via_dangling`, e.g. a via in a pad that the router left on the pad's layer). A candidate is removed
//! when its contacts stay connected without it (one contact or none: always), one item at a time to a fixpoint, so
//! a chain pad -> stub -> via -> stub that nothing continues from goes completely, while a via that joins a pad to a
//! plane fill, or two fills (stitching), stays. A track with a free end that must stay (another track ends on its
//! middle) is trimmed back to its last contact (KiCad's `track_dangling` of the tail); a one-layer via that is still
//! needed as a bridge (a track ends in the via, not in the pad under it) is replaced by short tracks from those track
//! ends to the via centre, inside its copper (checked exactly). The result is kept only when the fast unrouted count
//! does not rise.
//!
//! Scope: the stage alone prunes any unlocked dangling copper of the board (dangling copper connects nothing:
//! KiCad's `track_dangling` / `via_dangling`). [`PruneScoped`] wraps a stage (a whole flow) and, from the diff of
//! its output to its input, prunes only the copper the flow added, with the wider rule "removable when the contacts
//! stay connected without it" for every new track (new vias: as above): that also takes new stubs that a router
//! track merely crosses.
//!
//! Budget: one unit per item of the board up front, then the graph work (adjacency queries and the searches).

use std::collections::{BTreeMap, BTreeSet};
use std::sync::Arc;

use rstar::{primitives::GeomWithData, primitives::Rectangle, RTree, AABB};

use crate::geom::{dist, pseg, Shape, P};
use crate::model::{Model, Track, Via};
use crate::obstacles::{check_new_copper, pad_items, track_shape, via_layers, Item, Kind as OKind, Obstacles, Routes, Seg};
use crate::zoo::ir::obstacles::ObsParams;
use crate::route::conn::touches;
use crate::zoo::registry::Registry;
use crate::zoo::{score, Board, Ctx, Kind, Stage};

const EPS: f64 = 1e-5;

pub struct PruneStubs2;

/// `inner`, then prune what it added (module doc).
pub struct PruneScoped {
    pub name: String,
    pub inner: Arc<dyn Stage>,
}

pub fn register(r: &mut Registry) {
    r.stage(PruneStubs2, "remove dangling fan-out stubs and vias by geometry (free track ends, vias touching one item), to a fixpoint");
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Scope {
    /// unlocked dangling copper of the whole board
    Dangling,
    /// copper not in the reference board (any new track whose contacts stay connected without it)
    New,
}

struct Node {
    layers: Vec<usize>,
    item: Item,
    /// Some((is_track, index in the model)) for removable copper
    copper: Option<(bool, usize)>,
}

fn nodes_of(m: &Model, net: &str, cu: &[String], tracks: &[usize], vias: &[usize]) -> Vec<Node> {
    let mk = |shape: Shape, r: f64, kind: OKind, refd: &str| Item { shape, r, net: net.to_string(), layer: None, kind, refd: refd.to_string(), tag: None, clr: None };
    let mut v: Vec<Node> = vec![];
    for fp in &m.footprints {
        for p in fp.pads.iter().filter(|p| p.net == net) {
            for it in pad_items(fp, p, cu) {
                if let (false, Some(l)) = (it.kind == OKind::Hole, it.layer) {
                    v.push(Node { layers: vec![l], item: it, copper: None });
                }
            }
        }
    }
    for z in m.zones.iter().filter(|z| z.net == net) {
        for (l, ps) in &z.fills {
            if let Some(li) = cu.iter().position(|x| x == l) {
                for p in ps.iter().filter(|p| p.outer.len() >= 3) {
                    v.push(Node { layers: vec![li], item: mk(Shape::Poly(p.outer.clone(), p.holes.clone()), 0.0, OKind::Track, "zone"), copper: None });
                }
            }
        }
    }
    for &i in tracks {
        let t = &m.tracks[i];
        if let Some(li) = cu.iter().position(|x| *x == t.layer) {
            v.push(Node { layers: vec![li], item: mk(track_shape(t), t.w / 2.0, OKind::Track, ""), copper: Some((true, i)) });
        }
    }
    for &i in vias {
        let x = &m.vias[i];
        v.push(Node { layers: via_layers(cu, &x.top, &x.bot), item: mk(Shape::Point((x.x, x.y)), x.d / 2.0, OKind::Via, ""), copper: Some((false, i)) });
    }
    v
}

fn bbox(it: &Item) -> Rectangle<[f64; 2]> {
    let (x0, y0, x1, y1) = it.shape.bbox();
    let r = it.r + 1e-5;
    Rectangle::from_corners([x0 - r, y0 - r], [x1 + r, y1 + r])
}

/// Items covering the end `e` of track node `x` (half width `r`): alive copper of the net on its layer that holds
/// `e`, or another track whose end lies within this end's copper.
fn covering(nodes: &[Node], adj: &[usize], alive: &[bool], x: usize, e: P, r: f64) -> Vec<usize> {
    let l = nodes[x].layers[0];
    let mut out = vec![];
    for &y in adj {
        if !alive[y] || !nodes[y].layers.contains(&l) {
            continue;
        }
        let it = &nodes[y].item;
        if Shape::Point(e).distance(&it.shape) - it.r <= EPS {
            out.push(y);
            continue;
        }
        if let (Shape::Line(v), OKind::Track) = (&it.shape, it.kind) {
            if it.refd.is_empty() && v.len() >= 2 && (dist(v[0], e) <= r + EPS || dist(v[v.len() - 1], e) <= r + EPS) {
                out.push(y);
            }
        }
    }
    out
}

/// Free ends of track node `x` with ends `a`, `b` (half width `r`). With `short`, a track no longer than its width
/// whose ends are covered only by items that cover both of them (a grid jog left inside its neighbour's copper when
/// the router continued from the neighbour: KiCad reports it as `track_dangling`) has free ends too.
#[allow(clippy::too_many_arguments)]
fn free_ends(nodes: &[Node], adj: &[usize], alive: &[bool], x: usize, a: P, b: P, r: f64, short: bool) -> (bool, bool) {
    let ca = covering(nodes, adj, alive, x, a, r);
    let cb = covering(nodes, adj, alive, x, b, r);
    if short && dist(a, b) <= 2.0 * r + EPS && !ca.is_empty() {
        let fa = !ca.iter().any(|y| !cb.contains(y));
        let fb = !cb.iter().any(|y| !ca.contains(y));
        if fa && fb {
            return (true, true);
        }
    }
    (ca.is_empty(), cb.is_empty())
}

/// Keep flags (tracks, vias) after pruning `m` (module doc). `new`: (tracks, vias) that are new (Scope::New), else
/// None. `spend` meters the work (false: stop, keeping what was decided).
/// Which of the repairs beyond plain removal `prune_geom` may make.
#[derive(Clone, Copy, Debug)]
pub struct PruneOpts {
    /// trim track tails past their last contact
    pub trim: bool,
    /// replace one-layer bridging vias by tracks
    pub bridge: bool,
    /// short self-covered tracks count as free (`free_ends`)
    pub short: bool,
}

impl PruneOpts {
    pub const ALL: PruneOpts = PruneOpts { trim: true, bridge: true, short: true };
    pub const PLAIN: PruneOpts = PruneOpts { trim: false, bridge: false, short: false };
}

pub fn prune_geom(m: &Model, scope: Scope, new: Option<(&[bool], &[bool])>, opt: PruneOpts, spend: &dyn Fn(u64) -> bool) -> Pruned {
    let cu = m.layer_names();
    let mut trims: BTreeMap<usize, (P, P)> = BTreeMap::new();
    let mut bridges: Vec<(usize, Vec<Track>)> = vec![];
    let mut tk = vec![true; m.tracks.len()];
    let mut vk = vec![true; m.vias.len()];
    let is_new_t = |i: usize| new.map(|n| n.0[i]).unwrap_or(true);
    let is_new_v = |i: usize| new.map(|n| n.1[i]).unwrap_or(true);
    // nets with candidate copper
    let mut by_t: BTreeMap<&str, Vec<usize>> = BTreeMap::new();
    let mut by_v: BTreeMap<&str, Vec<usize>> = BTreeMap::new();
    for (i, t) in m.tracks.iter().enumerate() {
        by_t.entry(t.net.as_str()).or_default().push(i);
    }
    for (i, v) in m.vias.iter().enumerate() {
        by_v.entry(v.net.as_str()).or_default().push(i);
    }
    let nets: BTreeSet<&str> = m.tracks.iter().enumerate().filter(|(i, t)| !t.locked && is_new_t(*i)).map(|(_, t)| t.net.as_str()).chain(m.vias.iter().enumerate().filter(|(i, v)| !v.locked && is_new_v(*i)).map(|(_, v)| v.net.as_str())).filter(|n| !n.is_empty()).collect();
    for net in nets {
        let ts = by_t.get(net).cloned().unwrap_or_default();
        let vs = by_v.get(net).cloned().unwrap_or_default();
        let nodes = nodes_of(m, net, &cu, &ts, &vs);
        let n = nodes.len();
        if !spend(n as u64 * 4 + 1) {
            break;
        }
        let tree = RTree::bulk_load(nodes.iter().enumerate().map(|(i, nd)| GeomWithData::new(bbox(&nd.item), i)).collect::<Vec<_>>());
        let mut adj: Vec<Vec<usize>> = vec![vec![]; n];
        let mut near: Vec<Vec<usize>> = vec![vec![]; n];
        let mut work = 0u64;
        for i in 0..n {
            let r = bbox(&nodes[i].item);
            let env = AABB::from_corners(r.lower(), r.upper());
            for e in tree.locate_in_envelope_intersecting(&env) {
                let j = e.data;
                if j == i {
                    continue;
                }
                work += 1;
                let (a, b) = (&nodes[i], &nodes[j]);
                if !a.layers.iter().any(|l| b.layers.contains(l)) {
                    continue;
                }
                near[i].push(j);
                if j > i && touches(&a.item, &b.item) {
                    adj[i].push(j);
                    adj[j].push(i);
                }
            }
        }
        if !spend(work) {
            break;
        }
        let mut alive = vec![true; n];
        let mut nodes = nodes;
        loop {
            let mut changed = false;
            for x in 0..n {
                if !alive[x] {
                    continue;
                }
                let Some((is_t, idx)) = nodes[x].copper else { continue };
                if !is_t && !vk[idx] {
                    continue;
                }
                let locked = if is_t { m.tracks[idx].locked } else { m.vias[idx].locked };
                if locked || !(if is_t { is_new_t(idx) } else { is_new_v(idx) }) {
                    continue;
                }
                let cs: Vec<usize> = adj[x].iter().cloned().filter(|&j| alive[j]).collect();
                // free ends (tracks)
                let (mut fa, mut fb, mut ends) = (false, false, None);
                if is_t {
                    if let Shape::Line(v) = &nodes[x].item.shape {
                        let r = nodes[x].item.r;
                        let (a, b) = (v[0], v[v.len() - 1]);
                        (fa, fb) = free_ends(&nodes, &near[x], &alive, x, a, b, r, opt.short);
                        ends = Some((a, b));
                    }
                }
                let cand = if !is_t {
                    // a via that joins nothing across layers: all its contacts on one layer (KiCad's via_dangling)
                    let ls: BTreeSet<usize> = cs.iter().flat_map(|&j| nodes[j].layers.iter().cloned().filter(|l| nodes[x].layers.contains(l)).collect::<Vec<_>>()).collect();
                    ls.len() <= 1
                } else {
                    scope == Scope::New || cs.len() <= 1 || fa || fb
                };
                if !cand {
                    continue;
                }
                let removable = if cs.len() <= 1 {
                    true
                } else {
                    let mut seen = vec![false; n];
                    seen[x] = true;
                    seen[cs[0]] = true;
                    let mut st = vec![cs[0]];
                    let mut w = 0u64;
                    while let Some(u) = st.pop() {
                        w += adj[u].len() as u64;
                        for &v in &adj[u] {
                            if alive[v] && !seen[v] {
                                seen[v] = true;
                                st.push(v);
                            }
                        }
                    }
                    if !spend(w) {
                        return Pruned { tk, vk, trims, bridges };
                    }
                    cs.iter().all(|&c| seen[c])
                };
                if removable {
                    alive[x] = false;
                    changed = true;
                    match nodes[x].copper {
                        Some((true, i)) => tk[i] = false,
                        Some((false, i)) => vk[i] = false,
                        None => {}
                    }
                    continue;
                }
                // a via that joins nothing across layers but bridges its contacts on its one layer (a track ends in
                // the via, not in the pad under it): the same join by short tracks from those ends to the via centre,
                // inside the via's copper, and the via goes (validated against the board by the caller)
                if !is_t && opt.bridge {
                    let v = &m.vias[idx];
                    let c = (v.x, v.y);
                    let r = v.d / 2.0;
                    let mut adds = vec![];
                    let mut ok = !cs.is_empty();
                    for &j in &cs {
                        let it = &nodes[j].item;
                        let lname = nodes[j].layers.first().map(|&l| cu[l].clone()).unwrap_or_default();
                        match (&it.shape, nodes[j].copper) {
                            (Shape::Line(pts), Some((true, ti))) if m.tracks[ti].mid.is_none() => {
                                let (e0, e1) = (pts[0], pts[pts.len() - 1]);
                                let e = if dist(e0, c) <= dist(e1, c) { e0 } else { e1 };
                                if dist(e, c) > r + EPS || it.r > r {
                                    ok = false;
                                    break;
                                }
                                if dist(e, c) > 1e-6 {
                                    let t = &m.tracks[ti];
                                    adds.push(Track { net: t.net.clone(), layer: lname, a: e, b: c, w: t.w, locked: false, uuid: None, mid: None });
                                }
                            }
                            _ => {
                                // anything else must hold the via centre (a pad under the via)
                                if it.shape.distance(&Shape::Point(c)) - it.r > EPS {
                                    ok = false;
                                    break;
                                }
                            }
                        }
                    }
                    if ok && vk[idx] {
                        // the replacement joins the same contacts: the via stays in the graph as their stand-in
                        vk[idx] = false;
                        bridges.push((idx, adds));
                    }
                    continue;
                }
                // a track that must stay but runs past its last contact into free space: trim the dangling tail
                if let (true, Some((a, b)), true) = (is_t, ends, opt.trim && (fa || fb)) {
                    if m.tracks[idx].mid.is_some() {
                        continue;
                    }
                    let (dx, dy) = (b.0 - a.0, b.1 - a.1);
                    let l2 = dx * dx + dy * dy;
                    if l2 < 1e-12 {
                        continue;
                    }
                    // per contact: the parameter range on the track where it attaches (a point for vias, track ends
                    // and pads that hold a track end; an interval for a fill the track runs through)
                    let mut ts: Vec<(f64, f64)> = vec![];
                    let mut ok = true;
                    for &j in &cs {
                        match contact_interval(&nodes[j].item, a, b) {
                            Some(iv) => ts.push(iv),
                            None => {
                                ok = false;
                                break;
                            }
                        }
                    }
                    if !ok || ts.is_empty() {
                        continue;
                    }
                    let t_lo = if fa { ts.iter().map(|t| t.0).fold(1.0, f64::min) } else { 0.0 };
                    let t_hi = if fb { ts.iter().map(|t| t.1).fold(0.0, f64::max) } else { 1.0 };
                    if t_hi - t_lo < 1e-6 || (t_lo < 1e-6 && t_hi > 1.0 - 1e-6) {
                        continue;
                    }
                    let pa = (crate::zoo::apply::iu(a.0 + t_lo * dx), crate::zoo::apply::iu(a.1 + t_lo * dy));
                    let pb = (crate::zoo::apply::iu(a.0 + t_hi * dx), crate::zoo::apply::iu(a.1 + t_hi * dy));
                    let mut it = nodes[x].item.clone();
                    it.shape = Shape::seg(pa, pb);
                    if !cs.iter().all(|&j| touches(&it, &nodes[j].item)) {
                        continue;
                    }
                    nodes[x].item = it;
                    trims.insert(idx, (pa, pb));
                    changed = true;
                }
            }
            if !changed {
                break;
            }
        }
    }
    Pruned { tk, vk, trims, bridges }
}

/// Parameter `t` of the point of segment `a`-`b` nearest `q` (clamped to the segment).
fn t_of(q: P, a: P, b: P) -> f64 {
    let (dx, dy) = (b.0 - a.0, b.1 - a.1);
    let l2 = dx * dx + dy * dy;
    if l2 < 1e-12 {
        return 0.0;
    }
    (((q.0 - a.0) * dx + (q.1 - a.1) * dy) / l2).clamp(0.0, 1.0)
}

/// Where contact `it` attaches to the track `a`-`b`, as a parameter range `(lo, hi)` on the
/// segment that a trim may cut back to: the trimmed track from its kept end to `lo` (free end `a`) or `hi` (free
/// end `b`) still touches `it` by KiCad's anchor rule (`conn::touches`; the caller re-checks it).
/// - a via / round pad (`Shape::Point`): the projection of its centre (a point);
/// - another track: the projection of its end nearest the segment (a point);
/// - a pad or fill that holds an end of the track: that end (a point; the rule before P1c);
/// - a pad the track runs through (neither end in it; P1c-1, the through-pad tail): the projection of the pad's
///   centre when it lies in the pad (the trimmed end lies in the pad and the pad's anchor stays in the track's
///   copper), else None (the track only grazes the pad: no trim);
/// - a fill: only through a track end (KiCad's anchor rule, `conn::touches`), so the end it holds; None when it
///   holds neither (cannot be a contact; no trim).
///
/// Every contact is a point today; the range type keeps room for contacts that attach along a stretch.
pub(crate) fn contact_interval(it: &Item, a: P, b: P) -> Option<(f64, f64)> {
    let inside = |q: P| it.shape.distance(&Shape::Point(q)) - it.r <= EPS;
    match &it.shape {
        Shape::Point(p) => {
            let t = t_of(*p, a, b);
            return Some((t, t));
        }
        Shape::Line(v) if it.refd.is_empty() => {
            let (e0, e1) = (v[0], v[v.len() - 1]);
            let q = if pseg(e0, a, b) <= pseg(e1, a, b) { e0 } else { e1 };
            let t = t_of(q, a, b);
            return Some((t, t));
        }
        _ => {}
    }
    if inside(a) {
        return Some((0.0, 0.0));
    }
    if inside(b) {
        return Some((1.0, 1.0));
    }
    if it.refd == "zone" {
        // by the anchor rule a fill attaches to a track only through a track end (handled above)
        return None;
    }
    // the trimmed end must lie in the pad itself: KiCad marks a track end dangling when no item holds that end,
    // even if the pad's anchor lies in the track's copper
    let t = t_of(it.shape.centroid(), a, b);
    let q = (a.0 + t * (b.0 - a.0), a.1 + t * (b.1 - a.1));
    inside(q).then_some((t, t))
}

/// What `prune_geom` decided: keep flags, trimmed track ends, and vias replaced by short tracks (via index, tracks).
pub struct Pruned {
    pub tk: Vec<bool>,
    pub vk: Vec<bool>,
    pub trims: BTreeMap<usize, (P, P)>,
    pub bridges: Vec<(usize, Vec<Track>)>,
}

/// The board without the pruned copper (orphaned teardrops go with their tracks).
fn apply_keep(b: &Board, tk: &[bool], vk: &[bool], trims: &BTreeMap<usize, (P, P)>, adds: &[Track]) -> Board {
    b.with_model(|mm| {
        for (&i, &(a, bb)) in trims {
            mm.tracks[i].a = a;
            mm.tracks[i].b = bb;
        }
        mm.tracks.extend(adds.iter().cloned());
        let before: BTreeMap<String, usize> = mm.tracks.iter().fold(BTreeMap::new(), |mut c, t| {
            *c.entry(t.net.clone()).or_insert(0) += 1;
            c
        });
        let mut i = 0;
        mm.tracks.retain(|_| {
            i += 1;
            i > tk.len() || tk[i - 1]
        });
        let mut j = 0;
        mm.vias.retain(|_| {
            j += 1;
            vk[j - 1]
        });
        crate::zoo::apply::drop_orphan_teardrops(mm, &before);
    })
}

/// One prune pass with `opt`; None when it would raise the fast unrouted count.
fn prune_once(b: &Board, ctx: &Ctx, scope: Scope, new: Option<(&[bool], &[bool])>, opt: PruneOpts, name: &str) -> Option<Board> {
    let m = b.model();
    let n = (m.tracks.len() + m.vias.len()) as u64;
    if n == 0 || !ctx.budget.spend(n) {
        return Some(b.clone());
    }
    let Pruned { tk, mut vk, trims, bridges } = prune_geom(m, scope, new, opt, &|u| ctx.budget.spend(u));
    let trims: BTreeMap<usize, (P, P)> = trims.into_iter().filter(|(i, _)| tk[*i]).collect();
    // via replacements: their tracks must be legal against the board (they lie in the via's copper, so they are)
    let mut adds: Vec<Track> = vec![];
    if !bridges.is_empty() {
        let obs = ctx.ir::<Obstacles>(b, &ObsParams::default());
        let rules = ctx.rules(b);
        for (vi, ts) in bridges {
            let rt: Routes = ts.iter().fold(BTreeMap::new(), |mut r: Routes, t| {
                r.entry(t.net.clone()).or_default().segs.push(Seg { layer: t.layer.clone(), a: t.a, b: t.b, w: t.w });
                r
            });
            if check_new_copper(&obs, &rt, &rules).is_empty() {
                adds.extend(ts);
            } else {
                vk[vi] = true;
            }
        }
    }
    let (mut tk, mut trims) = (tk, trims);
    let (rt, rv) = (tk.iter().filter(|x| !**x).count(), vk.iter().filter(|x| !**x).count());
    if rt + rv + trims.len() == 0 {
        return Some(b.clone());
    }
    let mut out = apply_keep(b, &tk, &vk, &trims, &adds);
    let s0 = score::fast(b, ctx);
    let mut s1 = score::fast(&out, ctx);
    if s1.unrouted > s0.unrouted {
        // the fast scorer joins some nets differently (zone nets: fill islands and thermal spokes): undo the changes
        // of the nets that lost and keep the rest
        let worse: BTreeSet<String> = s1.per_net.iter().filter(|(n, c)| **c > s0.per_net.get(*n).copied().unwrap_or(0)).map(|(n, _)| n.clone()).collect();
        for (i, t) in m.tracks.iter().enumerate() {
            if worse.contains(&t.net) {
                tk[i] = true;
                trims.remove(&i);
            }
        }
        for (i, v) in m.vias.iter().enumerate() {
            if worse.contains(&v.net) {
                vk[i] = true;
            }
        }
        adds.retain(|t| !worse.contains(&t.net));
        out = apply_keep(b, &tk, &vk, &trims, &adds);
        s1 = score::fast(&out, ctx);
        ctx.event(name, "partial", serde_json::json!({"reverted_nets": worse.len()}));
    }
    let (rt, rv) = (tk.iter().filter(|x| !**x).count(), vk.iter().filter(|x| !**x).count());
    if s1.unrouted > s0.unrouted {
        ctx.event(name, "rejected", serde_json::json!({"tracks": rt, "vias": rv, "before": s0.unrouted, "after": s1.unrouted, "opts": format!("{opt:?}")}));
        return None;
    }
    ctx.event(name, "prune", serde_json::json!({"tracks": rt, "vias": rv, "trimmed": trims.len(), "via_bridges": adds.len()}));
    Some(out)
}

/// Prune (all repairs; if that raises the fast unrouted count, without the short-track rule, then plain removal) and keep the result when the fast
/// unrouted count does not rise.
pub fn prune_board(b: &Board, ctx: &Ctx, scope: Scope, new: Option<(&[bool], &[bool])>, name: &str) -> Board {
    for opt in [PruneOpts::ALL, PruneOpts { short: false, ..PruneOpts::ALL }, PruneOpts::PLAIN] {
        if let Some(o) = prune_once(b, ctx, scope, new, opt, name) {
            return o;
        }
    }
    b.clone()
}

/// Which tracks / vias of `out` are new against `inp`: a track is old when it lies on a track of `inp` of the same
/// net, layer and width (collinear, within its extent: canonical splits and merges of input tracks are old), a via
/// when `inp` has a via of the net at the same place.
pub fn new_copper(inp: &Model, out: &Model) -> (Vec<bool>, Vec<bool>) {
    let mut by: BTreeMap<(&str, &str), Vec<&Track>> = BTreeMap::new();
    for t in &inp.tracks {
        by.entry((t.net.as_str(), t.layer.as_str())).or_default().push(t);
    }
    let on = |t: &Track, o: &Track| (t.w - o.w).abs() < 1e-6 && pseg(t.a, o.a, o.b) < 1e-5 && pseg(t.b, o.a, o.b) < 1e-5 && t.mid.is_none() == o.mid.is_none();
    let nt: Vec<bool> = out.tracks.iter().map(|t| !by.get(&(t.net.as_str(), t.layer.as_str())).map(|v| v.iter().any(|o| on(t, o))).unwrap_or(false)).collect();
    let key = |v: &Via| (v.net.clone(), (v.x * 1e5).round() as i64, (v.y * 1e5).round() as i64);
    let old: BTreeSet<(String, i64, i64)> = inp.vias.iter().map(key).collect();
    let nv: Vec<bool> = out.vias.iter().map(|v| !old.contains(&key(v))).collect();
    (nt, nv)
}

impl Stage for PruneStubs2 {
    fn name(&self) -> &str {
        "prune-stubs2"
    }
    fn kind(&self) -> Kind {
        Kind::Post
    }
    fn run(&self, b: &Board, ctx: &Ctx) -> anyhow::Result<Board> {
        Ok(prune_board(b, ctx, Scope::Dangling, None, "prune-stubs2"))
    }
}

impl Stage for PruneScoped {
    fn name(&self) -> &str {
        &self.name
    }
    fn kind(&self) -> Kind {
        self.inner.kind()
    }
    fn run(&self, b: &Board, ctx: &Ctx) -> anyhow::Result<Board> {
        let out = self.inner.run(b, ctx)?;
        if out.hash() == b.hash() {
            return Ok(out);
        }
        let (nt, nv) = new_copper(b.model(), out.model());
        let pruned = prune_board(&out, ctx, Scope::New, Some((&nt, &nv)), &self.name);
        // then whatever dangles (new stubs a router left behind are new, old dangling copper too)
        Ok(prune_board(&pruned, ctx, Scope::Dangling, None, &self.name))
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::zoo::stages::escape_flow::EscapeFlow;
    use crate::zoo::stages::pattern_fanout::{tests::bga, PatternFanout};

    fn trk(net: &str, a: P, b: P) -> Track {
        Track { net: net.into(), layer: "F.Cu".into(), a, b, w: 0.15, locked: false, uuid: None, mid: None }
    }

    #[test]
    fn dangling_chains_go_bridges_stay() {
        let b = Board::new(bga(6, 1.0, 0.0, false));
        let ctx = Ctx::plain(0);
        let fan = PatternFanout::dogbone().run(&b, &ctx).unwrap();
        assert!(!fan.model().tracks.is_empty());
        // nothing continues: all fan-out copper goes
        let pr = PruneStubs2.run(&fan, &ctx).unwrap();
        assert_eq!((pr.model().tracks.len(), pr.model().vias.len()), (0, 0));
        // untagged stubs (uuid gone, split in the middle by the canonical form) go as well
        let split = fan.with_model(|m| {
            let t = m.tracks[0].clone();
            let mid = ((t.a.0 + t.b.0) / 2.0, (t.a.1 + t.b.1) / 2.0);
            m.tracks[0].b = mid;
            m.tracks[0].uuid = None;
            m.tracks.push(Track { a: mid, uuid: None, ..t });
            for t in m.tracks.iter_mut() {
                t.uuid = Some("other".into());
            }
        });
        let pr = PruneStubs2.run(&split, &ctx).unwrap();
        assert_eq!((pr.model().tracks.len(), pr.model().vias.len()), (0, 0));
    }

    #[test]
    fn connected_copper_is_kept() {
        // a two-pad net joined by a track, plus a dangling spur on it and a T-junction track
        let mut m = crate::zoo::fixtures::two_nets();
        let p: Vec<(String, P)> = m.footprints.iter().flat_map(|f| f.pads.iter().map(|p| (p.net.clone(), (p.x, p.y)))).collect();
        let n = "SIG1".to_string();
        let a = p.iter().find(|x| x.0 == n).unwrap().1;
        let bpos = p.iter().find(|x| x.0 == n && x.1 != a).unwrap().1;
        m.tracks = vec![trk(&n, a, bpos)];
        let mid = ((a.0 + bpos.0) / 2.0, (a.1 + bpos.1) / 2.0);
        m.tracks.push(trk(&n, mid, (mid.0, mid.1 + 2.0)));
        let b = Board::new(m);
        let ctx = Ctx::plain(0);
        let before = score::fast(&b, &ctx).unrouted;
        let pr = PruneStubs2.run(&b, &ctx).unwrap();
        assert_eq!(score::fast(&pr, &ctx).unrouted, before);
        // the spur is gone, the joining track (re-merged by the canonical form) stays
        let far = (mid.0, mid.1 + 2.0);
        assert!(pr.model().tracks.iter().all(|t| dist(t.a, far) > 1e-6 && dist(t.b, far) > 1e-6));
        assert!(pr.model().tracks.iter().any(|t| t.net == n));
    }

    #[test]
    fn via_on_one_layer_goes_and_tails_are_trimmed() {
        // SIG1 joined on F.Cu, plus a via in one of its pads (joins nothing across layers) and a stub from the other
        // pad that runs past the point where a second joining track ends on it
        let mut m = crate::zoo::fixtures::two_nets();
        let p: Vec<(String, P)> = m.footprints.iter().flat_map(|f| f.pads.iter().map(|p| (p.net.clone(), (p.x, p.y)))).collect();
        let a = p.iter().find(|x| x.0 == "SIG1").unwrap().1;
        let b = p.iter().find(|x| x.0 == "SIG1" && x.1 != a).unwrap().1;
        // stub from b straight up 3 mm; the joining track from a goes up 1.5 mm, then across to the stub's middle
        let top = (b.0, b.1 - 3.0);
        let j = (b.0, b.1 - 1.5);
        m.tracks = vec![trk("SIG1", b, top), trk("SIG1", a, (a.0, j.1)), trk("SIG1", (a.0, j.1), (j.0 - 0.01, j.1))];
        m.vias = vec![Via { net: "SIG1".into(), x: a.0, y: a.1, d: 0.6, drill: 0.3, kind: "through".into(), top: "F.Cu".into(), bot: "B.Cu".into(), locked: false, uuid: None }];
        let b0 = Board::new(m);
        let ctx = Ctx::plain(0);
        assert_eq!(score::fast(&b0, &ctx).unrouted, 0);
        let pr = PruneStubs2.run(&b0, &ctx).unwrap();
        assert_eq!(score::fast(&pr, &ctx).unrouted, 0);
        assert_eq!(pr.model().vias.len(), 0, "the via in the pad goes");
        // nothing reaches above the junction any more
        let ymin = pr.model().tracks.iter().flat_map(|t| [t.a.1, t.b.1]).fold(f64::INFINITY, f64::min);
        assert!(ymin > top.1 + 1.0, "tail not trimmed: {ymin}");
    }

    #[test]
    fn short_jog_inside_its_neighbour_goes() {
        // SIG1 joined; at the corner (c) a 0.06 mm tail of the same width points away, inside the corner's copper
        let mut m = crate::zoo::fixtures::two_nets();
        let p: Vec<(String, P)> = m.footprints.iter().flat_map(|f| f.pads.iter().map(|p| (p.net.clone(), (p.x, p.y)))).collect();
        let a = p.iter().find(|x| x.0 == "SIG1").unwrap().1;
        let b = p.iter().find(|x| x.0 == "SIG1" && x.1 != a).unwrap().1;
        let c = (a.0, a.1 - 3.0);
        m.tracks = vec![trk("SIG1", a, c), trk("SIG1", c, (b.0, c.1)), trk("SIG1", (b.0, c.1), b), trk("SIG1", c, (c.0 - 0.042, c.1 - 0.042))];
        let b0 = Board::new(m);
        let ctx = Ctx::plain(0);
        let pr = PruneStubs2.run(&b0, &ctx).unwrap();
        assert_eq!(score::fast(&pr, &ctx).unrouted, 0);
        assert!(pr.model().tracks.iter().all(|t| t.a.1 > c.1 - 0.02 && t.b.1 > c.1 - 0.02), "tail kept");
    }

    #[test]
    fn bridging_via_becomes_a_track() {
        // SIG1: the joining track ends inside a via in pad a but outside the pad itself
        let mut m = crate::zoo::fixtures::two_nets();
        let p: Vec<(String, P)> = m.footprints.iter().flat_map(|f| f.pads.iter().map(|p| (p.net.clone(), (p.x, p.y)))).collect();
        let a = p.iter().find(|x| x.0 == "SIG1").unwrap().1;
        let b = p.iter().find(|x| x.0 == "SIG1" && x.1 != a).unwrap().1;
        // pad a is 0.8 x 0.95; the via (d 1.4) reaches 0.7 around its centre; the track ends 0.6 above the centre
        let e = (a.0, a.1 - 0.6);
        m.tracks = vec![trk("SIG1", e, (a.0, a.1 - 3.0)), trk("SIG1", (a.0, a.1 - 3.0), (b.0, a.1 - 3.0)), trk("SIG1", (b.0, a.1 - 3.0), b)];
        m.vias = vec![Via { net: "SIG1".into(), x: a.0, y: a.1, d: 1.4, drill: 0.6, kind: "through".into(), top: "F.Cu".into(), bot: "B.Cu".into(), locked: false, uuid: None }];
        let b0 = Board::new(m);
        let ctx = Ctx::plain(0);
        assert_eq!(score::fast(&b0, &ctx).unrouted, 0);
        let pr = PruneStubs2.run(&b0, &ctx).unwrap();
        assert_eq!(score::fast(&pr, &ctx).unrouted, 0);
        assert_eq!(pr.model().vias.len(), 0);
        let (_, ev) = crate::zoo::guard::legality(&b0, &pr, &ctx.rules(&pr));
        assert!(ev.is_empty());
    }

    #[test]
    fn scoped_prunes_only_new_copper() {
        let b = Board::new(bga(5, 1.0, 0.0, false));
        let ctx = Ctx::plain(0);
        let s = PruneScoped { name: "t".into(), inner: Arc::new(EscapeFlow::default()) };
        let out = s.run(&b, &ctx).unwrap();
        assert_eq!(out.model().tracks.len(), 0);
        let (nt, _) = new_copper(b.model(), b.model());
        assert!(nt.iter().all(|x| !x));
    }

    /// SIG1 pads of `two_nets`: R1.2 at (10.825, 10), R2.1 at (19.175, 10) (0.8 x 0.95, F.Cu).
    fn sig1_pads(m: &Model) -> (P, P) {
        let p: Vec<(String, P)> = m.footprints.iter().flat_map(|f| f.pads.iter().map(|p| (p.net.clone(), (p.x, p.y)))).collect();
        let a = p.iter().find(|x| x.0 == "SIG1").unwrap().1;
        let b = p.iter().find(|x| x.0 == "SIG1" && x.1 != a).unwrap().1;
        if a.0 < b.0 { (a, b) } else { (b, a) }
    }

    fn xmin(b: &Board) -> f64 {
        b.model().tracks.iter().flat_map(|t| [t.a.0, t.b.0]).fold(f64::INFINITY, f64::min)
    }

    #[test]
    fn tail_through_a_pad_is_trimmed() {
        // P1c-1 (glasgow Z1): one track from pad R2.1 runs through pad R1.2 and 0.6 mm past it; neither end of the
        // track lies in R1.2 (its anchor lies in the track), so the old trim gave up and the tail stayed
        let mut m = crate::zoo::fixtures::two_nets();
        let (p1, p2) = sig1_pads(&m);
        m.tracks = vec![trk("SIG1", p2, (p1.0 - 0.6, p1.1))];
        let b0 = Board::new(m);
        let ctx = Ctx::plain(0);
        assert_eq!(score::fast(&b0, &ctx).unrouted, 0);
        let pr = PruneStubs2.run(&b0, &ctx).unwrap();
        assert_eq!(score::fast(&pr, &ctx).unrouted, 0, "unrouted unchanged");
        assert_eq!(pr.model().tracks.len(), 1);
        // the free end now lies in R1.2 (at its centre), nothing reaches past the pad
        assert!((xmin(&pr) - p1.0).abs() < 1e-3, "tail not trimmed: {}", xmin(&pr));
        let (_, ev) = crate::zoo::guard::legality(&b0, &pr, &ctx.rules(&pr));
        assert!(ev.is_empty());
    }

    #[test]
    fn tail_through_two_pads_both_ends_trimmed() {
        // both ends free: the track crosses both pads with a tail on each side; it is cut back to the two anchors
        let mut m = crate::zoo::fixtures::two_nets();
        let (p1, p2) = sig1_pads(&m);
        m.tracks = vec![trk("SIG1", (p1.0 - 0.6, p1.1), (p2.0 + 0.6, p2.1))];
        let b0 = Board::new(m);
        let ctx = Ctx::plain(0);
        let pr = PruneStubs2.run(&b0, &ctx).unwrap();
        assert_eq!(score::fast(&pr, &ctx).unrouted, 0);
        let t = &pr.model().tracks[0];
        let (lo, hi) = (t.a.0.min(t.b.0), t.a.0.max(t.b.0));
        assert!((lo - p1.0).abs() < 1e-3 && (hi - p2.0).abs() < 1e-3, "{lo} {hi}");
    }

    #[test]
    fn tail_past_a_via_is_trimmed() {
        // F.Cu: R1.2 -> 1 mm past a via at x = 14; the via joins a B.Cu track to a via in pad R2.1
        let mut m = crate::zoo::fixtures::two_nets();
        let (p1, p2) = sig1_pads(&m);
        let v = |x: f64| Via { net: "SIG1".into(), x, y: p1.1, d: 0.6, drill: 0.3, kind: "through".into(), top: "F.Cu".into(), bot: "B.Cu".into(), locked: false, uuid: None };
        m.tracks = vec![trk("SIG1", p1, (15.0, p1.1)), Track { layer: "B.Cu".into(), ..trk("SIG1", (14.0, p1.1), p2) }];
        m.vias = vec![v(14.0), v(p2.0)];
        let b0 = Board::new(m);
        let ctx = Ctx::plain(0);
        assert_eq!(score::fast(&b0, &ctx).unrouted, 0);
        let pr = PruneStubs2.run(&b0, &ctx).unwrap();
        assert_eq!(score::fast(&pr, &ctx).unrouted, 0);
        let xmax = pr.model().tracks.iter().filter(|t| t.layer == "F.Cu").flat_map(|t| [t.a.0, t.b.0]).fold(f64::NEG_INFINITY, f64::max);
        assert!((xmax - 14.0).abs() < 1e-3, "tail past the via kept: {xmax}");
        assert_eq!(pr.model().vias.len(), 2);
    }

    #[test]
    fn tail_from_a_fill_through_a_pad_is_trimmed() {
        // a SIG1 fill on F.Cu around R2.1 holds one end; the track runs through R1.2 with a tail past it
        let mut m = crate::zoo::fixtures::two_nets();
        let (p1, p2) = sig1_pads(&m);
        let z: crate::model::Zone = serde_json::from_value(serde_json::json!({"net": "SIG1", "layers": ["F.Cu"], "name": "S",
            "outline": [{"outer": [[17.5, 9.0], [19.6, 9.0], [19.6, 11.0], [17.5, 11.0]]}],
            "fills": {"F.Cu": [{"outer": [[17.5, 9.0], [19.6, 9.0], [19.6, 11.0], [17.5, 11.0]], "holes": []}]}}))
        .unwrap();
        m.zones = vec![z];
        m.tracks = vec![trk("SIG1", (18.0, p2.1), (p1.0 - 0.6, p1.1))];
        let b0 = Board::new(m);
        let ctx = Ctx::plain(0);
        assert_eq!(score::fast(&b0, &ctx).unrouted, 0);
        let pr = PruneStubs2.run(&b0, &ctx).unwrap();
        assert_eq!(score::fast(&pr, &ctx).unrouted, 0);
        assert!((xmin(&pr) - p1.0).abs() < 1e-3, "tail not trimmed: {}", xmin(&pr));
        let xmax = pr.model().tracks.iter().flat_map(|t| [t.a.0, t.b.0]).fold(f64::NEG_INFINITY, f64::max);
        assert!((xmax - 18.0).abs() < 1e-6, "the end in the fill stays");
    }

    #[test]
    fn tail_with_no_contact_inside_goes() {
        // one contact (the pad it starts in): removal, not trim (unchanged)
        let mut m = crate::zoo::fixtures::two_nets();
        let (p1, _) = sig1_pads(&m);
        m.tracks = vec![trk("SIG1", p1, (p1.0, p1.1 - 2.0))];
        let b0 = Board::new(m);
        let ctx = Ctx::plain(0);
        let pr = PruneStubs2.run(&b0, &ctx).unwrap();
        assert_eq!(pr.model().tracks.len(), 0);
        assert_eq!(score::fast(&pr, &ctx).unrouted, score::fast(&b0, &ctx).unrouted);
    }

    #[test]
    fn contact_interval_points() {
        let pad = Item { shape: Shape::Poly(vec![(-0.4, -0.5), (0.4, -0.5), (0.4, 0.5), (-0.4, 0.5)], vec![]), r: 0.0, net: "N".into(), layer: Some(0), kind: OKind::Pad, refd: "R1".into(), tag: None, clr: None };
        // the track runs through the pad: its centre's projection
        assert_eq!(contact_interval(&pad, (-2.0, 0.0), (2.0, 0.0)), Some((0.5, 0.5)));
        // the pad holds an end: that end
        assert_eq!(contact_interval(&pad, (0.1, 0.0), (2.0, 0.0)), Some((0.0, 0.0)));
        assert_eq!(contact_interval(&pad, (2.0, 0.0), (0.1, 0.0)), Some((1.0, 1.0)));
        // a track grazing the pad (its centre line misses the pad copper): no trim point
        assert_eq!(contact_interval(&pad, (-2.0, 0.6), (2.0, 0.6)), None);
        // a fill holding neither end is no contact
        let fill = Item { refd: "zone".into(), kind: OKind::Track, ..pad.clone() };
        assert_eq!(contact_interval(&fill, (-2.0, 0.0), (2.0, 0.0)), None);
        // a via: its centre's projection
        let via = Item { shape: Shape::Point((1.0, 0.3)), r: 0.3, kind: OKind::Via, refd: String::new(), ..pad };
        assert_eq!(contact_interval(&via, (-2.0, 0.0), (2.0, 0.0)), Some((0.75, 0.75)));
    }
}
