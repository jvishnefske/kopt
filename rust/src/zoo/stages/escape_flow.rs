//! `escape-flow` (Pre): escape routing of dense array / ring packages by min-cost flow (`zoo::ir::escape`), realised
//! as real copper; `prune-stubs` (Post): removes the escape copper the router did not use.
//!
//! `escape-flow`: for every detected package with pads that need escape, solve the package's min-cost max-flow
//! (`zoo::ir::flow`, successive shortest paths), decompose the flow into paths and realise each path: pad ->
//! [through via, in the pad or dog-bone] -> lane tracks at the package's neck-down width -> an exit stub that ends
//! just outside the package on the router's grid (on the layer the flow chose). Every path is checked exactly
//! (`check_new_copper`) against the board's copper on its own, then all kept paths together (conflicting nets are
//! dropped by greedy conflict degree, as the arena's legality guard does). A stub that ends in free space is same-net
//! copper the router continues from (its terminal cells). The board is returned only when the fast unrouted count
//! did not increase. New copper carries uuids derived from its content and the tag `escape-flow`
//! ([`tag_track`], [`tag_via`]), so `prune-stubs` recognises it later from the board alone.
//!
//! `prune-stubs`: removes tagged escape tracks / vias whose contacts (copper of their net they overlap on a shared
//! layer: pads, tracks, vias, own-net zone fills) stay connected without them, one at a time to a fixpoint, i.e.
//! dangling stubs and vias in a pad that nothing continues from; the result is kept only if the fast unrouted count
//! does not increase. A tagged track that the canonical form has
//! split or merged (another track ending on its middle) loses the tag and is left alone.
//!
//! Algorithms: `escape-then-pathfinder` (escape-flow, pathfinder-v1, complete, prune-stubs, tidy) and the same flow
//! without the escape stage, `pathfinder-complete`, as its control.

use std::collections::{BTreeMap, BTreeSet};

use crate::geom::{dist, merge_collinear, Shape, P};
use crate::model::{Model, Track, Via};
use crate::obstacles::{check_new_copper, pad_items, track_shape, via_layers, Item, Kind as OKind, NetRoute, NewVia, Obstacles, Reason, Routes, Seg};
#[cfg_attr(not(feature = "zoo-research"), allow(unused_imports))]
use crate::zoo::algos::pathfinder_v1::PathfinderV1;
use crate::route::conn::touches;
use crate::zoo::apply::iu;
use crate::zoo::canon::{content_uuid, nm};
use crate::zoo::ir::escape::{Escape, EscapeParams, Problem};
use crate::zoo::ir::flow::INF;
use crate::zoo::ir::obstacles::ObsParams;
use crate::zoo::registry::Registry;
#[cfg_attr(not(feature = "zoo-research"), allow(unused_imports))]
use crate::zoo::stages::complete::Complete;
#[cfg_attr(not(feature = "zoo-research"), allow(unused_imports))]
use crate::zoo::stages::tidy::Tidy;
#[cfg_attr(not(feature = "zoo-research"), allow(unused_imports))]
use crate::zoo::{score, Board, Ctx, Kind, Pipeline, Stage};

const TAG: &str = "escape-flow";
/// budget charge granularity of the flow solver
const CHUNK: u64 = 256;

fn tkey(t: &Track) -> String {
    let (a, b) = ((nm(t.a.0), nm(t.a.1)), (nm(t.b.0), nm(t.b.1)));
    let (a, b) = if b < a { (b, a) } else { (a, b) };
    format!("{}|{}|{:?}|{:?}|{}", t.net, t.layer, a, b, nm(t.w))
}

/// The content uuid of an escape track (orientation independent).
pub fn tag_track(t: &Track) -> String {
    content_uuid(TAG, &tkey(t))
}

pub fn tag_via(v: &Via) -> String {
    content_uuid(TAG, &format!("via|{}|{}|{}|{}|{}|{}|{}", v.net, nm(v.x), nm(v.y), nm(v.d), nm(v.drill), v.top, v.bot))
}

pub fn is_escape_track(t: &Track) -> bool {
    t.uuid.as_deref() == Some(tag_track(t).as_str())
}

pub fn is_escape_via(v: &Via) -> bool {
    v.uuid.as_deref() == Some(tag_via(v).as_str())
}

#[derive(Default)]
pub struct EscapeFlow {
    pub params: EscapeParams,
}

pub struct PruneStubs;

pub fn register(r: &mut Registry) {
    r.stage(EscapeFlow::default(), "escape routing of BGA / QFN packages detected from the board: min-cost flow over lanes, vias, exit slots; neck-down stubs to just outside the package");
    r.stage(PruneStubs, "remove escape-flow stubs and vias the router did not continue from");
    #[cfg(feature = "zoo-research")]
    r.algo(
        Pipeline::new("escape-then-pathfinder", Kind::Route).then(EscapeFlow::default(), 0).then(PathfinderV1::default(), 3).then(Complete::default(), 1).then(PruneStubs, 0).then(Tidy, 0),
        "escape-flow, then pathfinder-v1, complete, prune-stubs, tidy",
    );
    #[cfg(feature = "zoo-research")]
    r.algo(Pipeline::new("pathfinder-complete", Kind::Route).then(PathfinderV1::default(), 3).then(Complete::default(), 1).then(Tidy, 0), "pathfinder-v1, complete, tidy (control of escape-then-pathfinder)");
}

/// One realised flow unit: the copper of one pad's escape.
#[derive(Clone, Debug)]
pub struct Unit {
    pub net: String,
    pub route: NetRoute,
}

/// Realise the flow paths of a solved problem (`g` carries the flow) as copper, one unit per path.
pub fn realise(pr: &Problem, g: &crate::zoo::ir::flow::Network, rules: &crate::rules::Rules) -> Vec<Unit> {
    let by_arc: BTreeMap<usize, usize> = pr.demands.iter().enumerate().map(|(i, d)| (d.arc, i)).collect();
    let mut out = vec![];
    for path in g.decompose(pr.s, pr.t) {
        let Some(&di) = path.arcs.first().and_then(|e| by_arc.get(e)) else { continue };
        let net = pr.demands[di].net.clone();
        let w = iu(pr.width(rules, &net));
        let mut polys: Vec<(String, Vec<P>)> = vec![];
        let mut vias: Vec<NewVia> = vec![];
        for &e in &path.arcs {
            let Some(ag) = pr.arc_geo(e) else { continue };
            if let Some(l) = &ag.layer {
                let pts: Vec<P> = ag.pts.iter().map(|p| (iu(p.0), iu(p.1))).collect();
                match polys.last_mut() {
                    Some((pl, v)) if pl == l && v.last().map(|q| dist(*q, pts[0]) < 1e-9).unwrap_or(false) => v.extend_from_slice(&pts[1..]),
                    _ => polys.push((l.clone(), pts)),
                }
            }
            if let Some((p, d, dr)) = ag.via {
                vias.push(NewVia { xy: (iu(p.0), iu(p.1)), d: iu(d), drill: iu(dr), layers: None });
            }
        }
        let mut segs = vec![];
        for (l, v) in polys {
            let v = merge_collinear(&v);
            for s in v.windows(2) {
                if dist(s[0], s[1]) > 1e-9 {
                    segs.push(Seg { layer: l.clone(), a: s[0], b: s[1], w });
                }
            }
        }
        if segs.is_empty() && vias.is_empty() {
            continue;
        }
        out.push(Unit { net, route: NetRoute { segs, vias } });
    }
    out
}

/// Keep the units that are legal: each on its own against the board, then together (greedy drop of the net with the
/// most conflicts with other new copper). Returns the kept routes by net and the number of dropped units.
pub fn legalise(obs: &Obstacles, rules: &crate::rules::Rules, units: Vec<Unit>) -> (Routes, usize) {
    let n0 = units.len();
    let alone: Vec<bool> = units.iter().map(|u| check_new_copper(obs, &[(u.net.clone(), u.route.clone())].into_iter().collect(), rules).is_empty()).collect();
    let mut rt: Routes = BTreeMap::new();
    let mut per: BTreeMap<String, usize> = BTreeMap::new();
    for (u, ok) in units.into_iter().zip(alone) {
        if ok {
            *per.entry(u.net.clone()).or_default() += 1;
            let r = rt.entry(u.net).or_default();
            r.segs.extend(u.route.segs);
            r.vias.extend(u.route.vias);
        }
    }
    for _ in 0..rt.len() + 1 {
        let bad = check_new_copper(obs, &rt, rules);
        if bad.is_empty() {
            break;
        }
        // the net with the most violations goes first (ties: the first name)
        let worst = bad.iter().map(|(n, rs)| (rs.iter().filter(|r| !matches!(r, Reason::PadVias { .. })).count(), n.clone())).max_by(|a, b| a.0.cmp(&b.0).then(b.1.cmp(&a.1))).map(|x| x.1);
        match worst {
            Some(n) => {
                rt.remove(&n);
                per.remove(&n);
            }
            None => break,
        }
    }
    let kept: usize = per.values().sum();
    (rt, n0 - kept)
}

/// The board with `routes` added as tagged copper (through vias).
pub fn with_copper(b: &Board, routes: &Routes) -> Board {
    let cu = b.model().layer_names();
    let (top, bot) = (cu.first().cloned().unwrap_or_default(), cu.last().cloned().unwrap_or_default());
    b.with_model(|m| {
        for (net, r) in routes {
            for s in &r.segs {
                let mut t = Track { net: net.clone(), layer: s.layer.clone(), a: s.a, b: s.b, w: s.w, locked: false, uuid: None, mid: None };
                if nm(t.b.0) < nm(t.a.0) || (nm(t.b.0) == nm(t.a.0) && nm(t.b.1) < nm(t.a.1)) {
                    std::mem::swap(&mut t.a, &mut t.b);
                }
                t.uuid = Some(tag_track(&t));
                m.tracks.push(t);
            }
            for v in &r.vias {
                let mut nv = Via { net: net.clone(), x: v.xy.0, y: v.xy.1, d: v.d, drill: v.drill, kind: "through".into(), top: top.clone(), bot: bot.clone(), locked: false, uuid: None };
                nv.uuid = Some(tag_via(&nv));
                m.vias.push(nv);
            }
        }
    })
}

impl Stage for EscapeFlow {
    fn name(&self) -> &str {
        "escape-flow"
    }
    fn kind(&self) -> Kind {
        Kind::Pre
    }
    fn run(&self, b: &Board, ctx: &Ctx) -> anyhow::Result<Board> {
        let m = b.model();
        if m.footprints.is_empty() || m.nets.is_empty() {
            return Ok(b.clone());
        }
        // detection + network (unmetered IR): one unit per footprint pad first, then the exact checks it did
        let pads: u64 = m.footprints.iter().map(|f| f.pads.len() as u64).sum();
        if ctx.budget.remaining() < pads.max(1) || !ctx.budget.spend(pads.max(1)) {
            return Ok(b.clone());
        }
        let esc = ctx.ir::<Escape>(b, &self.params);
        if esc.problems.is_empty() {
            return Ok(b.clone());
        }
        if ctx.budget.remaining() < esc.work.max(1) || !ctx.budget.spend(esc.work.max(1)) {
            return Ok(b.clone());
        }
        let rules = ctx.rules(b);
        let mut units = vec![];
        let mut stats = vec![];
        for pr in &esc.problems {
            let mut g = pr.g.clone();
            let mut pending = 0u64;
            let mut alive = true;
            let res = g.min_cost_flow(pr.s, pr.t, INF, &mut |n| {
                pending += n;
                if pending >= CHUNK {
                    alive = ctx.budget.spend(pending);
                    pending = 0;
                }
                alive
            });
            if pending > 0 {
                ctx.budget.spend(pending);
            }
            let us = realise(pr, &g, &rules);
            stats.push(serde_json::json!({"ref": esc.packages[pr.pkg].reference, "demands": pr.demands.len(), "flow": res.flow, "complete": res.complete, "lanes": [pr.lanes.0, pr.lanes.1], "w": pr.w, "slots": pr.slots, "nodes": pr.nodes}));
            units.extend(us);
            if !alive {
                break;
            }
        }
        if units.is_empty() {
            return Ok(b.clone());
        }
        if !ctx.budget.spend(units.len() as u64) {
            return Ok(b.clone());
        }
        let obs = ctx.ir::<Obstacles>(b, &ObsParams::default());
        let n_units = units.len();
        let (routes, dropped) = legalise(&obs, &rules, units);
        ctx.event("escape-flow", "solve", serde_json::json!({"packages": stats, "units": n_units, "dropped": dropped, "nets": routes.len()}));
        if routes.is_empty() {
            return Ok(b.clone());
        }
        let out = with_copper(b, &routes);
        let (s0, s1) = (score::fast(b, ctx), score::fast(&out, ctx));
        if s1.unrouted > s0.unrouted {
            ctx.event("escape-flow", "rejected", serde_json::json!({"before": s0.unrouted, "after": s1.unrouted}));
            return Ok(b.clone());
        }
        Ok(out)
    }
}

/// Copper items of one net for the prune test: (layers, item, escape item: Some((is_track, index))).
type PItem = (Vec<usize>, Item, Option<(bool, usize)>);

fn net_items(m: &Model, net: &str, cu: &[String]) -> Vec<PItem> {
    let mut v: Vec<PItem> = vec![];
    let mk = |shape: Shape, r: f64, kind: OKind, refd: &str| Item { shape, r, net: net.to_string(), layer: None, kind, refd: refd.to_string(), tag: None, clr: None };
    for fp in &m.footprints {
        for p in fp.pads.iter().filter(|p| p.net == net) {
            for it in pad_items(fp, p, cu) {
                if let (false, Some(l)) = (it.kind == OKind::Hole, it.layer) {
                    v.push((vec![l], it, None));
                }
            }
        }
    }
    for z in m.zones.iter().filter(|z| z.net == net) {
        for (l, ps) in &z.fills {
            if let Some(li) = cu.iter().position(|x| x == l) {
                for p in ps.iter().filter(|p| p.outer.len() >= 3) {
                    v.push((vec![li], mk(Shape::Poly(p.outer.clone(), p.holes.clone()), 0.0, OKind::Track, "zone"), None));
                }
            }
        }
    }
    for (i, t) in m.tracks.iter().enumerate().filter(|(_, t)| t.net == net) {
        if let Some(li) = cu.iter().position(|x| *x == t.layer) {
            v.push((vec![li], mk(track_shape(t), t.w / 2.0, OKind::Track, ""), is_escape_track(t).then_some((true, i))));
        }
    }
    for (i, x) in m.vias.iter().enumerate().filter(|(_, x)| x.net == net) {
        v.push((via_layers(cu, &x.top, &x.bot), mk(Shape::Point((x.x, x.y)), x.d / 2.0, OKind::Via, ""), is_escape_via(x).then_some((false, i))));
    }
    v
}

/// nets with more copper items than this are left alone by the prune (quadratic test)
const PRUNE_CAP: usize = 3000;

/// Escape copper that nothing continues from (see the module doc): an escape track / via is removed when the copper
/// it touches stays connected without it (touch = shared layer and KiCad's anchor rule, `conn::touches`), one item at a time, to a
/// fixpoint. Returns the keep flags of tracks and vias and the work done.
pub fn prune(m: &Model) -> (Vec<bool>, Vec<bool>, usize) {
    let cu = m.layer_names();
    let mut tk = vec![true; m.tracks.len()];
    let mut vk = vec![true; m.vias.len()];
    let nets: BTreeSet<&str> = m.tracks.iter().filter(|t| is_escape_track(t)).map(|t| t.net.as_str()).chain(m.vias.iter().filter(|v| is_escape_via(v)).map(|v| v.net.as_str())).collect();
    let mut work = 0usize;
    for net in nets {
        let items = net_items(m, net, &cu);
        let n = items.len();
        if n > PRUNE_CAP {
            continue;
        }
        work += n * n;
        let mut adj: Vec<Vec<usize>> = vec![vec![]; n];
        for i in 0..n {
            for j in i + 1..n {
                let (a, b) = (&items[i], &items[j]);
                if a.0.iter().any(|l| b.0.contains(l)) && touches(&a.1, &b.1) {
                    adj[i].push(j);
                    adj[j].push(i);
                }
            }
        }
        let mut alive = vec![true; n];
        loop {
            let mut changed = false;
            for x in (0..n).filter(|&x| items[x].2.is_some()) {
                if !alive[x] {
                    continue;
                }
                let cs: Vec<usize> = adj[x].iter().cloned().filter(|&j| alive[j]).collect();
                let removable = if cs.len() <= 1 {
                    true
                } else {
                    // are the contacts connected without x?
                    let mut seen = vec![false; n];
                    seen[x] = true;
                    seen[cs[0]] = true;
                    let mut st = vec![cs[0]];
                    while let Some(u) = st.pop() {
                        work += adj[u].len();
                        for &v in &adj[u] {
                            if alive[v] && !seen[v] {
                                seen[v] = true;
                                st.push(v);
                            }
                        }
                    }
                    cs.iter().all(|&c| seen[c])
                };
                if removable {
                    alive[x] = false;
                    changed = true;
                    match items[x].2 {
                        Some((true, i)) => tk[i] = false,
                        Some((false, i)) => vk[i] = false,
                        None => {}
                    }
                }
            }
            if !changed {
                break;
            }
        }
    }
    (tk, vk, work)
}

impl Stage for PruneStubs {
    fn name(&self) -> &str {
        "prune-stubs"
    }
    fn kind(&self) -> Kind {
        Kind::Post
    }
    fn run(&self, b: &Board, ctx: &Ctx) -> anyhow::Result<Board> {
        let m = b.model();
        let n = (m.tracks.len() + m.vias.len()) as u64;
        if ctx.budget.remaining() < n.max(1) || !ctx.budget.spend(n.max(1)) {
            return Ok(b.clone());
        }
        let (tk, vk, _) = prune(m);
        if tk.iter().all(|x| *x) && vk.iter().all(|x| *x) {
            return Ok(b.clone());
        }
        let out = b.with_model(|mm| {
            let mut i = 0;
            mm.tracks.retain(|_| {
                i += 1;
                tk[i - 1]
            });
            let mut j = 0;
            mm.vias.retain(|_| {
                j += 1;
                vk[j - 1]
            });
        });
        let (s0, s1) = (score::fast(b, ctx), score::fast(&out, ctx));
        if s1.unrouted > s0.unrouted {
            return Ok(b.clone());
        }
        ctx.event("prune-stubs", "prune", serde_json::json!({"tracks": tk.iter().filter(|x| !**x).count(), "vias": vk.iter().filter(|x| !**x).count()}));
        Ok(out)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::zoo::guard;
    use crate::zoo::ir::escape::tests::{bga_board, qfn_board};

    fn run_stage(s: &dyn Stage, b: &Board) -> Board {
        s.run(b, &Ctx::plain(0)).unwrap()
    }

    #[test]
    fn realised_copper_is_legal_and_never_worse() {
        for (name, m) in [("bga5", bga_board(5, &|_, _| true, true)), ("bga5-novia", bga_board(5, &|_, _| true, false)), ("dep7", bga_board(7, &|i, j| !((2..=4).contains(&i) && (2..=4).contains(&j)), true)), ("qfn", qfn_board(6, 90.0))] {
            let b = Board::new(m);
            let out = run_stage(&EscapeFlow::default(), &b);
            let ctx = Ctx::plain(0);
            let (_, ev) = guard::legality(&b, &out, &ctx.rules(&out));
            assert!(ev.is_empty(), "{name}: illegal: {ev:?}");
            assert!(out.model().tracks.len() > 0, "{name}: nothing realised");
            assert!(score::fast(&out, &ctx).unrouted <= score::fast(&b, &ctx).unrouted);
            // every escape pad got one unit: each net has new copper starting at its pad centre
            let tagged = out.model().tracks.iter().filter(|t| is_escape_track(t)).count();
            assert_eq!(tagged, out.model().tracks.len(), "{name}: the canonical form kept the tags");
        }
    }

    #[test]
    fn every_escapable_ball_is_realised() {
        // 5 x 5, one layer: the flow says 20; all 20 must become legal copper (one stub chain per net)
        let b = Board::new(bga_board(5, &|_, _| true, false));
        let out = run_stage(&EscapeFlow::default(), &b);
        let nets: BTreeSet<&str> = out.model().tracks.iter().map(|t| t.net.as_str()).collect();
        assert_eq!(nets.len(), 20);
        // with vias: 25 nets, the inner ones with an in-pad via
        let b = Board::new(bga_board(5, &|_, _| true, true));
        let out = run_stage(&EscapeFlow::default(), &b);
        let nets: BTreeSet<&str> = out.model().tracks.iter().map(|t| t.net.as_str()).collect();
        assert_eq!(nets.len(), 25);
        assert!(!out.model().vias.is_empty());
        // stub ends lie on the router grid (pitch 0.2 from 0): the end of each chain away from the package
        let g = 0.2;
        let on = |v: f64| ((v / g) - (v / g).round()).abs() < 1e-6;
        let mut ends: BTreeMap<&str, Vec<P>> = BTreeMap::new();
        for t in &out.model().tracks {
            ends.entry(t.net.as_str()).or_default().extend([t.a, t.b]);
        }
        for (n, pts) in ends {
            let far = pts.iter().cloned().fold((0.0, 0.0), |acc: P, p| if dist(p, (15.0, 15.0)) > dist(acc, (15.0, 15.0)) { p } else { acc });
            assert!(on(far.0) && on(far.1), "{n}: stub end {far:?} off grid");
        }
    }

    #[test]
    fn prune_removes_unused_stubs_only() {
        let b = Board::new(bga_board(5, &|_, _| true, true));
        let out = run_stage(&EscapeFlow::default(), &b);
        assert!(!out.model().tracks.is_empty());
        // nothing continues from the stubs: all escape copper goes
        let pr = run_stage(&PruneStubs, &out);
        assert_eq!((pr.model().tracks.len(), pr.model().vias.len()), (0, 0));
        // a track of the router from one stub end to its header pad keeps that whole chain
        let m = out.model();
        let net = "N0_0";
        let pad = m.footprints.iter().flat_map(|f| f.pads.iter()).find(|p| p.net == net && p.num != "0_0").unwrap();
        let mut ends: Vec<P> = m.tracks.iter().filter(|t| t.net == net).flat_map(|t| [t.a, t.b]).collect();
        ends.sort_by(|a, b| dist(*b, (15.0, 15.0)).partial_cmp(&dist(*a, (15.0, 15.0))).unwrap());
        let far = ends[0];
        // the router's track: straight out of the stub end, around the board edge to the header pad
        let path = [far, (far.0, 1.0), (1.0, 1.0), (1.0, pad.y), (pad.x, pad.y)];
        let joined = out.with_model(|mm| {
            for w in path.windows(2) {
                mm.tracks.push(Track { net: net.into(), layer: "F.Cu".into(), a: w[0], b: w[1], w: 0.2, locked: false, uuid: None, mid: None });
            }
        });
        assert!(!score::fast(&joined, &Ctx::plain(0)).per_net.contains_key(net));
        let pr = run_stage(&PruneStubs, &joined);
        let kept: Vec<&Track> = pr.model().tracks.iter().filter(|t| t.net == net).collect();
        assert_eq!(kept.len(), joined.model().tracks.iter().filter(|t| t.net == net).count());
        assert!(pr.model().tracks.iter().all(|t| t.net == net));
    }

    #[test]
    fn empty_and_unpackaged_boards_are_unchanged() {
        for (_, m) in crate::zoo::fixtures::all() {
            let b = Board::new(m);
            if crate::zoo::ir::escape::detect(b.model()).is_empty() {
                assert_eq!(run_stage(&EscapeFlow::default(), &b).hash(), b.hash());
            }
            assert_eq!(run_stage(&PruneStubs, &b).hash(), b.hash());
        }
    }
}
