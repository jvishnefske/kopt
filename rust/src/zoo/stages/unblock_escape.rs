//! `unblock-escape` (Pre): an array package that is already fanned out but still has open balls (no copper of
//! their net, net incomplete) is often blocked by its own fan-out: earlier stubs and vias sit on the via sites and
//! lanes the open balls need. Per such package:
//!
//! 1. the dog-bone candidates of the open balls (`pattern_fanout::dogbone_cands`: surface exits, quadrant cell vias,
//!    vias in the pad) are checked exactly; for each candidate the copper in its way is read from the obstacle model
//!    (`check_track` / `check_via` conflicts). A candidate is unblockable by ripping when something other than an
//!    unlocked track / via is in the way (a pad, the edge, a keep-out);
//! 2. per open ball the candidate with the fewest blocking nets (then items, then cost) is kept; the union of their
//!    blocking items is the rip set (at most `max_nets` nets per package, balls with the fewest blockers first);
//! 3. the local re-plan is one `zoo::rip::transaction`: the blocking items are removed, then whatever of the
//!    ripped nets dangles (`prune-stubs2`, geometric), so their balls are open too; the joint escape of ripped + open
//!    balls is solved by the flow model (`escape-flow`) and what it leaves by the dog-bone matching
//!    (`dogbone-fanout`); then the ripped and the open signal nets are routed again (the completion router,
//!    everything else fixed). The result is accepted only when every ripped net is at least as connected as
//!    before, more balls of the package have escape copper, and (the transaction's rule) the fast unrouted count of
//!    the board drops; otherwise the input board is kept.
//!
//! A package without open balls or without any fanned-out ball is left to the fan-out stages.

use std::collections::{BTreeMap, BTreeSet};

use crate::obstacles::Kind as OKind;
use crate::zoo::algos::pathfinder_v1::{route_board, RANK};
use crate::zoo::derive;
use crate::zoo::ir::escape::{Package, PkgKind};
use crate::zoo::registry::Registry;
use crate::zoo::rip::transaction;
use crate::zoo::stages::complete::Complete;
use crate::zoo::stages::escape_flow::EscapeFlow;
use crate::zoo::stages::pattern_fanout::{detect_pkgs, dogbone_cands, Env, Geo, PatternFanout};
use crate::zoo::stages::prune_stubs2::{prune_board, Scope};
use crate::zoo::{score, Board, Ctx, Kind, Stage};

pub struct UnblockEscape {
    /// nets ripped at most per package
    pub max_nets: usize,
}

impl Default for UnblockEscape {
    fn default() -> Self {
        UnblockEscape { max_nets: 12 }
    }
}

pub fn register(r: &mut Registry) {
    r.stage(UnblockEscape::default(), "already fanned-out BGA with open balls: rip the fan-out copper on their via sites / lanes, re-plan the joint escape (flow + dog-bone), re-route; kept only if better");
}

/// What blocks one candidate: None = not unblockable by ripping copper; Some(uuids of tracks / vias, their nets).
fn blockers(env: &Env, g: &Geo, locked: &BTreeSet<String>) -> Option<(BTreeSet<String>, BTreeSet<String>)> {
    let mut uu = BTreeSet::new();
    let mut nets = BTreeSet::new();
    let mut note = |it: &crate::obstacles::Item| -> bool {
        match (it.kind, &it.tag) {
            (OKind::Track | OKind::Via | OKind::Hole, Some(t)) if it.refd.is_empty() && !locked.contains(t) => {
                uu.insert(t.clone());
                nets.insert(it.net.clone());
                true
            }
            _ => false,
        }
    };
    for s in &g.segs {
        let (ok, its) = env.obs.check_track(s.a, s.b, s.w, &g.net, &s.layer, &env.rules);
        if !ok {
            if its.is_empty() {
                return None;
            }
            for it in its {
                if !note(it) {
                    return None;
                }
            }
        }
    }
    let all: Vec<usize> = (0..env.obs.layers.len()).collect();
    for v in &g.vias {
        let (ok, its) = env.obs.check_via(v.xy, v.d, v.drill, &g.net, &all, &env.rules);
        if !ok {
            if its.is_empty() {
                return None;
            }
            for it in its {
                if !note(it) {
                    return None;
                }
            }
        }
    }
    Some((uu, nets))
}

/// Balls of `pkg` (indices) with escape copper or a complete net.
fn escaped(b: &Board, ctx: &Ctx, pkg_fp: usize, pads: &[usize], layer: &str) -> usize {
    let env = Env::new(b, ctx);
    let m = b.model();
    let fp = &m.footprints[pkg_fp];
    pads.iter().filter(|&&pi| {
        let p = &fp.pads[pi];
        !p.net.is_empty() && (!env.open.contains(&p.net) || env.pad_has_copper(m, p, layer))
    }).count()
}

fn plan(m: &crate::model::Model, env: &Env, pkg: &Package, max_nets: usize) -> Option<(Vec<String>, BTreeSet<String>, Vec<String>)> {
    let fp = &m.footprints[pkg.fp];
    let open: Vec<usize> = (0..pkg.pads.len()).filter(|&k| env.needs(m, &fp.pads[pkg.pads[k].pad], &pkg.layer)).collect();
    if open.is_empty() {
        return None;
    }
    // an already fanned-out package: some ball has copper of its net
    let fanned = pkg.pads.iter().filter(|q| !q.net.is_empty() && env.pad_has_copper(m, &fp.pads[q.pad], &pkg.layer)).count();
    if fanned == 0 {
        return None;
    }
    let locked: BTreeSet<String> = m.tracks.iter().filter(|t| t.locked).filter_map(|t| t.uuid.clone()).chain(m.vias.iter().filter(|v| v.locked).filter_map(|v| v.uuid.clone())).collect();
    let cands = dogbone_cands(m, env, pkg, &open, 2);
    // per open ball: the cheapest unblocking
    let mut best: BTreeMap<usize, (usize, usize, i64, BTreeSet<String>, BTreeSet<String>)> = BTreeMap::new();
    for c in &cands {
        let Some(g) = c.variants.last() else { continue };
        let Some((uu, nets)) = blockers(env, g, &locked) else { continue };
        if uu.is_empty() {
            // free already: the fan-out stages take it; nothing to rip for this ball
            best.insert(c.pad, (0, 0, c.cost, uu, nets));
            continue;
        }
        let key = (nets.len(), uu.len(), c.cost);
        match best.get(&c.pad) {
            Some(o) if (o.0, o.1, o.2) <= key => {}
            _ => {
                best.insert(c.pad, (key.0, key.1, key.2, uu, nets));
            }
        }
    }
    let mut order: Vec<(usize, usize, i64, usize)> = best.iter().filter(|(_, v)| v.0 > 0).map(|(&k, v)| (v.0, v.1, v.2, k)).collect();
    order.sort();
    let mut rip_u: BTreeSet<String> = BTreeSet::new();
    let mut rip_n: BTreeSet<String> = BTreeSet::new();
    let mut first: BTreeSet<String> = BTreeSet::new();
    for (_, _, _, k) in order {
        let (_, _, _, uu, nets) = &best[&k];
        let merged: BTreeSet<String> = rip_n.union(nets).cloned().collect();
        if merged.len() > max_nets {
            continue;
        }
        rip_n = merged;
        rip_u.extend(uu.iter().cloned());
        first.insert(pkg.pads[open[k]].net.clone());
    }
    if rip_u.is_empty() {
        return None;
    }
    Some((first.into_iter().collect(), rip_u, rip_n.into_iter().collect()))
}

impl Stage for UnblockEscape {
    fn name(&self) -> &str {
        "unblock-escape"
    }
    fn kind(&self) -> Kind {
        Kind::Pre
    }
    fn run(&self, b: &Board, ctx: &Ctx) -> anyhow::Result<Board> {
        let m0 = b.model();
        if m0.footprints.is_empty() || m0.nets.is_empty() || m0.tracks.is_empty() && m0.vias.is_empty() {
            return Ok(b.clone());
        }
        let pads: u64 = m0.footprints.iter().map(|f| f.pads.len() as u64).sum();
        if !ctx.budget.spend(pads.max(1)) {
            return Ok(b.clone());
        }
        let pkgs: Vec<Package> = detect_pkgs(m0).into_iter().filter(|p| p.kind == PkgKind::Array).collect();
        if pkgs.is_empty() {
            return Ok(b.clone());
        }
        let mut cur = b.clone();
        for pkg in pkgs {
            if ctx.budget.exhausted() {
                break;
            }
            let env = Env::new(&cur, ctx);
            let m = cur.model();
            if !env.layers.contains(&pkg.layer) {
                continue;
            }
            // the package as detected on the current board (same footprint index: the canonical form keeps footprints)
            let Some(pkg) = detect_pkgs(m).into_iter().find(|p| p.fp == pkg.fp && p.kind == PkgKind::Array) else { continue };
            let Some((first, rip_u, rip_n)) = plan(m, &env, &pkg, self.max_nets) else { continue };
            let ball_pads: Vec<usize> = pkg.pads.iter().map(|q| q.pad).collect();
            let before_esc = escaped(&cur, ctx, pkg.fp, &ball_pads, &pkg.layer);
            let before_net = score::fast(&cur, ctx).per_net.clone();
            ctx.event("unblock-escape", "plan", serde_json::json!({"ref": pkg.reference, "open_nets": first.len(), "rip_items": rip_u.len(), "rip_nets": rip_n.len(), "escaped": before_esc}));
            let layer = pkg.layer.clone();
            let fpi = pkg.fp;
            let rip_set: BTreeSet<String> = rip_n.iter().cloned().collect();
            let route = move |b0: &Board, ctx: &Ctx, nets: &[String]| -> anyhow::Result<Board> {
                // 1. rip the blocking items, then what dangles of the ripped nets
                let ripped = b0.with_model(|mm| {
                    mm.tracks.retain(|t| !t.uuid.as_ref().map(|u| rip_u.contains(u)).unwrap_or(false));
                    mm.vias.retain(|v| !v.uuid.as_ref().map(|u| rip_u.contains(u)).unwrap_or(false));
                });
                // (only the ripped nets' copper is a prune candidate)
                let (ct, cv): (Vec<bool>, Vec<bool>) = {
                    let m = ripped.model();
                    (m.tracks.iter().map(|t| rip_set.contains(&t.net)).collect(), m.vias.iter().map(|v| rip_set.contains(&v.net)).collect())
                };
                let ripped = prune_board(&ripped, ctx, Scope::Dangling, Some((&ct, &cv)), "unblock-escape");
                // 2. joint escape: flow model, then dog-bone for the rest
                let esc = EscapeFlow::default().run(&ripped, ctx)?;
                let fan = PatternFanout::dogbone().run(&esc, ctx)?;
                // 3. re-route the ripped and open signal nets
                let sig: BTreeSet<String> = derive::signal_nets(fan.model()).into_iter().collect();
                let open_now = score::fast(&fan, ctx);
                let sel: Vec<String> = nets.iter().filter(|n| sig.contains(*n) && open_now.per_net.contains_key(*n)).cloned().collect();
                let routed = if sel.is_empty() { fan } else { route_board(&fan, ctx, &Complete::default().opts, None, Some(sel), RANK, "unblock-escape")? };
                // acceptance: ripped nets as connected as before, more balls escaped
                let after = score::fast(&routed, ctx);
                for n in &rip_set {
                    if after.per_net.get(n).copied().unwrap_or(0) > before_net.get(n).copied().unwrap_or(0) {
                        return Ok(b0.clone());
                    }
                }
                if escaped(&routed, ctx, fpi, &ball_pads, &layer) <= before_esc {
                    return Ok(b0.clone());
                }
                Ok(routed)
            };
            let mut order = first.clone();
            order.extend(rip_n.iter().filter(|n| !first.contains(n)).cloned());
            let next = transaction(&cur, ctx, &order, &[], &route)?;
            ctx.event("unblock-escape", "result", serde_json::json!({"ref": pkg.reference, "kept": next.hash() != cur.hash()}));
            cur = next;
        }
        Ok(cur)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::model::Via;
    use crate::zoo::guard;
    use crate::zoo::stages::pattern_fanout::tests::bga;

    #[test]
    fn rips_a_blocking_fanout_and_gains() {
        // a fanned-out BGA where the open ball's only via sites are occupied by a neighbour's misplaced via
        let b0 = Board::new(bga(6, 0.8, 0.0, false));
        let ctx = Ctx::plain(0);
        let fan = PatternFanout::dogbone().run(&b0, &ctx).unwrap();
        // take one inner ball's fan-out away and put a foreign via into its pad region / cells
        let u = fan.model().footprints.iter().find(|f| f.reference == "U1").unwrap().clone();
        let ball = u.pads.iter().find(|p| p.num == "2_2").unwrap().clone();
        let other = u.pads.iter().find(|p| p.num == "3_3").unwrap().clone();
        let blocked = fan.with_model(|m| {
            m.tracks.retain(|t| t.net != ball.net && t.net != other.net);
            m.vias.retain(|v| v.net != ball.net && v.net != other.net);
            // 3_3's via in the middle of 2_2's cells: in 2_2's pad and on its cell centres? one via on the shared cell
            for (dx, dy) in [(-0.4, -0.4), (0.4, -0.4), (-0.4, 0.4)] {
                m.vias.push(Via { net: other.net.clone(), x: ball.x + dx, y: ball.y + dy, d: 0.45, drill: 0.2, kind: "through".into(), top: "F.Cu".into(), bot: "B.Cu".into(), locked: false, uuid: Some(format!("blk{dx}{dy}")) });
            }
        });
        let ctx = Ctx::plain(0);
        let out = UnblockEscape::default().run(&blocked, &ctx).unwrap();
        let (_, ev) = guard::legality(&blocked, &out, &ctx.rules(&out));
        assert!(ev.is_empty(), "{ev:?}");
        let (_, ev) = guard::never_worse(&blocked, &out, &ctx, guard::NeverWorse::Off);
        assert!(ev.is_empty(), "{ev:?}");
        assert!(score::fast(&out, &ctx).unrouted <= score::fast(&blocked, &ctx).unrouted);
    }
}
