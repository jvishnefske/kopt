//! Fast scorer (the arena's inner loop; KiCad stays the truth, Phase 2).
//!
//! * signal nets (>= 2 pads, no zone): missing connections by KiCad's anchor rule (`conn::unrouted`) over pads,
//!   tracks and vias;
//! * zone nets: pad components joined through the zone fills — `place::plane_nets`, KiCad-like island grouping.
//!   Fill mode (`[score] fills`, `--fills`; `FillMode`): `delta` (default) refills the zones around the copper
//!   that changed since the stored fills (`zoo::ir::refill`, an IR charged like every IR) and joins pads and vias
//!   to fills by shape overlap; `full` refills every zone from scratch; `stale` scores the stored (last-known)
//!   fills as they are, bit for bit the scorer before the refill (`Model::apply` does not refill);
//! * `vias`, `length`, `bends`, `skew`, `via_violations` (vias in a pad beyond one per pad) over the copper of every
//!   scored net (`general::route_metrics`);
//! * `illegal` is filled in by the arena: nets whose new copper the legality guard dropped.
//!
//! Lexicographic rank (lower is better): unrouted, via_violations, illegal, vias, skew, bends, length.

use serde::{Deserialize, Serialize};
use std::collections::{BTreeMap, HashSet};
use std::sync::Arc;

use crate::obstacles::{Obstacles, Routes};
use crate::route::{conn, general};
use crate::rules::Rules;
use crate::zoo::{derive, Board, Ctx};

#[derive(Clone, Debug, Default, Serialize, Deserialize, PartialEq)]
pub struct Score {
    pub unrouted: usize,
    pub unrouted_nets: usize,
    pub signal_unrouted: usize,
    pub zone_unrouted: usize,
    pub via_violations: usize,
    pub illegal: usize,
    pub vias: usize,
    pub skew: f64,
    pub bends: usize,
    pub length: f64,
    /// missing connections per incomplete net (complete nets are absent)
    pub per_net: BTreeMap<String, usize>,
}

impl Score {
    /// Rank key, lower is better.
    pub fn key(&self) -> Vec<f64> {
        vec![self.unrouted as f64, self.via_violations as f64, self.illegal as f64, self.vias as f64, self.skew, self.bends as f64, self.length]
    }

    pub fn cmp(&self, o: &Score) -> std::cmp::Ordering {
        crate::rank::cmp_keys(&self.key(), &o.key())
    }
}

pub const KEY_NAMES: [&str; 7] = ["unrouted", "via_violations", "illegal", "vias", "skew", "bends", "length"];

/// Score of board `b` under `rules`.
pub fn score(b: &Board, rules: &Rules) -> Score {
    score_opts(b, rules, false)
}

/// `score`; `shape_joins`: a zone-net pad also joins a fill piece whose boundary crosses the pad's copper (KiCad's
/// connectivity collides shapes; `place::plane_nets` alone joins by the pad centre). On with the refill modes.
pub fn score_opts(b: &Board, rules: &Rules, shape_joins: bool) -> Score {
    let m = b.model();
    let obs = Obstacles::new(m, rules, &|_| false, true);
    let sig = derive::signal_nets(m);
    let mut per = conn::unrouted(&obs, &Routes::new(), &sig, &BTreeMap::new());
    let signal_unrouted: usize = per.values().sum();
    let mut zone_unrouted = 0;
    for pn in crate::place::plane_nets(m, &obs) {
        let u = zone_groups(&pn, &obs, shape_joins);
        if u > 0 {
            zone_unrouted += u;
            per.insert(pn.net.clone(), u);
        }
    }
    let all: HashSet<String> = derive::scored_nets(m).into_iter().collect();
    let pads = general::pad_sites(&Obstacles::with_fills(m, rules, &|_| false, false, false));
    let unrouted = signal_unrouted + zone_unrouted;
    let mt = general::route_metrics(m, &|_| false, &all, &Routes::new(), unrouted, per.len(), &pads, 1);
    let g = |k: &str| mt.get(k).copied().unwrap_or(0.0);
    Score {
        unrouted,
        unrouted_nets: per.len(),
        signal_unrouted,
        zone_unrouted,
        via_violations: g("via_violations") as usize,
        illegal: 0,
        vias: g("vias") as usize,
        skew: g("skew"),
        bends: g("bends") as usize,
        length: g("length"),
        per_net: per,
    }
}

/// Missing connections of a zone net: `PlaneNet` groups, where a through-hole pad also joins the fill piece that
/// one of its live thermal spokes ends in (`obstacles::spoke_items`; the fill has a hole around the pad, so the
/// pad centre is not in it — `place::plane_nets` alone misses that join).
fn zone_groups(pn: &crate::place::PlaneNet, obs: &Obstacles, shape_joins: bool) -> usize {
    use crate::geom::Shape;
    let nc = pn.group.len();
    let ids: std::collections::BTreeSet<usize> = pn.group.iter().chain(pn.piece_group.iter()).cloned().collect();
    let idx: BTreeMap<usize, usize> = ids.iter().enumerate().map(|(i, g)| (*g, i)).collect();
    let mut d = conn::Dsu::new(idx.len());
    // with shape joins, a spoke joins only if its copper is in the fill (it touches the pad): no end-point joins
    for it in obs.items.iter().filter(|it| !shape_joins && it.refd == "spoke" && it.net == pn.net) {
        let (Some(l), Some(key), Shape::Line(v)) = (it.layer, it.tag.as_ref(), &it.shape) else { continue };
        let Some(end) = v.last() else { continue };
        // the pad: same key, centre nearest the spoke's start (several pads can share one number; the spoke starts
        // at the pad position, which can differ from the centroid of its copper)
        let start = v[0];
        let near = |c: usize| pn.cpads[c].iter().filter(|(k, _)| k == key).map(|(_, p)| crate::geom::dist(*p, start)).fold(f64::INFINITY, f64::min);
        let Some(ci) = (0..nc).filter(|&c| near(c).is_finite()).min_by(|&a, &b| near(a).partial_cmp(&near(b)).unwrap()) else { continue };
        for (pi, pc) in pn.pieces.iter().enumerate() {
            if pc.layer == l && crate::place::in_piece(pc, *end) {
                d.union(idx[&pn.group[ci]], idx[&pn.piece_group[pi]]);
            }
        }
    }
    if shape_joins {
        shape_join(pn, obs, &idx, &mut d);
    }
    let gs: std::collections::BTreeSet<usize> = pn.group.iter().map(|g| d.find(idx[g])).collect();
    gs.len().saturating_sub(1)
}

/// Pads and vias of `pn`'s net whose copper is crossed by the boundary of a fill piece on its layer join that piece.
fn shape_join(pn: &crate::place::PlaneNet, obs: &Obstacles, idx: &BTreeMap<usize, usize>, d: &mut conn::Dsu) {
    use crate::geom::Shape;
    use rstar::{primitives::GeomWithData, primitives::Rectangle, RTree, AABB};
    if pn.pieces.is_empty() {
        return;
    }
    let mut v = vec![];
    for (pi, pc) in pn.pieces.iter().enumerate() {
        for ring in std::iter::once(&pc.poly.outer).chain(pc.poly.holes.iter()) {
            let n = ring.len();
            for i in 0..n {
                let (a, b) = (ring[i], ring[(i + 1) % n]);
                v.push(GeomWithData::new(Rectangle::from_corners([a.0.min(b.0), a.1.min(b.1)], [a.0.max(b.0), a.1.max(b.1)]), (pi, a, b)));
            }
        }
    }
    let tree = RTree::bulk_load(v);
    // pads and vias collide by shape with the fill (KiCad's connectivity); tracks join by their ends (plane_nets)
    for &(ii, ci) in &pn.item_comp {
        let it = &obs.items[ii];
        if !matches!(it.kind, crate::obstacles::Kind::Pad | crate::obstacles::Kind::Via) {
            continue;
        }
        let Some(l) = it.layer else { continue };
        let (x0, y0, x1, y1) = it.shape.bbox();
        let r = it.r;
        let env = AABB::from_corners([x0 - r, y0 - r], [x1 + r, y1 + r]);
        let mut hit: std::collections::BTreeSet<usize> = std::collections::BTreeSet::new();
        for e in tree.locate_in_envelope_intersecting(&env) {
            let (pi, a, b) = e.data;
            if pn.pieces[pi].layer != l || hit.contains(&pi) {
                continue;
            }
            if it.shape.distance(&Shape::seg(a, b)) <= r + 1e-6 {
                hit.insert(pi);
            }
        }
        for pi in hit {
            d.union(idx[&pn.group[ci]], idx[&pn.piece_group[pi]]);
        }
    }
}

/// How the scorer treats zone fills (`[score] fills` in the config, `--fills` on the zoo commands).
pub use crate::zoo::ir::refill::Mode as FillMode;

/// Score of board `b` with its zones refilled by `mode` first (`zoo::ir::refill`): `Stale` is `score` exactly.
pub fn score_with(b: &Board, rules: &Rules, mode: FillMode) -> Score {
    match mode {
        FillMode::Stale => score(b, rules),
        _ => score_opts(&crate::zoo::ir::refill::refill_board(b, rules, mode).board, rules, true),
    }
}

/// `score` with the context's rules and fill mode (`ctx.cfg.score.fills`, default `Delta`: zones refilled where
/// the copper changed), cached per board. `Stale` reproduces the scorer of the stored fills bit for bit.
pub fn fast(b: &Board, ctx: &Ctx) -> Arc<Score> {
    // charged to the caller's budget once per run and board (cached or not): `Budget::charge_once`
    ctx.budget.charge_once(&format!("score {}", b.hex()), crate::zoo::cost_units(b));
    let rules = ctx.rules(b);
    let mode = ctx.cfg.score.fills;
    if mode == FillMode::Stale {
        return ctx.ir.get_with(b, &format!("score {:?}", ctx.cfg.rules), || score(b, &rules));
    }
    ctx.ir.get_ctx(b, &format!("score {:?} {mode:?}", ctx.cfg.rules), ctx, |c| {
        // the refill is an IR (charged once per run and board like every IR, also when this score was cached by
        // another run: `IrCache::get_ctx` replays it), shared with stages that ask for it
        let r = c.ir::<crate::zoo::ir::refill::Refill>(b, &crate::zoo::ir::refill::RefillParams { mode });
        score_opts(&r.board, &rules, true)
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn counts_signal_and_zone() {
        let ctx = Ctx::plain(0);
        let b = Board::new(crate::zoo::fixtures::two_nets());
        let s = fast(&b, &ctx);
        assert_eq!((s.unrouted, s.signal_unrouted, s.zone_unrouted), (1, 1, 0));
        assert_eq!(fast(&Board::new(crate::zoo::fixtures::routed()), &ctx).unrouted, 0);
        // ball field: 4 signal nets open; GND (ball + C1) not joined: one zone connection
        let s = fast(&Board::new(crate::zoo::fixtures::ball_field()), &ctx);
        assert_eq!((s.signal_unrouted, s.zone_unrouted), (4, 1));
    }

    #[test]
    fn fill_modes() {
        // the stale mode is today's scorer exactly; on boards without new copper every mode agrees
        let mut cfg = crate::config::Config::default();
        cfg.score.fills = FillMode::Stale;
        let stale = Ctx::new(cfg, 0, crate::zoo::Budget::unlimited());
        for (_, m) in crate::zoo::fixtures::all() {
            let b = Board::new(m);
            let rules = stale.rules(&b);
            assert_eq!(*fast(&b, &stale), score(&b, &rules));
            for mode in [FillMode::Delta, FillMode::Full] {
                assert_eq!(score_with(&b, &rules, mode).unrouted, score(&b, &rules).unrouted, "{mode:?}");
            }
        }
        // default (delta) charges the refill IR once, like every IR
        let ctx = Ctx::plain(0);
        assert_eq!(ctx.cfg.score.fills, FillMode::Delta);
        let b = Board::new(crate::zoo::fixtures::ball_field());
        let s1 = fast(&b, &ctx);
        let s2 = fast(&b, &ctx);
        assert!(std::sync::Arc::ptr_eq(&s1, &s2));
    }

    /// Timing of repeated scores of nearly identical boards (one run's IrCache): `KOPT_BENCH_MODEL=m.json cargo
    /// test --release -- --ignored --nocapture score_sequence_bench`. Board k = the input plus k short tracks.
    #[test]
    #[ignore]
    fn score_sequence_bench() {
        let Ok(path) = std::env::var("KOPT_BENCH_MODEL") else { return };
        let b0 = Board::load(std::path::Path::new(&path)).unwrap();
        let m0 = b0.model().clone();
        let sig = derive::signal_nets(&m0);
        let net = sig.first().cloned().unwrap_or_default();
        let bb = m0.outline_bbox;
        let layer = m0.layer_names()[0].clone();
        let boards: Vec<Board> = (0..12)
            .map(|k| {
                let mut ed = general::Edits { rip_mode: "none".into(), ..Default::default() };
                let segs: Vec<crate::obstacles::Seg> = (0..k)
                    .map(|j| {
                        let t = (j as f64 + 0.5) / 12.0;
                        let (x, y) = (bb[0] + t * (bb[2] - bb[0]), bb[1] + (0.3 + 0.4 * t) * (bb[3] - bb[1]));
                        crate::obstacles::Seg { layer: layer.clone(), a: (x, y), b: (x + 0.5, y), w: 0.2 }
                    })
                    .collect();
                ed.routes.insert(net.clone(), crate::obstacles::NetRoute { segs, vias: vec![] });
                b0.apply(&ed)
            })
            .collect();
        for mode in ["stale", "delta-nomemo", "delta"] {
            let mut cfg = crate::config::Config::default();
            cfg.score.fills = if mode == "stale" { FillMode::Stale } else { FillMode::Delta };
            let ctx = Ctx::new(cfg, 0, crate::zoo::Budget::unlimited());
            let t0 = std::time::Instant::now();
            let mut out = vec![];
            for b in &boards {
                if mode == "delta-nomemo" {
                    out.push(score_with(b, &ctx.rules(b), FillMode::Delta).unrouted);
                } else {
                    out.push(fast(b, &ctx).unrouted);
                }
            }
            let dt = t0.elapsed().as_secs_f64() / boards.len() as f64;
            eprintln!("BENCH {mode}: {:.1} ms per score, unrouted {:?}", dt * 1e3, out);
        }
    }
}
