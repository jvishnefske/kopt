//! `lns-window` and `tile-solve`: two routers built on the window normal form (`zoo/ir/window.rs`).
//!
//! **lns-window** (large-neighbourhood search): `pathfinder-v1` on the whole board with half of the budget, then
//! rounds over the missing connections (`window::failed_connections`, in a seeded order): crop a window around the
//! connection (`window::window_around`, margin in grid steps, doubled each round without progress), rip the mutable
//! copper of every routed net in it (`window::rip_mutable`: ports and fixed copper stay, so whatever the window
//! connected must be connected again), route the small board with the inner Route stage (`pathfinder-v1`, a
//! sub-budget, its own seed per window so the net order differs every time), and splice back. A window is kept
//! only when the splice is legal, the fast score of the whole board improves lexicographically and no complete net
//! becomes incomplete.
//!
//! **tile-solve**: an overlapping tiling of the board (tiles of ~`TILE_STEPS` grid steps, a quarter overlap, at most
//! `MAX_TILES` per side), each tile routed on its own small board (60 % of the budget, shared evenly) and kept by
//! the same rule; then a final `pathfinder-v1` pass over the whole board with what is left (kept by the same rule).
//!
//! **Metered variants** `lns-window-m` / `tile-solve-m` (`metered: true`; docs/design/DESIGN-ZOO.md "Window metering"): the
//! same search, but the full-board work per window is charged at the zoo standard instead of 1 unit per item:
//! the crop `CROP_COST` x `cost_units(cur)`, every whole-board `score::score` `cost_units`, and the splice
//! (`window::try_splice`: rebuild, two canonical forms, the guard's legality pass on the whole board)
//! `SPLICE_COST` x `cost_units(cur)` (measured wall ratios to `score::score`: `calibrate_window_charges`). So the
//! budget, not the wall cap, ends a run. (The splice used to cost 3-60 x a score: `canon::normalise_group` split
//! every track against its whole group, O(k^3) per (net, layer) group of k tracks; now O(k^2), same output.)
//! Two skips that only save work: a tile whose inner run changed nothing is not spliced, and (LNS) a window is
//! spliced only when its own small-board score improved (`better` on the crop vs the solved crop), since the
//! splice is the dearest step and most windows fail. tile-solve-m sizes its tiling so that the full-board steps
//! take at most half of the tile share (fewer, larger tiles on large boards) and never lets the tiles spend the
//! final pass's share. The original entries keep their 1-unit charges: they are members of portfolio / auto /
//! race / select entries whose outputs must not move.

use std::collections::BTreeSet;
use std::sync::Arc;

use crate::zoo::ir::window::{self, CropOpts, Joins};
use crate::zoo::registry::Registry;
use crate::zoo::score::{self, Score};
use crate::zoo::{cost_units, mix_seed, Board, Ctx, IrCache, Kind, Stage};

/// tile side in grid steps (tile-solve)
const TILE_STEPS: f64 = 160.0;
const MAX_TILES: usize = 6;

/// metered variants: crop of a window, in `cost_units` of the full board (measured 0.11-0.31 x `score::score` on
/// 6 train boards: `calibrate_window_charges`)
const CROP_COST: f64 = 0.3;
/// metered variants: splice back (rebuild, canonical forms, full-board legality), in `cost_units` of the full board
/// (measured 1.06-2.77 x `score::score`)
const SPLICE_COST: f64 = 3.0;

pub struct LnsWindow {
    pub name: String,
    /// registered Route stage used on the whole board and in the windows
    pub inner: String,
    /// share of the budget for the first whole-board run
    pub first_share: f64,
    /// window margin around a connection, grid steps (doubled each round without progress)
    pub margin_steps: f64,
    pub rounds: usize,
    /// charge full-board work at `cost_units` (the `-m` variant); false: 1 unit per item (the Round 1 entry)
    pub metered: bool,
}

impl Default for LnsWindow {
    fn default() -> Self {
        LnsWindow { name: "lns-window".into(), inner: "pathfinder-v1".into(), first_share: 0.5, margin_steps: 12.0, rounds: 4, metered: false }
    }
}

pub struct TileSolve {
    pub name: String,
    pub inner: String,
    pub tile_share: f64,
    /// see `LnsWindow::metered`
    pub metered: bool,
}

impl Default for TileSolve {
    fn default() -> Self {
        TileSolve { name: "tile-solve".into(), inner: "pathfinder-v1".into(), tile_share: 0.6, metered: false }
    }
}

pub fn register(r: &mut Registry) {
    #[cfg(feature = "zoo-research")]
    r.algo(LnsWindow::default(), "large-neighbourhood search: pathfinder-v1, then rip + re-route windows around missing connections (window IR), keep only improvements");
    r.algo(TileSolve::default(), "route window by window on an overlapping tiling (window IR), then a global pathfinder-v1 pass");
    #[cfg(feature = "zoo-research")]
    r.algo(LnsWindow { name: "lns-window-m".into(), metered: true, ..Default::default() }, "lns-window with full-board work per window (crop, splice, score) charged at cost_units: budget-bound, not wall-bound");
    #[cfg(feature = "zoo-research")]
    r.algo(TileSolve { name: "tile-solve-m".into(), metered: true, ..Default::default() }, "tile-solve with full-board work per tile (crop, splice, score) charged at cost_units: budget-bound, not wall-bound");
}

fn inner_stage(name: &str) -> anyhow::Result<Arc<dyn Stage>> {
    crate::zoo::registry::registry().get(name).map(|e| e.stage.clone()).ok_or_else(|| anyhow::anyhow!("inner stage {name} not registered"))
}

/// A context for a sub-solve: own budget, own seed, a fresh IR cache (small boards are not kept).
fn sub_ctx(ctx: &Ctx, units: u64, seed: u64) -> Ctx {
    Ctx { cfg: ctx.cfg.clone(), seed, budget: ctx.budget.sub(units), ir: Arc::new(IrCache::new()), log: ctx.log.clone() }
}

fn items(b: &Board) -> u64 {
    let m = b.model();
    (m.tracks.len() + m.vias.len() + m.footprints.iter().map(|f| f.pads.len()).sum::<usize>()) as u64 + 1
}

/// Charge a full-board step on `b`: metered, `k` x `cost_units(b)`, never more than what is left (a large charge
/// must not overrun the budget); unmetered (the Round 1 entries, unchanged), `items(b)`. False: stop.
fn charge_full(ctx: &Ctx, b: &Board, metered: bool, k: f64) -> bool {
    if !metered {
        return ctx.budget.spend(items(b));
    }
    charge(ctx, ((cost_units(b) as f64 * k) as u64).max(1))
}

/// Charge `n` (metered steps), never more than what is left; false: stop.
fn charge(ctx: &Ctx, n: u64) -> bool {
    let r = ctx.budget.remaining();
    if n > r {
        ctx.budget.spend(r);
        false
    } else {
        ctx.budget.spend(n)
    }
}

/// `cand` is better than `cur` (score `sc`) and loses no complete net.
fn better(cand: &Score, sc: &Score) -> bool {
    cand.cmp(sc) == std::cmp::Ordering::Less && cand.per_net.keys().all(|n| sc.per_net.contains_key(n))
}

/// Total budget a run may plan with (an unlimited budget gets a finite plan so the shares mean something).
fn plan(ctx: &Ctx) -> u64 {
    ctx.budget.remaining().min(4_000_000_000)
}

/// Route window `rect` of `cur`: crop, rip, inner stage, splice. None: nothing usable came back.
/// `metered`: the crop and the splice are charged as full-board work on `cur` (else 1 unit per small-board item).
#[allow(clippy::too_many_arguments)]
fn solve_window(cur: &Board, rect: window::Rect, rip: bool, inner: &dyn Stage, ctx: &Ctx, units: u64, seed: u64, metered: bool) -> Option<Board> {
    if metered && !charge_full(ctx, cur, true, CROP_COST) {
        return None;
    }
    let (small, map) = window::crop_with(cur, rect, &CropOpts { layers: None, joins: Joins::All }, ctx.rules(cur));
    if !metered && !ctx.budget.spend(items(&small)) {
        return None;
    }
    let input = if rip { window::rip_mutable(&small) } else { small.clone() };
    let sctx = sub_ctx(ctx, units, seed);
    let solved = inner.run(&input, &sctx).ok()?;
    if metered {
        // nothing new to splice (the splice would give `cur` back)
        if !rip && solved.hash() == small.hash() {
            return None;
        }
        // LNS: a window whose own score did not improve is not spliced (the splice is the dearest step; the
        // full-board test below still decides)
        if rip {
            if !charge(ctx, 2 * cost_units(&small)) {
                return None;
            }
            let r = ctx.rules(cur);
            if !better(&score::score(&solved, &r), &score::score(&small, &r)) {
                return None;
            }
        }
        if !charge_full(ctx, cur, true, SPLICE_COST) {
            return None;
        }
    }
    let out = window::try_splice(cur, &solved, &map).ok()?;
    (out.hash() != cur.hash()).then_some(out)
}

/// Seeded permutation (Fisher-Yates on splitmix).
fn shuffle<T>(v: &mut [T], seed: u64) {
    for i in (1..v.len()).rev() {
        let j = (mix_seed(seed, i as u64) % (i as u64 + 1)) as usize;
        v.swap(i, j);
    }
}

impl Stage for LnsWindow {
    fn name(&self) -> &str {
        &self.name
    }
    fn kind(&self) -> Kind {
        Kind::Route
    }
    fn run(&self, b: &Board, ctx: &Ctx) -> anyhow::Result<Board> {
        let inner = inner_stage(&self.inner)?;
        let total = plan(ctx);
        let first = inner.run(b, &ctx.with_budget(ctx.budget.sub((total as f64 * self.first_share) as u64)))?;
        let rules = ctx.rules(b);
        let mut cur = first;
        if !charge_full(ctx, &cur, self.metered, 1.0) {
            return Ok(cur);
        }
        let mut sc = score::score(&cur, &rules);
        let mut iter = 0u64;
        let mut margin = self.margin_steps;
        let mut tried: BTreeSet<(String, i64, i64, i64, i64, u64)> = BTreeSet::new();
        for round in 0..self.rounds {
            let mut fails = window::failed_connections(&cur, ctx);
            if fails.is_empty() || ctx.budget.exhausted() {
                break;
            }
            shuffle(&mut fails, mix_seed(ctx.seed, 1000 + round as u64));
            let step = window::grid_step(&cur, &rules);
            let mut progress = false;
            let n = fails.len() as u64;
            for (k, f) in fails.into_iter().enumerate() {
                if ctx.budget.exhausted() {
                    break;
                }
                // a connection fixed by an earlier window of this round is not open any more
                if !sc.per_net.contains_key(&f.net) {
                    continue;
                }
                let rect = window::window_around(&f, step, margin, cur.model().outline_bbox);
                let key = (f.net.clone(), (rect[0] * 1e3) as i64, (rect[1] * 1e3) as i64, (rect[2] * 1e3) as i64, (rect[3] * 1e3) as i64, margin.to_bits());
                if !tried.insert(key) && !progress {
                    continue;
                }
                let left = ctx.budget.remaining().min(total);
                let units = (left / (n - k as u64).max(4)).max(left / 64).min(left);
                iter += 1;
                let Some(cand) = solve_window(&cur, rect, true, inner.as_ref(), ctx, units, mix_seed(ctx.seed, iter), self.metered) else { continue };
                if !charge_full(ctx, &cand, self.metered, 1.0) {
                    break;
                }
                let s2 = score::score(&cand, &rules);
                if better(&s2, &sc) {
                    ctx.event(&self.name, "window", serde_json::json!({"net": f.net, "rect": rect, "unrouted": s2.unrouted}));
                    cur = cand;
                    sc = s2;
                    progress = true;
                }
            }
            if !progress {
                margin *= 2.0;
            }
        }
        Ok(cur)
    }
}

impl Stage for TileSolve {
    fn name(&self) -> &str {
        &self.name
    }
    fn kind(&self) -> Kind {
        Kind::Route
    }
    fn run(&self, b: &Board, ctx: &Ctx) -> anyhow::Result<Board> {
        let inner = inner_stage(&self.inner)?;
        let total = plan(ctx);
        let rules = ctx.rules(b);
        let mut cur = b.clone();
        if !charge_full(ctx, &cur, self.metered, 1.0) {
            return Ok(cur);
        }
        let mut sc = score::score(&cur, &rules);
        if sc.signal_unrouted == 0 {
            return Ok(cur);
        }
        let bb = b.model().outline_bbox;
        let step = window::grid_step(b, &rules);
        let span = (bb[2] - bb[0]).max(bb[3] - bb[1]);
        let mut side = (TILE_STEPS * step).max(span / MAX_TILES as f64);
        let mut tiles = window::tiling(bb, side, 0.25);
        let tile_budget = (total as f64 * self.tile_share) as u64;
        if self.metered {
            // the full-board steps of a tile (crop, splice, score) are paid from the tile share too: at most half
            // of it, so fewer, larger tiles on a large board (else the overhead eats the share and the final pass)
            let overhead = (cost_units(&cur) as f64 * (CROP_COST + SPLICE_COST + 1.0)) as u64;
            let n_max = (tile_budget / (2 * overhead.max(1))).max(1) as usize;
            while tiles.len() > n_max && side < span {
                side *= 1.25;
                tiles = window::tiling(bb, side, 0.25);
            }
        }
        let per = (tile_budget as f64 / tiles.len().max(1) as f64) as u64;
        let start = ctx.budget.used();
        for (i, t) in tiles.iter().enumerate() {
            if ctx.budget.exhausted() || sc.signal_unrouted == 0 {
                break;
            }
            // metered: the tiles never take the final pass's share
            if self.metered && ctx.budget.used() - start >= tile_budget {
                break;
            }
            let Some(cand) = solve_window(&cur, *t, false, inner.as_ref(), ctx, per, mix_seed(ctx.seed, i as u64 + 1), self.metered) else { continue };
            if !charge_full(ctx, &cand, self.metered, 1.0) {
                break;
            }
            let s2 = score::score(&cand, &rules);
            if better(&s2, &sc) {
                ctx.event(&self.name, "tile", serde_json::json!({"tile": i, "unrouted": s2.unrouted}));
                cur = cand;
                sc = s2;
            }
        }
        // final global pass
        if sc.signal_unrouted > 0 && !ctx.budget.exhausted() {
            // metered: keep back what scoring the result costs
            let reserve = if self.metered { cost_units(&cur) } else { 0 };
            let fin = inner.run(&cur, &ctx.with_budget(ctx.budget.sub(ctx.budget.remaining().saturating_sub(reserve))))?;
            if self.metered {
                // the global pass is metered by its own budget; its score is full-board work (the last step: charged
                // up to what is left, the reserve)
                if fin.hash() != cur.hash() {
                    ctx.budget.spend(cost_units(&fin).min(ctx.budget.remaining()));
                    let s2 = score::score(&fin, &rules);
                    if better(&s2, &sc) {
                        cur = fin;
                    }
                }
                return Ok(cur);
            }
            ctx.budget.spend(items(&fin));
            if fin.hash() != cur.hash() {
                let s2 = score::score(&fin, &rules);
                if better(&s2, &sc) {
                    cur = fin;
                }
            }
        }
        Ok(cur)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::zoo::fixtures;

    /// Wall time of the full-board steps of a window (crop, splice) relative to `score::score`, which is what
    /// `cost_units` stands for: the source of `CROP_COST` / `SPLICE_COST`. Models from `KOPT_CAL_MODELS`
    /// (colon separated model JSON paths); prints one row per board.
    /// `KOPT_CAL_MODELS=a.json:b.json cargo test --release calibrate_window_charges -- --ignored --nocapture`
    #[test]
    #[ignore]
    fn calibrate_window_charges() {
        let Ok(list) = std::env::var("KOPT_CAL_MODELS") else { return };
        let inner = inner_stage("pathfinder-v1").unwrap();
        let med = |mut v: Vec<f64>| {
            v.sort_by(f64::total_cmp);
            v[v.len() / 2]
        };
        for path in list.split(':') {
            let b = Board::load(std::path::Path::new(path)).unwrap();
            let ctx = Ctx::plain(0);
            let rules = ctx.rules(&b);
            let mut ts = vec![];
            for _ in 0..3 {
                let t = std::time::Instant::now();
                std::hint::black_box(score::score(&b, &rules));
                ts.push(t.elapsed().as_secs_f64());
            }
            let t_score = med(ts);
            let step = window::grid_step(&b, &rules);
            let fails = window::failed_connections(&b, &ctx);
            let (mut tc, mut tsp) = (vec![], vec![]);
            for f in fails.iter().step_by((fails.len() / 7).max(1)).take(7) {
                let rect = window::window_around(f, step, 12.0, b.model().outline_bbox);
                let t = std::time::Instant::now();
                let (small, map) = window::crop_with(&b, rect, &CropOpts { layers: None, joins: Joins::All }, rules.clone());
                tc.push(t.elapsed().as_secs_f64());
                let input = window::rip_mutable(&small);
                let sctx = sub_ctx(&Ctx::new(crate::config::Config::default(), 0, crate::zoo::Budget::new(400_000, None)), 400_000, 1);
                let solved = inner.run(&input, &sctx).unwrap();
                let t = std::time::Instant::now();
                let _ = std::hint::black_box(window::try_splice(&b, &solved, &map));
                tsp.push(t.elapsed().as_secs_f64());
            }
            if tc.is_empty() {
                println!("CAL {path}: no open connection");
                continue;
            }
            let cu = cost_units(&b);
            let n = tsp.len();
            println!("CAL {} cost_units {cu} score {:.3}s ({:.1} M units/s) crop/score {:.2} splice/score {:.2} (n {})", path.rsplit('/').next().unwrap(), t_score, cu as f64 / t_score / 1e6, med(tc) / t_score, med(tsp) / t_score, n);
        }
    }

    #[test]
    fn lns_and_tiles_route_the_simple_fixtures() {
        for st in [Box::new(LnsWindow::default()) as Box<dyn Stage>, Box::new(TileSolve::default())] {
            for f in [fixtures::two_nets(), fixtures::crossing()] {
                let ctx = Ctx::plain(0);
                let b = Board::new(f);
                let out = st.run(&b, &ctx).unwrap();
                assert!(score::fast(&out, &ctx).unrouted < score::fast(&b, &ctx).unrouted, "{}", st.name());
            }
        }
    }

    #[test]
    #[cfg(feature = "zoo-research")] // lns-window-m / tile-solve-m are research entries
    fn metered_variants_route_and_keep_to_the_budget() {
        let r = crate::zoo::registry::registry();
        for name in ["lns-window-m", "tile-solve-m"] {
            let st = r.get(name).unwrap().stage.clone();
            for f in [fixtures::two_nets(), fixtures::crossing()] {
                let ctx = Ctx::plain(0);
                let b = Board::new(f);
                let out = st.run(&b, &ctx).unwrap();
                assert!(score::fast(&out, &ctx).unrouted < score::fast(&b, &ctx).unrouted, "{name}");
            }
            // a budget of a few full-board charges binds: the run stops within 5 % of it, the same output each time
            let b = Board::new(fixtures::crossing_n(6, 2.0));
            let lim = 40 * cost_units(&b);
            let run = || {
                let ctx = Ctx::new(crate::config::Config::default(), 3, crate::zoo::Budget::new(lim, None));
                let out = st.run(&b, &ctx).unwrap();
                (out.hash().to_owned(), ctx.budget.used())
            };
            let (h, used) = run();
            assert!(used as f64 <= lim as f64 * 1.05, "{name}: used {used} of {lim}");
            assert_eq!(run().0, h, "{name}: deterministic");
        }
    }

    #[test]
    fn metered_charges_exceed_the_round1_charges() {
        // same board, same budget: the metered variant pays more per window, so it can afford fewer windows
        let b = Board::new(fixtures::crossing_n(6, 2.0));
        let cu = cost_units(&b);
        let ctx = Ctx::plain(0);
        assert!(cu > items(&b) * 50, "cost_units is the standard 100 / item");
        assert!(charge_full(&ctx, &b, true, CROP_COST) && charge_full(&ctx, &b, false, 1.0));
        assert_eq!(ctx.budget.used(), (cu as f64 * CROP_COST) as u64 + items(&b));
        // never more than what is left
        let c2 = Ctx::new(crate::config::Config::default(), 0, crate::zoo::Budget::new(10, None));
        assert!(!charge_full(&c2, &b, true, 1.0));
        assert_eq!(c2.budget.used(), 10);
    }

    #[test]
    fn lns_window_improves_on_a_dense_board_from_a_partial_start() {
        // pathfinder with a tight budget leaves connections open; the window rounds must not make it worse
        let b = Board::new(fixtures::crossing_n(6, 2.0));
        let ctx = Ctx::new(crate::config::Config::default(), 0, crate::zoo::Budget::new(400_000, None));
        let out = LnsWindow::default().run(&b, &ctx).unwrap();
        let c2 = Ctx::plain(0);
        let pf = inner_stage("pathfinder-v1").unwrap().run(&b, &Ctx::new(crate::config::Config::default(), 0, crate::zoo::Budget::new(200_000, None))).unwrap();
        assert!(score::fast(&out, &c2).cmp(&score::fast(&pf, &c2)) != std::cmp::Ordering::Greater);
    }
}
