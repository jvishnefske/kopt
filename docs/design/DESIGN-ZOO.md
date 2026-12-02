# Router zoo

> Paths under `archive/` (formerly `evidence/`) cite the maintainers' private measurement archive; it is not part of this repository. `kopt-rs zoo battle` regenerates comparable records.

Autorouters as pure `Board -> Board` functions, ranked by one arena. Code: `rust/src/zoo/`. The contract is
also the rustdoc at the top of `rust/src/zoo/mod.rs`; the worked example is `rust/src/zoo/algos/greedy_lee.rs`.

## Contract

```rust
pub trait Stage: Send + Sync {
    fn name(&self) -> &str;                 // unique, kebab-case
    fn kind(&self) -> Kind;                 // Pre | Route | Post
    fn run(&self, b: &Board, ctx: &Ctx) -> anyhow::Result<Board>;
}
pub struct Ctx { pub cfg: Arc<Config>, pub seed: u64, pub budget: Arc<Budget>, pub ir: Arc<IrCache>, pub log: Arc<dyn Sink> }
```

- `Board`: immutable `Arc<Model>` in canonical form + sha256 content hash. Return `b.apply(&edits)`
  (`Model::apply`: rip by net / uuid, footprint and copper moves, new segments and through vias) or
  `Board::new(model)`; `b.clone()` = no change.
- `ctx.rules(&b)`: design rules of that board (board rules + optional `kopt.toml`). `ctx.seed`: the only
  randomness. `ctx.ir::<T>(&b, &params)`: cached IRs. `ctx.event(..)`: logs (nothing may depend on them).
- Budget: call `ctx.budget.spend(n)` as you work (1 unit = 1 node expansion / inner iteration, chunks of at most
  ~1 % of a typical budget); stop when it returns `false`. Same board + seed + budget gives the same output on
  any machine. The wall deadline in the budget is a safety net only.
- Must hold (checked for every registered stage by `rust/src/zoo/contract.rs` on the fixture boards): pure (no
  files, env, globals, clock), deterministic (also with another rayon thread count), legal new copper
  (`check_new_copper`), never worse (no net complete on the input incomplete on the output), budget overrun < 5 %,
  no panic or error on an empty netlist or a fully routed board.
- Nothing board-specific: no net names, references, coordinates of a real board. Read layers / nets from the board
  (`zoo::derive::routing_layers`, `signal_nets`); work without `--config`. Vias are through vias. Via in pad is
  allowed on any pad (owner decision 2026-11-25): no penalty for it.

## Add an algorithm (one file, nothing else)

1. Copy `rust/src/zoo/algos/greedy_lee.rs` to `rust/src/zoo/algos/<your_name>.rs` (a Pre/Post building block goes
   to `zoo/stages/`). `build.rs` picks it up; do not edit `mod.rs`, `registry.rs`, `main.rs` or other files.
2. Implement `Stage`, and `pub fn register(r: &mut Registry) { r.algo(MyAlgo::default(), "one line"); }`
   (`r.stage(..)` for building blocks). Several variants = several `r.algo` calls with distinct names.
3. Use IRs through the cache: `ctx.ir::<Obstacles>(&b, &ObsParams::default())`,
   `ctx.ir::<Grid>(&b, &GridParams { nets, layers, pitch: None, obs: ObsParams::default() })`.
   A new IR is a new file in `zoo/ir/` with `impl Ir for T { type Params: Debug; fn build(b, ctx, p) -> T }`
   (pattern: `zoo/ir/obstacles.rs`); every field that changes the result must show in `Params`' `Debug`.
4. Compose with `Pipeline::new(name, kind).then(stage, share).judged(vec![..], share)` (budget split by share; a
   judged group is kept only when the fast unrouted count drops; `forked(stage, gate)`: the rest runs with and
   without the stage on half the budget each, the better result is kept). Example: `zoo/algos/incumbent_v1.rs`.
   Seeds: each stage gets `pipeline::stage_seed(run seed, stage name, occurrence of that name)`, so adding or
   removing an unrelated stage does not change the others' seeds (before 2026-11-26: the step position; that alone
   moved results by 10-20 unrouted); `then_same_seed` passes the run seed through (the `@` of a `--wrap`
   template: `<algo>+w` seed s runs the router with seed s, as bare `<algo>` seed s).
5. `cargo test --release` (the contract suite runs your stage automatically), then a smoke run:
   `kopt-rs zoo run --algo <name> --model m.json --budget 1e7 --out out.json`.

## Arena

```
kopt-rs zoo list
kopt-rs zoo run    --algo A|A+w|A+w2 [--wrap std|std2|TEMPLATE] --model in.json [--config kopt.toml] --seed S --budget U --out out.json
                   [--raw-out raw.json] [--report rec.json]
kopt-rs zoo score  --model m.json [--config kopt.toml] [--nets]
kopt-rs zoo battle --corpus DIR|corpus/cache [--split train|validation|heldout] [--state ripped|half|ref|all]
                   [--boards REGEX] [--kinds real,rex,synth] --algos a,b|all [--wrap std|std2|TEMPLATE [--wrapped-only]]
                   --seeds N --budget U|auto [--wall 180] [--par N] --out leaderboard.json [--records r.jsonl]
kopt-rs zoo writeback --raw state.model.json --model out.json --out edits.json
kopt-rs zoo canon | apply | diff | guard | fixtures      (tools)
bin/kpy-rs scripts/zoo_truth.py --records r.jsonl --out DIR [--top K | --algos a,b] [--boards REGEX]
```

`battle` runs every board x algorithm x seed, guarded; ranks per (board, seed) lexicographically on
`unrouted, via_violations, illegal, vias, skew, bends, length` (ties share the mean rank), then mean rank per
board, normalised to 0..1, mean over boards; plus a win/loss matrix. The leaderboard has no wall times (two
battles give the same file); records (JSON lines) have wall time, budget used, guard events, hashes in/out,
the stage's own `ctx.event` log (at most 2000 entries), the board's metadata and its 1-minute load average.

- **Corpus.** `--corpus corpus/cache` reads the cache layout (`zoo/corpus.rs`): board ids `<name>@<state>` (real
  `ripped|half|ref`, rex `as-is`, synthetic `start|ref`); `--state` selects the state class: `ripped` (no
  routing), `half` (real half, rex as-is, synthetic `-partial`/`-congested`), `ref` (designer / certified
  references), `all`. Default `--split train --state ripped`. A flat directory of model JSONs still works.
- **Parallel.** `--par N` runs N jobs at once (boards load on their first job, IRs are shared by the jobs of one
  board and dropped after its last). Results depend only on (board, algorithm, seed, budget) (since 2026-11-26 also for jobs that get IRs another job
  built: "Order independence"): a `--par 8` battle
  gave the same leaderboard file (md5) and the same output hashes as the serial one on 6 train boards x 4 algos
  (`archive/zoo-baseline/par/`). A job's record gets `load_warning` when the load average exceeded 0.75 x cores.
- **Resume.** Records are appended as jobs finish; jobs already in `--records` (same board, algorithm, seed,
  budget spec) are skipped. A second battle with the same records file runs nothing and writes the same
  leaderboard. (Use a new records file to re-measure.)
- **Isolation.** Every job runs under the guards plus a `catch_unwind` around loading and scoring; a board that
  does not load is listed under `skipped`; boards without nets or with nothing to route are no-ops.
- **Leaderboard additions** (`leaderboard_corpus`): `strata` (mean normalised rank per split, kind, state, family
  from the manifest / generator, size class S < 300 pads <= M < 1000 <= L < 3000 <= XL), `totals` per algorithm
  (unrouted, vias, failures, wall caps, illegal / regressed nets, and the gap to the reference routing where the
  board has one: real ripped / half -> the reference state, synthetic start -> `.ref.json`), `board_meta`.
- **Wrapped routers.** `--wrap std` adds `<algo>+w` for every Route algorithm: the algorithm inside one identical
  flow (`arena::STD_WRAP` = `escape-flow, ?zone-connect-vias, @:3, ?zone-connect, ?complete:1, prune-stubs,
  ?zone-connect, tidy`; `?` judged, `:n` budget share, `{x}` forked), so router quality and pre / post stages can be
  told apart. `--wrap std2` (`arena::STD2_WRAP`, section "Standard wrapper v2") is the measured successor; `std`
  stays as it is for comparability. Entries of every wrapper are named `<algo>+w`; the record's `wrap` field
  (`std`, `std2` or the template; absent before 2026-11-26) tells them apart, and `zoo run --algo <algo>+w --wrap W`
  (or the suffix forms `+w` = std, `+w2` = std2) reproduces the run (`scripts/zoo_truth.py` does). Resume keys and
  the leaderboard's record filter include the wrapper: a records file of a std battle does not resume a std2 one.
- **Thread pools.** Every concurrent job of a battle runs in its own rayon pool (cores / par threads, at least 2)
  and the guard runs a stage in a fresh pool of the caller's size; `IrCache` never blocks a rayon worker on
  another thread's build (it builds its own copy: builds are pure). Before, a worker waiting inside one job's
  parallel loop stole and stacked other jobs' tasks (a 5 s job took 266 s in a 6-job battle). Check (2026-11-26,
  6 train boards x 5 algorithms incl. portfolio-merge-3, budget 5e7): `--par 6` and serial give the same
  leaderboard (md5) and 30 / 30 equal output hashes; the slowest job under `--par 6` (with a 10-job battle running
  beside it) took 1.8 x its serial wall time. `Budget::detached(units)`: a side budget with its own `charge_once`
  record that inherits the deadline and the cancel (portfolio members).

## Order independence (2026-11-26, branch `zoo/leakfix`)

**Bug.** Jobs of one battle share an `IrCache` per board. `Budget::charge_once` was called at the request site
(`Ctx::ir`, `score::fast`), so what a *build* requested itself (the `Refill` inside `score::fast`'s cached closure,
`Obstacles` inside `Grid` / `FillSafe` / `GlobalGraph` / `Triangulation` / `Escape`, `score::fast` inside `Escape`,
`Grid` inside `Reach`, `GlobalGraph` inside `SteinerForest`) was charged only to the job that built the value. A
later job on the board got it cached and paid less; with a binding budget, or a pipeline step whose share of the
*remaining* budget moved, its result changed. Bisected on vesc-bldc4 (std2, budget 3e7): `sa-order+w` fresh vs after
`pathfinder-v1+w` diverged first at `fanout-v3` (1 221 700 vs 1 173 700 units: 48 000 = `cost_units` of its phase-1
board, the `Refill` of `score::fast` on that board, built by the earlier job), output 281844a5 vs 2fef16e7. The arena's
own judge (unlimited budget, same cache) pre-scored every input board, so no job ever paid the input's refill.
**Fix.** `IrCache::get_ctx`: a build runs on `Budget::recorder()`, its first-time charges are stored with the
value and replayed (`charge_once`, in order) onto every caller, built or cached. `Ctx::ir` and `score::fast` use it.
Tests: `cache::tests::nested_charges_replayed_on_cache_hits`, `arena::order_tests::jobs_sharing_a_cache_are_order_
independent` (std2 + std wrapped pathfinder-v1 / greedy-lee on every fixture, 3 budgets, 3 orders: hash and `used`
equal to a fresh cache; both fail on zoo-base). Sharing stays (no per-job cache, no wall cost).
**Check** (4 train boards x 6 entries incl. two std2-wrapped and portfolio-merge-3, budget 3e7): serial vs `--par 4`
24 / 24 equal (hash and used, leaderboard md5 equal), each equal to a fresh `zoo run` (24 / 24); zoo-base: serial vs
`--par 4` 22 / 24 equal `used`, serial vs fresh 1 hash and 19 `used` different. Isolated runs: output hashes unchanged
(6 / 6 checked, 23 / 24 battle jobs whose zoo-base counterpart was not order-affected), `used` now includes the input
board's refill once (`cost_units(input)` more: nrfmicro +13 700, vesc +45 200), as a standalone stage run pays it.
**Old results.** Every entry that got a cached value with nested charges from another job could spend differently:
std- and std2-wrapped entries (shared `escape-flow` / `?zone-connect-vias` / `{escape-flow}` / `fanout-v3` boards and
their scores), bare flows with a common first stage, and bare routers asking `Grid` / `Escape` / `GlobalGraph` of the
input board without asking `Obstacles` themselves. Outputs changed only where the budget (or a step's share) binds; the
shift is `cost_units` of a board per missed charge (<= 0.5 % of 2e8). Earlier battles (`archive/zoo-baseline`, std,
`--par 12`) may hold such records; they are not reproducible by `zoo run` where it happened.

## Score (round loop, 2026-11-26)

Owner-decided score for the round loop (`archive/zoo-round1/analyze.py`; replaces the battle's per-board rank as
the ranking, the battle leaderboard is unchanged).

- **Per key** (board, state, seed), lexicographic: completion fraction ↑ (routed ÷ connections to route on that
  board-state = (input unrouted − unrouted) ÷ input unrouted), via_violations ↓, wall > 60 s (0/1) ↓, vias ↓,
  skew ↓, bends ↓, length ↓. Used for the oracle (best entry per key) and win counts.
- **Per entry**: PRIMARY mean completion fraction over boards (seeds averaged per board-state, keys with 0
  connections to route left out and counted), with a bootstrap 95 % interval (2000 resamples of board names, both
  states of a board together, RNG seed 1); then the share of jobs over 60 s; then the mean per-board normalised rank
  on (via_violations, vias, skew, bends, length), ties averaged.
- **Wall time is a penalty after unrouted, not a cap**: a job over 60 s is not discarded, it only loses to an
  equally complete one. The 180 s hard cap (budget deadline) stays; an entry with any panic / failed job or
  `wall_cap` on > 5 % of its jobs is flagged "not rankable as is" (still listed).
- Reported, never optimised: total unrouted, KiCad unrouted where truth rows exist (`--truth`), guard events.
- Entry = algo + wrapper group (`<algo>+w2`, `<algo>+w`, bare). Several `--rec` dirs are merged, a duplicate
  (entry, board, seed) keeps the later dir's record. Entries missing keys are listed as incomplete, not ranked
  (`--intersect`: rank on the common keys, battle1 behaviour). `--oracle`: oracle completion, gap per entry,
  connections no entry closes, per-stratum oracle; `--strata`: per-stratum winners (split, kind, state, size,
  family). Battle 1 Stage A rescored: `archive/zoo-round1/stageA-rescored.md`.

## Budget standard

Work units per second, single job on this machine (20 cores; load average 6-9 from other agents), budget 2e8:

| board (pads) | pathfinder-v1 units / s, wall | greedy-lee units / s, wall |
|---|---|---|
| kicad-ecc83 (34) | 0.1 M, 0.04 s (done early) | 1.6 M, 0.01 s |
| nrfmicro (137) | 3.0 M, 1.5 s | 3.8 M, 0.06 s |
| vesc-bldc4 (427) | 3.0 M, 4.3 s | 3.4 M, 0.15 s |
| olimex-esp32-poe (590) | 3.5 M, 43 s | 5.9 M, 0.8 s |
| glasgow-revC3 (1145) | 2.6 M, 20 s | 4.7 M, 3.2 s |
| hackrf-one (1639) | 2.8 M, 65 s | 4.8 M, 12.8 s |
| kicad-video (2118) | 3.1 M, 65 s (budget) | 5.3 M, 20 s |
| rex pre-regions (2076, 6 layers) | 2.0 M, 102 s (budget) | 5.0 M, 19 s |

The rate is nearly size independent (2-3.5 M units / s for the incumbent router), small boards stop on their own
long before the budget, so one constant is right: **the standard ranked budget is 2e8 work units** (incumbent-v2:
39-57 s wall on mid-size real boards, about 100 s on the 6-layer rex), with a **hard wall cap of 180 s per job**
(the budget's deadline; reaching it is a `wall_cap` guard event and makes that run irreproducible). `--budget
auto` exists for experiments: `clamp(2e5 x pads, 1e8, 2.5e8)` (`arena::budget_auto`). Full-board work that an
algorithm requests is charged to its budget: `score::fast` and every `ctx.ir` build cost `cost_units(board)` =
100 units per copper item (pads, tracks, vias, fill polygons), once per run and (board, IR, params), whether a
shared cache had it or not (`Budget::charge_once`), so a run's spending depends on the run alone. That includes
what a build requests itself (the refill inside `score::fast`, the obstacles inside `Grid` / `FillSafe` / `Escape`,
...): a build runs on a recording budget (`Budget::recorder`) and its charges are stored with the cached value and
replayed onto every run that gets it (`IrCache::get_ctx`; fixed 2026-11-26, see "Order independence"). The arena's and
the guards' own scoring is not charged.

**`--budget size`** (P1b, opt-in; the planned `kopt route` default): `budget_size(pads, layers) = clamp(k x pads x
copper layers, 5e7, 1.5e9)` with `k = SIZE_UNITS_PER_PAD_LAYER = 1.5625e5`. Calibration: over the 94 train +
validation board-states of the Round 3 records the median of pads x copper layers is 1280, so `k = 2e8 / 1280` gives
the median board exactly the standard ranked budget (2e8). Records of the same run (incumbent-v2, seed median): used
units per pad x layer is about 2.7e3 on the boards that stop on their own (86 of 94) and the 8 that spend the budget are
the big ones (mch2022 6192, rex-pre-regions 12522 pad-layers), which `size` gives 9.7e8 and 1.5e9 (cap). `auto` and the
`zoo run` / `zoo battle` defaults (1e8 / 2e8 fixed) are unchanged, so every record and harness run reproduces.

## Window metering (2026-11-27, branch `zoo/r1-window-metering`, T4, `archive/zoo-round1/ab/window-metering.md`)

Why lns-window+w2 / tile-solve+w2 hit the 180 s cap: per window they crop, splice (`window::try_splice`) and
`score::score` the whole board, charged 1 unit per item. Measured (kicad-video@half, lns-window): 89 windows, 131 s
in the splice, 12 s in the scores, 19 s in the inner router. The splice was slow because `canon::normalise_group`
split every free track against its whole (net, layer) group with `split_at_junctions` of the group, whose output
for the other k-1 tracks it threw away: O(k^3) per group (2.3 s per splice on kicad-video, 5.7 s on rex-live).
- **Core fix (output-identical):** `general::split_seg_at_junctions(i, segs)` = the parts of segment i of
  `split_at_junctions(segs)`; canon uses it (O(k^2) per group). Splice now 1.1-2.8 x a `score::score` (was 3-63 x).
  Every board build is faster; no output moves (12 / 12 Round 1 jobs of other entries, 14 / 14 uncapped
  lns-window / tile-solve jobs hash-equal).
- **Metered variants** `lns-window-m`, `tile-solve-m` (originals unchanged: tile-solve is a member of portfolio /
  auto / race / select entries): crop 0.3, splice 3, every score 1 x `cost_units` (measured ratios,
  `lns_window::calibrate_window_charges`); LNS splices a window only when its own small-board score improved;
  tile-solve-m sizes the tiling so the full-board steps take at most half of the tile share and never spends the
  final pass's share.
- Result on the ticket's 20 keys (load 25-60 on 20 cores): lns-window-m+w2 0.7372 vs 0.6977 (+3.9 pts, CI
  [+1.4, +6.8]), 4 / 20 wall caps (all started at load >= 52; Round 1: 15 / 20); tile-solve-m+w2 0.7753 vs 0.7945
  (-1.9 pts [-3.6, -0.6]), 1 / 20 caps: honest metering costs tile-solve search (fewer, larger tiles on rex and
  kicad-video). The canon fix alone keeps tile-solve+w2's outputs and removes most of its caps at moderate load.

## Truth scoring (KiCad)

`zoo writeback` turns the output board into edits against the *raw* model of the state's `.kicad_pcb` by content
(raw tracks covered by output tracks of the same net / layer / width are kept, others ripped by KiCad uuid; output
copper not carried by the *kept* raw tracks added; vias by content key; footprints moved only when their reference
is unique; teardrops that went with ripped tracks listed). Its self-check re-applies the edits in Rust and diffs
canonically, pairing pieces that differ only by the writer's nm truncation (`check`; before 2026-11-27 it compared
exact nm keys and was non-zero on almost every board, so it caught nothing — see "Write-back fix" below). `scripts/zoo_truth.py` re-runs the job (the board hash must equal the record's), applies
the edits with pcbnew on a copy (synthetic boards: onto the materialised and re-extracted start board; never
materialise an output model directly — the Rust model drops keys like pad shapes), then refill, KiCad unrouted,
DRC signature diff against the start board.

Run on 6 train boards (budget 2e8; `archive/zoo-baseline/truth/`), unrouted fast / KiCad:

| board | noop | pathfinder-v1 | incumbent-v1 | incumbent-v2 | escape-then-pathfinder |
|---|---|---|---|---|---|
| bga-p1.0-n8-l4-s1 (synth) | 62 / 62 | 14 / 14 | 1 / 1 | 0 / 0 | 14 / 14 (+1 track_dangling) |
| ring-qfn32-p0.5-l2-s1 (synth) | 62 / 62 | 2 / 2 | 0 / 0 | 0 / 0 | 2 / 2 |
| kicad-pic-programmer (2 layers) | 86 / 86 | 0 / 0 | 0 / 0 | 0 / 0 | 0 / 0 |
| nrfmicro (2 layers) | 85 / 85 | 5 / 5 | 6 / 6 | 6 / 6 | 7 / 7 |
| olimex-esp32-poe (4 layers, pours) | 278 / 270 | 100 / 118 | 42 / 71 | 41 / 73 | 82 / 108 |
| vesc-bldc4 (4 layers, pours) | 209 / 206 | 112 / 121 | 75 / 89 | 74 / 90 | 100 / 114 |

20 of 30 agree exactly; every disagreement is on a board with copper pours, and almost all of it is the zone net
GND: KiCad's refill after the new copper isolates fill pieces and starves thermals (new DRC types
`isolated_copper`, `starved_thermal`), the fast scorer keeps the stale fills (olimex incumbent-v2: GND fast 0,
KiCad 29). Signal nets differ by 1-2 on a few nets. The first truth run also found 46 new `hole_clearance`
violations at mounting holes whose pads carry a 1.55 mm own clearance (not in the model then: fixed, see `Pad::
clearance`) and a write-back move of a repeated reference (fixed). incumbent-v1's fan-out adds vias below the
board's via rules (`via_diameter`, `drill_out_of_range`, `annular_width`: the fixed `--fanout-vias 0.4,0.2`
alternative); `escape-then-pathfinder` leaves one `track_dangling` on the BGA board (prune-stubs). The re-run hash
matched in 29 of 30 (incumbent-v1 on vesc: its unmetered fan-out takes ~100 s, so the router's time limit — the
budget's wall deadline — binds and the result depends on the machine).

### Write-back fix (2026-11-27, branch `zoo/r1-fill-island-scorer`, `archive/zoo-round1/ab/fill-island-scorer.md`)

Round 1 truth showed fast < KiCad by 6-14 on rex-live and +11/+12 on two rex-pre-regions rows, read as stale fill
islands. It was the write-back: an output track covered by a raw track was not written even when that raw track
was ripped (the output reuses part of it and turns off), so KiCad scored a board with gaps (`track_dangling`). Now
only *kept* raw tracks stand in for output copper. Train truth rows (36): within +-2 27 -> 34, mean abs gap 2.97 ->
0.50, and the KiCad order of the train top 6 now equals the fast order. The fast scorer is unchanged; the remaining
gaps are zone nets, +-1 mostly (worst olimex push-shove+w2 +3). `zoo_truth.py --writeback-kopt-rs` writes back with
another binary than the frozen re-run one.

## Guards (arena side, `zoo/guard.rs`)

- Stage on its own thread, `catch_unwind`, wall timeout (1.5 x wall + 10 s, then the budget is cancelled): a
  panic, error or timeout scores as the input board.
- Purity: the input hash is recomputed after the run.
- Legality: new copper (content diff to the input; pieces of input tracks re-split or merged by the canonical
  form are not new) must pass `check_new_copper` and the board's via types. The guard checks the *written* copper
  (`apply::iu` truncates every coordinate to whole nm, as pcbnew's `FromMM`) with `obstacles::GUARD_SLACK` = 4 nm
  of tolerance (routers check their candidates exactly): KiCad 10 DRC accepts a clearance up to 500 nm short
  (measured with `kicad-cli pcb drc`: 500 nm passes, 501 nm fails), and an exactly-legal candidate could lose
  1 nm in writing (all guard drops of pathfinder-v1 / greedy-lee / incumbent-v2 on 6 train boards were this).
  `apply::snap_routes` gives the copper `Board::apply` writes, for a check that must agree bit for bit. Fixed-copper violators are dropped
  first, then conflicts between new copper by greedy max-degree drop. A dropped net loses all its new copper.
- Never worse, `--never-worse strict|soft|off` (default `soft`). Strict: a regressed net gets its input copper
  back and new copper of other nets in the way is dropped, repeated to a fixpoint. Soft: restored only where the
  input copper is legal on the output as it is, else recorded as `regressed`. Measured on rex (input: the 419
  board, output: the handed-off 53 board): the fast scorer finds exactly the 10 regressed nets of E26; soft
  restores 0 of them (other nets' copper lies on every old path, as `restore` found in E25); strict restores all
  10 but cascades to 44 restored and 95 dropped nets: unrouted 53 -> 365. Strict is the contract for the test
  suite (an algorithm should not regress a net at all), soft is what the arena applies.
- Budget overrun (> 5 %) is recorded, not repaired.
- Annular ring (T5, `archive/zoo-round1/ab/annular-via.md`): `Rules::min_annular` is the setup `min_annular`, raised
  by any unconditional DRU `annular_width`. `Rules::legal_via` makes every `Rules::via` / `via_at` / `region_via` legal:
  a short ring first gets a smaller drill (`max(min_drill, d - 2 min_annular)`, same copper), and the pad grows only
  below `min_drill`. Measured: shrinking the drill beats growing the pad by +6.5 pts summed over the 9 stressed cells
  where they differ. `Obstacles::check_via`, and with it the guard, rejects `(d - drill) / 2 < min_annular`. On 8
  stressed train boards: 0 / 11 846 short-ringed new vias (Round 1: 7 656 / 12 134). Legal vias cost 0.9-1.2 pt
  completion against the Round 1 binary's illegal ones. Plain boards are hash-equal, 48 / 48.

## Fast scorer (`zoo/score.rs`)

Signal nets by KiCad's anchor rule (`conn::unrouted`); zone nets by fill islands as stored in the model
(last-known fills, `place::plane_nets`) plus joins through live thermal spokes. On rex: 53 board 53 (51 + 2) =
KiCad 53; 419 board 420 (275 + 145) vs KiCad 419 (275 + 144: GND 114 vs 113; KiCad refills before counting, the
model has the fills as saved).

## Known limits

- No zone refill inside the zoo: after new copper the fills are stale (both `Model::apply` and the scorer use the
  last-known fills, consistently). KiCad truth scoring (refill + DRC) is Phase 2.
- Canonical form merges collinear tracks and splits at junctions, so some tracks get content-derived uuids that
  KiCad does not know (rex 419: 101 of 3238 tracks); `zoo writeback` matches by content. The canonical form was
  not idempotent on boards with overlapping tracks (rex 419: 3213 tracks on the first pass, 3207 on the second);
  fixed (duplicate pieces dropped before merging, split / merge to a fixpoint): board hashes of such boards
  changed.
- Plane layers: the KiCad layer types are in the model now (`Layer::kind`); they decide when informative (some
  layer power / mixed); boards whose layers are all `signal` (KiCad's default; 21 of 26 real boards) still use the
  heuristic (zones over >= 50 % and no tracks), which cannot tell a filled signal layer from a plane when ripped.
- **Stale fills are the largest fast-vs-KiCad gap** (truth run, below): new tracks and vias cut zone fills and
  starve thermals after KiCad's refill; the fast scorer keeps the last-known fills and does not see it.
- Footprint flips in `Model::apply` are not verified against pcbnew (no flow here flips); rotations follow
  KiCad's `RotatePoint`, translations are verified.
- `incumbent-v1` loses against `scripts/pipeline.py`: no KiCad refill between stages, fast-scorer judge, fixed
  stage list.
- The placer (`fanout-v2*`) is not metered inside; it charges one unit per pad up front.

## Model additions (Phase 2)

All serde-default and skipped when empty: old model JSONs load and hash as before.
- `Zone::teardrop`: KiCad teardrop areas. `Model::zone_nets` ignores them (teardropped nets are signal nets
  again; on olimex-esp32-poe reference 608 of 628 zones were teardrops); their fill is an obstacle / same-net copper
  of their net's tracks and goes when `Model::apply` rips those tracks.
- `Layer::kind` (`type` in JSON): signal / power / mixed / jumper from the board's layers block.
- `Pad::polys`: per-layer outlines when one polygon does not describe the pad (several primitives, padstack
  modes); `Pad::clearance`: the pad's / footprint's own clearance override (applied as a minimum to copper and
  hole, in the obstacle model and the grid).
- `Model::copper`: copper graphics (footprint / board shapes and texts, net-tie bridges: `net_tie` nets may touch
  them): obstacles only. `Model::features`: counts for stratification (teardrop_zones, net_tie_footprints,
  multi_shape_pads, custom_pads, padstack_modes, blind_vias, micro_vias, copper_graphics, arcs; not hashed).
- Blind / buried vias of the input are obstacles on their own span (unchanged); new vias stay through.
- Corpus: `corpus/fetch.py --steps extract` re-extracts every state in place (done for all 119 real / rex states);
  `scripts/corpus_stats.py` shows `types` / `feat` columns.

## Zone nets (Phase 2)

`derive::net_kinds`: `Signal`, `Plane` (zone net with fill on some layer: join by via), `ZoneTracks` (zone net
without any fill: tracks); `derive::fill_layers`, `nearest_fill`, `zone_nets_scored`. Stage `zone-connect`
(`zone-connect-vias`: first phase only): per open pad component of a plane net a via into the main fill (in the pad,
else on rings around it with a stub), then Lee tracks from what is still open to the nearest same-net copper,
fill cell or via landing in the fill. Measured on 6 train boards, ripped (fast scorer, budget 2e8):

| board | connections | zone-net share | zone open | after fanout-v2 | after zone-connect | fanout-v2 + zone-connect |
|---|---|---|---|---|---|---|
| hackrf-one | 1233 | 56 % | 413 | 5 (31 s) | 2 (1.5 s) | 2 |
| olimex-esp32-poe | 364 | 37 % | 55 | 13 (23 s) | 0 (0.2 s) | 1 |
| glasgow-revC3 | 879 | 57 % | 370 | 61 (303 s) | 7 (0.8 s) | 11 |
| kicad-video | 1458 | 27 % | 275 | 0 (25 s) | 0 (1.7 s) | 0 |
| vesc-bldc4 | 308 | 56 % | 73 | 54 (34 s) | 15 (0.2 s) | 14 |
| antmicro-lpddr4 | 344 | 82 % | 270 | 21 (81 s) | 0 (0.6 s) | 1 |

`incumbent-v2` (zone-connect vias, pathfinder-v1, zone-connect, complete, zone-connect, tidy) is the config-free
reference flow; A/B on 10 train boards in `archive/zoo-baseline/ab/` (mean normalised rank 0.27 vs 0.33 / 0.43 for
the other orders, pathfinder-v1 alone 0.97; total unrouted 483 vs 1728).

## Baseline (2026-11-26, `archive/zoo-baseline/`)

`archive/zoo-baseline/run.sh`: train split, `ripped` (33 boards) and `half` (28 boards), every registered
algorithm bare plus every bare router inside the standard wrapper (`--wrap std`, 36 entries), 1 seed, budget 2e8,
wall cap 180 s, `--par 12` (results do not depend on it; wall times do: 2070 of 2196 jobs ran with the load
average above 15). Mean normalised rank, total unrouted over the boards (input: ripped 7635, half 5811):

| ripped | rank | unrouted | half | rank | unrouted |
|---|---|---|---|---|---|
| tile-solve+w | 0.224 | 839 | topo-rubberband+w | 0.210 | 1094 |
| line-probe+w | 0.241 | 975 | astar-ripup+w | 0.249 | 1206 |
| lns-window+w | 0.241 | 1067 | line-probe+w | 0.270 | 1253 |
| pathfinder-v1+w | 0.253 | 1103 | lagrangian+w | 0.271 | 1050 |
| incumbent-v2 (best bare) | 0.255 | 1135 | tile-solve+w | 0.281 | 997 |
| noop+w (the wrapper alone) | 0.322 | 1207 | incumbent-v2 (best bare) | 0.356 | 1271 |
| incumbent-v1 | 0.379 | 1923 | incumbent-v1 | 0.426 | - |
| pathfinder-v1 (bare) | 0.634 | 3541 | | | |

Per stratum (ripped / half): real boards tile-solve+w / topo-rubberband+w, synthetic sa-order+w /
line-probe-then-pathfinder, rex tile-solve+w; size L tile-solve+w (both), M tile-solve+w / topo-rubberband+w,
S sa-order+w / line-probe-then-pathfinder. The wrapper's zone-net stages are most of the gain over bare routers:
the wrapper with `noop` as the router already beats every bare router except incumbent-v2. Jobs over 60 s
(under the load above): incumbent-v1 25, lns-window(+w) 21-22, the fanout-v2 flows 14-15 (astar-ripup-flow,
lagrangian-flow, multilevel-then-complete; the unmetered fan-out alone took 303 s on glasgow and hit the cap),
tile-solve(+w) 14, pathfinder-v1(+w) 10-11, incumbent-v2 9.

## Core fix-up (2026-11-26, branch `zoo/fixup`, `archive/zoo-fixup/`)

A/B on 6 train boards (bga-p1.0-n8-l4, kicad-pic-programmer, nrfmicro, olimex-esp32-poe, vesc-bldc4,
hackrf-operacake), ripped + half, 2 seeds, budget 2e8, bare and `--wrap std`; total unrouted (guard drops):

| change | pathfinder-v1 | pathfinder-v1+w | greedy-lee | incumbent-v2 | negotiate-v2 |
|---|---|---|---|---|---|
| zoo-base | 738 / 185 (5) | 328 / 95 (3) | 854 / 183 (2) | 331 / 82 (3) | 849 / 434 |
| via-track kernel (`grid::kernel_vt`) | 708 / 178 | 327 / 90 | 820 / 171 | 326 / 80 | = |
| + segs_cross, guard nm slack | 699 / 172 (0) | 321 / 90 (0) | 818 / 164 (0) | 320 / 77 (0) | = |
| + seeds by stage name (reseed noise) | = | 327 / 94 | = | 317 / 80 | = (+w 389 -> 408) |
| + Escape IR changes, outline row scan | = | = | = | = | = |
| + negotiate-v2 on the shared kernel | | | | | 847 / 252 |

- **Via-track kernel**: a 45-degree step whose end cells were outside the end-cell kernel passed up to half a
  diagonal closer to a via (`kernel_vt` adds the nearer end cell of every such step; smaller than negotiate-v2's
  private `sqrt(r^2 + 1/2)` disc, which it now replaces: bare half 434 -> 252). `pathfinder-v1` outputs change on the
  train boards; same seed twice gives the same hash, and `pathfinder-v1` == `kopt-rs route` still holds on the
  canonical rex 419 model with its kopt.toml (seed 3, 1e8: hash c2804d2e..., the same as in Phase 1: the config
  regions' kernels there did not hit the diagonal case).
- **segs_cross**: orientation within 1e-9 mm of the line is collinear (scale-aware), and a proper crossing needs
  strict sides (one zero and one sign on each side made disjoint collinear pieces "cross": 966 of 120 000 random
  near-collinear pairs got distance 0 before).
- **incumbent-v2 illegal copper** (hackrf-operacake half seed 1, `/!OE`): pathfinder-v1's tracks at exactly the
  clearance, 1 nm short after truncation (130.6195 -> 130.619499); gone with the guard slack.
- **Escape IR**: `escape::detect` includes the tolerant array refit (`detect_binned` is the old one; a 144-ball
  0.65 mm BGA with jittered ball polygons was found with fewer balls); `build_array` reserves per layer only what is
  on the lattice sites there (pads on the pad layer, in-pad vias), so a 0.65 mm BGA with 0.3 mm balls has a lane
  per channel; public helpers (`Common`, `common`, `via_cands`, `run_checks`, `exit_pts`, `in_own_fill`, ...,
  `escape_flow::with_copper`, `global_corridor::Maze`). No effect on the 6 boards above (no fine-pitch array).
- **Grid outline**: row scan + R-tree instead of O(cells x outline segments); hash-equal on 44 / 44 jobs; wall
  4.6 -> 4.1 s for greedy-lee on crkbd-corne-cherry (1510 outline vertices), no change on simple outlines.
- **Corpus re-extraction**: `corpus/fetch.py --steps extract` (43 boards ok; orangecrab and tinyfpga-bx failed as
  before): zone `min_thickness`, `island_mode`, `island_area`, `hatch` are in the models now. `refill_truth.py` on
  the 24 rows of `archive/zoo-refill/` that its records reproduce (6 boards x 4 wrapped routers, zoo-base binary):
  delta within +-2 of KiCad 23 / 24 before and after (one row 146 -> 145, KiCad 144), full 14 / 24 both, stale 8 /
  24 both: the refill validation had already read these settings from the KiCad model, so nothing moved.
- **Scorer speed**: `refill::delta_memo` memoises edge trees and the per-zone-layer cut-and-open by content
  (`IrCache::memo`, exact: `delta_memo_is_exact`). Repeated scores of nearly identical boards (bench
  `score_sequence_bench`, half boards plus 0..11 short F.Cu tracks): olimex 419 -> 281 ms, vesc 159 -> 119 ms,
  hackrf-one 1049 -> 948 ms per score (stale 15 / 11 / 72 ms). The <= 3 x stale target is **not** reached: the
  cost is the cut-and-open of the large fills on every layer that gets new copper (a stored KiCad fill already
  has hundreds of items within clearance, so every touched plane re-opens a fill-sized window).

## Standard wrapper v2 (`--wrap std2`, 2026-11-26, `archive/zoo-fixup/std2/`)

`arena::STD2_WRAP` = `{escape-flow}, fanout-v3, @:3, ?zone-connect, ?complete:1, prune-stubs2, ?zone-connect, tidy,
polish` (`{x}`: forked, only on boards with a package the escape IR detects). Chosen by measurement: train split,
ripped (33 boards) and half (28 boards), 2 seeds, budget 2e8, router pathfinder-v1, default `delta` scorer,
derived regions on; mean normalised rank among the variants (lower is better), totals over all (board, seed):

| variant | ripped rank | unrouted | via_viol | half rank | unrouted | via_viol | wall (ripped + half) |
|---|---|---|---|---|---|---|---|
| V0 `std` | 0.806 | 2194 | 63 | 0.682 | 2040 | 278 | 2946 s |
| V1 fanout-v3 for ?zone-connect-vias, prune-stubs2 | 0.792 | 2079 | 30 | 0.722 | 2169 | 228 | 3129 s |
| V2 V1 + polish | 0.422 | 2056 | 28 | 0.499 | 2150 | 228 | 4446 s |
| V3 V2 without escape-flow | 0.369 | 2124 | 2 | 0.455 | 2045 | 172 | 4100 s |
| **V4 V2 with {escape-flow} (std2)** | **0.319** | 2091 | 2 | 0.399 | 2137 | 178 | 5189 s |
| V5 V4 + ?dogbone-fanout, ?ring-fanout first | 0.407 | 1997 | 194 | 0.385 | 2042 | 695 | 5586 s |
| V6 V4 + ?dogbone-fanout, ?ring-fanout-tv1 first | 0.386 | 1999 | 22 | 0.359 | 2026 | 305 | 5804 s |

Head to head: std2 vs std rank 0.121 / 0.879 (ripped), 0.286 / 0.714 (half). V4 vs V6 0.439 / 0.561 (ripped),
0.545 / 0.455 (half): a tie on the mean (V6 routes 92 + 111 more connections but has more via violations and is
slower); V4 is the simpler flow. Escape-flow: always on (V2) < off (V3) < forked (V4) in both states; the on / off
rule fitted in `archive/zoo-portfolio/escape-lofo.json` lost to always-on under leave-one-family-out (1451 vs 1428
unrouted for tile-solve), so the forked step (no fitted parameter) replaces both. The fork doubles the routing work
on boards with a package: std2 costs ~1.75 x the wall time of std at the same work budget.

## Derived regions A/B (2026-11-26, `archive/zoo-fixup/regions/`)

`ctx.rules` adds the neck-down regions of `zoo::ir::regions` when the configuration has none; `[rules]
derive_regions`, `derive_perimeter` (regions also for QFN / QFP / SON / connectors) and `derive_via` (`minimum`:
the board's smallest legal via, the default since this A/B; `largest`: the largest that fits the pocket). Train,
ripped + half, 2 seeds, budget 2e8, pathfinder-v1 inside the std2 template; mean rank among the four:

| config | ripped rank | unrouted | via_viol | half rank | unrouted | via_viol |
|---|---|---|---|---|---|---|
| regions on (arrays + perimeter, largest via) | 0.457 | 2093 | 2 | 0.449 | 2096 | 185 |
| arrays only (`derive_perimeter = false`) | 0.543 | 2190 | 3 | 0.521 | 2148 | 190 |
| **minimum via (`derive_via = "minimum"`)** | **0.442** | 2093 | 2 | **0.432** | 1971 | 188 |
| regions off | 0.558 | 2215 | 3 | 0.598 | 2412 | 205 |

Perimeter regions help (keep them); the minimum via is the default. Bare pathfinder-v1 (ripped, 2 seeds): on 7172
unrouted / rank 0.470, arrays only 7165 / 0.515, off 7175 / 0.515: on the train split regions do not hurt the
bare router. The Escape IR, the pattern stages and fanout-v3 take a package's neck-down width / via from the
regions (`Rules::width_at` / `via_at`), one source with the router (A/B on 13 BGA / QFN boards: ripped equal,
half 1873 -> 1831 unrouted).

## Big polygons (2026-11-27, T1 `zoo/r1-big-poly-obstacles`, `archive/zoo-round1/ab/big-poly-obstacles.md`)

A net-less copper graphic of 43 756 vertices over the whole mch2022-badge outline was one `Shape::Poly` item. Every
clearance query, grid cell and refill window paid all of its vertices. 164 / 180 mch2022 jobs hit the guard timeout.
The refill also gave the scorer one capsule per edge: 0.9 M points in one boolean op, 100 s and 2.7 GB per `zoo score`.

**Change.**
- `obstacles::copper_items` splits a graphic above `geom::BIG_POLY` = 2000 vertices into pieces of at most 64
  vertices (`geom::split_poly`, exact half-plane cuts, holes supported, memoised).
- A ring that is not simple is first resolved by an even-odd `i_overlay` union.
- Refill dilates a piece by one outline offset (`dilated_item`).
- The arena scores the input before the job's deadline starts and records both scoring times in `RunRecord::score_s`.
- Below the threshold nothing changes: the largest train / heldout graphic has 1 061 vertices. Zone fills are not split.

**Measured.**
- Train stand-in, vesc-bldc4 plus a 44 000-vertex band: `zoo score` 100.6 s -> 0.64 s.
- Acceptance on 8 boards x {noop+w2, esc4} x 2 seeds, quiet machine:
  - no guard events;
  - stress wall within 1.5 x plain + 5 s on 32 / 32;
  - completion -0.02 / -0.82 pts;
  - plain outputs equal to Round 1 on 32 / 32.
- A/B on 10 plain train boards (incl. rex-live and kicad-video fills) x 3 entries x 2 seeds: 60 / 60 identical
  `board_out` and `used`.

## Portfolio with a pfan-before tail (Round 1 T3, 2026-11-27, `archive/zoo-round1/ab/portfolio-pfan-member.md`)

`portfolio-merge-esc4-pfan-tail` (`zoo/algos/portfolio_pfan.rs`): esc4's four members exactly as in esc4, then
`pfan-before` alone on what they left unspent of their allowances (not run, and not a merge member, when they spent
it), esc4's per-net merge over all members and finishing pass + `prune-stubs2`. Train, seeds 0-1, budget 2e8, `--wall
900`: the ticket's 12 board-states 0.8494 -> **0.8704** (+2.11 pts, paired 95 % [+0.86, +3.53]), its 12 T2 board-states
0.8583 -> 0.8609 (+0.26 [-0.04, +0.75]); >60 s share +12 points (pfan-before runs after the members: median +23 s where
it runs). The gain is on boards < ~800 pads; on larger ones esc4's members spend the budget and the run is esc4's.
Measured and dropped: pfan-before as a 5th *parallel* member (1/5 or 1/3 of the member budget) — the budget is
zero-sum and binds on every large board, the esc4 members lose there what pfan-before brings on the small ones (1/3:
T2 -0.27 pts, 21 more unrouted). `--wall 180` at load 40-65 capped every rex job (results load-dependent): A/Bs of
large boards on a loaded machine need a deadline that does not bind.

## Phase 1 results (2026-11-25, `archive/zoo-core/`)

- `pathfinder-v1` == `kopt-rs route --work-budget U` (same flags, seed, canonical rex 419 model, kopt.toml):
  identical board hash at U = 1e8 (seed 3, round 0) and U = 1.2e9 (seed 5, three blocker rounds); budget used
  100 008 836 / 1.2e9 + 1 716.
- `Model::apply` == pcbnew `apply_edits` on rex 419 (fan-out v2 edits: 237 segments, 114 vias, 5 rips; shove edits:
  2 moves, 11 segments, 6 vias): same tracks and vias after the canonical form; moved pads within 1 nm.
- Battle (config-free, budget 2e8, seed 0; fixtures + rex 419 + rex 53), run twice: identical leaderboard (md5
  d490b9a2). Overall mean normalised rank: incumbent-v1 0.31, pathfinder-v1 0.40, greedy-lee 0.48, noop 0.81.
  rex 419: incumbent-v1 173 (2 nets regressed, soft guard), pathfinder-v1 299, greedy-lee 342, noop 420.
  rex 53: all 53 (without the config's BGA region nothing more routes).

## Round 1 improve step: outcomes (2026-11-27)

Tickets from `archive/zoo-round1/TICKETS.md`; A/B write-ups under `archive/zoo-round1/ab/` on each branch.

| ticket | branch | result | decision |
|---|---|---|---|
| T1 big-poly-obstacles | `zoo/r1-big-poly-obstacles` (6285502, 10948db) | all acceptance criteria pass on a quiet machine: 0/32 stress jobs capped, plain outputs 32/32 equal, `zoo score` on the 44k-vertex stand-in 100 s → 0.7 s; second cost found and fixed in the refill (one capsule per edge → per-piece offset); A/B on 10 plain train boards: identical outputs | merged (fast-forward) |
| T2 std2-tails-for-portfolios | `zoo/r1-std2-tails-for-portfolios` (5037996) | **negative**: esc4-w2 −0.0038 [−0.0203, +0.0109], esc4-t2 +0.0010 [−0.0060, +0.0084] on 24 keys; std2 members close zone connections (0.55× esc4) but lose signal ones, the merge does not combine both | not merged; branch kept for reference (its `+w2` member resolve and `{x}` fork parsing in `portfolio.rs` are reusable) |
| T3 portfolio-pfan-member | `zoo/r1-portfolio-pfan-member` (a22ad92) | `portfolio-merge-esc4-pfan-tail` +2.11 pts [+0.86, +3.53] (T3 boards), +0.26 [−0.04, +0.75] (T2 boards); a parallel 5th member loses (budget dilution) | merged |
| T4 window-metering | `zoo/r1-window-metering` (43f0841) | canon split O(k³)→O(k²) (outputs hash-equal); `lns-window-m` +3.95 pts [+1.39, +6.79], reproducible; `tile-solve-m` **negative** −1.91 [−3.64, −0.63] | merged; `tile-solve-m` stays registered but is not entered in battles |
| T5 annular-via | `zoo/r1-annular-via` (7afa2c0) | 0 short-ring vias (Round 1: 7656/12134 on stressed boards), plain hashes 48/48 equal; completion −0.9…−1.2 pts on stressed boards vs illegal Round 1 copper | merged as a legality fix (merge rule exception: the lost completion was through vias KiCad rejects) |
| T6 fill-island-scorer (orchestrator) | `zoo/r1-fill-island-scorer` (0ff8017) | premise wrong: fast scorer was right, `zoo writeback` dropped output tracks covered by ripped raw tracks; fast-vs-KiCad mean gap on train truth 2.97 → 0.50 | merged (truth tooling fix) |

Measurement note: during the improve step 6 agents shared the machine (load 25–65); wall-cap criteria were evaluated with `--wall 900` or re-runs. Round 2's battle re-measures every merged change on a quiet machine with `RAYON_NUM_THREADS` capped per job.

## Round 2 freeze (2026-11-29, tag `zoo-round2`, `archive/zoo-round2/`)

- Harness: `sched.py` sets `RAYON_NUM_THREADS = max(2, cores // par)` per job and records `rayon_threads` and
  `sched_load1` [start, end]; `analyze.py --boards REGEX`, a truth row applies only to its own seed (Round 1's
  KiCad column was x3 with seeds 0-2); score unchanged.
- Records: every log event has `t_s` (wall s since the job's deadline started, `MemSink`); pipeline `step` /
  `judged` / `fork` events carry `parent_used` and `job_used` (root budget, cumulative over fork branches). Logs
  only: 5 / 5 train jobs hash- and `used`-equal to the Round 1 frozen binary (`hashcheck/compare.json`).
- Entries: `ENTRIES.md` (validation top 12 + noop+w2 / pathfinder-v1 / incumbent-v2 + esc4-pfan-tail,
  lns-window-m+w2). Launch: `stages.sh`.

## Thread budgets (Round 2 harness H1, 2026-11-29, branch `zoo/r2-thread-pools`, `archive/zoo-round2/ab/thread-pools.md`)

A job's thread budget is the global rayon pool (`RAYON_NUM_THREADS` / `--threads`) divided by `--par` (min 1);
`zoo/pools.rs`. At `--par 1` the job uses the global pool itself; at `--par > 1` each slot has its own pool, which
the guard runs the stage in (`pools::job_pool`) and the arena scores in. Portfolio members (`run_parallel`) each
install a pool of `max(1, caller / k)`. No path builds a pool above its caller's budget. Records carry
`job_threads` and `threads_max` (sampled process thread count). Frozen Round 2 binary: 43-50 threads per job at
`RAYON_NUM_THREADS=2`; now `B + 3 + Σ k(1 + max(1, B/k))` (auto-1 5, esc4 13 at B = 2). Outputs: 20/20 hashcheck
jobs board_out- and used-equal at 2 / 20 threads and vs the frozen binary.

## Margin graphics are board edges (Round 2 T2, 2026-11-29, `zoo/r2-margin-edges`, `archive/zoo-round2/ab/margin-edges.md`)

KiCad's DRC tests `copper_edge_clearance` against every shape on Edge.Cuts **or Margin**: board-level and
footprint graphics, stroke width and fill included; texts are not edges. Measured with kicad-cli 10, probes in the
evidence. The zone filler knocks Margin out too.
- **Model.** `Model::edge_items` (`kopt_model` 2): the merged effective areas of all Margin shapes (ERROR_OUTSIDE).
  It is serde-default, written and hashed only when non-empty, so boards without Margin keep their hashes.
- **Obstacles.** The rings of the edge items are edge rings (copper-to-edge distance, like the outline). Their
  areas are `Obstacles::edge_solid`: `edge_ok` (so every check and the guard) and the grid's outline mask treat
  them as outside the board.
- **Measured** (train, 8 boards x {pfan-tail, portfolio-merge-5} x 2 seeds):
  - stand-ins with `make_margin_stress.py`: 0 new Margin violations on 32 / 32 rows (frozen: 47-154 per row);
  - plain outputs hash-equal on 28 / 28 jobs; nrfmicro (a real Margin rectangle) moves with equal KiCad
    unrouted.
  - Completion on the stand-ins 0.70 vs 0.90 plain. Their lines partition every board: the pad-count bound is
    0.887.
  - Most of the rest: the plane model joins pads only to the main fill group, so pads next to a cut-off fill
    piece stay open, and fanout-v3 spends its budget looking for the main group. That is a follow-up.
- **Freeze.** Re-extract the states whose board has Margin graphics (train: nrfmicro; validation: ice40 at least).

## Wall trim (Round 2 T4, 2026-11-30, branch `zoo/r2-wall-trim`, `archive/zoo-round2/ab/wall-trim.md`)

- `portfolio::warm_scores`: the members' fast scores are built in parallel (caller's rayon pool, uncharged side
  budget) before the unchanged sequential `score::fast` loop, which then hits `ctx.ir` and charges the same
  (`IrCache::get_ctx` replays build charges): `board_out` and `used` equal to the Round 2 records on 72 / 72 jobs.
  Used by `PortfolioMerge` and `WeightedMerge`. The scoring phase shrinks ~65 % (6 % → 2 % of wall), i.e. ≈ −4 % of
  wall; the ticket's ≤ 0.93 wall ratio is not reachable this way (measured 0.91-1.04 under load 28-52, noise larger
  than the effect).
- `portfolio-merge-esc4-pfan-tail60` (`portfolio_pfan60.rs`): pfan-before starts once esc4's two topo-rubberband
  members are done, on the lower bound `Σ (allowance − used)` of pfan-tail's tail allowance, beside the tile-solve
  members (no serial tail, no speculation). Completion 0.8576 vs 0.8573 (paired +0.0002 [0, +0.0006]), wall per key
  0.78-0.83 × pfan-tail; > 60 s share −17 … −21 pts load-normalised, not measurable raw on the loaded machine.
  Dropped: a speculative fixed-share tail (−0.29 pts). After H1, its member threads should take
  `pools::member_threads` pools like `run_parallel`.


## Fine-grid transactional escape (Round 2 T3, 2026-11-30, branch `zoo/r2-fine-escape-tx`, `archive/zoo-round2/ab/fine-escape-tx.md`)

`fine-escape` (`zoo/stages/fine_escape.rs`, Post): the rex escape router (`esc_route.py` + `esc_astar.c`,
DESIGN-AUTOROUTER §16 E36-E43) as a generic, metered zoo stage. Per open signal net a window (the gap between its
largest component and the nearest other one, plus 3 via pitches) is rasterised at clearance / 4 (0.02-0.05 mm):
per routing layer the keep-off of every `Obstacles` item (+ clearance + half width + one cell), a via plane with
hole clearance / hole-to-hole; counts split hard / soft (unlocked copper of signal nets). 8-neighbour A* with
through-via moves (1 unit per expansion; raster 1 unit per 16 cells). E38 transactions: soft cells cost, the soft
items the new copper conflicts with (exact check) are ripped and their nets re-routed (victim pen x4, 60 pops,
freeze after 2 rips); a ripped track leaving the window keeps its outer parts; any failure, an exact
`check_new_copper` violation or a touched net with more components restores the snapshot; dangling leaves of the
touched nets are pruned. Zone fills: walls for single-layer zone nets, a step cost for multi-layer ones (KiCad
refills); a kept crossing triggers a `score::fast` never-worse check of the output. Second pass with seeded cost
noise (E40). Entries (`zoo/algos/pfan_tail_fx.rs`): `pfan-tail-fx` (pfan-tail on the whole budget, fine-escape on
its leftover), `pfan-tail-fx-r5` (pfan-tail on 95 %), **`pfan-tail-fx-r5p`** (r5 + 3 full-board charges kept for a
final `prune-stubs2`), `pfan-tail-fx-z3` (smt: a bounded Z3 `Optimize` picks each corner target's main layer and
the order).

Acceptance (12 train board-states x seeds 0-1, budget 2e8, `--wall 900` on a shared machine): control 0.7840;
pfan-tail-fx 0.7924 (+0.85 pts [+0.20, +1.99]), r5 0.7973 (+1.34 [+0.41, +2.78]), **r5p 0.7969 (+1.29 [+0.38,
+2.75]) ≥ 0.7940**, z3 0.7898 (+0.58 [+0.15, +1.33]; vs the heuristic order 1 key better, 9 worse: negative).
Gains: rex boards (rex-live 22/23 → 18/19), glasgow, ulx3s; nothing where pfan-tail spends the budget (kicad-video,
rex-1423, crkbd) except via the 5 % reserve, which moves those keys both ways (rex-1423 s1 70 → 83). KiCad truth
(seed 0, 5 rex + ulx3s@half): KiCad unrouted ≤ fast on every row; plain pfan-tail-fx adds victims' stubs
(rex-pre-blockers +5 net `track_dangling`, over the +2 bound), r5p's final prune removes them (+0 on all 5 rex
rows); ulx3s@half counts +9 for r5p, all signature churn of capped DRC types (A/B note). Walls in-session (load 30-65): r5p paired median +5 s; no `wall_cap` at 900 s. Existing entries unchanged
(10 / 10 jobs hash- and `used`-equal to the Round 2 records; the control re-run 24 / 24).

## Finish prune (Round 3 T1, 2026-11-30, branch `zoo/r2-finish-prune`, `archive/zoo-round2/ab/finish-prune.md`)

- `PortfolioMerge` / `portfolio-merge-esc4-pfan-tail` finishing pass `portfolio::FINISH` =
  `prune-stubs2,?complete:1,?zone-connect,tidy,prune-stubs2`: the merge's dangling donor stubs are pruned *before*
  `complete` (funded by construction, and they no longer block its routes); `race-4` prunes its winner
  (`prune-stubs2!`); the registered `auto-1` / `auto-2` end with a funded `prune-stubs2!`.
- `Pipeline::then_funded` / template suffix `x!`: the last weighted step before it (and the share-0 steps after that)
  leave `FUND_ITEMS` (3) x `cost_units` plus `JUDGE_ITEMS` (1) per judged step. Pipelines without `!` budget as
  before (10 / 10 other-entry jobs hash- and `used`-equal).
- Measured and dropped: reserving the prune's units before the finish's `complete` (the ticket's proposal). On the
  boards where `complete` spends the whole budget it is near all-or-nothing (cut short, its result is judged worse
  and dropped): +10 unrouted on 8 train keys (reserve 6 `cost_units`), +7 (4); prune-first +1.
- Acceptance (train, 10 board-states x seeds 0-1 x 6 entries): completion vs Round 2 -0.06 … +0.28 pts (pm-3 +0.28
  [+0.04, +0.65], pm-5 +0.24 [+0.01, +0.52]); starved funded prunes 0; remaining KiCad stubs are a `prune-stubs2`
  geometry gap (a track through a pad with a tail past it is neither removed nor trimmed), not budget.

## Round 3 freeze (2026-11-30, tag `zoo-round3`, `archive/zoo-round3/`)

- Corpus: the Margin states re-extracted with `edge_items` (`kopt_model` 2): train nrfmicro and validation
  olimex-ice40hx8k-evb-revB1, reference / ripped / half; held-out has no Margin graphics. Every other battle state
  keeps its Round 2 hash (90 / 90), re-extraction of 10 others is content-equal (`corpus-margin.md`).
- Harness: `sched.py` keeps RAYON_NUM_THREADS = max(2, cores // par) with `zoo battle --par 1`, no longer stamps
  `rayon_threads` (the binary records `job_threads` / `threads_max`); `threads_check.py` checks `threads_max` =
  B + 3 + max over member phases of k (1 + max(1, B // k)) after each split. Truth: `zoo_truth.py` writes the net
  new DRC per type (`drc_net_by_type`, `drc_capped`; H2) and keeps the DRC reports with `--keep-drc` (H3);
  `truth_drc.py` sums them per entry.
- Entries: `ENTRIES.md` (Round 2 validation top 12 minus the retire list, z3-lns+w2 kept as the Z3 reference,
  + noop+w2 / pathfinder-v1 / incumbent-v2 + pfan-tail-fx-r5p, portfolio-merge-esc4-pfan-tail60). Launch:
  `stages.sh`.

## Round 3 result (2026-12-01, `archive/zoo-round3/REPORT.md`)

- Validation best `pfan-tail-fx-r5p` 0.8807 [0.776, 0.956] (Round 2 best 0.8886 [0.806, 0.954]); all 15 entries
  rankable; oracle 0.8880 (gap 0.0074); train best r5p 0.9331; Spearman validation / train 0.954.
- The −0.8 pts are the corpus, not routing: the Margin re-extract made `olimex-ice40hx8k-evb-revB1` legal (every entry
  −1.0 … −1.2 pts; ice40@ripped 0.53 → 0.30). Same keys without ice40: R3 best − R2 best +0.0033 [+0.0008, +0.0066].
- **Stop rule** (best validation completion gains less than its CI width, twice; design.md row 4r): **fired** (Round 2
  without mch2022 +0.0035 n.s.; Round 3 −0.0079 [−0.0316, +0.0057], +0.0033 without ice40, both far below the CI
  width 0.18). The round loop stops.
- KiCad truth (top 6 × 12 boards, seed 0): re-run hash 72 / 72, fast == KiCad 43 / 72 (gaps −2 … +1), net new DRC
  (H2, net of the cap) train 11-19 / validation 33-49 per entry, only `starved_thermal`, `track_dangling`,
  `isolated_copper`; no copper violation.
- Held-out (run once; top 10 + noop+w2 / pathfinder-v1 / incumbent-v2, 3 seeds, 35 board-states): Spearman vs
  validation −0.03 on all 35 (push-shove+w2 0.8651, incumbent-v2 0.8632, auto-1 0.8602, r5p 0.8573 #4; no
  significant difference), **0.934 on the 29 board-states without a cap / timeout** (r5p #1, 0.8976). The three XL
  boards (kria-k26 2 728, jetson-agx-thor 4 862, thunderscope 2 970 pads) decide: portfolios cut at 180 s, and every
  entry with a tile-solve member times out to the input on thunderscope@half (`TICKETS.md` F5).
- Findings / Phase 1 tickets: `archive/zoo-round3/TICKETS.md` (F1 fine-escape ignores Margin edges,
  `fine_escape.rs:1798`; F2 threads_check sampling misses; F3 round compare across a changed corpus; F5 tile-solve
  deadline; F6 corpus reproducibility).

## Close-out / shipped presets (2026-12-01, tag `zoo-final`)

The zoo stops as a research loop. It is now an **internal benchmark and regression harness**: frozen binaries per
release, `archive/zoo-round3/{sched.py,stages.sh}` (`--split train|validation|heldout`), `analyze.py` /
`make_report.py` (score unchanged), KiCad truth (`truth_prep.py` / `truth.sh` / `truth_drc.py`, 12 boards), and the
held-out split kept for release checks only.

| preset | entry | validation | train | held-out (all 35 / 29 uncapped) | wall vs best (median: val / train / held-out) |
|---|---|---|---|---|---|
| `--preset best` | `pfan-tail-fx-r5p` | 0.8807 #1 | 0.9331 #1 | 0.8573 #4 / 0.8976 #1 | 1 |
| `--preset fast` | `portfolio-merge-esc4-pfan-tail60` | 0.8779 #3 | 0.9276 #3 | 0.8536 #8 / 0.8927 #3 | 0.78 / 0.85 / 0.91 |
| `--preset classic` | `pathfinder-v1` | 0.7149 | 0.7000 | 0.6047 / 0.6342 | 0.25 / 0.27 / 0.30 |

The data supports the choices with two caveats, recorded and not acted on:
- *best* is not best on held-out XL boards (> ~2 500 pads at the 180 s cap): `select-by-features` / `auto-1` win by
  5-12 pts there, and the tile-solve timeout (F5) returns the input. Recommended: a size guard (above ~2 500 pads run
  `select-by-features`) and the F5 fix before shipping any tile-solve preset.
- *fast* is only modestly faster (0.78-0.91 ×). If a clearly faster preset is wanted: `portfolio-merge-3`
  (0.65-0.70 × wall, −0.4 pts validation, −0.07 pts held-out uncapped).

**Registry trim (P1a, `rust/src/zoo/presets.rs`).** The default build registers only the presets' closure: the three
preset entries; what they resolve by name (`portfolio-merge-esc4-pfan-tail`, `pfan-before`, `tile-solve`,
`topo-rubberband`, and `astar-ripup` for select-by-features' candidates); the references `noop`, `incumbent-v2`,
`greedy-lee`, `select-by-features`; every composable stage; and the aliases `best` / `fast` / `classic`
(`zoo run --algo best`; stages, so `battle --algos all` is unchanged). Every other algorithm registers only with
`--features zoo-research` (`smt` implies it; nix package `kopt-rs-research`); the battle harness needs that build.
Gating is on registration calls only, so outputs are hash-identical (`archive/p1-registry/hashcheck.json`).
Each entry has a tier (`Entry::tier`: Preset, Alias, Reference, Internal, Stage, Research; metadata only).

**`best` size guard (P1-T5).** `best` = `pfan-tail-fx-r5p` up to `BEST_MAX_PADS` = 2 400 pads, `select-by-features`
above. Round 3 records (pads = sum of footprint pads): r5p ahead of or level with select-by-features on every board up
to 2 118 pads (kicad-video; train, validation and held-out); behind on the held-out XL boards (kria-k26 2 728: −12 pts
both states, agx-thor 4 862: −6 / −12, thunderscope 2 970: −0.4 / tie at 0.0 from the F5 timeout). No board lies in
2 118 … 2 728; 2 400 is the middle of the gap. Every train / validation board is below it, so `best` is r5p on all of
them. A projected-wall guard (pads × layers × rate vs the cap) is left to P1b's size budget.

**Harness (P1-T2 / P1-T3).** Shared copies in `archive/harness/` (`analyze.py`, `make_report.py --round-dir`,
`rr.py --prev/--cur`, `threads_check.py --round-dir`, tests `pytest archive/harness`); the Round 3 copies carry the
same fixes. `threads_check`: jobs under 5 ms or with `used` 0 are `short`, not `below` (Round 3: 99 below -> 0);
w2 entries named `X+w2`. Round-to-round comparisons list board-states whose `board_in` changed between the rounds
(`analyze.py --prev-rec [--drop-changed]`, `rr.py` leaves them out unless `--include-changed`): R2 -> R3 finds ice40
(the Margin re-extract) **and nrfmicro@half / @ripped** (train), which the hand-made Round 3 comparison missed.

## Phase 2: one Rust CLI `kopt` (2026-12-01, branch `zoo/p2-cli`, `archive/p2/`)

- Binaries `kopt` (new tree) and `kopt-rs` (legacy name, one release; also `kopt` invoked as `kopt-rs`). The old
  `main.rs` is `cli/legacy.rs`, reachable as `kopt legacy ...`; `kopt zoo ...` is the zoo tree unchanged.
- `kopt route BOARD`: stage (board + .kicad_pro + .kicad_dru, E68) -> pcbnew extract (embedded helper) ->
  `arena::run_one` of the preset alias (size guard included) -> optional `--nets` scope -> `zoo::writeback` (check 0)
  -> pcbnew apply -> `kicad-cli pcb drc --refill-zones --save-board` (E56) -> gate (KiCad DRC signatures + KiCad
  unrouted against the staged input) -> `--out` / `--in-place` (backup, lock refusal E43). At the battle budget the
  in-process run is hash-equal to the Round 3 record (coldfire@half: board_in / board_out equal).
- DRC repair loop (`--repair`, default 3): the Round 3 truth rows already showed `drc_net_new` 1-2 on these boards
  (violations the fast legality guard does not see); the gate refuses them, and the loop reverts the nets named in
  new violations to their input copper (legality guard again) until KiCad reports no new signature.
- Checks: `check::Check` registry (drc, parity, unrouted, reload, sides, vias, moves; length / power / bom stubs);
  `kopt gate` = `[gate] checks` against a base. `kopt check all` on the live rex board reproduces final_gate.py /
  verify_board.sh verdicts (`archive/p2/check/`).
- Config: one strict schema (`deny_unknown_fields`, `kopt config --schema`); 15 Python/Rust divergences resolved in
  `config.rs` module docs. Tool keys (`[kicad]`) are not taken from auto-discovered project configs (security review).
