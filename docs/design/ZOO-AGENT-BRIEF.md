# Brief for every router-zoo implementation agent

> Paths under `archive/` (formerly `evidence/`) cite the maintainers' private measurement archive; it is not part of this repository. `kopt-rs zoo battle` regenerates comparable records.

You add ONE item (an algorithm, a building-block stage, or an IR) to the router zoo. The zoo is a set of PCB
autorouters, each a pure `Board -> Board` function, that will be ranked by an arena on a **hidden set of KiCad
boards** you will never see. Read `DESIGN-ZOO.md` (contract, how to add a file) and
`rust/src/zoo/algos/greedy_lee.rs` (worked example) first; the rustdoc at the top of `rust/src/zoo/mod.rs` is the
contract.

## Isolation (strict)
- Never work in `<repo>` itself. Create your worktree:
  `git -C <repo> worktree add <worktrees>/<name> -b zoo/<name> zoo-base`
  and work only there (its own `rust/target/`). `<name>` is given in your task.
- Add **new files only**, in `rust/src/zoo/algos/`, `rust/src/zoo/stages/` or `rust/src/zoo/ir/` (`build.rs`
  registers them). Tests go inline in your file(s). Do not edit any existing tracked file — not `mod.rs`,
  `Cargo.toml`, `main.rs`, the router core, nor the docs. If you believe a core change is needed, do NOT make it:
  work around it and describe the need in your report (exact file, function, change). Exception: if your task
  says it may add a crate, edit only `rust/Cargo.toml` `[dependencies]` (one line per crate, pure Rust,
  permissive licence) and say so in the report.
- Commit on your branch `zoo/<name>` (do not push, do not merge), each message ending with the line
  `Claude-Session: https://claude.ai/code/session_01LLGNtki3dt6SCn5v1x17a5`
- Never touch anything under the owner's KiCad project tree.
- Do the work yourself; do not spawn sub-agents.

## Rules of the game
- The contract suite (`rust/src/zoo/contract.rs`, runs over the registry in `cargo test --release`) must pass
  for everything you register: pure, deterministic for (board, seed, budget) — also across rayon thread counts,
  so no HashMap iteration order, no time, no thread-race-dependent results — legal new copper
  (`check_new_copper`), no net that was complete becomes incomplete, budget overrun < 5 %
  (`ctx.budget.spend(n)` per unit of inner work; stop when it returns false and return the best board so far),
  no panic on an empty or a fully routed board.
- **Generalise.** The ranking boards are unknown: 2 to 8+ layers, BGAs of any pitch, QFNs, connectors, power
  planes, partially routed states. No board-specific constants, net names, references or coordinates; derive
  everything from the board (`zoo::derive`, `ctx.rules(&b)`), and work without a config file. Tuning constants
  to the few boards you can see is the main way to lose on the hidden set — prefer scale-free choices (in units
  of the board's own clearances, pitches, grid steps).
- Ranking is lexicographic, lower is better: unrouted connections, via_violations, illegal copper, vias, skew,
  bends, length. An algorithm does not have to beat the incumbent everywhere: being best on some family of
  boards, or a strong building block inside pipelines, is valuable. Robustness matters: returning the input
  unchanged beats crashing.
- Vias are through vias. Via in pad is allowed on any pad, no limit.
- Zone nets: on real boards most open connections after signal routing are zone-net ones. `derive::net_kinds`
  says per net Signal / Plane (fill on some layer: join by via) / ZoneTracks (no fill: route as tracks); the
  `zone-connect` stage closes them generically and `incumbent-v2` is the config-free reference flow to beat.
  Teardrops are not zones any more (`Zone::teardrop`); `derive::routing_layers` uses KiCad layer types.
- Reuse what exists rather than re-deriving it: `Obstacles`/`Grid` IRs (`zoo/ir/`), `check_new_copper`,
  `conn::components`/`conn::unrouted`, `score::fast`, `general::net_order`, `general::split_at_junctions`,
  `geom::*`, `topology::rmst`, `Pipeline` (`zoo/pipeline.rs`) to combine your route stage with registered
  Pre/Post stages (`zone-connect`, `fanout-v2*`, `complete`, `tidy`), and other IRs present in `zoo/ir/` when you start.
- Boards you may use (read-only model JSONs): `<repo>/work/corpus/*.json` (six small fixtures;
  `rex419.json` and `rex53.json` are one real 6-layer BGA board in two states, optional config
  the rex project's `minimal/kopt.toml` (private)), and — if it exists when you start —
  the train split under `<repo>/corpus/cache/train/` (real boards in ripped / half / reference states,
  rex, synthetic; `kopt-rs zoo battle --corpus <repo>/corpus/cache --split train --state ripped|half`).
  Never read anything under a `heldout` (or `validation`) directory. Build your own small in-code test boards for your unit tests
  (pattern: `rust/src/zoo/fixtures.rs`).
- Machine etiquette: other agents build at the same time. Use `cargo build --release -j 4` / `cargo test
  --release -j 4`; keep smoke runs short (`--budget` up to ~2e8, a few boards); do not run long benchmarks —
  the arena does all ranked measurement later.

## Done means
1. `cargo test --release` green in your worktree (all old tests + contract suite + your unit tests),
   `cargo build --release` without new warnings.
2. Smoke table: `kopt-rs zoo battle --corpus <repo>/work/corpus --algos noop,greedy-lee,pathfinder-v1,<yours>
   --seeds 2 --budget 2e8 --out lb.json` (for an IR or a Pre/Post stage: a small pipeline that uses it, registered
   as an algo, versus the same pipeline without it).
3. Committed on `zoo/<name>`.

## Report (short, under 400 words)
Files added; names registered; the method in 3-5 sentences as actually implemented (say where it departs from the
textbook method and why); smoke table (unrouted per board for the four algos); test count; commit hash; core
changes you would need (if any); known weaknesses. State what you verified versus what you assume. Report
failures plainly — an honest "does not beat noop on X" is useful.

## Wave 2 addendum (2026-11-26) — read this too
- Lessons from wave 1 (baseline: `archive/zoo-baseline/`): rex alone misled us. Zone-net handling and package
  escape decide most of the ranking: the standard wrapper with `noop` as its router beats every bare router
  except `incumbent-v2`. So (a) your smoke table must use real train boards, not only the fixtures:
  `kopt-rs zoo battle --corpus <repo>/corpus/cache --split train --state ripped --boards <6-8 boards you pick: 2 synthetic, 4+ real, mixed sizes> --algos incumbent-v2,<yours> --wrap std --seeds 1 --budget 2e8 --par 4 --out lb.json`
  and the same with `--state half`; (b) a Route algorithm is judged mainly as `<algo>+w` (inside `--wrap std`:
  escape-flow, zone-connect-vias, router, zone-connect, complete, prune-stubs, zone-connect, tidy), so make the
  router good at what the wrapper leaves: signal nets in congested areas, around existing copper.
- Shared helpers now exist — use them instead of copies: IR `Reach` (`zoo/ir/reach.rs`: which components of a net
  can be joined without ripping), `zoo::rip` (`blockers`, `transaction`: rip input copper and re-route as a
  transaction), public `greedy_lee::{Maze, realise}`, `derive::{net_kinds, NetKind, fill_layers, nearest_fill}`,
  IRs `GlobalGraph`, `Triangulation`, `Escape`, `flow`, `window` (crop/splice), stages `zone-connect*`,
  `escape-flow`, `prune-stubs`.
- Time: the target is about one minute of wall time per board at the standard budget 2e8; there is a hard
  180 s cap per job. `score::fast` and `ctx.ir` now cost budget. Unmetered loops make results machine-dependent
  and will be disqualified — charge all inner work.
- Known scorer weakness: zone fills are stale after new copper (KiCad refills and may split a fill), so do not
  optimise for the fast scorer's zone counts by squeezing copper through fills; keep new tracks off plane layers.

## Core fix-up addendum (2026-11-26, `zoo/fixup`) — facts that changed
- Legality: the guard checks the written copper (whole nm, as pcbnew) with a 4 nm slack (`obstacles::GUARD_SLACK`;
  KiCad DRC accepts 500 nm). Check your candidates exactly as before; no need to pre-snap to nm. If you must agree
  bit for bit with what `Board::apply` writes, check `apply::snap_routes(&routes, no_merge)` but hand the
  *unsnapped* routes to `apply` (`iu` is not idempotent).
- `Grid::kernels` covers diagonal steps (`grid::kernel_vt`); drop private kernel workarounds.
- `geom::segs_cross` is order independent for nearly collinear segments: no need to test both point orders.
- Seeds: a pipeline stage's seed depends on (run seed, stage name, occurrence), not on its position; the `@` of a
  `--wrap` template keeps the run seed. `Pipeline::forked(stage, gate)` / `{stage}` in templates: run the rest
  with and without the stage on half the budget each, keep the better.
- Side runs: `ctx.budget.detached(units)` (own charge_once record, inherits deadline and cancel; charge `used()`
  back yourself in a fixed order). Never nest your own long tasks in rayon across members; `IrCache` no longer
  blocks rayon workers. `IrCache::memo(key, f)`: content-keyed memo of pure sub-results across boards of a run.
- Escape: `escape::detect` is the tolerant detector (= `pattern_fanout::detect_pkgs`); `Common`, `common`,
  `via_cands(_at)`, `Check`, `check_ok`, `run_checks`, `exit_pts`, `snap_to`, `len_cost`, `in_own_fill`,
  `pad_has_copper`, `escape_flow::with_copper`, `global_corridor::Maze` are public: use them, do not copy them.
  Neck-down widths / vias at a package come from `Rules::width_at` / `Rules::via_at` (config or derived regions).
- `--wrap std2` is the measured successor of `std` (DESIGN-ZOO.md "Standard wrapper v2"); `std` is unchanged.
- Corpus models carry zone `min_thickness`, `island_mode`, `island_area`, `hatch` (re-extracted).
