# Changelog

## 0.2.0 (unreleased)

### Constrained decoupling-capacitor placement

- `kopt place --decap` with a `[decap]` section (the `decap-place` stage): named decoupling capacitors move to the
  nearest legal spot clear of a BGA's reserved escape pockets (the dog-bone via spots of the `reserve` nets), with
  the rail pad within `max_loop` of the IC's rail pads, and every pad reconnected by a stub to own-net copper or a
  new via beside the pad into its plane (in a free ball-field pocket or on rings; never a via in a pad, new or
  existing). The side
  never changes. Off without the section.
- `[rules] region_clearance = true`: the exact check of new copper uses a `[[rules.region]]`'s `clearance` for copper
  wholly inside the region (a `.kicad_dru` that lowers the Power class clearance in a BGA courtyard, as imx6 rex's
  "bga: ball-field clearance 0.09 mm"). Off by default: net-class clearances everywhere, as before.

### Two-way length matching

- `kopt tune --shorten` (or `[tune] shorten = true`): before meandering, every member more than its group's
  tolerance above the group's shortest member (or above `max` / `target`) is re-routed alone in its `[[bus]]`
  topology and kept when it is legal, complete and shorter (`tune::shorten`). The report gives each attempt, every
  member's length and each group's spread (skew) before and after, also as text. Off by default.

### Topology-aware bus routing (fly-by DDR)

- `[[bus]]` entries (`name`, `nets`, `topology = "fly-by" | "point-to-point"`, `chain`, `stub`, `layers`) and
  `kopt route --bus` (or `[route] bus = true`): the `bus-topology` stage routes each fly-by net as a daisy chain
  through the `chain` footprints in order (controller -> first DRAM -> second DRAM, then terminations) and each
  point-to-point net pad to pad, instead of the Steiner trees every other router builds (on the imx6 rex board the
  tree route left a 69.8 mm stub on DRAM_A3). The negotiated-congestion router of `pathfinder-v1` does it in a new
  chain mode (`RouteOpts::chains`): one leg per consecutive pair of terminals, the earlier legs walled off for the
  later ones except within `stub` mm of their shared terminal; `RouteOpts::net_layers` keeps a bus on its layers.
  Then the preset routes the rest of the board and the bus nets are put back as the bus stage left them (the
  legality guard drops the preset's copper that conflicts with them). `--preset noop` routes the buses only.
- Off by default: without `[[bus]]` the stage is the identity and no preset changes. The legacy `[bus.<name>]`
  tables of the Python package still load (as before, free-form).

### Routing layer allowlist

- `[route] layers = ["F.Cu", "In2.Cu", "B.Cu"]` (or `kopt route --layers F.Cu,In2.Cu,B.Cu`): the router puts new
  tracks only on these copper layers. Without it the routing layers are derived as before, and an inner `power`
  layer that already carries (power) tracks counted as a routing layer, so signal nets were routed onto a power
  layer whose board rules forbid them (imx6 rex: `plane: In3 carries power copper only`, 199 DRC errors dropped
  by the repair rounds). The other layers are flagged `no_route` in the extracted model; every stage reads the
  layer set from `derive::routing_layers`. Off by default: models without the option serialise and hash as before.

### Fuzzing and parser hardening

- Fuzz pipeline (`.github/workflows/fuzz.yml`, `fuzz/README.md`): cargo-fuzz targets in `rust/fuzz/` for the
  S-expression reader and `.kicad_dru` parser, the BOM check's netlist / board / class-table readers, the
  `power_dump` JSON reader, component values, `kicad-cli` position CSVs and sweep grids; an atheris target for
  `kopt/sexpr.py`. 60 s per target on pull requests and pushes, 10 minutes daily.
- `sexpr::parse` (Rust) no longer panics on a backslash before a multi-byte character in a quoted string, reads
  `\r` as a carriage return, and rejects lists nested deeper than 512 levels instead of overflowing the stack.
  The `power_dump` reader rejects JSON nested deeper than 128 levels.
- `kopt/sexpr.py`: escaped strings keep non-ASCII text (no more mojibake), and unbalanced parentheses raise
  `ValueError` (an extra `)` raised `IndexError`; a missing `)` returned a partial list). `rules.parse_dru` reads
  a malformed rules file as no rules and short rule items as empty, as the Rust reader does.

### Placement optimisation, critical loops, board perimeter

- `kopt place BOARD` and `kopt route --place` (or `[route] place = true`): the `place-opt` stage optimises the
  placement of the movable footprints (and with `[place] rotate` their 90 degree orientation). Cost: weighted
  half-perimeter wirelength, the critical loops below, and `spread-place`'s routing halo. It first pre-optimises
  with **extra space** (`[place] extra_space`, default 1.5: the board is virtually enlarged about its centre, parts
  keep their size, so they sort themselves by connectivity without being jammed), then compacts the result back,
  legalises it and refines it on the real board. Every accepted pose passes `spread-place`'s exact checks
  (courtyards, pad clearances, keepouts) plus containment in the detected board perimeter; the result is never
  worse for the scorer. Locked, through-hole, already-routed, `freeze` and edge-connector parts stay; nothing
  changes side; `max_move` bounds the distance from the input position.
- **Critical loops** (`rust/src/placement/loops.rs`, options in `[loops]`), detected from the netlist, values and
  footprint names: connector protection (TVS / ESD parts, clamp diodes, series resistors, ferrites, fuses,
  common-mode chokes at their connector pin), bypass capacitors (each assigned to an IC power pin, smallest value
  first; loop capacitor - power pin - ground pin - capacitor) and switching converters (hot loop, switch node to
  inductor, bootstrap, output and further input capacitors, feedback divider at the FB pin and away from the
  switch node). `[[loops.loop]]` declares loops of your own. `kopt check BOARD loops` lists every loop with its
  members, length, area and cost (text and `--json`); `kopt place` prints the same table before -> after.
- **Board perimeter detector** (`rust/src/placement/perimeter.rs`, options in `[perimeter]`): chains the Edge.Cuts
  shapes as drawn (lines, arcs, circles, rectangles, polygons, beziers; any order and direction, gaps up to `gap`
  bridged) into outer boundaries and cutouts, and reports open ends with their coordinates. It is the containment
  constraint of the placement stages, recognises edge connectors (which keep their edge), and reports how full
  the board is. `kopt check BOARD perimeter` prints it; the outline itself is never modified. The extractor now
  emits the shapes as `edge_shapes` (hashed only when present, so older models keep their hashes).
- `kopt route --rubber-band-parts` (or `[route] rubber_band_parts = true`): the `rubber-band-parts` stage runs
  after routing and `rubber-band`. Movable parts slide (translations, at most `[place] band_max_move`) toward the
  place that shortens the tracks on their pads and their critical loops; the track ends on their pads follow;
  `rubber-band` then runs again. Each slide is a checked transaction (placement legality, track clearances, board
  edge, keepouts, connectivity). Only copper this run made is touched unless `[place] band_input_copper = true`.
- All of it is off by default: without the flags `kopt route` runs exactly as before.

### Placement spreading and rubber band

- `kopt route --spread` (or `[route] spread = true`): the `spread-place` stage runs before the router and moves
  movable footprints apart (a routing halo that grows with the pad count, against the wirelength of their nets),
  by small translations only, with exact courtyard, clearance, board edge and keepout checks on every move, and a
  never-worse check on the result. Options in `[spread]`.
- `kopt route --rubber-band` (or `[route] rubber_band = true`): the `rubber-band` stage pulls the new tracks taut
  after routing (any-angle shortcuts and vertex slides between their pads, vias and junctions), as transactions
  that keep clearances and connectivity and never add vias, skew or bends.
- Both are registered zoo stages (`spread-place`, `rubber-band`), so the contract suite checks them; without the
  flags `kopt route` runs exactly as before.

First open-source release (MIT). One Rust binary, `kopt`, replaces the Python engine for routing.

### Router: the zoo close-out (P0 / zoo rounds 1-3)

- Routers are pure `Board -> Board` stages ranked by one arena on a corpus of real open-hardware boards (train /
  validation / held-out) plus certified synthetic boards; three improvement rounds, then the stop rule fired
  (best validation gain below its CI width twice).
- Shipped presets: `best` = `pfan-tail-fx-r5p` (validation 0.881 #1, train 0.933 #1, held-out uncapped 0.898 #1),
  `fast` = `portfolio-merge-esc4-pfan-tail60` (0.78-0.91x the wall time), `classic` = `pathfinder-v1`.
- Engine work that got there: BGA / QFN / connector pattern fan-out, min-cost-flow escape routing, transactional
  fine-grid escape, funded stub pruning, big-polygon obstacles, Margin graphics as board edges, order-independent
  IR sharing, per-job thread budgets, approximate zone refill in the fast scorer, KiCad truth scoring.

### P1: presets and engine fixes

- Default build registers only the presets' closure; `--features zoo-research` (and `smt`, Z3) for the rest.
- `best` size guard: `select-by-features` above 2 400 pads. `--budget size` (pads x copper layers).
- Fixes: portfolio deadline cancel, prune-stubs2 through-pad tails, split-plane landings, duplicate-track rips in
  the write-back, fine-escape Margin edges, `[fine_escape]` options (default off), reduce-vias stage; no board
  names in defaults.

### P2: the `kopt` CLI

- `kopt route | check | gate | inspect | init | config | zoo | legacy`; `kopt-rs` kept as a one-release alias.
- `kopt route`: staged extract via an embedded pcbnew helper, in-process preset run (hash-equal to `zoo run`),
  write-back with self-check, pcbnew apply, `kicad-cli` refill, gate on new KiCad DRC errors and unrouted, DRC
  repair rounds, `--out` / `--in-place` with backup and KiCad lock refusal.
- KiCad discovery (flags, config, env, PATH, platform installs, nix); one strict `kopt.toml` schema
  (`kopt config --schema`); tool paths only from trusted config sources.
- Checks registry: drc, parity, unrouted, reload, sides, vias, moves; `kopt gate` reproduces the hand-off gate.
- KiCad 10 IPC plugin: Route (best), Route (fast), Check, applied as one undo step.

### P3: length checks and tuning, power and BOM checks

- `kopt check length` with rule packs `rules/ddr3-imx6.toml` and `rules/rgmii.toml` (per-net lengths agree with the
  reference test model to the micrometre).
- `kopt tune`: accordions, coupled pair meanders, trombones, unzigs; KiCad-gated write-back with whole-net
  reverts (DDR3 example: 4 -> 11 of 13 tests, 0 new DRC errors).
- `kopt check power` (copper neck min-cut, IPC-2221 temperature rise, via ampacity) and `kopt check bom`
  (part numbers, offline basic / extended class table, stock).

### P4: power fix-ups

- `kopt power rules` (IPC-2221 minimum widths per rail into a generated `.kicad_dru` block, idempotent),
  `power widen`, `power strips` (width-violating runs to zone strips), `power pour` (pours, stitching vias, neck
  report). Replay on a 6-layer board: 83 track-width errors -> 0, 0 new DRC errors.

### P5: release engineering

- **Fix:** `kopt route` now writes back against the board as extracted (KiCad uuids) instead of the canonical
  model. A replaced merged or split collinear track used to be "ripped" under a content uuid KiCad does not know
  and stayed on the board as stale copper. Router outputs are unchanged (equal hashes); on coldfire@half the gate
  now passes without a repair round (KiCad unrouted 165 -> 7, was 8).
- clippy passes without errors (default and smt builds); CI workflows (build, tests, clippy, plugin and grep-gate
  pytest, golden KiCad E2E) and a draft-release workflow (static musl binary + plugin PCM zip).
- Flake: `packages.kopt` (default), `kopt-smt`, `zoo-battle`; `apps.kopt`, `apps.zoo-battle`; `checks`.
- No machine paths in code, scripts or docs (grep gates over rust/, plugins/, scripts/, bin/, docs).
- Docs: new README, `docs/` (architecture, cli, config, benchmark, plugin), design logs under `docs/design/`.
- The Python `route` / `place` / `run` commands (`kopt-py`) are deprecated and print a notice.
