# Architecture

A summary of how kopt is put together. The long-form design logs, with every experiment and decision, are
[design/DESIGN-AUTOROUTER.md](design/DESIGN-AUTOROUTER.md) (the engine, 2026-11-22 to 11-25) and
[design/DESIGN-ZOO.md](design/DESIGN-ZOO.md) (the router zoo, presets, CLI).

## Layers

```
 board.kicad_pcb ──► stage (+ .kicad_pro, .kicad_dru) ──► pcbnew extract ──► Model (JSON) ──► Board (canonical, hashed)
                                                                  │                               │
                                                                  │                        preset / zoo entry
                                                                  │                               │
                                                                  ▼                               ▼
                         write-back edits  ◄────────────── extracted Model  vs  candidate Board
                                │
                pcbnew apply (staged copy) ──► kicad-cli refill ──► gate (KiCad DRC + unrouted vs input) ──► repair ──► --out / --in-place
```

| part | where | what |
|---|---|---|
| CLI | `rust/src/cli/` | clap command tree; `route`, `check`, `gate`, `tune`, `power`, `inspect`, `init`, `config`; exit codes 0 / 1 / 2 |
| KiCad bridge | `rust/src/kicad/` | tool discovery (`locate.rs`), the embedded pcbnew helper (`helper.rs`, `rust/kicad-helper/kopt_kicad.py`), staging and lock handling (`project.rs`) |
| model | `rust/src/model.rs` | the board as data: footprints, pads (with polygons per layer), tracks, arcs, vias, zones with fills, rule areas, rules |
| rules | `rust/src/rules.rs`, `config.rs` | design rules from the board setup, net classes and `.kicad_dru` (KiCad 10 precedence), plus `kopt.toml` |
| geometry | `rust/src/geom.rs`, `obstacles.rs` | exact point / segment / polygon distances; an R-tree obstacle model checking every new track and via exactly (`check_new_copper`) |
| router zoo | `rust/src/zoo/` | routers as pure `Board -> Board` stages, shared IRs, budget, guards, arena; the presets |
| checks | `rust/src/check/` | the check registry used by `kopt check` / `kopt gate` ([check/README.md](../rust/src/check/README.md)) |
| length / tune | `rust/src/length.rs`, `rust/src/tune/` | routed length along the copper graph (pad hit, via barrels by stackup), rule packs, the meander tuner |
| power | `rust/src/power/` | IPC-2221 widths, neck min-cut analysis, widen / strips / pours, the BOM check |
| plugin | `plugins/kicad/` | KiCad 10 IPC plugin driving `kopt route --no-apply --emit-edits` |

## The router zoo

Every router is a `Stage` (`rust/src/zoo/mod.rs`):

```rust
pub trait Stage: Send + Sync {
    fn name(&self) -> &str;
    fn kind(&self) -> Kind;                       // Pre | Route | Post
    fn run(&self, b: &Board, ctx: &Ctx) -> anyhow::Result<Board>;
}
```

- `Board` is an immutable, canonical model (1 nm grid, collinear tracks merged, split at junctions, sorted) with a
  sha256 content hash. Same input board + seed + budget gives the same output hash on any machine and with any
  thread count; a contract test suite (`zoo/contract.rs`) checks purity, determinism, legality of new copper,
  "never worse" (no complete net becomes incomplete), budget overrun under 5 % and robustness, for every
  registered stage.
- Work is metered in budget units (one node expansion / inner iteration). `--budget size` scales with
  pads x copper layers; the wall clock is only a safety net, so a run without `--time` is reproducible.
- Shared intermediate representations (grid, obstacles, triangulation, escape lanes, windows, ...) are built
  once per board and parameter set (`zoo/ir/`, `IrCache`).
- Pipelines compose stages with budget shares, judged groups (kept only when the fast unrouted count drops) and
  forks; portfolios run members on their own budgets and merge per net.
- Guards (`zoo/guard.rs`) run after every stage: a legality guard drops new copper that violates the exact
  clearance model, a never-worse guard restores nets that got worse.
- The fast scorer (`zoo/score.rs`) counts unrouted connections with last-known zone fills, the way KiCad's
  connectivity does after a refill (approximately: see "limits" in the README).

The shipped presets (`zoo/presets.rs`) are aliases: `best` = `pfan-tail-fx-r5p` (BGA / QFN / connector pattern
fan-out, escape flow, the PathFinder router, a stub prune; `select-by-features` above 2 400 pads), `fast` =
`portfolio-merge-esc4-pfan-tail60`, `classic` = `pathfinder-v1`. The default build registers only what the
presets need plus references; `--features zoo-research` registers every research router, and `--features smt`
adds the Z3-based ones.

`kopt route --spread` and `--rubber-band` wrap the preset in a pipeline: `spread-place` (a `Pre` stage,
`zoo/stages/spread.rs`: greedy, deterministic translations of movable SMD footprints that trade a routing halo
against wirelength, each move checked exactly for courtyards, pad clearances, board edge and keepouts; 5 % of the
budget) -> the preset (its own seed) -> `rubber-band` (a `Post` stage in `zoo/stages/post_opt.rs`: taut any-angle
string pulling of the new tracks as legal, connectivity-preserving transactions; funded with 12 `cost_units`).
Without the flags the preset runs alone, bit for bit as before.

## Write-back

The routers work on the canonical board, whose merged / split tracks carry content-derived uuids that KiCad does
not know. The write-back (`zoo/writeback.rs`) is therefore computed against the board *as extracted*: a KiCad
track is kept when the candidate has it or covers it, otherwise it is ripped by its KiCad uuid; a candidate track
is new when the kept KiCad tracks do not cover it; vias by content, footprints by reference; teardrops whose
tracks went are listed for removal. A self-check applies the edits to the extracted model and requires the
canonical result to equal the candidate exactly. (Before 0.2.0, `kopt route` computed it against the canonical
board, which could leave the KiCad pieces of a replaced merged track on the board.)

## Gate and repair

The edits are applied by pcbnew on a staged copy, zones are refilled by `kicad-cli pcb drc --refill-zones
--save-board`, and the result is compared with the staged input: KiCad DRC violation *signatures* (type + items)
that are new and of error severity fail the gate, as does a KiCad unrouted count above the input's. Repair drops
new copper at the violation positions (exact items first, then widening areas) or reverts whole nets to their
input copper, and gates again. `kopt tune` uses the same path with whole-net reverts only (dropping a piece of a
meander would open the net).

## Checks

`kopt check` runs entries of one registry; each returns `pass | fail | skip | error | not_implemented` with
metrics and details. KiCad-backed results (DRC report, unrouted, pcbnew board facts) are memoised per board, so
`kopt check BOARD all` runs DRC once. `kopt gate` is the `[gate] checks` list against a base board.

## Python

`kopt/` is the original Python engine (pcbnew + CP-SAT placement / bus routing, FastAPI gateway). It is
deprecated except as the source of the pcbnew helper's model extraction and writer (`kopt/model.py`,
`kopt/writer.py` and their imports), which `rust/src/kicad/helper.rs` embeds into the binary.
