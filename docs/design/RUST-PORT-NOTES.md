# kopt-rs: Rust port of the kopt engine (engine notes)

(Historical notes of the `rust-port` branch, 2026-11; the legacy engine is `kopt legacy ...` today.) The compute engine is in Rust. KiCad I/O (pcbnew),
DRC, ERC and schematic parity (kicad-cli) and the CP-SAT stages stay in Python. Results come back as an edits
JSON, which Python applies to the board with `kopt.writer`.

```
            python (board env)                       rust (kopt-rs)                      python (board env)
 .kicad_pro ──► kopt.model.extract ──► model.json ──► route | explode ──► edits.json ──► kopt.rs_bridge apply ──► .kicad_pcb
                                                       │ progress.jsonl, best.json, best.edits.json (checkpoints)
                                                       └ telemetry trial (same schema as kopt.telemetry)
```

## Build and run

```sh
nix build .#kopt-rs -o result-rs                # or: cd rust && cargo build --release  (nix develop has cargo)
cd rust && cargo test                           # 20 unit tests

# one shot: export model -> kopt-rs -> apply edits (work copy; the input project is never modified)
bin/kpy-rs -m kopt.rs_bridge route   PROJECT.kicad_pro --work W --out OUT.kicad_pcb [kopt-rs route flags]
bin/kpy-rs -m kopt.rs_bridge explode PROJECT.kicad_pro --work W --out OUT.kicad_pcb [kopt-rs explode flags]

# or by hand
bin/kpy-rs -m kopt.rs_bridge model board.kicad_pcb model.json
rust/target/release/kopt-rs route --model model.json --nets 'SIG.*' --work W --out edits.json
bin/kpy-rs -m kopt.rs_bridge apply board.kicad_pcb edits.json out.kicad_pcb
```

`bin/kpy-rs` is the board-env Python, with this worktree's `kopt` on the path. It uses the flake-built envs of
the main checkout, or `$KOPT_RESULT`. `kopt.rs_bridge` finds the binary from `$KOPT_RS`, then
`rust/target/release`, then `PATH`.

## Ported (with Rust tests mirroring the Python ones)

| Python | Rust | Notes |
|---|---|---|
| `geom.py` | `geom.rs` | Exact point/segment/polygon distance kernel (replaces the shapely calls) |
| `sexpr.py`, `rules.py` (parse_dru, via restrictions, KiCad 10 precedence, regions, `lattice_tables`) | `sexpr.rs`, `rules.rs` | Tables match exactly: tt 2, t45 3, via-track 4,4,3,2, via-via 5,5,5,4,3 |
| `config.py` (rules, rank) | `config.rs` | |
| `rank.py` | `rank.rs` | |
| `obstacles.py` | `obstacles.rs` | (shape + radius) model with `rstar` R-trees; `check_new_copper` including same-net hole-to-hole |
| `runner.py` | `runner.rs` | Ticks, heartbeat thread, progress.jsonl, monotone atomic checkpoints, re-score guard with rollback, stall, target, no-worse, resume, Ctrl-C (`ctrlc`) |
| `telemetry.py` | `telemetry.rs` | Schema 1: trial.json, trials.jsonl, progress.jsonl.gz, nets.json.gz, moves.json.gz. `kopt telemetry export` reads Rust trials unchanged (`engine: kopt-rs`) |
| `route/grid.py`, `pathfinder.py`, `general.py` | `route/{grid,pathfinder,general}.rs` | Same masks, kernels, A*, negotiation, rip-all on stagnation, exact check + feedback. Rayon parallelises the grid build |
| (new) | `route/conn.rs` | Copper connectivity (union-find + R-tree): router terminals, plus the independent checkpoint re-score |
| (new) | `explode.rs` | Explode → route → compact (below) |

## Explode → route → compact (`kopt-rs explode`)

The four stages, in priority order:

1. **Rigid bodies.** Footprints are unioned when routed copper joins their pads, and that copper moves with
   them. A body is fixed if it contains a locked footprint or one matching `--freeze`. Copper attached to no
   pad is ripped (listed in `rip_uuids`).
2. **Explode.** Each movable body is moved so that the space between bodies grows about `--factor` times
   (default 4). Offsets from the content centroid are scaled, so topology is preserved. The canvas is the
   outline scaled by the same factor.
3. **Fan-out and route.**
   - SMD pads of zone (plane) nets get an exact-checked fan-out via. The via moves with its body.
   - Nets inside one body are routed once and become body copper.
   - Nets that span bodies are routed with PathFinder.
   - Priority 1 is that all nets connect. The unrouted count after the exploded routing is a floor that
     compaction may not exceed.
4. **Compact.** Each stage takes a smaller scale `s` and runs a physics step:
   - It is my own position-based solver, not rapier. Forces are gravity toward `C + s·h`, springs along
     inter-body nets, and separation of courtyard/copper rectangles with a routing-channel halo. The halo is
     soft: it is scaled 1 → 0 before a stage is declared infeasible. Bodies are clamped to the canvas.
   - Then every inter-body net is ripped and re-routed. PathFinder's negotiated rip-up is the push and shove of
     tracks.
   - A stage is accepted only if no connection is lost, the exact clearance check of all copper is clean, and
     the rank improves. Otherwise the step is halved from the last accepted state.

   Rank: `unrouted, drc, outside, area, length, vias`. `outside` means content beyond the original outline, and
   it is only allowed when `--outline-margin` rewrites the outline to the content bbox plus a margin.

Output: footprint moves, copper moves by uuid, ripped stray uuids, new copper, and an optional rectangular
outline. Rotation and side are not optimised in this mode.

## Still Python

- KiCad I/O (pcbnew) and DRC, ERC, parity and netlist diff (kicad-cli via `kopt verify`).
- **CP-SAT stages (placement, bus lattice router):** these stay in the Python solver worker. The `cp_sat` crate
  needs a C++ or-tools install plus libprotobuf and only exposes a basic builder (no solution callback or hints).
  That isn't enough for the time-sliced, hinted, heartbeat-driven solves kopt relies on, so I didn't attempt it.
- GLOP geometry, tune, diagnose, placement legaliser/LNS, edges, verify, pipeline and the API gateway.
- **kiutils-rs** (direct `.kicad_pcb` I/O) was not adopted. KiCad 10 boards (pcbnew 10.0.8 output) aren't a
  documented round-trip target, so the bridge keeps the board edits in pcbnew, which is lossless by
  construction.

## Benchmarks (same machine, 20 cores; Rust with rayon default threads)

| case | Python (numba) | Rust | result |
|---|---|---|---|
| Synthetic 2-layer test board (`tests/test_route_general._make`: 14 parts, 20 nets incl. 6 mutually crossing), end to end incl. model export + apply | 7.0 s | **1.7 s** | Both 0 unrouted, KiCad DRC 0 errors. Python 21 vias / 69 bends / 279.4 mm, Rust 21 / 71 / 280.3 mm |
| rex (`minimal/rex.kicad_pro`), 73 ETHERNET_PHY + PERIPHERALS nets (38 to route), 150 iterations, grid 593×593×6 @ 0.1695 mm | 24.0 s total; grid build 1.6 s | **6.9 s total** (engine 4.1 s); grid build 0.11 s, 0.01–0.09 s / iteration | Both DRC 0 errors (baseline histogram). Legal: Python 20/38, Rust 22/38. Board unrouted: Python 1149, Rust 1147 |
| explode → route → compact, synthetic 25-part placement board (`tests/place_fixture.make`, 3 ICs + 21 R + header, messy start, 3 overlaps) | n/a | 17.7 s | 0 unrouted, 0 overlaps, KiCad DRC 0 errors (silk warnings only). Content area 16117 mm² exploded → 618 mm² inside the 50×40 outline. With `--outline-margin 1`: outline rewritten to 31.2×23.2 mm (−64 %), DRC clean |

## Gaps / next steps

- Explode mode on rex (506 footprints, 492 bodies, `--factor 2 --pitch 0.17 --freeze 'J.*|MH.*'`, 900 s) runs
  but does not compact yet:
  - 418 fan-out vias; exploded routing leaves 696 unrouted (204 nets) and 321 clearance violations, because 17
    body overlaps survive the physics step;
  - no compaction stage was accepted (overlaps 8–33 per stage), so the result is the exploded layout, which
    lies outside the board and does not pass DRC. Do not apply it.
- Explode mode on large boards isn't tuned:
  - after the explode step, a few body overlaps can remain when fixed bodies or big copper-joined groups pin
    the layout;
  - nets that can't escape inner BGA balls with the Default class stay unrouted (no fan-out width regions in
    the router yet);
  - use `--factor 2 --pitch 0.17` to keep the grid tractable.
- No rotation or side moves in explode mode; no multi-pitch grid; no parallel net routing (PathFinder
  negotiation is sequential; rayon is used for the grid and could be used for conflict scoring).
- `kopt-rs` does not run kicad-cli itself; run `kopt verify` on the applied board.
