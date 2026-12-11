# kopt: a KiCad 10 autorouter and board-check toolkit

`kopt` is a command-line PCB autorouter for KiCad 10 boards, written in safe Rust. It reads a `.kicad_pcb`,
routes the unrouted connections with a benchmarked router preset, writes the new copper back through KiCad's own
`pcbnew`, refills the zones with `kicad-cli`, and accepts the result only if KiCad's DRC reports no new error and
the unrouted count did not grow. Around the router it ships the checks and fix-ups a board needs before hand-off:

| command | what it does |
|---|---|
| `kopt route` | route a board end to end: extract, preset, write-back, KiCad refill, DRC / unrouted gate, repair |
| `kopt check` | named checks: KiCad DRC, schematic parity, unrouted, reload, sides, vias, moves, length, power, BOM |
| `kopt gate` | the hand-off gate of a final board against its base |
| `kopt tune` | length / skew tuning (accordions, trombones) to `[[length.group]]` rules, KiCad-gated |
| `kopt power` | power rails: IPC-2221 width rules into `.kicad_dru`, widen tracks, zone strips, pours |
| `kopt inspect` / `init` / `config` | what kopt sees on a board, a starter `kopt.toml`, the config schema |
| `kopt zoo` | the router engine and its internal benchmark (`zoo battle`) |

A KiCad 10 plugin (`plugins/kicad/`) adds *Route (best)*, *Route (fast)* and *Check* buttons to the PCB editor
and applies a route as one undoable change.

The input board is never modified unless you pass `--in-place` (a backup is kept), and kopt refuses to write a
board that KiCad has open.

## Install

kopt needs **KiCad 10** (10.0.6 or later): `kicad-cli`, and KiCad's Python with the `pcbnew` module. kopt
itself is one binary with no other runtime dependency.

**Nix** (also pins a KiCad 10):

```sh
nix run github:jvishnefske/kopt#kopt -- --help
nix profile install github:jvishnefske/kopt#kopt
```

**Cargo** (a recent stable Rust):

```sh
git clone https://github.com/jvishnefske/kopt && cd kopt/rust
cargo build --release            # target/release/kopt
```

**Release binary**: each GitHub release has a static Linux x86_64 build (`kopt-<version>-x86_64-linux-musl.tar.gz`)
and the plugin's PCM zip.

### How kopt finds KiCad

`kopt inspect BOARD --tools` prints what it found and where from. First hit wins:

- **kicad-cli**: `--kicad-cli PATH`, `[kicad] cli` in a trusted config, `$KICAD_CLI`, `$KOPT_KICAD_CLI`,
  `kicad-cli` on `PATH`, the platform installs (`/Applications/KiCad/...`, `C:\Program Files\KiCad\<ver>\bin`),
  then nix (a KiCad 10 already in the store, else `nix build nixpkgs#kicad-small`).
- **a Python that imports `pcbnew`**: `--kicad-python PATH`, `[kicad] python` / `pythonpath`, `$KICAD_PYTHON`
  (+ `$KICAD_PYTHONPATH`), the kopt flake's env (`$KOPT_BOARD_PY`), derived from the kicad-cli above (nix),
  KiCad's bundled interpreter (macOS, Windows), then `python3` on `PATH` (Debian / Ubuntu KiCad packages).

kopt writes its small pcbnew helper script to `$XDG_CACHE_HOME/kopt` (owner-only, checked against the embedded
copy before every run).

## Quickstart

```sh
kopt route board.kicad_pcb --preset best --out routed.kicad_pcb
kopt route board.kicad_pcb --preset fast --in-place --time 2m      # backup board.kicad_pcb.kopt-<ts>.bak
kopt route board.kicad_pcb --nets 'USB_.*|ETH_.*' --out routed.kicad_pcb
kopt route board.kicad_pcb --no-apply --emit-edits edits.json     # only the edits (what the plugin applies)
```

A run reports the fast in-process unrouted count, then KiCad's verdict, e.g.
`ok: ... unrouted 165 -> 8, DRC new 0`. Exit codes: 0 ok / pass, 1 a gate or check failed, 2 an error.
`--json` prints one JSON object with every number.

How a route is accepted:

1. the board (+ `.kicad_pro`, `.kicad_dru`) is staged in a work directory and extracted with pcbnew;
2. the preset routes it in-process; `--budget` (work units, default by board size) makes a run reproducible,
   `--time` adds a wall-clock cap;
3. the result becomes edits against the board as extracted (rips by KiCad uuid, new tracks and vias), applied
   with pcbnew on a staged copy; `kicad-cli` refills the zones;
4. **gate**: KiCad DRC (no new *error* signature against the input) and KiCad unrouted (not above the input's);
5. **repair**: new copper at the new violations is dropped (or the net reverted to its input copper) and the gate
   runs again, up to `--repair` rounds (default 5);
6. on pass the board is written to `--out`, or over the input with `--in-place`.

## Checks, gate, tune, power

```sh
kopt check board.kicad_pcb                                     # all = drc, parity, unrouted
kopt check board.kicad_pcb drc unrouted --base old.kicad_pcb   # only new violations count
kopt check --list
kopt gate final.kicad_pcb --base start.kicad_pcb               # the [gate] checks of kopt.toml

# length / skew, with the rule packs in rules/ (DDR3 per the i.MX6 hardware guide, RGMII)
kopt check board.kicad_pcb length --rules rules/ddr3-imx6.toml
kopt tune  board.kicad_pcb --rules rules/ddr3-imx6.toml --group all --out tuned.kicad_pcb

# power rails ([power.rails.*]); examples/power.kopt.toml is a small worked example
kopt --config examples/power.kopt.toml check board.kicad_pcb power bom
kopt --config examples/power.kopt.toml power rules board.kicad_pcb --stackup 1oz
kopt power widen  board.kicad_pcb --out widened.kicad_pcb
kopt power strips board.kicad_pcb --out strips.kicad_pcb
```

The files in `examples/` describe one real board. Copy and adapt them; nothing in them is a default.

## Configuration

kopt reads an optional `kopt.toml` next to the board (or `--config FILE`). Every key is optional, and unknown
keys are errors.

```sh
kopt init board.kicad_pcb           # a commented starter <board dir>/kopt.toml
kopt config --schema                # the JSON schema of kopt.toml
kopt config show board.kicad_pcb    # the effective config, defaults filled in
kopt config check kopt.toml
```

**Trust rule.** `[kicad] cli / python / pythonpath` name programs that kopt runs. kopt takes them only from
`--config FILE`, the user config (`$XDG_CONFIG_HOME/kopt/config.toml`, else `~/.config/kopt/config.toml`) or the
environment. In a `kopt.toml` that kopt only found next to a board they are ignored with a warning, so a
downloaded project cannot make kopt run its binaries (`--trust-project-config` overrides this). Tool paths must
be absolute. More in [docs/config.md](docs/config.md).

## Presets and measured performance

The presets are the winners of an internal benchmark, the "router zoo" ([docs/benchmark.md](docs/benchmark.md)).
Every candidate router ran on a corpus of real open-hardware boards (train / validation / held-out splits) at a
fixed work budget. Each board ranks the entries on unrouted, via violations, illegal copper, vias, skew, bends and
length; the score is the mean normalised rank (1.0 = best on every board).

| preset | router | validation | train | held-out (all / without capped XL boards) | wall vs `best` |
|---|---|---|---|---|---|
| `best` (default) | `pfan-tail-fx-r5p`; `select-by-features` above 2 400 pads | 0.881 (#1) | 0.933 (#1) | 0.857 (#4) / 0.898 (#1) | 1 |
| `fast` | `portfolio-merge-esc4-pfan-tail60` | 0.878 (#3) | 0.928 (#3) | 0.854 / 0.893 | 0.78-0.91 |
| `classic` | `pathfinder-v1` (negotiated congestion) | 0.715 | 0.700 | 0.605 / 0.634 | 0.25-0.30 |

End to end (KiCad 10.0.8, seed 0, KiCad's unrouted count before -> after, 0 new DRC errors on every run): the
KiCad *coldfire* demo with half its nets ripped 165 -> 8 (`best`, 94-156 s), olimex ESP32-POE 88 -> 16-19, a
6-layer i.MX6 board 419 -> 55-89.

Limits:

- **Large boards.** Above ~2 400 pads `best` switches to `select-by-features`. On the held-out XL boards (2 700 to
  4 900 pads) no preset is reliably ahead, the 180 s benchmark cap binds, and a tile-solve member can time out and
  return the input unchanged. Expect long runs and partial routing there.
- **The fast guard is not KiCad's DRC.** The in-process legality guard misses some violations KiCad finds
  (shorts and crossings on inner layers, clearance to old copper). The KiCad gate catches them, and the repair
  rounds drop the offending new copper, which costs routed connections (one on coldfire; 48 -> 56 unrouted on the
  i.MX6 board at a large budget). New KiCad *warnings* (dangling stubs, isolated copper, starved thermals) are
  reported but do not fail the gate.
- **Repair rounds are bounded.** If new DRC errors remain after `--repair` rounds, nothing is written (exit 1)
  unless `--force`.
- **Through vias only.** No blind, buried or micro vias are generated.
- **Placement is an optimiser of an existing placement, not a placer from scratch.** `kopt place` (or
  `kopt route --place`) moves unlocked SMD parts that have no copper on their pads, at most `[place] max_move`
  from where they are, and rotates them only with `[place] rotate`; it never flips a part to the other side or
  swaps two parts, and it is a greedy search, so it finds a better legal placement, not the best one. ICs,
  connectors and anything outside `[place] movable` stay where you put them. Critical loops are detected by
  heuristics on the netlist, values and footprint names: read `kopt check BOARD loops` before trusting them.
  `--spread` and `--rubber-band-parts` are smaller still (translations of at most 2 mm and 1 mm by default).
  Length tuning cannot always reach a window in dense bundles; it reports what is left.

## KiCad plugin

```sh
cd plugins/kicad && python3 build_pcm_zip.py     # dist/kopt-kicad-0.2.0.zip
```

In KiCad: *Plugin and Content Manager > Install from File...*, pick the zip, and turn on *Preferences > Plugins >
Enable KiCad API*. The plugin runs the `kopt` binary (`$KOPT_BIN`, `PATH`, or bundled under
`plugins/bin/<os>-<arch>/`). Details: [docs/plugin.md](docs/plugin.md).

## Documentation

- [docs/cli.md](docs/cli.md): command reference (generated from `--help`)
- [docs/config.md](docs/config.md): `kopt.toml`
- [docs/architecture.md](docs/architecture.md): router, write-back, gate and checks
- [docs/benchmark.md](docs/benchmark.md): the router zoo as a benchmark (`zoo battle`, corpus, stop rule)
- [docs/plugin.md](docs/plugin.md): the KiCad plugin
- [docs/design/](docs/design/): the design logs and experiment history
- [CHANGELOG.md](CHANGELOG.md)

The Python package `kopt/` (the pre-Rust engine, `nix run .#kopt-py`) is deprecated: its `route` and `place`
commands print a notice and will be removed. The measurement archive behind the design logs lives in the maintainers' archive and is not part of this repository.

## Development

```sh
nix develop                                       # cargo, clippy, KiCad 10, the board Python env
cd rust && cargo test                             # KiCad E2E tests: cargo test --release -- --ignored
nix develop .#smt -c cargo test --features smt    # with the Z3 research routers
python3 -m pytest plugins/kicad/tests tests/test_grep_gate.py
nix flake check
```

## License

MIT, see [LICENSE](LICENSE). Copyright (c) 2026 John Vishnefske. Corpus boards are fetched from their own
repositories under their own licences (`corpus/manifest.toml`) and are not part of this repository, except the
KiCad demo boards of the golden tests (`tests/golden/`, CC-BY-SA-4.0, see the README there).
