# Golden fixtures

## `boards/`: redistributable boards for the golden E2E (`run_golden.py`, CI job `golden`)

Each board is a `half` start state of the router-zoo corpus (`corpus/manifest.toml`, built by `corpus/fetch.py`):
the original design loaded and saved by KiCad 10.0.8, then a seeded half of its routed nets ripped (seed 0: a net is
ripped when sha256("0:" + net)[0] < 128), zones refilled. Files are gzipped (`.kicad_pcb.gz`, `.kicad_pro.gz`);
each directory carries the upstream licence. These are modified versions of the upstream boards (format
conversion, tracks removed); all rights to the designs remain with their authors.

| board | upstream | commit | file | licence |
|---|---|---|---|---|
| `nrfmicro` | https://github.com/joric/nrfmicro | 5ac390d9d133e781a46a9c9fe43880f4826422e0 | hardware/nrfmicro.kicad_pcb | Unlicense |
| `smartknob-view-base` | https://github.com/scottbez1/smartknob (Copyright 2022 Scott Bezek) | 4eb988399c3fda6ffd3006772856093dfe9adb86 | electronics/view_base/view_base.kicad_pcb | Apache-2.0 |
| `antmicro-arty-expansion` | https://github.com/antmicro/arty-expansion-board (Antmicro) | 715431bdda7c410146e381fa4a3a8fe375c77611 | arty-a7-expansion.kicad_pcb | Apache-2.0 |

`baseline.json`: the preset and work budget of the run and, per board, KiCad's unrouted count before / after and
the zoo output hash of the reference run. The check is `unrouted_after <= baseline`, 0 new KiCad DRC errors, gate
pass, write-back self-check 0, input untouched. The budget makes a run reproducible (no wall clock); a change that
alters routing shows as a different `board_out`, and `--update` records a new baseline after review.

```sh
nix develop -c python3 tests/golden/run_golden.py --kopt rust/target/release/kopt
```

## `*.kopt.toml`

`place_edges.toml`, `sample.kopt.toml`: config fixtures of the Python tests.
