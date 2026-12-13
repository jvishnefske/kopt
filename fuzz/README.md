# Fuzzing

libFuzzer targets for every parser that reads a user file: KiCad boards, netlists and rule
files, the BOM class table, the `power_dump` JSON, `kicad-cli` position CSVs, component values
and sweep grids. Four Rust targets live in `rust/fuzz/` (via
[cargo-fuzz](https://github.com/rust-fuzz/cargo-fuzz)); one Python target lives here (via
[atheris](https://github.com/google/atheris)).

| Target | Entry point | Oracles |
| --- | --- | --- |
| `sexpr` | `kopt::sexpr::parse`, `strip_comments`, `kopt::rules::parse_dru` | no panic; a parsed tree written back (atoms bare, strings quoted and escaped) parses to the same tree |
| `bom_inputs` | `kopt::power::bom::parse_netlist`, `parse_board`, `parse_table` (first byte selects) | no panic; every part has a reference; board parts have a side |
| `power_dump` | `kopt::power::raster::Dump::parse` | no panic; malformed or too deeply nested JSON is an error |
| `small_parsers` | `kopt::length::parse_value`, `kopt::kicad::cli::parse_pos`, `kopt::sweep::parse_grid` | no panic; values are never negative or NaN; sides are lower case; a grid has the product of its axes' value counts |
| `fuzz_sexpr.py` | `kopt.sexpr.parse`, `strip_comments`, `kopt.rules.parse_dru` | `parse` raises only `ValueError`; parse -> write -> parse is the identity; the rest never raise |

`rust/fuzz/` is its own Cargo workspace on nightly (`rust/fuzz/rust-toolchain.toml`) with
`kopt-rs`'s default features; the flake build, its toolchain and the `smt` feature are not
affected.

## Run locally

```bash
rustup toolchain install nightly --profile minimal
cargo install cargo-fuzz --locked
python3 -m pip install atheris pytest
cd rust/fuzz && cargo fuzz run sexpr -- -max_total_time=60 -dict=sexpr.dict
python3 fuzz/fuzz_sexpr.py fuzz/corpus/sexpr -dict=fuzz/sexpr.dict -max_total_time=60
```

A Rust crash is written to `rust/fuzz/artifacts/<target>/`; reproduce it with
`cargo fuzz run <target> artifacts/<target>/<file>`, fix the library code, and add the input
as a unit test next to the code it broke. A Python crash input is replayed with
`python3 fuzz/fuzz_sexpr.py <file>`; its regression tests are in `tests/test_sexpr.py`.

## Corpus and dictionaries

`corpus/<target>/seed-*` (here and under `rust/fuzz/`) are checked-in seeds: a rules file, the
BOM tests' netlist, board and class table, the head of the `nrfmicro` golden board, a
`power_dump` sample, component values, a position CSV and a sweep grid. Everything else the
fuzzer adds is ignored by git. `<target>.dict` files hold grammar tokens.

## CI

`.github/workflows/fuzz.yml` runs every target for 60 s on pull requests and pushes, for 10
minutes daily (Rust corpora are then minimized), and on demand (`workflow_dispatch`, seconds
per target as input). Corpora are kept in the Actions cache so scheduled runs build on each
other; crashes are uploaded as `fuzz-artifacts-<target>`.
