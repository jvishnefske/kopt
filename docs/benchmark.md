# The router zoo as a benchmark

kopt's presets were chosen by an arena of competing routers, the "router zoo". The research loop is closed (see
"Stop rule" below); the arena stays as an **internal benchmark and regression harness**: it ranks a new router, or
a change to an existing one, against the shipped presets on a fixed corpus, reproducibly. Full history:
[design/DESIGN-ZOO.md](design/DESIGN-ZOO.md); the round reports live in the maintainers' archive; `zoo battle` regenerates the records.

## Running a battle

```sh
# the research build registers every router, not only the presets' closure
nix run .#zoo-battle -- --corpus corpus/cache --split validation --state half \
    --algos best,fast,classic,my-router --seeds 3 --budget 2e8 --wall 180 --par 4 \
    --out leaderboard.json --records records.jsonl

# or from a checkout
cd rust && cargo build --release --features zoo-research
target/release/kopt zoo battle --corpus ../corpus/cache ...
target/release/kopt zoo run --algo best --model board.model.json --budget 2e8 --out out.json   # one job
```

- Jobs are (board, router, seed); each runs under the arena's guards (legality, never-worse, wall cap, panic
  isolation). A job's output depends only on (board, router, seed, budget): `--par` changes wall time, not results.
- `--records` (JSON lines) is appended as jobs finish and makes a battle resumable: jobs already in the file are
  skipped. Records carry wall time, budget used, guard events, input / output hashes and the router's event log.
- The leaderboard has no wall times, so two battles give byte-identical files.

## Ranking

Per (board, seed) the entries are ranked lexicographically on `unrouted, via_violations, illegal, vias, skew,
bends, length` (ties share the mean rank), normalised to 0..1, averaged per board, then over boards. Bootstrap CIs
over boards come from the maintainers' analysis harness. Strata: split, kind (real / synthetic / project), state,
family and size class (S < 300 pads <= M < 1000 <= L < 3000 <= XL).

Two scorers:

- **fast** (in-process, `zoo/score.rs`): unrouted connections with last-known zone fills, illegal copper from the
  exact clearance model. Every battle uses it.
- **KiCad truth** (`scripts/zoo_truth.py`): writes each output back into the
  board with pcbnew, refills with kicad-cli, counts KiCad unrouted and new DRC signatures per type. Used on the top
  entries of a round to check the fast scorer (Round 3: equal hashes 72 / 72, fast == KiCad on 43 / 72 board-states,
  gaps -2 ... +1).

## Corpus

`corpus/manifest.toml` lists the real boards: public repositories pinned by commit, licence, split family, tags.
`corpus/fetch.py` rebuilds `corpus/cache/` (untracked): anonymous sparse checkouts, conversion to KiCad 10, the
`reference` / `ripped` / `half` start states, model extraction; plus seeded synthetic boards with certified
reference routings from `corpus-gen/`. Splits are by family (`corpus/splits.toml`): **train** (tuning),
**validation** (ranking and preset choice), **held-out** (run once per release; never tuned on).

```sh
bin/kpy-rs corpus/fetch.py                  # all steps; --steps fetch,convert,states,synth,probe,manifest --only REGEX
```

Board states: `ripped` (every unlocked track and via removed), `half` (a seeded half of the routed nets ripped),
`reference` (the designer's routing: the human score).

## Stop rule

The research loop ran in rounds (train -> improve -> validation battle -> KiCad truth). It stops when the best
validation score gains less than its CI width twice in a row. It fired after Round 3 (Round 2 +0.0035 n.s.;
Round 3 -0.0079 [-0.0316, +0.0057], against a CI width of 0.18), and the presets were frozen
(`docs/design/DESIGN-ZOO.md`, "Close-out / shipped presets"):

| preset | entry | validation | train | held-out (all 35 / 29 uncapped) |
|---|---|---|---|---|
| best | `pfan-tail-fx-r5p` | 0.8807 #1 | 0.9331 #1 | 0.8573 #4 / 0.8976 #1 |
| fast | `portfolio-merge-esc4-pfan-tail60` | 0.8779 #3 | 0.9276 #3 | 0.8536 #8 / 0.8927 #3 |
| classic | `pathfinder-v1` | 0.7149 | 0.7000 | 0.6047 / 0.6342 |

A new router or a change to a preset member is accepted the same way: a validation battle against the presets at
the standard budget (2e8 units, 180 s cap, seeds 0-2, ripped + half), a KiCad truth run of the top entries, and the
held-out split only for a release decision.

## Adding a router

One file in `rust/src/zoo/algos/` implementing `Stage` plus a `register` function (`build.rs` picks it up);
copy `greedy_lee.rs`. `cargo test --release` runs the contract suite on it automatically (purity, determinism,
legal new copper, never worse, budget overrun, robustness). Details: `rust/src/zoo/mod.rs` and DESIGN-ZOO.md,
"Add an algorithm".
