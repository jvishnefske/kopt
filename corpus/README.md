# Router-zoo corpus

Benchmark boards for ranking autoroute algorithms (plan: router zoo, Design sections 3-4). Three sources:
seeded **synthetic** boards from `corpus-gen/`, **real open-hardware** KiCad boards fetched from public
repositories, and the private **rex** board in five routing states. Everything big lives in the untracked
`corpus/cache/`, rebuilt from the tracked files below.

## Layout

```
corpus/
  manifest.toml      real + rex boards: source URL, pinned commit, path, licence, split family, tags; `status` and
                     `stats` lines are written back by fetch.py (layers, pads, nets, connections, human routing)
  splits.toml        family -> train / validation / heldout
  fetch.py           rebuilds cache/ (fetch, convert, states, rex, synth, loader probe, manifest stats)
  ingest.py          per-board pcbnew work (convert to KiCad 10, make a start state, extract the model)
  probe_router.py    sanity probe: the existing router on corpus models, before / after
  cache/             (untracked)
    src/<host>__<owner>__<repo>/      sparse shallow git checkouts at the pinned commits
    conv/<name>/                      the board loaded + saved by KiCad 10 (+ migrated .kicad_pro, .kicad_dru)
    <split>/real/<name>/<state>/      <name>.kicad_pcb/.kicad_pro/.kicad_dru, <name>.model.json,
                                      state.json (KiCad counts, routing metrics, features), unrouted.json
    train/rex/<name>/as-is/           rex states (same files)
    <split>/synth/<group>/            <board>.json (start), <board>.ref.json (certified reference), <board>.meta.json
    heldout/README.md                 the do-not-touch notice
    index.json                        status of every board (failures with their reason), loader probe results
corpus-gen/                           the synthetic generator (Rust crate, path dependency on ../rust for Model)
scripts/model_to_board.py             synthetic model -> .kicad_pcb (+ --extract / --compare round trip)
scripts/truth_score.py                KiCad truth score of a board, optional DRC signature diff against a base
scripts/corpus_stats.py               the corpus table
```

`<split>` is `train`, `validation` or `heldout`.

### Start states

| kind | states | what |
|---|---|---|
| real | `reference` | the designer's routing (zones refilled): its unrouted / vias / length are the *human* score |
| real | `ripped` | every unlocked track and via removed (and the teardrop zones that belonged to them), zones kept and refilled (the router's usual input) |
| real | `half` | a seeded half of the routed nets ripped (seed 0: net chosen when sha256("0:"+net)[0] < 128) |
| rex | `as-is` | the five rex boards exactly as they are (KiCad unrouted: live 53, pre-regions 419, pre-place 746, pre-blockers 930, 1423: 1156) |
| synth | start | pads only, or pads + pre-routed copper (variants), see below |
| synth | `.ref.json` | the generator's reference routing, *certified* by the built-in checker: 0 violations, 0 unrouted |

Every model is what `kopt/model.py::extract` writes (via `kopt.rs_bridge.export_model`), and every one is loaded
by the Rust `kopt::model::Model` in the probe step (`corpus-gen load`).

## Regenerate

```
cd <repo>                         # the checkout
bin/kpy-rs corpus/fetch.py        # all steps; --steps fetch,convert,states,rex,synth,probe,manifest; --only REGEX
bin/kpy-rs scripts/corpus_stats.py
```

- Needs git, cargo and the nix KiCad 10 board env (`bin/kpy-rs`, see memory "KiCad via nix").
- `fetch` is anonymous: `GIT_CONFIG_GLOBAL=/dev/null`, no credential helper, a generic `git/2.43.0` user agent,
  only the public URLs in the manifest; `--depth 1 --filter=blob:none` + sparse checkout of the board, its
  `.kicad_pro` / `.kicad_dru` and the licence files. Nothing about this project is sent.
- rex is read from `$KOPT_REX_DIR` (default `~/Documents/Kicad/imx6-openrex-kicad-port/minimal`), copied, never
  written.
- Synthetic only: `cd corpus-gen && cargo run --release -- suite --out DIR` (byte-identical on every run), or a
  single board: `corpus-gen bga --seed 3 pitch=0.8 n=16 layers=6 caps=far --out x.json`; `corpus-gen list`.
- The KiCad view of a synthetic board: `bin/kpy-rs scripts/model_to_board.py X.json OUTDIR --extract X.kicad.json`
  (KiCad-filled zones; then `scripts/truth_score.py OUTDIR/X.kicad_pcb`).

## Synthetic families (`corpus-gen`)

Seeded (own xoshiro256** PRNG, no dependency drift), JLCPCB-like rules (2 layers: 0.127/0.127, via 0.5/0.3;
4+ layers: 0.09/0.09, via 0.45/0.2; copper-edge 0.3, hole clearance 0.2-0.25, hole-to-hole 0.25).

| family | what | reference |
|---|---|---|
| `bga` | n x n BGA, pitch 0.4-1.0, 4-8 layers, GND/VCC planes or none, decaps on the far side (under the BGA) or the same side, centre / random depopulation | ring k escapes on signal layer k (dog-bone, lane between the vias, via-in-pad target); certified at 0.8 / 1.0, unknown at 0.4-0.65 (through vias do not fit) |
| `ring` | QFN / QFP / SOIC to series 0402s and a header / FPC, power pins to GND (B.Cu pour) or GND/VCC planes, QFN exposed pad via-in-pad | pinwheel fan-out on F.Cu + plane vias |
| `bus` | bus with diff pairs TSSOP -> FPC, 90 degree bend or straight with offset; mounting holes and keep-outs off the corridor; a second bus between THT headers crossing it | nested L's / jogs on F.Cu, crossing bus on the other layer |
| `rent` | mixed parts (0402-0805, SOT-23, SOIC, TSSOP, QFN, THT headers, some on the bottom), Rent-style bisection netlist, GND/VCC zones | none (unknown) |
| `lattice` | route-first random boards on a routing lattice (2-6 layers) | the routing it was grown with |
| `conn` | `field`: facing 2xN headers / FPCs, order preserving (or `scramble`d); `flyby`: controller BGA + x8 memories, address fly-by to terminators, byte lanes | straight lanes for `field` without scramble; unknown otherwise |
| `power` | ICs with supply pins, a decap per supply pin, regulator, input connector; GND / VCC (or split VCC_A/VCC_B) planes, VIN pour, top GND pour | a plane via per SMD power pad |

Variants: `partial` (a seeded half of a certified reference kept, 30 % of it locked) and `congested` (lattice:
locked blocker nets in the free space + unlocked detours of 30 % of the nets through other nets' corridors, so a
router has to rip to finish). Both keep `feasible = known`.

**Feasibility.** `meta.json: feasible = "known"` means a reference routing with 0 violations and 0 unrouted
connections exists (`<name>.ref.json`), checked by `corpus-gen check` (clearance by net class, edge, hole
clearance, hole-to-hole, min sizes, KiCad's anchor connectivity rule). Materialised and run through
`kicad-cli pcb drc`, the certified references gave no copper violation and no unconnected item (see
"Verification"). `unknown` boards come without a reference; their optimum is not known.

**Fills.** corpus-gen computes zone fills itself (outline minus foreign copper grown by the clearance, islands
without own copper removed; same-net pads joined solidly, i.e. no thermal spokes). They are polygons *with holes*;
KiCad's are fractured (holes = 0) and 1-2 % smaller (thermal gaps). `model_to_board.py --extract` gives the KiCad
version when that matters.

## Licences

Each real board's licence is in `manifest.toml` (`licence`, read from the repository's licence file at the pinned
commit). All are open-hardware or permissive: CERN-OHL (1.2, 2.0 P/W/S), CC-BY(-SA) 4.0, MIT, Apache-2.0,
GPL-2.0/3.0, 0BSD, Unlicense, BSD-style. Converted boards, ripped states and models are derivative works under the
same licence; attribution = the manifest entry. Boards with a non-commercial licence (KiCad's stickhub demo) or
without any licence in the board folder (ArduPilot schematics repository) were left out. rex is private
(`redistributable = false`): only its manifest entries are tracked, its files exist only in the local cache.
corpus-gen output is MIT like the crate.

## Split policy

- Unit = family (`split_family` in the manifest; the suite group `<family>-<label>` for synthetic boards). All
  revisions / sibling boards of one design (and Greg Davill's two ECP5 + DDR3 boards) share a family, all seeds
  and variants of one parameter set share a group, so near-duplicates never straddle two splits.
- **train** (~50 %): implementer agents may read, tune and test on these. rex is in train (it has been tuned on).
- **validation** (~25 %): arena only.
- **held-out** (~25 %): arena only, run once per generation; the train -> held-out gap is reported.
  Files live only under `cache/heldout/`. **Implementer agents must not be pointed at `corpus/cache/heldout/`**,
  nor given held-out names or statistics; `scripts/corpus_stats.py` hides held-out rows unless `--all`.

## Verification (2026-11-25)

- `cargo test --release` in `corpus-gen/`: 8 tests green (determinism per seed, serde round trip incl. the
  extract-only keys, every suite board legal and with >= 2 pads per net, references complete, suite byte-identical
  and free of duplicate boards). `corpus-gen suite` run twice from the CLI: `diff -r` identical (48 boards,
  36 with a certified reference).
- KiCad cross-check of the certifier (`scripts/verify_synth_refs.py`): all 40 references of the suite then (now
  36) materialised and DRC'd: 0 copper / courtyard errors, 0 unconnected items. (A first run found courtyard
  overlaps on lattice/power boards that the checker did not model; the checker now checks courtyards and PTH
  inside courtyards.)
- `extract(materialise(model))` on bus, ring, BGA, power and lattice boards: footprints, pads (position, size,
  rotation, layers, type, shape, net), tracks, vias, rules, net classes and zone settings identical; footprint
  bbox 0.005 mm smaller in KiCad (courtyard polygon built with max_error); fills 0-5 % smaller in KiCad
  (thermal gaps), fractured (0 holes) where corpus-gen writes holes. Before a rounding fix, `pcbnew.FromMM`
  truncated 16.4 mm to 16.399999.
- Rust loader probe (`fetch.py --steps probe`): 203 models (114 real states, 5 rex, 48 synthetic starts, 36
  references), 0 rejected.
- `truth_score.py` on olimex-esp32-poe-revM2: reference vs itself unrouted 1 (the designers left one), DRC diff
  0 new / 0 gone; ripped unrouted 239 (new: starved_thermal); half 77.

## Known problems

- `tinyfpga-bx` (KiCad 4.0.7 file, format version 4) does not load in KiCad 10 (parser: "Expecting net name.
  Got 'number'", line 290); listed as failed in `index.json` / the manifest status.
- `orangecrab-r0.2.1` hangs in KiCad 10's zone filler (pcbnew python and `kicad-cli pcb drc --refill-zones` both
  stop progressing at ~0 % CPU); the state step times out, the board is listed as failed. Its family
  (`gregdavill-ecp5`, held-out) still has butterstick-r1.0.
- `kicad-microwave` has no routable net (an RF demo of shapes); kept as an edge case: `kopt-rs route` exits 1
  with "no nets selected" on it, as on the power-only synthetic boards.
- Teardrops are zones in KiCad: `kopt/model.py` marks them (`teardrop: true`, re-extracted with `fetch.py --steps
  extract`), so teardropped nets are signal nets in the Rust model. `ripped` / `half` drop the teardrops of the
  ripped nets.
- The `half` state rips nets by name hash, not by area; nets without copper are never "ripped".
- Real-board `connections` counts pads - 1 per net with >= 2 pads (NPTH excluded), zone nets included; most
  zone-net connections are made by the refilled pours, so `ripped` unrouted < `connections`.
- The existing router routes no zone nets unless `--include-zone-nets`; power families and many real boards
  then show residual unrouted counts that a plane fan-out stage, not the router, has to close.
- KiCad DRC of real boards reports what the designers left (silk, courtyard, library warnings, sometimes errors);
  compare with `truth_score.py --base <reference>` (signature diff), never with absolute counts.
- Synthetic zone fills are approximations (see above); synthetic boards have no silk/fab graphics.
- The corpus-gen checker counts unrouted with KiCad's anchor rule but does not model thermal spokes; on rex it
  reports 58 where KiCad reports 53.
