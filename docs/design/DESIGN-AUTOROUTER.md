# Autorouter design (kopt-rs): route all nets, 1 via per pad, differential pairs by name

> Paths under `archive/` (formerly `evidence/`) cite the maintainers' private measurement archive; it is not part of this repository. `kopt-rs zoo battle` regenerates comparable records.

Status: DRAFT, work in progress. Branch `rust-port`, uncommitted.

## 1. Requirements (from the owner, 2026-11-22)
R1. Route **all** nets of the board (no net class skipped, DRAM included).
R2. **Via constraint:** at most **1 via per pad** by default. A manual override raises the limit to 2
    (explicit flag only; never chosen automatically).
R3. **No chip-specific rules.** Nothing keyed on part numbers, pin names or reference designators.
    Constraints come from the board model (net names, pad geometry, rules file) only.
R4. **Differential pairs by net name:** a pair is two nets whose names differ only by a P/N marker
    (`_P`/`_N`, `+`/`-`, `P`/`N` suffix). Pairs are routed on the same layer set and length-matched.
R5. **Statistical evidence:** every change is judged with A/B tests over several boards or seeds and a
    non-parametric test (Mann-Whitney U, two-sided, alpha 0.05), not single runs.
R6. **Stop rule:** stop when every net is routed (unrouted = 0) and the optimisation has no
    statistically significant improvement over the last N accepted changes.
R7. Keep this document current with the evidence for each decision (section 6).

## 2. Metrics (lexicographic, lower is better)
1. `unrouted` connections (must reach 0)
2. `via_violations`: sum over pads of max(0, vias_at_pad - limit)  (limit 1, or 2 with override)
3. `vias` total
4. `diffpair_skew_mm` (max |len(P) - len(N)| over pairs)
5. `length` total mm, `bends`

## 3. Acceptance tests
- T1 unit: pad via counting on a synthetic 2-pad board (1 via allowed, 2nd rejected; override allows 2).
- T2 unit: P/N name detection (`X_P/X_N`, `X+/X-`, `DP/DM`, negatives such as `ABP`/`ABQ` are not pairs).
- T3 integration: on the rex board, unrouted reaches 0 within the time budget, DRC errors 0.
- T4 statistical A/B: candidate vs baseline over >= 8 seeds (or >= 5 boards), Mann-Whitney on each metric.
  A change is accepted only if it is significantly better on `unrouted` (p < 0.05) and not significantly
  worse on `via_violations`.

## 4. Baseline (evidence so far, unconstrained vias, 150-900 s budgets, DRAM skipped)
| run | budget | unrouted | vias | source |
|---|---|---|---|---|
| default, 4 layers | 900 s | 475 | 139 | scratchpad/rs3 |
| default | 150 s | 564 | 66 | scratchpad/random1 |
| best random sample | 150 s | 419 | 185 | scratchpad/random1 |
These baselines do not meet R1/R2 (DRAM skipped, vias unconstrained). They are the starting point only.

## 5. Plan
P1. Measure current via count per pad on the baseline output (evidence for R2 gap).
P2. Add per-pad via limit to the router (limit 1; `--max-vias-per-pad 2` override).
P3. Add P/N pair detection by name (T2) and pair-aware routing (same layers, length match at the end).
P4. Route DRAM nets (remove the skip) and test T3.
P5. A/B harness (`scripts/ab_test.py`, Mann-Whitney) for every change; results appended to section 6.
P6. Loop: each cycle proposes one change, runs A/B, keeps or reverts. Stop per R6.

## 6. Evidence log
(entries added as each step is measured)

### E1 (P1, measured 2026-11-22): via count per pad on the 900 s default output
Source: scratchpad/rs3/out.kicad_pcb, script scratchpad/viapad.py (pcbnew, via within 0.3 mm of a same-net pad).
- pads with a net: 2006; vias on the board: 363
- vias per pad: 0 -> 1746 pads, 1 -> 245, 2 -> 14, 3 -> 1
- pads with more than 1 via: 15 (the 1-via rule is violated at 15 pads, worst case 3 vias)
Reading: the current router is close to 1 via per pad but not at it. R2 still needs an enforced limit (P2).

### E2 (measured 2026-11-22): all nets, 4 signal layers (F.Cu, In1.Cu, In4.Cu, B.Cu), 900 s, seed 0
Board: `minimal/rex.kicad_pcb` exported with `kpy-rs -m kopt.rs_bridge model`. 589 nets; 301 selected by default
rules (zone nets and single-pad nets excluded; Whether the DRAM nets are in the selection is NOT yet verified.)
- `--max-vias-per-pad 1` (candidate) and `--max-vias-per-pad 99` (control): identical outcomes, final checkpoint at
  iter 31, reason `time`: unrouted 493 connections (166 nets), vias 229 (126 new), skew 42.8 mm, length 2662 mm, DRC 0 (router metric).
- Independent check of the candidate output (pad outline + 0.3 mm, same definition): 50 pads with new vias, none with > 1.
Reading: the per-pad limit did not bind on this run, so it has no measured effect yet. The router is far from
unrouted = 0 within 900 s (T3 not met). No A/B yet (step 5 not run on this board). Metric and definitions: see section 2.

## 7. Decisions (2026-11-22)
- **Bare P/N pairs:** keep the written rule (stem of at least 2 characters). `DP/DN` is not paired by name. Reversible: one line in `diffpair.rs`.
- **24 h improvement loop (step 6): not started.** Its stop rule cannot fire while E2 leaves 493 connections unrouted,
  and the via-limit A/B has no signal because the limit never binds on this board. Start it after the unrouted count
  is driven down.
- **Python push-and-shove port to Rust: not started.** It does not address the unrouted count.
- **Next work item:** diagnose the search. In E2 iteration 0 there are 69 unreachable nets and 151 conflict nets, and only
  30 of 250 nets come back legal. Find which nets are unreachable and why (terminal cells, forbidden cells, clearance halo).

### E3 (2026-11-22): rip illegal router copper (scripts/rip_illegal.py)
- Original board `minimal/rex.kicad_pcb` with the project's `.kicad_pro`/`.kicad_dru`: DRC 0 errors, 499 unconnected items.
- E2 router output (limit-99 run, 84 routed nets, 126 vias) applied to a copy: DRC 499 clearance errors + 199 hole_clearance
  errors, all on new vias and tracks against the inner GND/PWR zone fills. The router does not treat zone fills as obstacles,
  so its exact check (copper only) passed.
- Rip loop: rip every net with a new-copper error, re-apply, re-run DRC. Converged in 3 rounds: 42 nets ripped, 42 kept.
- Final output: DRC 0 errors, 0 new vias kept, 223 new segments on 42 nets; **unconnected items still 499**, so the kept
  copper adds no connectivity in KiCad's measure.
- Output (not applied to the live board, which KiCad has open): scratchpad `rip/loop1/rex.kicad_pcb`.

## 8. Topology first, then constraints (2026-11-22)
Order: (1) topology on the abstract model, (2) constrained realisation with exact checks and feedback. The kopt README
(lesson 2) records that topology-first alone gave 50/50 topologies but 12 DRC-clean nets, so stage 2 is never skipped.
- **Stage 1, done:** `kopt-rs topo --model M --out F` (`route/topology.rs`). Rectilinear MST over pad centres per
  selected net. Reference length only: an MST is at most 1.5x the minimum Steiner tree. Rex, 301 nets: total 8970 mm.
  For the 42 nets kept by E3, routed copper is 221 mm against 318 mm of MST (median ratio 0.63 per net).
- **Stage 2, unblocked by the spike (2026-11-22, section 9):** the zone fills can be exported and predict the E3 rip set exactly. The model exports zone outlines only
  (`kopt/model.py:196`), not the filled polygons with their clearance cutouts, so the router cannot see them.
  Next: export filled polygons per layer from pcbnew after a zone refill, then add them as fixed copper for every
  net except the zone's own net (`obstacles.rs`).

## 9. Spike: zone fills as a router constraint (2026-11-22)
Question: can the filled zone polygons (with their clearance cutouts) be exported, and do they explain the E3 failures?
- **Export works.** `kpy-rs` + pcbnew: `ZONE_FILLER(board).Fill(board.Zones())`, then `z.GetFilledPolysList(layer)` per
  copper layer, layer named by `GetStandardLayerName` (the same canonical names as the model, `In1.Cu`...). The rex
  board gives 5 zones on 5 inner layers, with 19, 2, 1, 1 and 24 filled polygons (`scratchpad/zspike/fill.py`).
  Note: `GetLayerName` returns the user names (`L2_SIG_GNDFILL`), not the model names; use the standard name.
- **Prediction:** shapely buffers each new track by half-width plus 0.1 mm (the zone clearance in the DRC message) and each
  new via by half its diameter plus 0.1 mm, and tests intersection with foreign-net fill on the same layer (`predict.py`).
  On the E2 output this flags **42 of 84 nets**. The DRC rip loop (E3) removed **42 nets**; the two sets are identical
  (overlap 42, predicted-only 0, ripped-only 0).
- **Implication:** a fixed-copper constraint from the fills is enough to make the router avoid the failures. Nothing
  else in the E3 DRC output is unexplained by this.
- **Still to build (not started):** (a) export fills and per-zone clearance in `kopt/model.py` (cross-repo, uncommitted),
  (b) `Model` gets `fills` and the zone clearance, (c) `Obstacles::new` adds each fill polygon as a `Shape::Poly` item
  (r = 0, net = zone net, layer, kind Track) so foreign nets see it, (d) re-run the rex route and check DRC.
  The zone clearance must come from the zone, not the netclass; using the netclass (0.2 mm) would be stricter and rip more.

## 10. Step 1: zone fills as obstacles (2026-11-23)

Implemented: `kopt.model.extract` refills in memory and exports `zones[].fills` (per copper layer, `GetFilledPolysList`)
and `zones[].clearance` (largest local override, mm). `kopt-rs` `Obstacles::with_fills` (`--zone-fills obstacle`) adds
each fill polygon as copper of its zone's net with the zone clearance (`Item.clr`, applied as a floor on top of the
net-class clearance, for copper and holes). `--zone-fills ignore` stays the default. Tests: 31 pass (2 new:
foreign-net rejection and same-net acceptance, zone clearance overriding the net class).

Measured on rex (`--layers F.Cu,In1.Cu,In4.Cu,B.Cu`, seed 0, 150 s, single runs; not an A/B, so no accept decision):

| run | unrouted | vias (new) | skew | predicted fill conflicts (tracks / vias) | DRC, stored fills | DRC, `--refill-zones` |
|---|---|---|---|---|---|---|
| ignore (control) | 585 | 169 | 42.8 | 102 / 263 | 793: clearance 365, hole_clearance 199 | 229 (baseline) |
| obstacle | 649 | 103 (existing, kept) | 0.6 | 0 / 0 | 229 (baseline) | 229 (baseline) |

The baseline is the untouched board refilled: 229 violations (`lib_footprint_mismatch` 199, `lib_footprint_issues` 29,
`via_dangling` 1); unconnected items 499. The obstacle route adds 0 clearance and 0 hole violations, and its unconnected
count is still 499, which is step 2's question.

Findings:
- The DRC must be run on a copy named like its project (`out.kicad_pro`/`out.kicad_dru` beside `out.kicad_pcb`). Without
  the matching name KiCad falls back to its default minimums (0.2 mm track, 0.3 mm hole, 0.5 mm via) and reports about
  1300 false violations. Any DRC helper (`scripts/rip_illegal.py` included) must copy the project under the output's name; not yet checked against that script.
- With stored (stale) fills the E3 premise holds: the router's copper hits the fills of the unrouted board. With a refill,
  KiCad carves the fill around the copper and the zone errors disappear. Both are now checked: `--zone-fills obstacle`
  avoids the zone errors without a refill, which is what a fab-side DRC of stored fills sees.
- The 102 / 263 predicted conflicts come from `predict.py` on `model.zones[].fills`, the same numbers as the spike (42/42
  rip set is a different check: the spike predicted rip nets, this one counts segments).
- `metrics.vias` and `metrics.length` include the board's existing copper of the selected nets (kept with `rip none`);
  the edits file holds only new copper. Not a mismatch.

Next: step 2 (connectivity audit), then step 7 (A/B of the obstacle mode vs ignore over 8+ seeds, since 150 s on one
seed does not show the cost on `unrouted`).

### A/B: zone-fills obstacle (2026-11-23)
- baseline: `rust/target/release/kopt-rs` 
- candidate: `rust/target/release/kopt-rs` --zone-fills obstacle
- common: `--layers F.Cu,In1.Cu,In4.Cu,B.Cu`; seeds 8, budget 150 s; failed runs: 0

| metric | median base | median cand | rank-biserial r (cand-base) | p (Mann-Whitney) |
|---|---|---|---|---|
| unrouted | 580.0 | 649.0 | +1.000 | 0.0006 |
| via_violations | 0.0 | 0.0 | +0.000 | 1.0000 |
| vias | 172.5 | 103.0 | -1.000 | 0.0004 |
| skew | 42.77885 | 0.6343 | -1.000 | 0.0004 |
| length | 2028.3389499999998 | 1232.6933 | -1.000 | 0.0007 |

Verdict: **REJECT** (accept = unrouted significantly lower and via_violations not significantly higher).

### A/B: aco (2026-11-23)
- baseline: `rust/target/release/kopt-rs` 
- candidate: `rust/target/release/kopt-rs` --aco
- common: `--layers F.Cu,In1.Cu,In4.Cu,B.Cu`; seeds 8, budget 150 s; failed runs: 0

| metric | median base | median cand | rank-biserial r (cand-base) | p (Mann-Whitney) |
|---|---|---|---|---|
| unrouted | 580.0 | 578.0 | +0.125 | 0.7209 |
| via_violations | 0.0 | 0.0 | +0.000 | 1.0000 |
| vias | 173.5 | 180.0 | +0.328 | 0.2926 |
| skew | 42.77885 | 43.34065 | +0.375 | 0.2220 |
| length | 2022.90705 | 2079.39555 | +0.094 | 0.7984 |

Verdict: **REJECT** (accept = unrouted significantly lower and via_violations not significantly higher).

### A/B: iterations 120 (2026-11-23)
- baseline: `rust/target/release/kopt-rs` 
- candidate: `rust/target/release/kopt-rs` --iterations 120
- common: `--layers F.Cu,In1.Cu,In4.Cu,B.Cu`; seeds 8, budget 150 s; failed runs: 0

| metric | median base | median cand | rank-biserial r (cand-base) | p (Mann-Whitney) |
|---|---|---|---|---|
| unrouted | 580.0 | 581.5 | -0.062 | 0.8745 |
| via_violations | 0.0 | 0.0 | +0.000 | 1.0000 |
| vias | 173.5 | 171.0 | -0.031 | 0.9576 |
| skew | 42.77885 | 42.77885 | +0.000 | 1.0000 |
| length | 2022.90705 | 2028.3389499999998 | -0.031 | 0.9581 |

Verdict: **REJECT** (accept = unrouted significantly lower and via_violations not significantly higher).

### A/B: via-cost 5 (2026-11-23)
- baseline: `rust/target/release/kopt-rs` 
- candidate: `rust/target/release/kopt-rs` --via-cost 5
- common: `--layers F.Cu,In1.Cu,In4.Cu,B.Cu`; seeds 8, budget 150 s; failed runs: 0

| metric | median base | median cand | rank-biserial r (cand-base) | p (Mann-Whitney) |
|---|---|---|---|---|
| unrouted | 579.0 | 554.0 | -0.625 | 0.0404 |
| via_violations | 0.0 | 0.0 | +0.000 | 1.0000 |
| vias | 171.5 | 190.5 | +0.906 | 0.0027 |
| skew | 42.77885 | 42.9525 | +0.656 | 0.0297 |
| length | 2022.90705 | 2126.1603999999998 | +0.469 | 0.1304 |

Verdict: **ACCEPT** (accept = unrouted significantly lower and via_violations not significantly higher).

### A/B: via-cost 20 (2026-11-23)
- baseline: `rust/target/release/kopt-rs` --via-cost 5
- candidate: `rust/target/release/kopt-rs` --via-cost 20
- common: `--layers F.Cu,In1.Cu,In4.Cu,B.Cu`; seeds 8, budget 150 s; failed runs: 0

| metric | median base | median cand | rank-biserial r (cand-base) | p (Mann-Whitney) |
|---|---|---|---|---|
| unrouted | 554.0 | 559.5 | +0.375 | 0.2265 |
| via_violations | 0.0 | 0.0 | +0.000 | 1.0000 |
| vias | 190.5 | 161.0 | -1.000 | 0.0009 |
| skew | 42.9525 | 43.16695 | +0.750 | 0.0128 |
| length | 2126.1603999999998 | 2034.5716000000002 | -0.562 | 0.0650 |

Verdict: **REJECT** (accept = unrouted significantly lower and via_violations not significantly higher).

### A/B: cycle 1: via_cost=2.5 (2026-11-23)
- baseline: `rust/target/release/kopt-rs` --via-cost 5
- candidate: `rust/target/release/kopt-rs` --via-cost 2.5 --iterations 60 --pres-fac 0.5 --pres-growth 1.6 --hist-fac 1 --bend-cost 0.3
- common: `--layers F.Cu,In1.Cu,In4.Cu,B.Cu`; seeds 8, budget 150 s; failed runs: 0

| metric | median base | median cand | rank-biserial r (cand-base) | p (Mann-Whitney) |
|---|---|---|---|---|
| unrouted | 554.0 | 554.0 | +0.125 | 0.7126 |
| via_violations | 0.0 | 0.0 | +0.000 | 1.0000 |
| vias | 190.5 | 195.5 | +0.578 | 0.0580 |
| skew | 42.9525 | 42.6051 | -1.000 | 0.0005 |
| length | 2126.1603999999998 | 2183.86165 | +0.281 | 0.3823 |

Verdict: **REJECT** (accept = unrouted significantly lower and via_violations not significantly higher).

### A/B: cycle 2: via_cost=10 (2026-11-23)
- baseline: `rust/target/release/kopt-rs` --via-cost 5
- candidate: `rust/target/release/kopt-rs` --via-cost 10 --iterations 60 --pres-fac 0.5 --pres-growth 1.6 --hist-fac 1 --bend-cost 0.3
- common: `--layers F.Cu,In1.Cu,In4.Cu,B.Cu`; seeds 8, budget 150 s; failed runs: 0

| metric | median base | median cand | rank-biserial r (cand-base) | p (Mann-Whitney) |
|---|---|---|---|---|
| unrouted | 554.0 | 579.5 | +0.688 | 0.0236 |
| via_violations | 0.0 | 0.0 | +0.000 | 1.0000 |
| vias | 190.5 | 174.0 | -0.875 | 0.0038 |
| skew | 42.9525 | 42.77885 | -0.656 | 0.0297 |
| length | 2126.1603999999998 | 2026.76575 | -0.469 | 0.1304 |

Verdict: **REJECT** (accept = unrouted significantly lower and via_violations not significantly higher).

### A/B: cycle 3: iterations=30 (2026-11-23)
- baseline: `rust/target/release/kopt-rs` --via-cost 5
- candidate: `rust/target/release/kopt-rs` --via-cost 5 --iterations 30 --pres-fac 0.5 --pres-growth 1.6 --hist-fac 1 --bend-cost 0.3
- common: `--layers F.Cu,In1.Cu,In4.Cu,B.Cu`; seeds 8, budget 150 s; failed runs: 0

| metric | median base | median cand | rank-biserial r (cand-base) | p (Mann-Whitney) |
|---|---|---|---|---|
| unrouted | 554.0 | 554.0 | +0.000 | 1.0000 |
| via_violations | 0.0 | 0.0 | +0.000 | 1.0000 |
| vias | 190.5 | 190.5 | +0.000 | 1.0000 |
| skew | 42.9525 | 42.9525 | +0.000 | 1.0000 |
| length | 2126.1603999999998 | 2126.1603999999998 | +0.000 | 1.0000 |

Verdict: **REJECT** (accept = unrouted significantly lower and via_violations not significantly higher).

### A/B: cycle 4: iterations=120 (2026-11-23)
- baseline: `rust/target/release/kopt-rs` --via-cost 5
- candidate: `rust/target/release/kopt-rs` --via-cost 5 --iterations 120 --pres-fac 0.5 --pres-growth 1.6 --hist-fac 1 --bend-cost 0.3
- common: `--layers F.Cu,In1.Cu,In4.Cu,B.Cu`; seeds 8, budget 150 s; failed runs: 0

| metric | median base | median cand | rank-biserial r (cand-base) | p (Mann-Whitney) |
|---|---|---|---|---|
| unrouted | 554.0 | 554.0 | +0.000 | 1.0000 |
| via_violations | 0.0 | 0.0 | +0.000 | 1.0000 |
| vias | 190.5 | 190.5 | +0.000 | 1.0000 |
| skew | 42.9525 | 42.9525 | +0.000 | 1.0000 |
| length | 2126.1603999999998 | 2126.1603999999998 | +0.000 | 1.0000 |

Verdict: **REJECT** (accept = unrouted significantly lower and via_violations not significantly higher).

### A/B: cycle 5: pres_fac=0.25 (2026-11-23)
- baseline: `rust/target/release/kopt-rs` --via-cost 5
- candidate: `rust/target/release/kopt-rs` --via-cost 5 --iterations 60 --pres-fac 0.25 --pres-growth 1.6 --hist-fac 1 --bend-cost 0.3
- common: `--layers F.Cu,In1.Cu,In4.Cu,B.Cu`; seeds 8, budget 150 s; failed runs: 0

| metric | median base | median cand | rank-biserial r (cand-base) | p (Mann-Whitney) |
|---|---|---|---|---|
| unrouted | 554.0 | 577.0 | +0.766 | 0.0110 |
| via_violations | 0.0 | 0.0 | +0.000 | 1.0000 |
| vias | 190.5 | 178.0 | -0.719 | 0.0178 |
| skew | 42.9525 | 42.7788 | -0.844 | 0.0048 |
| length | 2126.1603999999998 | 1936.07535 | -0.875 | 0.0019 |

Verdict: **REJECT** (accept = unrouted significantly lower and via_violations not significantly higher).

### A/B: cycle 6: pres_fac=1 (2026-11-23)
- baseline: `rust/target/release/kopt-rs` --via-cost 5
- candidate: `rust/target/release/kopt-rs` --via-cost 5 --iterations 60 --pres-fac 1 --pres-growth 1.6 --hist-fac 1 --bend-cost 0.3
- common: `--layers F.Cu,In1.Cu,In4.Cu,B.Cu`; seeds 8, budget 150 s; failed runs: 0

| metric | median base | median cand | rank-biserial r (cand-base) | p (Mann-Whitney) |
|---|---|---|---|---|
| unrouted | 554.0 | 526.0 | -0.562 | 0.0657 |
| via_violations | 0.0 | 0.0 | +0.000 | 1.0000 |
| vias | 190.5 | 217.0 | +0.766 | 0.0115 |
| skew | 42.9525 | 43.3297 | +0.750 | 0.0107 |
| length | 2126.1603999999998 | 2441.0299999999997 | +0.844 | 0.0030 |

Verdict: **REJECT** (accept = unrouted significantly lower and via_violations not significantly higher).

### A/B: cycle 7: pres_growth=1.05 (2026-11-23)
- baseline: `rust/target/release/kopt-rs` --via-cost 5
- candidate: `rust/target/release/kopt-rs` --via-cost 5 --iterations 60 --pres-fac 0.5 --pres-growth 1.05 --hist-fac 1 --bend-cost 0.3
- common: `--layers F.Cu,In1.Cu,In4.Cu,B.Cu`; seeds 8, budget 150 s; failed runs: 0

| metric | median base | median cand | rank-biserial r (cand-base) | p (Mann-Whitney) |
|---|---|---|---|---|
| unrouted | 554.0 | 614.5 | +1.000 | 0.0009 |
| via_violations | 0.0 | 0.0 | +0.000 | 1.0000 |
| vias | 190.5 | 145.0 | -1.000 | 0.0009 |
| skew | 42.9525 | 42.73945 | -0.625 | 0.0390 |
| length | 2126.1603999999998 | 1554.3731 | -1.000 | 0.0002 |

Verdict: **REJECT** (accept = unrouted significantly lower and via_violations not significantly higher).

### A/B: cycle 8: pres_growth=3 (2026-11-23)
- baseline: `rust/target/release/kopt-rs` --via-cost 5
- candidate: `rust/target/release/kopt-rs` --via-cost 5 --iterations 60 --pres-fac 0.5 --pres-growth 3 --hist-fac 1 --bend-cost 0.3
- common: `--layers F.Cu,In1.Cu,In4.Cu,B.Cu`; seeds 8, budget 150 s; failed runs: 0

| metric | median base | median cand | rank-biserial r (cand-base) | p (Mann-Whitney) |
|---|---|---|---|---|
| unrouted | 554.0 | 520.0 | -0.875 | 0.0038 |
| via_violations | 0.0 | 0.0 | +0.000 | 1.0000 |
| vias | 190.5 | 217.0 | +0.859 | 0.0045 |
| skew | 42.9525 | 42.854150000000004 | -0.328 | 0.2853 |
| length | 2126.1603999999998 | 2435.30875 | +0.906 | 0.0011 |

Verdict: **ACCEPT** (accept = unrouted significantly lower and via_violations not significantly higher).

### A/B: cycle 9: via_cost=2.5 (2026-11-23)
- baseline: `rust/target/release/kopt-rs` --via-cost 5 --iterations 60 --pres-fac 0.5 --pres-growth 3 --hist-fac 1 --bend-cost 0.3
- candidate: `rust/target/release/kopt-rs` --via-cost 2.5 --iterations 60 --pres-fac 0.5 --pres-growth 3 --hist-fac 1 --bend-cost 0.3
- common: `--layers F.Cu,In1.Cu,In4.Cu,B.Cu`; seeds 8, budget 150 s; failed runs: 0

| metric | median base | median cand | rank-biserial r (cand-base) | p (Mann-Whitney) |
|---|---|---|---|---|
| unrouted | 520.0 | 525.0 | +0.438 | 0.1553 |
| via_violations | 0.0 | 0.0 | +0.000 | 1.0000 |
| vias | 217.0 | 218.0 | +0.312 | 0.3163 |
| skew | 42.854150000000004 | 42.6445 | -1.000 | 0.0005 |
| length | 2428.37935 | 2412.15095 | +0.031 | 0.9591 |

Verdict: **REJECT** (accept = unrouted significantly lower and via_violations not significantly higher).

### A/B: cycle 10: via_cost=10 (2026-11-23)
- baseline: `rust/target/release/kopt-rs` --via-cost 5 --iterations 60 --pres-fac 0.5 --pres-growth 3 --hist-fac 1 --bend-cost 0.3
- candidate: `rust/target/release/kopt-rs` --via-cost 10 --iterations 60 --pres-fac 0.5 --pres-growth 3 --hist-fac 1 --bend-cost 0.3
- common: `--layers F.Cu,In1.Cu,In4.Cu,B.Cu`; seeds 8, budget 150 s; failed runs: 0

| metric | median base | median cand | rank-biserial r (cand-base) | p (Mann-Whitney) |
|---|---|---|---|---|
| unrouted | 520.0 | 515.0 | -0.125 | 0.7128 |
| via_violations | 0.0 | 0.0 | +0.000 | 1.0000 |
| vias | 217.0 | 209.5 | -0.391 | 0.2069 |
| skew | 42.854150000000004 | 43.1099 | +0.750 | 0.0124 |
| length | 2428.37935 | 2482.94545 | +0.438 | 0.1605 |

Verdict: **REJECT** (accept = unrouted significantly lower and via_violations not significantly higher).

### A/B: cycle 11: iterations=30 (2026-11-23)
- baseline: `rust/target/release/kopt-rs` --via-cost 5 --iterations 60 --pres-fac 0.5 --pres-growth 3 --hist-fac 1 --bend-cost 0.3
- candidate: `rust/target/release/kopt-rs` --via-cost 5 --iterations 30 --pres-fac 0.5 --pres-growth 3 --hist-fac 1 --bend-cost 0.3
- common: `--layers F.Cu,In1.Cu,In4.Cu,B.Cu`; seeds 8, budget 150 s; failed runs: 0

| metric | median base | median cand | rank-biserial r (cand-base) | p (Mann-Whitney) |
|---|---|---|---|---|
| unrouted | 520.0 | 517.0 | -0.062 | 0.8731 |
| via_violations | 0.0 | 0.0 | +0.000 | 1.0000 |
| vias | 217.0 | 217.0 | +0.016 | 1.0000 |
| skew | 42.854150000000004 | 42.854150000000004 | +0.000 | 1.0000 |
| length | 2435.30875 | 2445.3114 | +0.078 | 0.8328 |

Verdict: **REJECT** (accept = unrouted significantly lower and via_violations not significantly higher).

### A/B: cycle 12: iterations=120 (2026-11-23)
- baseline: `rust/target/release/kopt-rs` --via-cost 5 --iterations 60 --pres-fac 0.5 --pres-growth 3 --hist-fac 1 --bend-cost 0.3
- candidate: `rust/target/release/kopt-rs` --via-cost 5 --iterations 120 --pres-fac 0.5 --pres-growth 3 --hist-fac 1 --bend-cost 0.3
- common: `--layers F.Cu,In1.Cu,In4.Cu,B.Cu`; seeds 8, budget 150 s; failed runs: 0

| metric | median base | median cand | rank-biserial r (cand-base) | p (Mann-Whitney) |
|---|---|---|---|---|
| unrouted | 520.0 | 517.0 | -0.125 | 0.7095 |
| via_violations | 0.0 | 0.0 | +0.000 | 1.0000 |
| vias | 215.0 | 217.0 | +0.125 | 0.7095 |
| skew | 42.854150000000004 | 42.854150000000004 | +0.000 | 1.0000 |
| length | 2414.2429 | 2445.3114 | +0.078 | 0.8328 |

Verdict: **REJECT** (accept = unrouted significantly lower and via_violations not significantly higher).

### A/B: cycle 13: pres_fac=0.25 (2026-11-23)
- baseline: `rust/target/release/kopt-rs` --via-cost 5 --iterations 60 --pres-fac 0.5 --pres-growth 3 --hist-fac 1 --bend-cost 0.3
- candidate: `rust/target/release/kopt-rs` --via-cost 5 --iterations 60 --pres-fac 0.25 --pres-growth 3 --hist-fac 1 --bend-cost 0.3
- common: `--layers F.Cu,In1.Cu,In4.Cu,B.Cu`; seeds 8, budget 150 s; failed runs: 0

| metric | median base | median cand | rank-biserial r (cand-base) | p (Mann-Whitney) |
|---|---|---|---|---|
| unrouted | 520.0 | 520.0 | -0.109 | 0.7520 |
| via_violations | 0.0 | 0.0 | +0.000 | 1.0000 |
| vias | 217.0 | 230.0 | +0.688 | 0.0236 |
| skew | 42.854150000000004 | 42.7788 | -1.000 | 0.0004 |
| length | 2428.47435 | 2468.3563 | +0.344 | 0.2786 |

Verdict: **REJECT** (accept = unrouted significantly lower and via_violations not significantly higher).

### A/B: cycle 14: pres_fac=1 (2026-11-23)
- baseline: `rust/target/release/kopt-rs` --via-cost 5 --iterations 60 --pres-fac 0.5 --pres-growth 3 --hist-fac 1 --bend-cost 0.3
- candidate: `rust/target/release/kopt-rs` --via-cost 5 --iterations 60 --pres-fac 1 --pres-growth 3 --hist-fac 1 --bend-cost 0.3
- common: `--layers F.Cu,In1.Cu,In4.Cu,B.Cu`; seeds 8, budget 150 s; failed runs: 0

| metric | median base | median cand | rank-biserial r (cand-base) | p (Mann-Whitney) |
|---|---|---|---|---|
| unrouted | 520.0 | 523.5 | +0.406 | 0.1880 |
| via_violations | 0.0 | 0.0 | +0.000 | 1.0000 |
| vias | 217.0 | 211.5 | -0.141 | 0.6737 |
| skew | 42.854150000000004 | 43.3297 | +0.750 | 0.0110 |
| length | 2435.30875 | 2425.77335 | -0.031 | 0.9591 |

Verdict: **REJECT** (accept = unrouted significantly lower and via_violations not significantly higher).

### A/B: cycle 15: pres_growth=1.5 (2026-11-23)
- baseline: `rust/target/release/kopt-rs` --via-cost 5 --iterations 60 --pres-fac 0.5 --pres-growth 3 --hist-fac 1 --bend-cost 0.3
- candidate: `rust/target/release/kopt-rs` --via-cost 5 --iterations 60 --pres-fac 0.5 --pres-growth 1.5 --hist-fac 1 --bend-cost 0.3
- common: `--layers F.Cu,In1.Cu,In4.Cu,B.Cu`; seeds 8, budget 150 s; failed runs: 0

| metric | median base | median cand | rank-biserial r (cand-base) | p (Mann-Whitney) |
|---|---|---|---|---|
| unrouted | 520.0 | 556.0 | +0.953 | 0.0016 |
| via_violations | 0.0 | 0.0 | +0.000 | 1.0000 |
| vias | 217.0 | 184.0 | -0.984 | 0.0011 |
| skew | 42.854150000000004 | 42.8969 | +0.031 | 0.9573 |
| length | 2428.37935 | 2098.03955 | -0.906 | 0.0011 |

Verdict: **REJECT** (accept = unrouted significantly lower and via_violations not significantly higher).

### A/B: cycle 16: hist_fac=0.5 (2026-11-23)
- baseline: `rust/target/release/kopt-rs` --via-cost 5 --iterations 60 --pres-fac 0.5 --pres-growth 3 --hist-fac 1 --bend-cost 0.3
- candidate: `rust/target/release/kopt-rs` --via-cost 5 --iterations 60 --pres-fac 0.5 --pres-growth 3 --hist-fac 0.5 --bend-cost 0.3
- common: `--layers F.Cu,In1.Cu,In4.Cu,B.Cu`; seeds 8, budget 150 s; failed runs: 0

| metric | median base | median cand | rank-biserial r (cand-base) | p (Mann-Whitney) |
|---|---|---|---|---|
| unrouted | 520.0 | 523.5 | +0.188 | 0.5618 |
| via_violations | 0.0 | 0.0 | +0.000 | 1.0000 |
| vias | 217.0 | 212.0 | +0.078 | 0.8325 |
| skew | 42.854150000000004 | 42.7788 | -0.625 | 0.0384 |
| length | 2428.37935 | 2418.0648 | +0.031 | 0.9591 |

Verdict: **REJECT** (accept = unrouted significantly lower and via_violations not significantly higher).

### A/B: cycle 17: hist_fac=2 (2026-11-23)
- baseline: `rust/target/release/kopt-rs` --via-cost 5 --iterations 60 --pres-fac 0.5 --pres-growth 3 --hist-fac 1 --bend-cost 0.3
- candidate: `rust/target/release/kopt-rs` --via-cost 5 --iterations 60 --pres-fac 0.5 --pres-growth 3 --hist-fac 2 --bend-cost 0.3
- common: `--layers F.Cu,In1.Cu,In4.Cu,B.Cu`; seeds 8, budget 150 s; failed runs: 0

| metric | median base | median cand | rank-biserial r (cand-base) | p (Mann-Whitney) |
|---|---|---|---|---|
| unrouted | 520.0 | 511.5 | -0.422 | 0.1712 |
| via_violations | 0.0 | 0.0 | +0.000 | 1.0000 |
| vias | 217.0 | 217.0 | +0.234 | 0.4613 |
| skew | 42.854150000000004 | 42.8345 | -0.234 | 0.4311 |
| length | 2435.30875 | 2429.1817 | +0.156 | 0.6454 |

Verdict: **REJECT** (accept = unrouted significantly lower and via_violations not significantly higher).

### A/B: cycle 18: bend_cost=0.15 (2026-11-23)
- baseline: `rust/target/release/kopt-rs` --via-cost 5 --iterations 60 --pres-fac 0.5 --pres-growth 3 --hist-fac 1 --bend-cost 0.3
- candidate: `rust/target/release/kopt-rs` --via-cost 5 --iterations 60 --pres-fac 0.5 --pres-growth 3 --hist-fac 1 --bend-cost 0.15
- common: `--layers F.Cu,In1.Cu,In4.Cu,B.Cu`; seeds 8, budget 150 s; failed runs: 0

| metric | median base | median cand | rank-biserial r (cand-base) | p (Mann-Whitney) |
|---|---|---|---|---|
| unrouted | 520.0 | 525.0 | +0.156 | 0.6345 |
| via_violations | 0.0 | 0.0 | +0.000 | 1.0000 |
| vias | 215.0 | 209.5 | -0.047 | 0.9161 |
| skew | 42.854150000000004 | 42.854150000000004 | -0.125 | 0.6963 |
| length | 2414.2429 | 2393.7806499999997 | -0.062 | 0.8785 |

Verdict: **REJECT** (accept = unrouted significantly lower and via_violations not significantly higher).

### A/B: cycle 19: bend_cost=0.6 (2026-11-23)
- baseline: `rust/target/release/kopt-rs` --via-cost 5 --iterations 60 --pres-fac 0.5 --pres-growth 3 --hist-fac 1 --bend-cost 0.3
- candidate: `rust/target/release/kopt-rs` --via-cost 5 --iterations 60 --pres-fac 0.5 --pres-growth 3 --hist-fac 1 --bend-cost 0.6
- common: `--layers F.Cu,In1.Cu,In4.Cu,B.Cu`; seeds 8, budget 150 s; failed runs: 0

| metric | median base | median cand | rank-biserial r (cand-base) | p (Mann-Whitney) |
|---|---|---|---|---|
| unrouted | 520.0 | 517.0 | -0.188 | 0.5627 |
| via_violations | 0.0 | 0.0 | +0.000 | 1.0000 |
| vias | 215.0 | 220.0 | +0.375 | 0.2234 |
| skew | 42.854150000000004 | 42.8148 | -0.281 | 0.3601 |
| length | 2414.2429 | 2493.663 | +0.375 | 0.2345 |

Verdict: **REJECT** (accept = unrouted significantly lower and via_violations not significantly higher).

### A/B: cycle 20: hist_fac=2.0034 (2026-11-23)
- baseline: `rust/target/release/kopt-rs` --via-cost 5 --iterations 60 --pres-fac 0.5 --pres-growth 3 --hist-fac 1 --bend-cost 0.3
- candidate: `rust/target/release/kopt-rs` --via-cost 5 --iterations 60 --pres-fac 0.5 --pres-growth 3 --hist-fac 2.0034 --bend-cost 0.3
- common: `--layers F.Cu,In1.Cu,In4.Cu,B.Cu`; seeds 8, budget 150 s; failed runs: 0

| metric | median base | median cand | rank-biserial r (cand-base) | p (Mann-Whitney) |
|---|---|---|---|---|
| unrouted | 520.0 | 515.0 | -0.328 | 0.2929 |
| via_violations | 0.0 | 0.0 | +0.000 | 1.0000 |
| vias | 216.0 | 217.0 | +0.297 | 0.3399 |
| skew | 42.854150000000004 | 42.8345 | -0.234 | 0.4311 |
| length | 2417.7708000000002 | 2432.72255 | +0.188 | 0.5737 |

Verdict: **REJECT** (accept = unrouted significantly lower and via_violations not significantly higher).

### A/B: cycle 21: pres_fac=0.2329 (2026-11-23)
- baseline: `rust/target/release/kopt-rs` --via-cost 5 --iterations 60 --pres-fac 0.5 --pres-growth 3 --hist-fac 1 --bend-cost 0.3
- candidate: `rust/target/release/kopt-rs` --via-cost 5 --iterations 60 --pres-fac 0.2329 --pres-growth 3 --hist-fac 1 --bend-cost 0.3
- common: `--layers F.Cu,In1.Cu,In4.Cu,B.Cu`; seeds 8, budget 150 s; failed runs: 0

| metric | median base | median cand | rank-biserial r (cand-base) | p (Mann-Whitney) |
|---|---|---|---|---|
| unrouted | 520.0 | 519.5 | +0.172 | 0.5990 |
| via_violations | 0.0 | 0.0 | +0.000 | 1.0000 |
| vias | 217.0 | 217.0 | +0.219 | 0.4932 |
| skew | 42.854150000000004 | 42.7788 | -1.000 | 0.0004 |
| length | 2435.30875 | 2374.7677 | -0.250 | 0.4418 |

Verdict: **REJECT** (accept = unrouted significantly lower and via_violations not significantly higher).

### A/B: cycle 22: bend_cost=0.1332 (2026-11-23)
- baseline: `rust/target/release/kopt-rs` --via-cost 5 --iterations 60 --pres-fac 0.5 --pres-growth 3 --hist-fac 1 --bend-cost 0.3
- candidate: `rust/target/release/kopt-rs` --via-cost 5 --iterations 60 --pres-fac 0.5 --pres-growth 3 --hist-fac 1 --bend-cost 0.1332
- common: `--layers F.Cu,In1.Cu,In4.Cu,B.Cu`; seeds 8, budget 150 s; failed runs: 0

| metric | median base | median cand | rank-biserial r (cand-base) | p (Mann-Whitney) |
|---|---|---|---|---|
| unrouted | 520.0 | 525.5 | +0.312 | 0.3177 |
| via_violations | 0.0 | 0.0 | +0.000 | 1.0000 |
| vias | 219.5 | 211.0 | +0.031 | 0.9580 |
| skew | 42.854150000000004 | 43.3854 | +0.781 | 0.0096 |
| length | 2428.37935 | 2359.036 | -0.250 | 0.4418 |

Verdict: **REJECT** (accept = unrouted significantly lower and via_violations not significantly higher).

### A/B: cycle 23: pres_growth=2.6225 (2026-11-23)
- baseline: `rust/target/release/kopt-rs` --via-cost 5 --iterations 60 --pres-fac 0.5 --pres-growth 3 --hist-fac 1 --bend-cost 0.3
- candidate: `rust/target/release/kopt-rs` --via-cost 5 --iterations 60 --pres-fac 0.5 --pres-growth 2.6225 --hist-fac 1 --bend-cost 0.3
- common: `--layers F.Cu,In1.Cu,In4.Cu,B.Cu`; seeds 8, budget 150 s; failed runs: 0

| metric | median base | median cand | rank-biserial r (cand-base) | p (Mann-Whitney) |
|---|---|---|---|---|
| unrouted | 520.0 | 517.5 | +0.000 | 1.0000 |
| via_violations | 0.0 | 0.0 | +0.000 | 1.0000 |
| vias | 217.0 | 207.0 | -0.375 | 0.2261 |
| skew | 42.854150000000004 | 42.8345 | -0.141 | 0.6628 |
| length | 2435.30875 | 2359.8111 | -0.344 | 0.2786 |

Verdict: **REJECT** (accept = unrouted significantly lower and via_violations not significantly higher).

### A/B: cycle 24: bend_cost=0.269 (2026-11-23)
- baseline: `rust/target/release/kopt-rs` --via-cost 5 --iterations 60 --pres-fac 0.5 --pres-growth 3 --hist-fac 1 --bend-cost 0.3
- candidate: `rust/target/release/kopt-rs` --via-cost 5 --iterations 60 --pres-fac 0.5 --pres-growth 3 --hist-fac 1 --bend-cost 0.269
- common: `--layers F.Cu,In1.Cu,In4.Cu,B.Cu`; seeds 8, budget 150 s; failed runs: 0

| metric | median base | median cand | rank-biserial r (cand-base) | p (Mann-Whitney) |
|---|---|---|---|---|
| unrouted | 520.0 | 519.0 | -0.281 | 0.3713 |
| via_violations | 0.0 | 0.0 | +0.000 | 1.0000 |
| vias | 217.0 | 218.5 | +0.266 | 0.3991 |
| skew | 42.854150000000004 | 42.8738 | +0.094 | 0.7855 |
| length | 2428.37935 | 2343.99415 | -0.156 | 0.6454 |

Verdict: **REJECT** (accept = unrouted significantly lower and via_violations not significantly higher).

### A/B: cycle 25: via_cost=1.9354, iterations=134, hist_fac=0.3911 (2026-11-23)
- baseline: `rust/target/release/kopt-rs` --via-cost 5 --iterations 60 --pres-fac 0.5 --pres-growth 3 --hist-fac 1 --bend-cost 0.3
- candidate: `rust/target/release/kopt-rs` --via-cost 1.9354 --iterations 134 --pres-fac 0.5 --pres-growth 3 --hist-fac 0.3911 --bend-cost 0.3
- common: `--layers F.Cu,In1.Cu,In4.Cu,B.Cu`; seeds 8, budget 150 s; failed runs: 0

| metric | median base | median cand | rank-biserial r (cand-base) | p (Mann-Whitney) |
|---|---|---|---|---|
| unrouted | 520.0 | 527.5 | +0.672 | 0.0267 |
| via_violations | 0.0 | 0.0 | +0.000 | 1.0000 |
| vias | 217.0 | 230.0 | +0.969 | 0.0013 |
| skew | 42.854150000000004 | 42.6445 | -1.000 | 0.0004 |
| length | 2435.30875 | 2403.17705 | -0.094 | 0.7984 |

Verdict: **REJECT** (accept = unrouted significantly lower and via_violations not significantly higher).

### A/B: cycle 26: via_cost=12.7754, iterations=63 (2026-11-23)
- baseline: `rust/target/release/kopt-rs` --via-cost 5 --iterations 60 --pres-fac 0.5 --pres-growth 3 --hist-fac 1 --bend-cost 0.3
- candidate: `rust/target/release/kopt-rs` --via-cost 12.7754 --iterations 63 --pres-fac 0.5 --pres-growth 3 --hist-fac 1 --bend-cost 0.3
- common: `--layers F.Cu,In1.Cu,In4.Cu,B.Cu`; seeds 8, budget 150 s; failed runs: 0

| metric | median base | median cand | rank-biserial r (cand-base) | p (Mann-Whitney) |
|---|---|---|---|---|
| unrouted | 520.0 | 518.5 | +0.000 | 1.0000 |
| via_violations | 0.0 | 0.0 | +0.000 | 1.0000 |
| vias | 217.0 | 199.5 | -0.750 | 0.0135 |
| skew | 42.854150000000004 | 42.83785 | -0.281 | 0.3696 |
| length | 2428.4940500000002 | 2371.7206 | +0.000 | 1.0000 |

Verdict: **REJECT** (accept = unrouted significantly lower and via_violations not significantly higher).

### A/B: cycle 27: pres_growth=1.7591, hist_fac=0.5838 (2026-11-23)
- baseline: `rust/target/release/kopt-rs` --via-cost 5 --iterations 60 --pres-fac 0.5 --pres-growth 3 --hist-fac 1 --bend-cost 0.3
- candidate: `rust/target/release/kopt-rs` --via-cost 5 --iterations 60 --pres-fac 0.5 --pres-growth 1.7591 --hist-fac 0.5838 --bend-cost 0.3
- common: `--layers F.Cu,In1.Cu,In4.Cu,B.Cu`; seeds 8, budget 150 s; failed runs: 0

| metric | median base | median cand | rank-biserial r (cand-base) | p (Mann-Whitney) |
|---|---|---|---|---|
| unrouted | 520.0 | 536.5 | +0.625 | 0.0401 |
| via_violations | 0.0 | 0.0 | +0.000 | 1.0000 |
| vias | 217.0 | 200.0 | -0.875 | 0.0038 |
| skew | 42.854150000000004 | 42.8182 | -0.406 | 0.1867 |
| length | 2428.37935 | 2274.2278 | -0.781 | 0.0070 |

Verdict: **REJECT** (accept = unrouted significantly lower and via_violations not significantly higher).

### A/B: cycle 28: via_cost=7.8202, iterations=40, bend_cost=0.3886 (2026-11-23)
- baseline: `rust/target/release/kopt-rs` --via-cost 5 --iterations 60 --pres-fac 0.5 --pres-growth 3 --hist-fac 1 --bend-cost 0.3
- candidate: `rust/target/release/kopt-rs` --via-cost 7.8202 --iterations 40 --pres-fac 0.5 --pres-growth 3 --hist-fac 1 --bend-cost 0.3886
- common: `--layers F.Cu,In1.Cu,In4.Cu,B.Cu`; seeds 8, budget 150 s; failed runs: 0

| metric | median base | median cand | rank-biserial r (cand-base) | p (Mann-Whitney) |
|---|---|---|---|---|
| unrouted | 520.0 | 516.5 | -0.172 | 0.5990 |
| via_violations | 0.0 | 0.0 | +0.000 | 1.0000 |
| vias | 215.0 | 214.5 | -0.109 | 0.7522 |
| skew | 42.854150000000004 | 42.7951 | -0.266 | 0.3861 |
| length | 2414.2429 | 2462.0802 | +0.188 | 0.5737 |

Verdict: **REJECT** (accept = unrouted significantly lower and via_violations not significantly higher).

### A/B: cycle 29: pres_fac=0.5078, pres_growth=1.6133, hist_fac=2.2713 (2026-11-23)
- baseline: `rust/target/release/kopt-rs` --via-cost 5 --iterations 60 --pres-fac 0.5 --pres-growth 3 --hist-fac 1 --bend-cost 0.3
- candidate: `rust/target/release/kopt-rs` --via-cost 5 --iterations 60 --pres-fac 0.5078 --pres-growth 1.6133 --hist-fac 2.2713 --bend-cost 0.3
- common: `--layers F.Cu,In1.Cu,In4.Cu,B.Cu`; seeds 8, budget 150 s; failed runs: 0

| metric | median base | median cand | rank-biserial r (cand-base) | p (Mann-Whitney) |
|---|---|---|---|---|
| unrouted | 520.0 | 531.0 | +0.438 | 0.1553 |
| via_violations | 0.0 | 0.0 | +0.000 | 1.0000 |
| vias | 217.0 | 204.5 | -0.766 | 0.0115 |
| skew | 42.854150000000004 | 43.0312 | +0.688 | 0.0222 |
| length | 2435.30875 | 2267.81025 | -0.781 | 0.0070 |

Verdict: **REJECT** (accept = unrouted significantly lower and via_violations not significantly higher).

### A/B: cycle 30: hist_fac=1.9985 (2026-11-23)
- baseline: `rust/target/release/kopt-rs` --via-cost 5 --iterations 60 --pres-fac 0.5 --pres-growth 3 --hist-fac 1 --bend-cost 0.3
- candidate: `rust/target/release/kopt-rs` --via-cost 5 --iterations 60 --pres-fac 0.5 --pres-growth 3 --hist-fac 1.9985 --bend-cost 0.3
- common: `--layers F.Cu,In1.Cu,In4.Cu,B.Cu`; seeds 8, budget 150 s; failed runs: 0

| metric | median base | median cand | rank-biserial r (cand-base) | p (Mann-Whitney) |
|---|---|---|---|---|
| unrouted | 520.0 | 517.0 | -0.312 | 0.3170 |
| via_violations | 0.0 | 0.0 | +0.000 | 1.0000 |
| vias | 215.0 | 217.0 | +0.281 | 0.3703 |
| skew | 42.854150000000004 | 42.8345 | -0.234 | 0.4311 |
| length | 2414.2429 | 2429.1817 | +0.156 | 0.6454 |

Verdict: **REJECT** (accept = unrouted significantly lower and via_violations not significantly higher).

### A/B: cycle 31: via_cost=8.1409, iterations=83, pres_growth=2.4773 (2026-11-23)
- baseline: `rust/target/release/kopt-rs` --via-cost 5 --iterations 60 --pres-fac 0.5 --pres-growth 3 --hist-fac 1 --bend-cost 0.3
- candidate: `rust/target/release/kopt-rs` --via-cost 8.1409 --iterations 83 --pres-fac 0.5 --pres-growth 2.4773 --hist-fac 1 --bend-cost 0.3
- common: `--layers F.Cu,In1.Cu,In4.Cu,B.Cu`; seeds 8, budget 150 s; failed runs: 0

| metric | median base | median cand | rank-biserial r (cand-base) | p (Mann-Whitney) |
|---|---|---|---|---|
| unrouted | 520.0 | 509.5 | -0.578 | 0.0582 |
| via_violations | 0.0 | 0.0 | +0.000 | 1.0000 |
| vias | 217.0 | 217.5 | +0.078 | 0.8328 |
| skew | 42.854150000000004 | 43.0312 | +0.781 | 0.0092 |
| length | 2435.30875 | 2462.5771 | +0.250 | 0.4418 |

Verdict: **REJECT** (accept = unrouted significantly lower and via_violations not significantly higher).

### A/B: cycle 32: pres_fac=0.6938, hist_fac=0.4373 (2026-11-23)
- baseline: `rust/target/release/kopt-rs` --via-cost 5 --iterations 60 --pres-fac 0.5 --pres-growth 3 --hist-fac 1 --bend-cost 0.3
- candidate: `rust/target/release/kopt-rs` --via-cost 5 --iterations 60 --pres-fac 0.6938 --pres-growth 3 --hist-fac 0.4373 --bend-cost 0.3
- common: `--layers F.Cu,In1.Cu,In4.Cu,B.Cu`; seeds 8, budget 150 s; failed runs: 0

| metric | median base | median cand | rank-biserial r (cand-base) | p (Mann-Whitney) |
|---|---|---|---|---|
| unrouted | 520.0 | 511.0 | -0.438 | 0.1556 |
| via_violations | 0.0 | 0.0 | +0.000 | 1.0000 |
| vias | 215.0 | 233.5 | +0.609 | 0.0455 |
| skew | 42.854150000000004 | 43.251 | +0.531 | 0.0741 |
| length | 2414.2429 | 2619.88055 | +0.656 | 0.0281 |

Verdict: **REJECT** (accept = unrouted significantly lower and via_violations not significantly higher).

### A/B: cycle 33: iterations=63 (2026-11-23)
- baseline: `rust/target/release/kopt-rs` --via-cost 5 --iterations 60 --pres-fac 0.5 --pres-growth 3 --hist-fac 1 --bend-cost 0.3
- candidate: `rust/target/release/kopt-rs` --via-cost 5 --iterations 63 --pres-fac 0.5 --pres-growth 3 --hist-fac 1 --bend-cost 0.3
- common: `--layers F.Cu,In1.Cu,In4.Cu,B.Cu`; seeds 8, budget 150 s; failed runs: 0

| metric | median base | median cand | rank-biserial r (cand-base) | p (Mann-Whitney) |
|---|---|---|---|---|
| unrouted | 520.0 | 517.0 | -0.062 | 0.8731 |
| via_violations | 0.0 | 0.0 | +0.000 | 1.0000 |
| vias | 217.0 | 217.0 | +0.016 | 1.0000 |
| skew | 42.854150000000004 | 42.854150000000004 | +0.000 | 1.0000 |
| length | 2435.30875 | 2445.3114 | +0.078 | 0.8328 |

Verdict: **REJECT** (accept = unrouted significantly lower and via_violations not significantly higher).

### A/B: cycle 34: pres_fac=0.7964, pres_growth=2.8215 (2026-11-23)
- baseline: `rust/target/release/kopt-rs` --via-cost 5 --iterations 60 --pres-fac 0.5 --pres-growth 3 --hist-fac 1 --bend-cost 0.3
- candidate: `rust/target/release/kopt-rs` --via-cost 5 --iterations 60 --pres-fac 0.7964 --pres-growth 2.8215 --hist-fac 1 --bend-cost 0.3
- common: `--layers F.Cu,In1.Cu,In4.Cu,B.Cu`; seeds 8, budget 150 s; failed runs: 0

| metric | median base | median cand | rank-biserial r (cand-base) | p (Mann-Whitney) |
|---|---|---|---|---|
| unrouted | 520.0 | 517.0 | +0.031 | 0.9580 |
| via_violations | 0.0 | 0.0 | +0.000 | 1.0000 |
| vias | 217.0 | 221.5 | +0.219 | 0.4939 |
| skew | 42.854150000000004 | 43.251 | +0.531 | 0.0788 |
| length | 2435.30875 | 2508.54885 | +0.375 | 0.2345 |

Verdict: **REJECT** (accept = unrouted significantly lower and via_violations not significantly higher).

### A/B: cycle 35: hist_fac=0.8083, bend_cost=0.3615 (2026-11-23)
- baseline: `rust/target/release/kopt-rs` --via-cost 5 --iterations 60 --pres-fac 0.5 --pres-growth 3 --hist-fac 1 --bend-cost 0.3
- candidate: `rust/target/release/kopt-rs` --via-cost 5 --iterations 60 --pres-fac 0.5 --pres-growth 3 --hist-fac 0.8083 --bend-cost 0.3615
- common: `--layers F.Cu,In1.Cu,In4.Cu,B.Cu`; seeds 8, budget 150 s; failed runs: 0

| metric | median base | median cand | rank-biserial r (cand-base) | p (Mann-Whitney) |
|---|---|---|---|---|
| unrouted | 520.0 | 514.5 | -0.312 | 0.3174 |
| via_violations | 0.0 | 0.0 | +0.000 | 1.0000 |
| vias | 217.0 | 223.5 | +0.641 | 0.0353 |
| skew | 42.854150000000004 | 42.7951 | -0.812 | 0.0039 |
| length | 2428.37935 | 2422.6558 | +0.250 | 0.4418 |

Verdict: **REJECT** (accept = unrouted significantly lower and via_violations not significantly higher).

### A/B: cycle 36: iterations=65 (2026-11-23)
- baseline: `rust/target/release/kopt-rs` --via-cost 5 --iterations 60 --pres-fac 0.5 --pres-growth 3 --hist-fac 1 --bend-cost 0.3
- candidate: `rust/target/release/kopt-rs` --via-cost 5 --iterations 65 --pres-fac 0.5 --pres-growth 3 --hist-fac 1 --bend-cost 0.3
- common: `--layers F.Cu,In1.Cu,In4.Cu,B.Cu`; seeds 8, budget 150 s; failed runs: 0

| metric | median base | median cand | rank-biserial r (cand-base) | p (Mann-Whitney) |
|---|---|---|---|---|
| unrouted | 520.0 | 517.0 | -0.125 | 0.7095 |
| via_violations | 0.0 | 0.0 | +0.000 | 1.0000 |
| vias | 215.0 | 217.0 | +0.125 | 0.7095 |
| skew | 42.854150000000004 | 42.854150000000004 | +0.000 | 1.0000 |
| length | 2414.2429 | 2445.3114 | +0.078 | 0.8328 |

Verdict: **REJECT** (accept = unrouted significantly lower and via_violations not significantly higher).

### A/B: cycle 37: iterations=148, pres_fac=0.4608 (2026-11-23)
- baseline: `rust/target/release/kopt-rs` --via-cost 5 --iterations 60 --pres-fac 0.5 --pres-growth 3 --hist-fac 1 --bend-cost 0.3
- candidate: `rust/target/release/kopt-rs` --via-cost 5 --iterations 148 --pres-fac 0.4608 --pres-growth 3 --hist-fac 1 --bend-cost 0.3
- common: `--layers F.Cu,In1.Cu,In4.Cu,B.Cu`; seeds 8, budget 150 s; failed runs: 0

| metric | median base | median cand | rank-biserial r (cand-base) | p (Mann-Whitney) |
|---|---|---|---|---|
| unrouted | 520.0 | 536.0 | +0.641 | 0.0353 |
| via_violations | 0.0 | 0.0 | +0.000 | 1.0000 |
| vias | 219.5 | 205.5 | -0.516 | 0.0914 |
| skew | 42.854150000000004 | 42.7951 | -0.562 | 0.0562 |
| length | 2435.30875 | 2310.6306 | -0.562 | 0.0650 |

Verdict: **REJECT** (accept = unrouted significantly lower and via_violations not significantly higher).

### A/B: cycle 38: hist_fac=1.5822, bend_cost=0.373 (2026-11-23)
- baseline: `rust/target/release/kopt-rs` --via-cost 5 --iterations 60 --pres-fac 0.5 --pres-growth 3 --hist-fac 1 --bend-cost 0.3
- candidate: `rust/target/release/kopt-rs` --via-cost 5 --iterations 60 --pres-fac 0.5 --pres-growth 3 --hist-fac 1.5822 --bend-cost 0.373
- common: `--layers F.Cu,In1.Cu,In4.Cu,B.Cu`; seeds 8, budget 150 s; failed runs: 0

| metric | median base | median cand | rank-biserial r (cand-base) | p (Mann-Whitney) |
|---|---|---|---|---|
| unrouted | 520.0 | 522.0 | +0.109 | 0.7517 |
| via_violations | 0.0 | 0.0 | +0.000 | 1.0000 |
| vias | 217.0 | 216.5 | +0.156 | 0.6363 |
| skew | 42.854150000000004 | 42.8738 | -0.203 | 0.5167 |
| length | 2435.30875 | 2407.6652000000004 | -0.094 | 0.7984 |

Verdict: **REJECT** (accept = unrouted significantly lower and via_violations not significantly higher).

### A/B: cycle 39: hist_fac=1.0381, bend_cost=0.5567 (2026-11-23)
- baseline: `rust/target/release/kopt-rs` --via-cost 5 --iterations 60 --pres-fac 0.5 --pres-growth 3 --hist-fac 1 --bend-cost 0.3
- candidate: `rust/target/release/kopt-rs` --via-cost 5 --iterations 60 --pres-fac 0.5 --pres-growth 3 --hist-fac 1.0381 --bend-cost 0.5567
- common: `--layers F.Cu,In1.Cu,In4.Cu,B.Cu`; seeds 8, budget 150 s; failed runs: 0

| metric | median base | median cand | rank-biserial r (cand-base) | p (Mann-Whitney) |
|---|---|---|---|---|
| unrouted | 520.0 | 513.0 | -0.203 | 0.5262 |
| via_violations | 0.0 | 0.0 | +0.000 | 1.0000 |
| vias | 217.0 | 222.5 | +0.656 | 0.0308 |
| skew | 42.854150000000004 | 42.8345 | -0.219 | 0.4840 |
| length | 2428.37935 | 2434.4638 | +0.250 | 0.4418 |

Verdict: **REJECT** (accept = unrouted significantly lower and via_violations not significantly higher).

### A/B: cycle 40: via_cost=5.5747, iterations=58, pres_growth=2.2889 (2026-11-23)
- baseline: `rust/target/release/kopt-rs` --via-cost 5 --iterations 60 --pres-fac 0.5 --pres-growth 3 --hist-fac 1 --bend-cost 0.3
- candidate: `rust/target/release/kopt-rs` --via-cost 5.5747 --iterations 58 --pres-fac 0.5 --pres-growth 2.2889 --hist-fac 1 --bend-cost 0.3
- common: `--layers F.Cu,In1.Cu,In4.Cu,B.Cu`; seeds 8, budget 150 s; failed runs: 0

| metric | median base | median cand | rank-biserial r (cand-base) | p (Mann-Whitney) |
|---|---|---|---|---|
| unrouted | 520.0 | 520.5 | -0.094 | 0.7920 |
| via_violations | 0.0 | 0.0 | +0.000 | 1.0000 |
| vias | 215.0 | 212.0 | -0.062 | 0.8742 |
| skew | 42.854150000000004 | 42.8738 | -0.031 | 0.9573 |
| length | 2414.2429 | 2470.5915 | +0.281 | 0.3823 |

Verdict: **REJECT** (accept = unrouted significantly lower and via_violations not significantly higher).

### A/B: cycle 41: pres_fac=0.5418, pres_growth=2.5281, bend_cost=0.1107 (2026-11-23)
- baseline: `rust/target/release/kopt-rs` --via-cost 5 --iterations 60 --pres-fac 0.5 --pres-growth 3 --hist-fac 1 --bend-cost 0.3
- candidate: `rust/target/release/kopt-rs` --via-cost 5 --iterations 60 --pres-fac 0.5418 --pres-growth 2.5281 --hist-fac 1 --bend-cost 0.1107
- common: `--layers F.Cu,In1.Cu,In4.Cu,B.Cu`; seeds 8, budget 150 s; failed runs: 0

| metric | median base | median cand | rank-biserial r (cand-base) | p (Mann-Whitney) |
|---|---|---|---|---|
| unrouted | 520.0 | 509.5 | -0.500 | 0.1031 |
| via_violations | 0.0 | 0.0 | +0.000 | 1.0000 |
| vias | 217.0 | 220.5 | +0.422 | 0.1703 |
| skew | 42.854150000000004 | 43.3854 | +0.750 | 0.0081 |
| length | 2435.30875 | 2518.36225 | +0.562 | 0.0650 |

Verdict: **REJECT** (accept = unrouted significantly lower and via_violations not significantly higher).

### A/B: cycle 42: via_cost=5.5342, pres_fac=0.9194 (2026-11-23)
- baseline: `rust/target/release/kopt-rs` --via-cost 5 --iterations 60 --pres-fac 0.5 --pres-growth 3 --hist-fac 1 --bend-cost 0.3
- candidate: `rust/target/release/kopt-rs` --via-cost 5.5342 --iterations 60 --pres-fac 0.9194 --pres-growth 3 --hist-fac 1 --bend-cost 0.3
- common: `--layers F.Cu,In1.Cu,In4.Cu,B.Cu`; seeds 8, budget 150 s; failed runs: 0

| metric | median base | median cand | rank-biserial r (cand-base) | p (Mann-Whitney) |
|---|---|---|---|---|
| unrouted | 520.0 | 502.0 | -0.406 | 0.1886 |
| via_violations | 0.0 | 0.0 | +0.000 | 1.0000 |
| vias | 217.0 | 225.5 | +0.375 | 0.2265 |
| skew | 42.854150000000004 | 43.3297 | +0.750 | 0.0117 |
| length | 2435.30875 | 2517.39645 | +0.500 | 0.1049 |

Verdict: **REJECT** (accept = unrouted significantly lower and via_violations not significantly higher).

### A/B: cycle 43: via_cost=9.0822 (2026-11-23)
- baseline: `rust/target/release/kopt-rs` --via-cost 5 --iterations 60 --pres-fac 0.5 --pres-growth 3 --hist-fac 1 --bend-cost 0.3
- candidate: `rust/target/release/kopt-rs` --via-cost 9.0822 --iterations 60 --pres-fac 0.5 --pres-growth 3 --hist-fac 1 --bend-cost 0.3
- common: `--layers F.Cu,In1.Cu,In4.Cu,B.Cu`; seeds 8, budget 150 s; failed runs: 0

| metric | median base | median cand | rank-biserial r (cand-base) | p (Mann-Whitney) |
|---|---|---|---|---|
| unrouted | 520.0 | 513.5 | -0.344 | 0.2694 |
| via_violations | 0.0 | 0.0 | +0.000 | 1.0000 |
| vias | 217.0 | 204.5 | -0.438 | 0.1544 |
| skew | 42.854150000000004 | 42.9525 | +0.438 | 0.1520 |
| length | 2428.37935 | 2489.9367 | +0.469 | 0.1304 |

Verdict: **REJECT** (accept = unrouted significantly lower and via_violations not significantly higher).

### A/B: cycle 44: via_cost=2.1726, bend_cost=0.1141 (2026-11-23)
- baseline: `rust/target/release/kopt-rs` --via-cost 5 --iterations 60 --pres-fac 0.5 --pres-growth 3 --hist-fac 1 --bend-cost 0.3
- candidate: `rust/target/release/kopt-rs` --via-cost 2.1726 --iterations 60 --pres-fac 0.5 --pres-growth 3 --hist-fac 1 --bend-cost 0.1141
- common: `--layers F.Cu,In1.Cu,In4.Cu,B.Cu`; seeds 8, budget 150 s; failed runs: 0

| metric | median base | median cand | rank-biserial r (cand-base) | p (Mann-Whitney) |
|---|---|---|---|---|
| unrouted | 520.0 | 513.0 | -0.328 | 0.2918 |
| via_violations | 0.0 | 0.0 | +0.000 | 1.0000 |
| vias | 215.0 | 231.5 | +0.594 | 0.0510 |
| skew | 42.854150000000004 | 42.6445 | -1.000 | 0.0004 |
| length | 2414.2429 | 2467.1856 | +0.438 | 0.1605 |

Verdict: **REJECT** (accept = unrouted significantly lower and via_violations not significantly higher).

### A/B: cycle 45: pres_fac=0.303 (2026-11-23)
- baseline: `rust/target/release/kopt-rs` --via-cost 5 --iterations 60 --pres-fac 0.5 --pres-growth 3 --hist-fac 1 --bend-cost 0.3
- candidate: `rust/target/release/kopt-rs` --via-cost 5 --iterations 60 --pres-fac 0.303 --pres-growth 3 --hist-fac 1 --bend-cost 0.3
- common: `--layers F.Cu,In1.Cu,In4.Cu,B.Cu`; seeds 8, budget 150 s; failed runs: 0

| metric | median base | median cand | rank-biserial r (cand-base) | p (Mann-Whitney) |
|---|---|---|---|---|
| unrouted | 520.0 | 501.5 | -0.781 | 0.0100 |
| via_violations | 0.0 | 0.0 | +0.000 | 1.0000 |
| vias | 217.0 | 231.0 | +0.938 | 0.0019 |
| skew | 42.854150000000004 | 42.8345 | -0.375 | 0.1416 |
| length | 2428.37935 | 2527.0940499999997 | +0.688 | 0.0207 |

Verdict: **ACCEPT** (accept = unrouted significantly lower and via_violations not significantly higher).

### A/B: cycle 46: via_cost=2.5 (2026-11-23)
- baseline: `rust/target/release/kopt-rs` --via-cost 5 --iterations 60 --pres-fac 0.303 --pres-growth 3 --hist-fac 1 --bend-cost 0.3
- candidate: `rust/target/release/kopt-rs` --via-cost 2.5 --iterations 60 --pres-fac 0.303 --pres-growth 3 --hist-fac 1 --bend-cost 0.3
- common: `--layers F.Cu,In1.Cu,In4.Cu,B.Cu`; seeds 8, budget 150 s; failed runs: 0

| metric | median base | median cand | rank-biserial r (cand-base) | p (Mann-Whitney) |
|---|---|---|---|---|
| unrouted | 502.0 | 519.5 | +0.734 | 0.0156 |
| via_violations | 0.0 | 0.0 | +0.000 | 1.0000 |
| vias | 231.0 | 226.0 | -0.438 | 0.1541 |
| skew | 42.8345 | 42.7951 | -0.875 | 0.0008 |
| length | 2527.0940499999997 | 2393.1506499999996 | -0.688 | 0.0207 |

Verdict: **REJECT** (accept = unrouted significantly lower and via_violations not significantly higher).

### A/B: cycle 47: via_cost=10 (2026-11-23)
- baseline: `rust/target/release/kopt-rs` --via-cost 5 --iterations 60 --pres-fac 0.303 --pres-growth 3 --hist-fac 1 --bend-cost 0.3
- candidate: `rust/target/release/kopt-rs` --via-cost 10 --iterations 60 --pres-fac 0.303 --pres-growth 3 --hist-fac 1 --bend-cost 0.3
- common: `--layers F.Cu,In1.Cu,In4.Cu,B.Cu`; seeds 8, budget 150 s; failed runs: 0

| metric | median base | median cand | rank-biserial r (cand-base) | p (Mann-Whitney) |
|---|---|---|---|---|
| unrouted | 502.0 | 533.5 | +0.953 | 0.0016 |
| via_violations | 0.0 | 0.0 | +0.000 | 1.0000 |
| vias | 231.0 | 200.0 | -1.000 | 0.0009 |
| skew | 42.8345 | 42.7788 | -1.000 | 0.0001 |
| length | 2527.0940499999997 | 2360.9635 | -0.969 | 0.0003 |

Verdict: **REJECT** (accept = unrouted significantly lower and via_violations not significantly higher).

### A/B: cycle 48: iterations=30 (2026-11-23)
- baseline: `rust/target/release/kopt-rs` --via-cost 5 --iterations 60 --pres-fac 0.303 --pres-growth 3 --hist-fac 1 --bend-cost 0.3
- candidate: `rust/target/release/kopt-rs` --via-cost 5 --iterations 30 --pres-fac 0.303 --pres-growth 3 --hist-fac 1 --bend-cost 0.3
- common: `--layers F.Cu,In1.Cu,In4.Cu,B.Cu`; seeds 8, budget 150 s; failed runs: 0

| metric | median base | median cand | rank-biserial r (cand-base) | p (Mann-Whitney) |
|---|---|---|---|---|
| unrouted | 502.0 | 501.5 | -0.156 | 0.6335 |
| via_violations | 0.0 | 0.0 | +0.000 | 1.0000 |
| vias | 231.0 | 232.0 | +0.125 | 0.7087 |
| skew | 42.8345 | 42.8345 | +0.000 | 1.0000 |
| length | 2527.0940499999997 | 2531.52755 | +0.094 | 0.7923 |

Verdict: **REJECT** (accept = unrouted significantly lower and via_violations not significantly higher).

### A/B: cycle 49: iterations=120 (2026-11-23)
- baseline: `rust/target/release/kopt-rs` --via-cost 5 --iterations 60 --pres-fac 0.303 --pres-growth 3 --hist-fac 1 --bend-cost 0.3
- candidate: `rust/target/release/kopt-rs` --via-cost 5 --iterations 120 --pres-fac 0.303 --pres-growth 3 --hist-fac 1 --bend-cost 0.3
- common: `--layers F.Cu,In1.Cu,In4.Cu,B.Cu`; seeds 8, budget 150 s; failed runs: 0

| metric | median base | median cand | rank-biserial r (cand-base) | p (Mann-Whitney) |
|---|---|---|---|---|
| unrouted | 502.0 | 501.5 | -0.156 | 0.6330 |
| via_violations | 0.0 | 0.0 | +0.000 | 1.0000 |
| vias | 231.0 | 231.0 | +0.094 | 0.7892 |
| skew | 42.8345 | 42.8345 | +0.000 | 1.0000 |
| length | 2527.0940499999997 | 2527.0940499999997 | +0.062 | 0.8743 |

Verdict: **REJECT** (accept = unrouted significantly lower and via_violations not significantly higher).

### A/B: cycle 50: pres_fac=0.1515 (2026-11-23)
- baseline: `rust/target/release/kopt-rs` --via-cost 5 --iterations 60 --pres-fac 0.303 --pres-growth 3 --hist-fac 1 --bend-cost 0.3
- candidate: `rust/target/release/kopt-rs` --via-cost 5 --iterations 60 --pres-fac 0.1515 --pres-growth 3 --hist-fac 1 --bend-cost 0.3
- common: `--layers F.Cu,In1.Cu,In4.Cu,B.Cu`; seeds 8, budget 150 s; failed runs: 0

| metric | median base | median cand | rank-biserial r (cand-base) | p (Mann-Whitney) |
|---|---|---|---|---|
| unrouted | 502.0 | 523.0 | +0.688 | 0.0238 |
| via_violations | 0.0 | 0.0 | +0.000 | 1.0000 |
| vias | 231.0 | 212.5 | -0.453 | 0.1400 |
| skew | 42.8345 | 42.7788 | -1.000 | 0.0001 |
| length | 2527.0940499999997 | 2274.0597 | -0.906 | 0.0011 |

Verdict: **REJECT** (accept = unrouted significantly lower and via_violations not significantly higher).

### A/B: cycle 51: pres_fac=0.606 (2026-11-23)
- baseline: `rust/target/release/kopt-rs` --via-cost 5 --iterations 60 --pres-fac 0.303 --pres-growth 3 --hist-fac 1 --bend-cost 0.3
- candidate: `rust/target/release/kopt-rs` --via-cost 5 --iterations 60 --pres-fac 0.606 --pres-growth 3 --hist-fac 1 --bend-cost 0.3
- common: `--layers F.Cu,In1.Cu,In4.Cu,B.Cu`; seeds 8, budget 150 s; failed runs: 0

| metric | median base | median cand | rank-biserial r (cand-base) | p (Mann-Whitney) |
|---|---|---|---|---|
| unrouted | 502.0 | 525.5 | +0.844 | 0.0054 |
| via_violations | 0.0 | 0.0 | +0.000 | 1.0000 |
| vias | 231.0 | 207.5 | -1.000 | 0.0009 |
| skew | 42.8345 | 43.3854 | +1.000 | 0.0003 |
| length | 2527.0940499999997 | 2387.9733 | -0.938 | 0.0006 |

Verdict: **REJECT** (accept = unrouted significantly lower and via_violations not significantly higher).

### A/B: cycle 52: pres_growth=1.5 (2026-11-23)
- baseline: `rust/target/release/kopt-rs` --via-cost 5 --iterations 60 --pres-fac 0.303 --pres-growth 3 --hist-fac 1 --bend-cost 0.3
- candidate: `rust/target/release/kopt-rs` --via-cost 5 --iterations 60 --pres-fac 0.303 --pres-growth 1.5 --hist-fac 1 --bend-cost 0.3
- common: `--layers F.Cu,In1.Cu,In4.Cu,B.Cu`; seeds 8, budget 150 s; failed runs: 0

| metric | median base | median cand | rank-biserial r (cand-base) | p (Mann-Whitney) |
|---|---|---|---|---|
| unrouted | 502.0 | 547.5 | +1.000 | 0.0009 |
| via_violations | 0.0 | 0.0 | +0.000 | 1.0000 |
| vias | 231.0 | 193.5 | -1.000 | 0.0009 |
| skew | 42.8345 | 42.7788 | -0.750 | 0.0076 |
| length | 2527.0940499999997 | 2059.7999 | -1.000 | 0.0002 |

Verdict: **REJECT** (accept = unrouted significantly lower and via_violations not significantly higher).

### A/B: cycle 53: hist_fac=0.5 (2026-11-23)
- baseline: `rust/target/release/kopt-rs` --via-cost 5 --iterations 60 --pres-fac 0.303 --pres-growth 3 --hist-fac 1 --bend-cost 0.3
- candidate: `rust/target/release/kopt-rs` --via-cost 5 --iterations 60 --pres-fac 0.303 --pres-growth 3 --hist-fac 0.5 --bend-cost 0.3
- common: `--layers F.Cu,In1.Cu,In4.Cu,B.Cu`; seeds 8, budget 150 s; failed runs: 0

| metric | median base | median cand | rank-biserial r (cand-base) | p (Mann-Whitney) |
|---|---|---|---|---|
| unrouted | 502.0 | 502.0 | -0.156 | 0.6332 |
| via_violations | 0.0 | 0.0 | +0.000 | 1.0000 |
| vias | 231.0 | 237.5 | +0.312 | 0.3177 |
| skew | 42.8345 | 42.7788 | -1.000 | 0.0001 |
| length | 2527.0940499999997 | 2549.43835 | +0.156 | 0.6454 |

Verdict: **REJECT** (accept = unrouted significantly lower and via_violations not significantly higher).

### A/B: cycle 54: hist_fac=2 (2026-11-23)
- baseline: `rust/target/release/kopt-rs` --via-cost 5 --iterations 60 --pres-fac 0.303 --pres-growth 3 --hist-fac 1 --bend-cost 0.3
- candidate: `rust/target/release/kopt-rs` --via-cost 5 --iterations 60 --pres-fac 0.303 --pres-growth 3 --hist-fac 2 --bend-cost 0.3
- common: `--layers F.Cu,In1.Cu,In4.Cu,B.Cu`; seeds 8, budget 150 s; failed runs: 0

| metric | median base | median cand | rank-biserial r (cand-base) | p (Mann-Whitney) |
|---|---|---|---|---|
| unrouted | 502.0 | 506.0 | +0.125 | 0.7122 |
| via_violations | 0.0 | 0.0 | +0.000 | 1.0000 |
| vias | 231.0 | 226.5 | -0.125 | 0.7122 |
| skew | 42.8345 | 42.8345 | +0.000 | 1.0000 |
| length | 2527.0940499999997 | 2563.3163999999997 | +0.250 | 0.4418 |

Verdict: **REJECT** (accept = unrouted significantly lower and via_violations not significantly higher).

### A/B: cycle 55: bend_cost=0.15 (2026-11-23)
- baseline: `rust/target/release/kopt-rs` --via-cost 5 --iterations 60 --pres-fac 0.303 --pres-growth 3 --hist-fac 1 --bend-cost 0.3
- candidate: `rust/target/release/kopt-rs` --via-cost 5 --iterations 60 --pres-fac 0.303 --pres-growth 3 --hist-fac 1 --bend-cost 0.15
- common: `--layers F.Cu,In1.Cu,In4.Cu,B.Cu`; seeds 8, budget 150 s; failed runs: 0

| metric | median base | median cand | rank-biserial r (cand-base) | p (Mann-Whitney) |
|---|---|---|---|---|
| unrouted | 502.0 | 508.0 | +0.219 | 0.4942 |
| via_violations | 0.0 | 0.0 | +0.000 | 1.0000 |
| vias | 231.0 | 230.0 | +0.016 | 1.0000 |
| skew | 42.8345 | 42.8345 | +0.000 | 1.0000 |
| length | 2527.0940499999997 | 2500.8481 | -0.031 | 0.9591 |

Verdict: **REJECT** (accept = unrouted significantly lower and via_violations not significantly higher).

### A/B: cycle 56: bend_cost=0.6 (2026-11-23)
- baseline: `rust/target/release/kopt-rs` --via-cost 5 --iterations 60 --pres-fac 0.303 --pres-growth 3 --hist-fac 1 --bend-cost 0.3
- candidate: `rust/target/release/kopt-rs` --via-cost 5 --iterations 60 --pres-fac 0.303 --pres-growth 3 --hist-fac 1 --bend-cost 0.6
- common: `--layers F.Cu,In1.Cu,In4.Cu,B.Cu`; seeds 8, budget 150 s; failed runs: 0

| metric | median base | median cand | rank-biserial r (cand-base) | p (Mann-Whitney) |
|---|---|---|---|---|
| unrouted | 502.0 | 512.0 | +0.562 | 0.0655 |
| via_violations | 0.0 | 0.0 | +0.000 | 1.0000 |
| vias | 231.0 | 225.5 | -0.250 | 0.4285 |
| skew | 42.8345 | 42.8148 | -0.500 | 0.0303 |
| length | 2527.0940499999997 | 2485.2595499999998 | -0.281 | 0.3823 |

Verdict: **REJECT** (accept = unrouted significantly lower and via_violations not significantly higher).

### A/B: cycle 57: hist_fac=0.5322 (2026-11-23)
- baseline: `rust/target/release/kopt-rs` --via-cost 5 --iterations 60 --pres-fac 0.303 --pres-growth 3 --hist-fac 1 --bend-cost 0.3
- candidate: `rust/target/release/kopt-rs` --via-cost 5 --iterations 60 --pres-fac 0.303 --pres-growth 3 --hist-fac 0.5322 --bend-cost 0.3
- common: `--layers F.Cu,In1.Cu,In4.Cu,B.Cu`; seeds 8, budget 150 s; failed runs: 0

| metric | median base | median cand | rank-biserial r (cand-base) | p (Mann-Whitney) |
|---|---|---|---|---|
| unrouted | 502.0 | 496.0 | -0.562 | 0.0657 |
| via_violations | 0.0 | 0.0 | +0.000 | 1.0000 |
| vias | 231.0 | 244.5 | +1.000 | 0.0009 |
| skew | 42.8345 | 42.7788 | -1.000 | 0.0002 |
| length | 2527.0940499999997 | 2565.8019000000004 | +0.562 | 0.0650 |

Verdict: **REJECT** (accept = unrouted significantly lower and via_violations not significantly higher).

### A/B: cycle 58: via_cost=2.5312, iterations=63 (2026-11-23)
- baseline: `rust/target/release/kopt-rs` --via-cost 5 --iterations 60 --pres-fac 0.303 --pres-growth 3 --hist-fac 1 --bend-cost 0.3
- candidate: `rust/target/release/kopt-rs` --via-cost 2.5312 --iterations 63 --pres-fac 0.303 --pres-growth 3 --hist-fac 1 --bend-cost 0.3
- common: `--layers F.Cu,In1.Cu,In4.Cu,B.Cu`; seeds 8, budget 150 s; failed runs: 0

| metric | median base | median cand | rank-biserial r (cand-base) | p (Mann-Whitney) |
|---|---|---|---|---|
| unrouted | 502.0 | 519.0 | +0.688 | 0.0237 |
| via_violations | 0.0 | 0.0 | +0.000 | 1.0000 |
| vias | 231.0 | 228.5 | -0.188 | 0.5571 |
| skew | 42.8345 | 42.7951 | -1.000 | 0.0001 |
| length | 2527.0940499999997 | 2470.7719500000003 | -0.281 | 0.3823 |

Verdict: **REJECT** (accept = unrouted significantly lower and via_violations not significantly higher).

### A/B: cycle 59: bend_cost=0.1905 (2026-11-23)
- baseline: `rust/target/release/kopt-rs` --via-cost 5 --iterations 60 --pres-fac 0.303 --pres-growth 3 --hist-fac 1 --bend-cost 0.3
- candidate: `rust/target/release/kopt-rs` --via-cost 5 --iterations 60 --pres-fac 0.303 --pres-growth 3 --hist-fac 1 --bend-cost 0.1905
- common: `--layers F.Cu,In1.Cu,In4.Cu,B.Cu`; seeds 8, budget 150 s; failed runs: 0

| metric | median base | median cand | rank-biserial r (cand-base) | p (Mann-Whitney) |
|---|---|---|---|---|
| unrouted | 502.0 | 510.0 | +0.109 | 0.7524 |
| via_violations | 0.0 | 0.0 | +0.000 | 1.0000 |
| vias | 231.0 | 233.0 | +0.094 | 0.7920 |
| skew | 42.8345 | 42.8345 | +0.000 | 1.0000 |
| length | 2527.0940499999997 | 2472.1630999999998 | -0.125 | 0.7209 |

Verdict: **REJECT** (accept = unrouted significantly lower and via_violations not significantly higher).

### A/B: cycle 60: pres_fac=0.3009, pres_growth=1.3868, bend_cost=0.206 (2026-11-23)
- baseline: `rust/target/release/kopt-rs` --via-cost 5 --iterations 60 --pres-fac 0.303 --pres-growth 3 --hist-fac 1 --bend-cost 0.3
- candidate: `rust/target/release/kopt-rs` --via-cost 5 --iterations 60 --pres-fac 0.3009 --pres-growth 1.3868 --hist-fac 1 --bend-cost 0.206
- common: `--layers F.Cu,In1.Cu,In4.Cu,B.Cu`; seeds 8, budget 150 s; failed runs: 0

| metric | median base | median cand | rank-biserial r (cand-base) | p (Mann-Whitney) |
|---|---|---|---|---|
| unrouted | 502.0 | 577.5 | +1.000 | 0.0009 |
| via_violations | 0.0 | 0.0 | +0.000 | 1.0000 |
| vias | 231.0 | 174.0 | -1.000 | 0.0009 |
| skew | 42.8345 | 42.7788 | -1.000 | 0.0003 |
| length | 2527.0940499999997 | 1852.65025 | -1.000 | 0.0002 |

Verdict: **REJECT** (accept = unrouted significantly lower and via_violations not significantly higher).

### A/B: cycle 61: iterations=37, pres_growth=1.8505 (2026-11-23)
- baseline: `rust/target/release/kopt-rs` --via-cost 5 --iterations 60 --pres-fac 0.303 --pres-growth 3 --hist-fac 1 --bend-cost 0.3
- candidate: `rust/target/release/kopt-rs` --via-cost 5 --iterations 37 --pres-fac 0.303 --pres-growth 1.8505 --hist-fac 1 --bend-cost 0.3
- common: `--layers F.Cu,In1.Cu,In4.Cu,B.Cu`; seeds 8, budget 150 s; failed runs: 0

| metric | median base | median cand | rank-biserial r (cand-base) | p (Mann-Whitney) |
|---|---|---|---|---|
| unrouted | 502.0 | 540.5 | +0.781 | 0.0099 |
| via_violations | 0.0 | 0.0 | +0.000 | 1.0000 |
| vias | 231.0 | 212.5 | -0.734 | 0.0153 |
| skew | 42.8345 | 42.7788 | -0.750 | 0.0056 |
| length | 2527.0940499999997 | 2313.3798500000003 | -0.719 | 0.0148 |

Verdict: **REJECT** (accept = unrouted significantly lower and via_violations not significantly higher).

### A/B: cycle 62: iterations=23, pres_growth=1.1438, hist_fac=1.8853 (2026-11-23)
- baseline: `rust/target/release/kopt-rs` --via-cost 5 --iterations 60 --pres-fac 0.303 --pres-growth 3 --hist-fac 1 --bend-cost 0.3
- candidate: `rust/target/release/kopt-rs` --via-cost 5 --iterations 23 --pres-fac 0.303 --pres-growth 1.1438 --hist-fac 1.8853 --bend-cost 0.3
- common: `--layers F.Cu,In1.Cu,In4.Cu,B.Cu`; seeds 8, budget 150 s; failed runs: 0

| metric | median base | median cand | rank-biserial r (cand-base) | p (Mann-Whitney) |
|---|---|---|---|---|
| unrouted | 502.0 | 612.0 | +1.000 | 0.0009 |
| via_violations | 0.0 | 0.0 | +0.000 | 1.0000 |
| vias | 231.0 | 143.5 | -1.000 | 0.0009 |
| skew | 42.8345 | 42.7822 | -0.250 | 0.3982 |
| length | 2527.0940499999997 | 1543.56155 | -1.000 | 0.0002 |

Verdict: **REJECT** (accept = unrouted significantly lower and via_violations not significantly higher).

### A/B: cycle 63: via_cost=7.7455 (2026-11-23)
- baseline: `rust/target/release/kopt-rs` --via-cost 5 --iterations 60 --pres-fac 0.303 --pres-growth 3 --hist-fac 1 --bend-cost 0.3
- candidate: `rust/target/release/kopt-rs` --via-cost 7.7455 --iterations 60 --pres-fac 0.303 --pres-growth 3 --hist-fac 1 --bend-cost 0.3
- common: `--layers F.Cu,In1.Cu,In4.Cu,B.Cu`; seeds 8, budget 150 s; failed runs: 0

| metric | median base | median cand | rank-biserial r (cand-base) | p (Mann-Whitney) |
|---|---|---|---|---|
| unrouted | 502.0 | 510.0 | +0.422 | 0.1712 |
| via_violations | 0.0 | 0.0 | +0.000 | 1.0000 |
| vias | 231.0 | 219.0 | -0.562 | 0.0637 |
| skew | 42.8345 | 42.7788 | -1.000 | 0.0001 |
| length | 2527.0940499999997 | 2452.00045 | -0.156 | 0.6454 |

Verdict: **REJECT** (accept = unrouted significantly lower and via_violations not significantly higher).

### A/B: cycle 64: via_cost=4.1262, hist_fac=2.3165 (2026-11-23)
- baseline: `rust/target/release/kopt-rs` --via-cost 5 --iterations 60 --pres-fac 0.303 --pres-growth 3 --hist-fac 1 --bend-cost 0.3
- candidate: `rust/target/release/kopt-rs` --via-cost 4.1262 --iterations 60 --pres-fac 0.303 --pres-growth 3 --hist-fac 2.3165 --bend-cost 0.3
- common: `--layers F.Cu,In1.Cu,In4.Cu,B.Cu`; seeds 8, budget 150 s; failed runs: 0

| metric | median base | median cand | rank-biserial r (cand-base) | p (Mann-Whitney) |
|---|---|---|---|---|
| unrouted | 518.0 | 518.0 | -0.078 | 0.8334 |
| via_violations | 0.0 | 0.0 | +0.000 | 1.0000 |
| vias | 219.0 | 233.0 | +0.594 | 0.0519 |
| skew | 42.8345 | 42.8738 | +1.000 | 0.0002 |
| length | 2471.5427 | 2517.47275 | +0.344 | 0.2786 |

Verdict: **REJECT** (accept = unrouted significantly lower and via_violations not significantly higher).

### A/B: cycle 65: iterations=159 (2026-11-23)
- baseline: `rust/target/release/kopt-rs` --via-cost 5 --iterations 60 --pres-fac 0.303 --pres-growth 3 --hist-fac 1 --bend-cost 0.3
- candidate: `rust/target/release/kopt-rs` --via-cost 5 --iterations 159 --pres-fac 0.303 --pres-growth 3 --hist-fac 1 --bend-cost 0.3
- common: `--layers F.Cu,In1.Cu,In4.Cu,B.Cu`; seeds 8, budget 150 s; failed runs: 0

| metric | median base | median cand | rank-biserial r (cand-base) | p (Mann-Whitney) |
|---|---|---|---|---|
| unrouted | 518.0 | 502.0 | -0.453 | 0.1406 |
| via_violations | 0.0 | 0.0 | +0.000 | 1.0000 |
| vias | 219.0 | 225.5 | +0.516 | 0.0910 |
| skew | 42.8345 | 42.8345 | +0.000 | 1.0000 |
| length | 2471.5427 | 2470.6285 | +0.078 | 0.8335 |

Verdict: **REJECT** (accept = unrouted significantly lower and via_violations not significantly higher).

### A/B: cycle 66: iterations=51, hist_fac=0.5469, bend_cost=0.1295 (2026-11-23)
- baseline: `rust/target/release/kopt-rs` --via-cost 5 --iterations 60 --pres-fac 0.303 --pres-growth 3 --hist-fac 1 --bend-cost 0.3
- candidate: `rust/target/release/kopt-rs` --via-cost 5 --iterations 51 --pres-fac 0.303 --pres-growth 3 --hist-fac 0.5469 --bend-cost 0.1295
- common: `--layers F.Cu,In1.Cu,In4.Cu,B.Cu`; seeds 8, budget 150 s; failed runs: 0

| metric | median base | median cand | rank-biserial r (cand-base) | p (Mann-Whitney) |
|---|---|---|---|---|
| unrouted | 518.0 | 507.0 | -0.391 | 0.2069 |
| via_violations | 0.0 | 0.0 | +0.000 | 1.0000 |
| vias | 219.0 | 233.5 | +0.641 | 0.0354 |
| skew | 42.8345 | 42.8345 | +0.000 | 1.0000 |
| length | 2471.5427 | 2523.5341 | +0.250 | 0.4418 |

Verdict: **REJECT** (accept = unrouted significantly lower and via_violations not significantly higher).

### A/B: cycle 67: via_cost=4.1178 (2026-11-23)
- baseline: `rust/target/release/kopt-rs` --via-cost 5 --iterations 60 --pres-fac 0.303 --pres-growth 3 --hist-fac 1 --bend-cost 0.3
- candidate: `rust/target/release/kopt-rs` --via-cost 4.1178 --iterations 60 --pres-fac 0.303 --pres-growth 3 --hist-fac 1 --bend-cost 0.3
- common: `--layers F.Cu,In1.Cu,In4.Cu,B.Cu`; seeds 8, budget 150 s; failed runs: 0

| metric | median base | median cand | rank-biserial r (cand-base) | p (Mann-Whitney) |
|---|---|---|---|---|
| unrouted | 518.0 | 499.5 | -0.547 | 0.0736 |
| via_violations | 0.0 | 0.0 | +0.000 | 1.0000 |
| vias | 219.0 | 243.5 | +0.812 | 0.0073 |
| skew | 42.8345 | 42.7951 | -1.000 | 0.0001 |
| length | 2471.5427 | 2579.9527 | +0.469 | 0.1304 |

Verdict: **REJECT** (accept = unrouted significantly lower and via_violations not significantly higher).

### A/B: cycle 68: via_cost=2.608 (2026-11-23)
- baseline: `rust/target/release/kopt-rs` --via-cost 5 --iterations 60 --pres-fac 0.303 --pres-growth 3 --hist-fac 1 --bend-cost 0.3
- candidate: `rust/target/release/kopt-rs` --via-cost 2.608 --iterations 60 --pres-fac 0.303 --pres-growth 3 --hist-fac 1 --bend-cost 0.3
- common: `--layers F.Cu,In1.Cu,In4.Cu,B.Cu`; seeds 8, budget 150 s; failed runs: 0

| metric | median base | median cand | rank-biserial r (cand-base) | p (Mann-Whitney) |
|---|---|---|---|---|
| unrouted | 518.0 | 515.0 | -0.172 | 0.5990 |
| via_violations | 0.0 | 0.0 | +0.000 | 1.0000 |
| vias | 219.0 | 231.0 | +0.625 | 0.0398 |
| skew | 42.8345 | 42.7951 | -1.000 | 0.0001 |
| length | 2471.5427 | 2486.66025 | +0.188 | 0.5737 |

Verdict: **REJECT** (accept = unrouted significantly lower and via_violations not significantly higher).

### A/B: cycle 69: via_cost=2.8518, pres_fac=0.5689, hist_fac=0.5452 (2026-11-23)
- baseline: `rust/target/release/kopt-rs` --via-cost 5 --iterations 60 --pres-fac 0.303 --pres-growth 3 --hist-fac 1 --bend-cost 0.3
- candidate: `rust/target/release/kopt-rs` --via-cost 2.8518 --iterations 60 --pres-fac 0.5689 --pres-growth 3 --hist-fac 0.5452 --bend-cost 0.3
- common: `--layers F.Cu,In1.Cu,In4.Cu,B.Cu`; seeds 8, budget 150 s; failed runs: 0

| metric | median base | median cand | rank-biserial r (cand-base) | p (Mann-Whitney) |
|---|---|---|---|---|
| unrouted | 518.0 | 509.5 | -0.234 | 0.4616 |
| via_violations | 0.0 | 0.0 | +0.000 | 1.0000 |
| vias | 219.0 | 233.5 | +0.734 | 0.0155 |
| skew | 42.8345 | 42.6445 | -0.500 | 0.0728 |
| length | 2471.5427 | 2549.94515 | +0.594 | 0.0499 |

Verdict: **REJECT** (accept = unrouted significantly lower and via_violations not significantly higher).

### A/B: cycle 70: iterations=29, pres_growth=1.9944 (2026-11-23)
- baseline: `rust/target/release/kopt-rs` --via-cost 5 --iterations 60 --pres-fac 0.303 --pres-growth 3 --hist-fac 1 --bend-cost 0.3
- candidate: `rust/target/release/kopt-rs` --via-cost 5 --iterations 29 --pres-fac 0.303 --pres-growth 1.9944 --hist-fac 1 --bend-cost 0.3
- common: `--layers F.Cu,In1.Cu,In4.Cu,B.Cu`; seeds 8, budget 150 s; failed runs: 0

| metric | median base | median cand | rank-biserial r (cand-base) | p (Mann-Whitney) |
|---|---|---|---|---|
| unrouted | 518.0 | 511.0 | -0.375 | 0.2247 |
| via_violations | 0.0 | 0.0 | +0.000 | 1.0000 |
| vias | 219.0 | 218.5 | +0.141 | 0.6737 |
| skew | 42.8345 | 42.7788 | -0.500 | 0.0728 |
| length | 2471.5427 | 2348.1529499999997 | -0.188 | 0.5737 |

Verdict: **REJECT** (accept = unrouted significantly lower and via_violations not significantly higher).

### A/B: cycle 71: pres_fac=0.206, hist_fac=0.7622 (2026-11-23)
- baseline: `rust/target/release/kopt-rs` --via-cost 5 --iterations 60 --pres-fac 0.303 --pres-growth 3 --hist-fac 1 --bend-cost 0.3
- candidate: `rust/target/release/kopt-rs` --via-cost 5 --iterations 60 --pres-fac 0.206 --pres-growth 3 --hist-fac 0.7622 --bend-cost 0.3
- common: `--layers F.Cu,In1.Cu,In4.Cu,B.Cu`; seeds 8, budget 150 s; failed runs: 0

| metric | median base | median cand | rank-biserial r (cand-base) | p (Mann-Whitney) |
|---|---|---|---|---|
| unrouted | 518.0 | 502.5 | -0.453 | 0.1409 |
| via_violations | 0.0 | 0.0 | +0.000 | 1.0000 |
| vias | 219.0 | 237.0 | +0.578 | 0.0582 |
| skew | 42.8345 | 42.7788 | -1.000 | 0.0001 |
| length | 2471.5427 | 2580.3665499999997 | +0.406 | 0.1949 |

Verdict: **REJECT** (accept = unrouted significantly lower and via_violations not significantly higher).

### A/B: cycle 72: iterations=35, hist_fac=0.4066 (2026-11-23)
- baseline: `rust/target/release/kopt-rs` --via-cost 5 --iterations 60 --pres-fac 0.303 --pres-growth 3 --hist-fac 1 --bend-cost 0.3
- candidate: `rust/target/release/kopt-rs` --via-cost 5 --iterations 35 --pres-fac 0.303 --pres-growth 3 --hist-fac 0.4066 --bend-cost 0.3
- common: `--layers F.Cu,In1.Cu,In4.Cu,B.Cu`; seeds 8, budget 150 s; failed runs: 0

| metric | median base | median cand | rank-biserial r (cand-base) | p (Mann-Whitney) |
|---|---|---|---|---|
| unrouted | 518.0 | 487.0 | -0.844 | 0.0054 |
| via_violations | 0.0 | 0.0 | +0.000 | 1.0000 |
| vias | 219.0 | 247.5 | +0.906 | 0.0027 |
| skew | 42.8345 | 42.7395 | -1.000 | 0.0003 |
| length | 2471.5427 | 2625.1591 | +0.812 | 0.0047 |

Verdict: **ACCEPT** (accept = unrouted significantly lower and via_violations not significantly higher).

### A/B: cycle 73: via_cost=2.5 (2026-11-23)
- baseline: `rust/target/release/kopt-rs` --via-cost 5 --iterations 35 --pres-fac 0.303 --pres-growth 3 --hist-fac 0.4066 --bend-cost 0.3
- candidate: `rust/target/release/kopt-rs` --via-cost 2.5 --iterations 35 --pres-fac 0.303 --pres-growth 3 --hist-fac 0.4066 --bend-cost 0.3
- common: `--layers F.Cu,In1.Cu,In4.Cu,B.Cu`; seeds 8, budget 150 s; failed runs: 0

| metric | median base | median cand | rank-biserial r (cand-base) | p (Mann-Whitney) |
|---|---|---|---|---|
| unrouted | 508.0 | 515.5 | +0.281 | 0.3823 |
| via_violations | 0.0 | 0.0 | +0.000 | 1.0000 |
| vias | 227.5 | 233.5 | +0.188 | 0.5612 |
| skew | 42.7395 | 42.7395 | -0.375 | 0.0746 |
| length | 2497.20425 | 2422.3327 | -0.188 | 0.5737 |

Verdict: **REJECT** (accept = unrouted significantly lower and via_violations not significantly higher).

### A/B: cycle 74: via_cost=10 (2026-11-23)
- baseline: `rust/target/release/kopt-rs` --via-cost 5 --iterations 35 --pres-fac 0.303 --pres-growth 3 --hist-fac 0.4066 --bend-cost 0.3
- candidate: `rust/target/release/kopt-rs` --via-cost 10 --iterations 35 --pres-fac 0.303 --pres-growth 3 --hist-fac 0.4066 --bend-cost 0.3
- common: `--layers F.Cu,In1.Cu,In4.Cu,B.Cu`; seeds 8, budget 150 s; failed runs: 0

| metric | median base | median cand | rank-biserial r (cand-base) | p (Mann-Whitney) |
|---|---|---|---|---|
| unrouted | 508.0 | 521.5 | +0.328 | 0.2933 |
| via_violations | 0.0 | 0.0 | +0.000 | 1.0000 |
| vias | 227.5 | 216.0 | -0.688 | 0.0238 |
| skew | 42.7395 | 42.7395 | -0.250 | 0.2946 |
| length | 2497.20425 | 2436.01645 | -0.156 | 0.6454 |

Verdict: **REJECT** (accept = unrouted significantly lower and via_violations not significantly higher).

### A/B: cycle 75: iterations=20 (2026-11-23)
- baseline: `rust/target/release/kopt-rs` --via-cost 5 --iterations 35 --pres-fac 0.303 --pres-growth 3 --hist-fac 0.4066 --bend-cost 0.3
- candidate: `rust/target/release/kopt-rs` --via-cost 5 --iterations 20 --pres-fac 0.303 --pres-growth 3 --hist-fac 0.4066 --bend-cost 0.3
- common: `--layers F.Cu,In1.Cu,In4.Cu,B.Cu`; seeds 8, budget 150 s; failed runs: 0

| metric | median base | median cand | rank-biserial r (cand-base) | p (Mann-Whitney) |
|---|---|---|---|---|
| unrouted | 508.0 | 487.0 | -0.453 | 0.1406 |
| via_violations | 0.0 | 0.0 | +0.000 | 1.0000 |
| vias | 227.5 | 246.5 | +0.453 | 0.1403 |
| skew | 42.7395 | 42.7395 | +0.000 | 1.0000 |
| length | 2497.20425 | 2621.6306000000004 | +0.516 | 0.0922 |

Verdict: **REJECT** (accept = unrouted significantly lower and via_violations not significantly higher).

### A/B: cycle 76: iterations=70 (2026-11-23)
- baseline: `rust/target/release/kopt-rs` --via-cost 5 --iterations 35 --pres-fac 0.303 --pres-growth 3 --hist-fac 0.4066 --bend-cost 0.3
- candidate: `rust/target/release/kopt-rs` --via-cost 5 --iterations 70 --pres-fac 0.303 --pres-growth 3 --hist-fac 0.4066 --bend-cost 0.3
- common: `--layers F.Cu,In1.Cu,In4.Cu,B.Cu`; seeds 8, budget 150 s; failed runs: 0

| metric | median base | median cand | rank-biserial r (cand-base) | p (Mann-Whitney) |
|---|---|---|---|---|
| unrouted | 508.0 | 487.0 | -0.453 | 0.1406 |
| via_violations | 0.0 | 0.0 | +0.000 | 1.0000 |
| vias | 227.5 | 246.5 | +0.438 | 0.1541 |
| skew | 42.7395 | 42.7395 | +0.000 | 1.0000 |
| length | 2497.20425 | 2603.7097000000003 | +0.484 | 0.1144 |

Verdict: **REJECT** (accept = unrouted significantly lower and via_violations not significantly higher).

### A/B: cycle 77: pres_fac=0.1515 (2026-11-23)
- baseline: `rust/target/release/kopt-rs` --via-cost 5 --iterations 35 --pres-fac 0.303 --pres-growth 3 --hist-fac 0.4066 --bend-cost 0.3
- candidate: `rust/target/release/kopt-rs` --via-cost 5 --iterations 35 --pres-fac 0.1515 --pres-growth 3 --hist-fac 0.4066 --bend-cost 0.3
- common: `--layers F.Cu,In1.Cu,In4.Cu,B.Cu`; seeds 8, budget 150 s; failed runs: 0

| metric | median base | median cand | rank-biserial r (cand-base) | p (Mann-Whitney) |
|---|---|---|---|---|
| unrouted | 508.0 | 509.0 | -0.062 | 0.8747 |
| via_violations | 0.0 | 0.0 | +0.000 | 1.0000 |
| vias | 227.5 | 236.0 | +0.172 | 0.5984 |
| skew | 42.7395 | 42.7395 | -0.125 | 0.6477 |
| length | 2497.20425 | 2488.348 | +0.000 | 1.0000 |

Verdict: **REJECT** (accept = unrouted significantly lower and via_violations not significantly higher).

### A/B: cycle 78: pres_fac=0.606 (2026-11-23)
- baseline: `rust/target/release/kopt-rs` --via-cost 5 --iterations 35 --pres-fac 0.303 --pres-growth 3 --hist-fac 0.4066 --bend-cost 0.3
- candidate: `rust/target/release/kopt-rs` --via-cost 5 --iterations 35 --pres-fac 0.606 --pres-growth 3 --hist-fac 0.4066 --bend-cost 0.3
- common: `--layers F.Cu,In1.Cu,In4.Cu,B.Cu`; seeds 8, budget 150 s; failed runs: 0

| metric | median base | median cand | rank-biserial r (cand-base) | p (Mann-Whitney) |
|---|---|---|---|---|
| unrouted | 508.0 | 536.0 | +0.688 | 0.0207 |
| via_violations | 0.0 | 0.0 | +0.000 | 1.0000 |
| vias | 227.5 | 211.0 | -0.781 | 0.0100 |
| skew | 42.7395 | 43.3297 | +1.000 | 0.0005 |
| length | 2497.20425 | 2344.6675 | -0.594 | 0.0499 |

Verdict: **REJECT** (accept = unrouted significantly lower and via_violations not significantly higher).

### A/B: cycle 79: pres_growth=1.5 (2026-11-23)
- baseline: `rust/target/release/kopt-rs` --via-cost 5 --iterations 35 --pres-fac 0.303 --pres-growth 3 --hist-fac 0.4066 --bend-cost 0.3
- candidate: `rust/target/release/kopt-rs` --via-cost 5 --iterations 35 --pres-fac 0.303 --pres-growth 1.5 --hist-fac 0.4066 --bend-cost 0.3
- common: `--layers F.Cu,In1.Cu,In4.Cu,B.Cu`; seeds 8, budget 150 s; failed runs: 0

| metric | median base | median cand | rank-biserial r (cand-base) | p (Mann-Whitney) |
|---|---|---|---|---|
| unrouted | 508.0 | 566.0 | +1.000 | 0.0009 |
| via_violations | 0.0 | 0.0 | +0.000 | 1.0000 |
| vias | 227.5 | 188.0 | -1.000 | 0.0009 |
| skew | 42.7395 | 42.7001 | -0.344 | 0.2482 |
| length | 2497.20425 | 1962.66785 | -1.000 | 0.0002 |

Verdict: **REJECT** (accept = unrouted significantly lower and via_violations not significantly higher).

### A/B: cycle 80: hist_fac=0.2033 (2026-11-23)
- baseline: `rust/target/release/kopt-rs` --via-cost 5 --iterations 35 --pres-fac 0.303 --pres-growth 3 --hist-fac 0.4066 --bend-cost 0.3
- candidate: `rust/target/release/kopt-rs` --via-cost 5 --iterations 35 --pres-fac 0.303 --pres-growth 3 --hist-fac 0.2033 --bend-cost 0.3
- common: `--layers F.Cu,In1.Cu,In4.Cu,B.Cu`; seeds 8, budget 150 s; failed runs: 0

| metric | median base | median cand | rank-biserial r (cand-base) | p (Mann-Whitney) |
|---|---|---|---|---|
| unrouted | 508.0 | 497.0 | -0.016 | 1.0000 |
| via_violations | 0.0 | 0.0 | +0.000 | 1.0000 |
| vias | 227.5 | 237.5 | -0.047 | 0.9162 |
| skew | 42.7395 | 42.7395 | +0.000 | 1.0000 |
| length | 2497.20425 | 2565.288 | +0.125 | 0.7209 |

Verdict: **REJECT** (accept = unrouted significantly lower and via_violations not significantly higher).

### A/B: cycle 81: hist_fac=0.8132 (2026-11-23)
- baseline: `rust/target/release/kopt-rs` --via-cost 5 --iterations 35 --pres-fac 0.303 --pres-growth 3 --hist-fac 0.4066 --bend-cost 0.3
- candidate: `rust/target/release/kopt-rs` --via-cost 5 --iterations 35 --pres-fac 0.303 --pres-growth 3 --hist-fac 0.8132 --bend-cost 0.3
- common: `--layers F.Cu,In1.Cu,In4.Cu,B.Cu`; seeds 8, budget 150 s; failed runs: 0

| metric | median base | median cand | rank-biserial r (cand-base) | p (Mann-Whitney) |
|---|---|---|---|---|
| unrouted | 508.0 | 509.5 | +0.062 | 0.8785 |
| via_violations | 0.0 | 0.0 | +0.000 | 1.0000 |
| vias | 227.5 | 224.0 | -0.266 | 0.4001 |
| skew | 42.7395 | 42.8345 | +1.000 | 0.0003 |
| length | 2497.20425 | 2500.37515 | -0.031 | 0.9591 |

Verdict: **REJECT** (accept = unrouted significantly lower and via_violations not significantly higher).

### A/B: cycle 82: bend_cost=0.15 (2026-11-23)
- baseline: `rust/target/release/kopt-rs` --via-cost 5 --iterations 35 --pres-fac 0.303 --pres-growth 3 --hist-fac 0.4066 --bend-cost 0.3
- candidate: `rust/target/release/kopt-rs` --via-cost 5 --iterations 35 --pres-fac 0.303 --pres-growth 3 --hist-fac 0.4066 --bend-cost 0.15
- common: `--layers F.Cu,In1.Cu,In4.Cu,B.Cu`; seeds 8, budget 150 s; failed runs: 0

| metric | median base | median cand | rank-biserial r (cand-base) | p (Mann-Whitney) |
|---|---|---|---|---|
| unrouted | 508.0 | 501.5 | -0.078 | 0.8335 |
| via_violations | 0.0 | 0.0 | +0.000 | 1.0000 |
| vias | 227.5 | 238.5 | +0.188 | 0.5632 |
| skew | 42.7395 | 42.7788 | +0.625 | 0.0109 |
| length | 2497.20425 | 2518.1387 | +0.125 | 0.7209 |

Verdict: **REJECT** (accept = unrouted significantly lower and via_violations not significantly higher).

### A/B: cycle 83: bend_cost=0.6 (2026-11-23)
- baseline: `rust/target/release/kopt-rs` --via-cost 5 --iterations 35 --pres-fac 0.303 --pres-growth 3 --hist-fac 0.4066 --bend-cost 0.3
- candidate: `rust/target/release/kopt-rs` --via-cost 5 --iterations 35 --pres-fac 0.303 --pres-growth 3 --hist-fac 0.4066 --bend-cost 0.6
- common: `--layers F.Cu,In1.Cu,In4.Cu,B.Cu`; seeds 8, budget 150 s; failed runs: 0

| metric | median base | median cand | rank-biserial r (cand-base) | p (Mann-Whitney) |
|---|---|---|---|---|
| unrouted | 508.0 | 505.5 | +0.031 | 0.9581 |
| via_violations | 0.0 | 0.0 | +0.000 | 1.0000 |
| vias | 227.5 | 239.0 | +0.094 | 0.7924 |
| skew | 42.7395 | 42.75915 | +0.125 | 0.6694 |
| length | 2497.20425 | 2569.23335 | +0.125 | 0.7209 |

Verdict: **REJECT** (accept = unrouted significantly lower and via_violations not significantly higher).

### A/B: cycle 84: iterations=20, pres_fac=0.5856, hist_fac=0.7504 (2026-11-23)
- baseline: `rust/target/release/kopt-rs` --via-cost 5 --iterations 35 --pres-fac 0.303 --pres-growth 3 --hist-fac 0.4066 --bend-cost 0.3
- candidate: `rust/target/release/kopt-rs` --via-cost 5 --iterations 20 --pres-fac 0.5856 --pres-growth 3 --hist-fac 0.7504 --bend-cost 0.3
- common: `--layers F.Cu,In1.Cu,In4.Cu,B.Cu`; seeds 8, budget 150 s; failed runs: 0

| metric | median base | median cand | rank-biserial r (cand-base) | p (Mann-Whitney) |
|---|---|---|---|---|
| unrouted | 508.0 | 518.5 | +0.234 | 0.4609 |
| via_violations | 0.0 | 0.0 | +0.000 | 1.0000 |
| vias | 227.5 | 223.0 | -0.375 | 0.2237 |
| skew | 42.7395 | 43.3854 | +1.000 | 0.0005 |
| length | 2497.20425 | 2476.10105 | -0.156 | 0.6454 |

Verdict: **REJECT** (accept = unrouted significantly lower and via_violations not significantly higher).

### A/B: cycle 85: via_cost=3.3425, iterations=46 (2026-11-23)
- baseline: `rust/target/release/kopt-rs` --via-cost 5 --iterations 35 --pres-fac 0.303 --pres-growth 3 --hist-fac 0.4066 --bend-cost 0.3
- candidate: `rust/target/release/kopt-rs` --via-cost 3.3425 --iterations 46 --pres-fac 0.303 --pres-growth 3 --hist-fac 0.4066 --bend-cost 0.3
- common: `--layers F.Cu,In1.Cu,In4.Cu,B.Cu`; seeds 8, budget 150 s; failed runs: 0

| metric | median base | median cand | rank-biserial r (cand-base) | p (Mann-Whitney) |
|---|---|---|---|---|
| unrouted | 508.0 | 524.5 | +0.391 | 0.2072 |
| via_violations | 0.0 | 0.0 | +0.000 | 1.0000 |
| vias | 227.5 | 225.5 | -0.250 | 0.4289 |
| skew | 42.7395 | 42.7395 | -0.375 | 0.0746 |
| length | 2497.20425 | 2404.8177 | -0.344 | 0.2786 |

Verdict: **REJECT** (accept = unrouted significantly lower and via_violations not significantly higher).

### A/B: cycle 86: iterations=20, hist_fac=0.2505, bend_cost=0.736 (2026-11-23)
- baseline: `rust/target/release/kopt-rs` --via-cost 5 --iterations 35 --pres-fac 0.303 --pres-growth 3 --hist-fac 0.4066 --bend-cost 0.3
- candidate: `rust/target/release/kopt-rs` --via-cost 5 --iterations 20 --pres-fac 0.303 --pres-growth 3 --hist-fac 0.2505 --bend-cost 0.736
- common: `--layers F.Cu,In1.Cu,In4.Cu,B.Cu`; seeds 8, budget 150 s; failed runs: 0

| metric | median base | median cand | rank-biserial r (cand-base) | p (Mann-Whitney) |
|---|---|---|---|---|
| unrouted | 508.0 | 515.0 | +0.219 | 0.4945 |
| via_violations | 0.0 | 0.0 | +0.000 | 1.0000 |
| vias | 227.5 | 229.0 | -0.203 | 0.5280 |
| skew | 42.7395 | 42.6445 | -1.000 | 0.0006 |
| length | 2497.20425 | 2515.20725 | +0.094 | 0.7984 |

Verdict: **REJECT** (accept = unrouted significantly lower and via_violations not significantly higher).

### A/B: cycle 87: pres_fac=0.1568, bend_cost=0.1506 (2026-11-23)
- baseline: `rust/target/release/kopt-rs` --via-cost 5 --iterations 35 --pres-fac 0.303 --pres-growth 3 --hist-fac 0.4066 --bend-cost 0.3
- candidate: `rust/target/release/kopt-rs` --via-cost 5 --iterations 35 --pres-fac 0.1568 --pres-growth 3 --hist-fac 0.4066 --bend-cost 0.1506
- common: `--layers F.Cu,In1.Cu,In4.Cu,B.Cu`; seeds 8, budget 150 s; failed runs: 0

| metric | median base | median cand | rank-biserial r (cand-base) | p (Mann-Whitney) |
|---|---|---|---|---|
| unrouted | 508.0 | 511.0 | +0.141 | 0.6742 |
| via_violations | 0.0 | 0.0 | +0.000 | 1.0000 |
| vias | 227.5 | 228.0 | -0.031 | 0.9581 |
| skew | 42.7395 | 42.7395 | -0.250 | 0.2946 |
| length | 2497.20425 | 2473.6071 | +0.000 | 1.0000 |

Verdict: **REJECT** (accept = unrouted significantly lower and via_violations not significantly higher).

### A/B: cycle 88: pres_fac=0.1218 (2026-11-23)
- baseline: `rust/target/release/kopt-rs` --via-cost 5 --iterations 35 --pres-fac 0.303 --pres-growth 3 --hist-fac 0.4066 --bend-cost 0.3
- candidate: `rust/target/release/kopt-rs` --via-cost 5 --iterations 35 --pres-fac 0.1218 --pres-growth 3 --hist-fac 0.4066 --bend-cost 0.3
- common: `--layers F.Cu,In1.Cu,In4.Cu,B.Cu`; seeds 8, budget 150 s; failed runs: 0

| metric | median base | median cand | rank-biserial r (cand-base) | p (Mann-Whitney) |
|---|---|---|---|---|
| unrouted | 508.0 | 506.5 | +0.156 | 0.6355 |
| via_violations | 0.0 | 0.0 | +0.000 | 1.0000 |
| vias | 227.5 | 224.0 | -0.125 | 0.7122 |
| skew | 42.7395 | 42.7788 | +0.672 | 0.0097 |
| length | 2497.20425 | 2415.4259 | -0.156 | 0.6454 |

Verdict: **REJECT** (accept = unrouted significantly lower and via_violations not significantly higher).

### A/B: cycle 89: via_cost=2.3389 (2026-11-23)
- baseline: `rust/target/release/kopt-rs` --via-cost 5 --iterations 35 --pres-fac 0.303 --pres-growth 3 --hist-fac 0.4066 --bend-cost 0.3
- candidate: `rust/target/release/kopt-rs` --via-cost 2.3389 --iterations 35 --pres-fac 0.303 --pres-growth 3 --hist-fac 0.4066 --bend-cost 0.3
- common: `--layers F.Cu,In1.Cu,In4.Cu,B.Cu`; seeds 8, budget 150 s; failed runs: 0

| metric | median base | median cand | rank-biserial r (cand-base) | p (Mann-Whitney) |
|---|---|---|---|---|
| unrouted | 508.0 | 514.5 | +0.000 | 1.0000 |
| via_violations | 0.0 | 0.0 | +0.000 | 1.0000 |
| vias | 227.5 | 233.5 | +0.109 | 0.7524 |
| skew | 42.7395 | 42.7395 | -0.250 | 0.2946 |
| length | 2497.20425 | 2490.75615 | +0.062 | 0.8785 |

Verdict: **REJECT** (accept = unrouted significantly lower and via_violations not significantly higher).

### A/B: cycle 90: via_cost=12.5931, iterations=21, pres_fac=0.2597 (2026-11-23)
- baseline: `rust/target/release/kopt-rs` --via-cost 5 --iterations 35 --pres-fac 0.303 --pres-growth 3 --hist-fac 0.4066 --bend-cost 0.3
- candidate: `rust/target/release/kopt-rs` --via-cost 12.5931 --iterations 21 --pres-fac 0.2597 --pres-growth 3 --hist-fac 0.4066 --bend-cost 0.3
- common: `--layers F.Cu,In1.Cu,In4.Cu,B.Cu`; seeds 8, budget 150 s; failed runs: 0

| metric | median base | median cand | rank-biserial r (cand-base) | p (Mann-Whitney) |
|---|---|---|---|---|
| unrouted | 508.0 | 527.0 | +0.469 | 0.1275 |
| via_violations | 0.0 | 0.0 | +0.000 | 1.0000 |
| vias | 227.5 | 215.5 | -0.781 | 0.0100 |
| skew | 42.7395 | 42.9722 | +1.000 | 0.0006 |
| length | 2497.20425 | 2433.40665 | -0.312 | 0.3282 |

Verdict: **REJECT** (accept = unrouted significantly lower and via_violations not significantly higher).

### A/B: cycle 91: via_cost=3.472 (2026-11-23)
- baseline: `rust/target/release/kopt-rs` --via-cost 5 --iterations 35 --pres-fac 0.303 --pres-growth 3 --hist-fac 0.4066 --bend-cost 0.3
- candidate: `rust/target/release/kopt-rs` --via-cost 3.472 --iterations 35 --pres-fac 0.303 --pres-growth 3 --hist-fac 0.4066 --bend-cost 0.3
- common: `--layers F.Cu,In1.Cu,In4.Cu,B.Cu`; seeds 8, budget 150 s; failed runs: 0

| metric | median base | median cand | rank-biserial r (cand-base) | p (Mann-Whitney) |
|---|---|---|---|---|
| unrouted | 508.0 | 521.5 | +0.297 | 0.3442 |
| via_violations | 0.0 | 0.0 | +0.000 | 1.0000 |
| vias | 227.5 | 230.5 | -0.188 | 0.5624 |
| skew | 42.7395 | 42.7395 | -0.375 | 0.0746 |
| length | 2497.20425 | 2434.6218 | -0.281 | 0.3823 |

Verdict: **REJECT** (accept = unrouted significantly lower and via_violations not significantly higher).

### A/B: cycle 92: via_cost=8.19 (2026-11-23)
- baseline: `rust/target/release/kopt-rs` --via-cost 5 --iterations 35 --pres-fac 0.303 --pres-growth 3 --hist-fac 0.4066 --bend-cost 0.3
- candidate: `rust/target/release/kopt-rs` --via-cost 8.19 --iterations 35 --pres-fac 0.303 --pres-growth 3 --hist-fac 0.4066 --bend-cost 0.3
- common: `--layers F.Cu,In1.Cu,In4.Cu,B.Cu`; seeds 8, budget 150 s; failed runs: 0

| metric | median base | median cand | rank-biserial r (cand-base) | p (Mann-Whitney) |
|---|---|---|---|---|
| unrouted | 508.0 | 503.0 | -0.094 | 0.7984 |
| via_violations | 0.0 | 0.0 | +0.000 | 1.0000 |
| vias | 227.5 | 229.0 | +0.078 | 0.8333 |
| skew | 42.7395 | 42.7395 | -0.250 | 0.2946 |
| length | 2497.20425 | 2606.7960999999996 | +0.344 | 0.2786 |

Verdict: **REJECT** (accept = unrouted significantly lower and via_violations not significantly higher).

### A/B: cycle 93: via_cost=5.0503, iterations=24, pres_fac=0.3037 (2026-11-23)
- baseline: `rust/target/release/kopt-rs` --via-cost 5 --iterations 35 --pres-fac 0.303 --pres-growth 3 --hist-fac 0.4066 --bend-cost 0.3
- candidate: `rust/target/release/kopt-rs` --via-cost 5.0503 --iterations 24 --pres-fac 0.3037 --pres-growth 3 --hist-fac 0.4066 --bend-cost 0.3
- common: `--layers F.Cu,In1.Cu,In4.Cu,B.Cu`; seeds 8, budget 150 s; failed runs: 0

| metric | median base | median cand | rank-biserial r (cand-base) | p (Mann-Whitney) |
|---|---|---|---|---|
| unrouted | 508.0 | 488.5 | -0.359 | 0.2473 |
| via_violations | 0.0 | 0.0 | +0.000 | 1.0000 |
| vias | 227.5 | 241.5 | +0.359 | 0.2473 |
| skew | 42.7395 | 42.7788 | +0.297 | 0.2888 |
| length | 2497.20425 | 2611.0539 | +0.469 | 0.1304 |

Verdict: **REJECT** (accept = unrouted significantly lower and via_violations not significantly higher).

### A/B: cycle 94: pres_fac=0.257, pres_growth=1.4498 (2026-11-23)
- baseline: `rust/target/release/kopt-rs` --via-cost 5 --iterations 35 --pres-fac 0.303 --pres-growth 3 --hist-fac 0.4066 --bend-cost 0.3
- candidate: `rust/target/release/kopt-rs` --via-cost 5 --iterations 35 --pres-fac 0.257 --pres-growth 1.4498 --hist-fac 0.4066 --bend-cost 0.3
- common: `--layers F.Cu,In1.Cu,In4.Cu,B.Cu`; seeds 8, budget 150 s; failed runs: 0

| metric | median base | median cand | rank-biserial r (cand-base) | p (Mann-Whitney) |
|---|---|---|---|---|
| unrouted | 508.0 | 574.5 | +1.000 | 0.0009 |
| via_violations | 0.0 | 0.0 | +0.000 | 1.0000 |
| vias | 227.5 | 178.5 | -1.000 | 0.0009 |
| skew | 42.7395 | 42.7788 | +0.641 | 0.0239 |
| length | 2497.20425 | 1946.0785500000002 | -1.000 | 0.0002 |

Verdict: **REJECT** (accept = unrouted significantly lower and via_violations not significantly higher).

### A/B: cycle 95: via_cost=3.9503, iterations=37, pres_fac=0.1617 (2026-11-23)
- baseline: `rust/target/release/kopt-rs` --via-cost 5 --iterations 35 --pres-fac 0.303 --pres-growth 3 --hist-fac 0.4066 --bend-cost 0.3
- candidate: `rust/target/release/kopt-rs` --via-cost 3.9503 --iterations 37 --pres-fac 0.1617 --pres-growth 3 --hist-fac 0.4066 --bend-cost 0.3
- common: `--layers F.Cu,In1.Cu,In4.Cu,B.Cu`; seeds 8, budget 150 s; failed runs: 0

| metric | median base | median cand | rank-biserial r (cand-base) | p (Mann-Whitney) |
|---|---|---|---|---|
| unrouted | 508.0 | 502.0 | -0.219 | 0.4942 |
| via_violations | 0.0 | 0.0 | +0.000 | 1.0000 |
| vias | 227.5 | 246.0 | +0.359 | 0.2473 |
| skew | 42.7395 | 42.7788 | +0.594 | 0.0323 |
| length | 2497.20425 | 2571.7327 | +0.219 | 0.5054 |

Verdict: **REJECT** (accept = unrouted significantly lower and via_violations not significantly higher).

### A/B: cycle 96: pres_growth=1.9277 (2026-11-23)
- baseline: `rust/target/release/kopt-rs` --via-cost 5 --iterations 35 --pres-fac 0.303 --pres-growth 3 --hist-fac 0.4066 --bend-cost 0.3
- candidate: `rust/target/release/kopt-rs` --via-cost 5 --iterations 35 --pres-fac 0.303 --pres-growth 1.9277 --hist-fac 0.4066 --bend-cost 0.3
- common: `--layers F.Cu,In1.Cu,In4.Cu,B.Cu`; seeds 8, budget 150 s; failed runs: 0

| metric | median base | median cand | rank-biserial r (cand-base) | p (Mann-Whitney) |
|---|---|---|---|---|
| unrouted | 508.0 | 534.0 | +0.625 | 0.0404 |
| via_violations | 0.0 | 0.0 | +0.000 | 1.0000 |
| vias | 227.5 | 210.5 | -0.797 | 0.0084 |
| skew | 42.7395 | 42.7395 | +0.000 | 1.0000 |
| length | 2497.20425 | 2256.29585 | -0.750 | 0.0104 |

Verdict: **REJECT** (accept = unrouted significantly lower and via_violations not significantly higher).

### A/B: cycle 97: via_cost=3.3313, pres_fac=0.1173 (2026-11-23)
- baseline: `rust/target/release/kopt-rs` --via-cost 5 --iterations 35 --pres-fac 0.303 --pres-growth 3 --hist-fac 0.4066 --bend-cost 0.3
- candidate: `rust/target/release/kopt-rs` --via-cost 3.3313 --iterations 35 --pres-fac 0.1173 --pres-growth 3 --hist-fac 0.4066 --bend-cost 0.3
- common: `--layers F.Cu,In1.Cu,In4.Cu,B.Cu`; seeds 8, budget 150 s; failed runs: 0

| metric | median base | median cand | rank-biserial r (cand-base) | p (Mann-Whitney) |
|---|---|---|---|---|
| unrouted | 508.0 | 517.0 | +0.250 | 0.4306 |
| via_violations | 0.0 | 0.0 | +0.000 | 1.0000 |
| vias | 227.5 | 226.0 | -0.109 | 0.7524 |
| skew | 42.7395 | 42.75915 | +0.172 | 0.5501 |
| length | 2497.20425 | 2395.9312 | -0.219 | 0.5054 |

Verdict: **REJECT** (accept = unrouted significantly lower and via_violations not significantly higher).

### A/B: cycle 98: via_cost=4.712, bend_cost=0.4981 (2026-11-23)
- baseline: `rust/target/release/kopt-rs` --via-cost 5 --iterations 35 --pres-fac 0.303 --pres-growth 3 --hist-fac 0.4066 --bend-cost 0.3
- candidate: `rust/target/release/kopt-rs` --via-cost 4.712 --iterations 35 --pres-fac 0.303 --pres-growth 3 --hist-fac 0.4066 --bend-cost 0.4981
- common: `--layers F.Cu,In1.Cu,In4.Cu,B.Cu`; seeds 8, budget 150 s; failed runs: 0

| metric | median base | median cand | rank-biserial r (cand-base) | p (Mann-Whitney) |
|---|---|---|---|---|
| unrouted | 508.0 | 505.5 | -0.047 | 0.9162 |
| via_violations | 0.0 | 0.0 | +0.000 | 1.0000 |
| vias | 227.5 | 241.5 | +0.328 | 0.2926 |
| skew | 42.7395 | 42.7395 | -0.250 | 0.2946 |
| length | 2497.20425 | 2625.46465 | +0.281 | 0.3823 |

Verdict: **REJECT** (accept = unrouted significantly lower and via_violations not significantly higher).

### A/B: cycle 99: bend_cost=0.1339 (2026-11-23)
- baseline: `rust/target/release/kopt-rs` --via-cost 5 --iterations 35 --pres-fac 0.303 --pres-growth 3 --hist-fac 0.4066 --bend-cost 0.3
- candidate: `rust/target/release/kopt-rs` --via-cost 5 --iterations 35 --pres-fac 0.303 --pres-growth 3 --hist-fac 0.4066 --bend-cost 0.1339
- common: `--layers F.Cu,In1.Cu,In4.Cu,B.Cu`; seeds 8, budget 150 s; failed runs: 0

| metric | median base | median cand | rank-biserial r (cand-base) | p (Mann-Whitney) |
|---|---|---|---|---|
| unrouted | 508.0 | 505.0 | +0.031 | 0.9591 |
| via_violations | 0.0 | 0.0 | +0.000 | 1.0000 |
| vias | 227.5 | 240.5 | +0.094 | 0.7926 |
| skew | 42.7395 | 42.7788 | +0.625 | 0.0109 |
| length | 2497.20425 | 2543.557 | +0.094 | 0.7984 |

Verdict: **REJECT** (accept = unrouted significantly lower and via_violations not significantly higher).

### A/B: cycle 100: via_cost=11.0905, hist_fac=0.8798, bend_cost=0.4912 (2026-11-23)
- baseline: `rust/target/release/kopt-rs` --via-cost 5 --iterations 35 --pres-fac 0.303 --pres-growth 3 --hist-fac 0.4066 --bend-cost 0.3
- candidate: `rust/target/release/kopt-rs` --via-cost 11.0905 --iterations 35 --pres-fac 0.303 --pres-growth 3 --hist-fac 0.8798 --bend-cost 0.4912
- common: `--layers F.Cu,In1.Cu,In4.Cu,B.Cu`; seeds 8, budget 150 s; failed runs: 0

| metric | median base | median cand | rank-biserial r (cand-base) | p (Mann-Whitney) |
|---|---|---|---|---|
| unrouted | 508.0 | 523.5 | +0.312 | 0.3282 |
| via_violations | 0.0 | 0.0 | +0.000 | 1.0000 |
| vias | 227.5 | 206.0 | -0.719 | 0.0180 |
| skew | 42.7395 | 42.7788 | +0.297 | 0.2888 |
| length | 2497.20425 | 2346.0933999999997 | -0.281 | 0.3823 |

Verdict: **REJECT** (accept = unrouted significantly lower and via_violations not significantly higher).

### A/B: cycle 101: via_cost=3.968, hist_fac=0.3182 (2026-11-23)
- baseline: `rust/target/release/kopt-rs` --via-cost 5 --iterations 35 --pres-fac 0.303 --pres-growth 3 --hist-fac 0.4066 --bend-cost 0.3
- candidate: `rust/target/release/kopt-rs` --via-cost 3.968 --iterations 35 --pres-fac 0.303 --pres-growth 3 --hist-fac 0.3182 --bend-cost 0.3
- common: `--layers F.Cu,In1.Cu,In4.Cu,B.Cu`; seeds 8, budget 150 s; failed runs: 0

| metric | median base | median cand | rank-biserial r (cand-base) | p (Mann-Whitney) |
|---|---|---|---|---|
| unrouted | 508.0 | 505.0 | -0.141 | 0.6740 |
| via_violations | 0.0 | 0.0 | +0.000 | 1.0000 |
| vias | 227.5 | 247.0 | +0.438 | 0.1553 |
| skew | 42.7395 | 42.7395 | -0.375 | 0.0746 |
| length | 2497.20425 | 2542.94355 | +0.188 | 0.5737 |

Verdict: **REJECT** (accept = unrouted significantly lower and via_violations not significantly higher).

### A/B: cycle 102: pres_fac=0.2247 (2026-11-23)
- baseline: `rust/target/release/kopt-rs` --via-cost 5 --iterations 35 --pres-fac 0.303 --pres-growth 3 --hist-fac 0.4066 --bend-cost 0.3
- candidate: `rust/target/release/kopt-rs` --via-cost 5 --iterations 35 --pres-fac 0.2247 --pres-growth 3 --hist-fac 0.4066 --bend-cost 0.3
- common: `--layers F.Cu,In1.Cu,In4.Cu,B.Cu`; seeds 8, budget 150 s; failed runs: 0

| metric | median base | median cand | rank-biserial r (cand-base) | p (Mann-Whitney) |
|---|---|---|---|---|
| unrouted | 508.0 | 498.5 | -0.234 | 0.4619 |
| via_violations | 0.0 | 0.0 | +0.000 | 1.0000 |
| vias | 227.5 | 236.5 | +0.266 | 0.4001 |
| skew | 42.7395 | 42.7788 | +0.250 | 0.3640 |
| length | 2497.20425 | 2574.98605 | +0.312 | 0.3282 |

Verdict: **REJECT** (accept = unrouted significantly lower and via_violations not significantly higher).

### A/B: cycle 103: via_cost=3.5922, iterations=95, bend_cost=0.5574 (2026-11-23)
- baseline: `rust/target/release/kopt-rs` --via-cost 5 --iterations 35 --pres-fac 0.303 --pres-growth 3 --hist-fac 0.4066 --bend-cost 0.3
- candidate: `rust/target/release/kopt-rs` --via-cost 3.5922 --iterations 95 --pres-fac 0.303 --pres-growth 3 --hist-fac 0.4066 --bend-cost 0.5574
- common: `--layers F.Cu,In1.Cu,In4.Cu,B.Cu`; seeds 8, budget 150 s; failed runs: 0

| metric | median base | median cand | rank-biserial r (cand-base) | p (Mann-Whitney) |
|---|---|---|---|---|
| unrouted | 508.0 | 511.5 | +0.141 | 0.6740 |
| via_violations | 0.0 | 0.0 | +0.000 | 1.0000 |
| vias | 227.5 | 230.0 | +0.078 | 0.8330 |
| skew | 42.7395 | 42.7395 | -0.203 | 0.4054 |
| length | 2497.20425 | 2414.60405 | -0.281 | 0.3823 |

Verdict: **REJECT** (accept = unrouted significantly lower and via_violations not significantly higher).

### A/B: cycle 104: via_cost=5.3134, iterations=20 (2026-11-23)
- baseline: `rust/target/release/kopt-rs` --via-cost 5 --iterations 35 --pres-fac 0.303 --pres-growth 3 --hist-fac 0.4066 --bend-cost 0.3
- candidate: `rust/target/release/kopt-rs` --via-cost 5.3134 --iterations 20 --pres-fac 0.303 --pres-growth 3 --hist-fac 0.4066 --bend-cost 0.3
- common: `--layers F.Cu,In1.Cu,In4.Cu,B.Cu`; seeds 8, budget 150 s; failed runs: 0

| metric | median base | median cand | rank-biserial r (cand-base) | p (Mann-Whitney) |
|---|---|---|---|---|
| unrouted | 508.0 | 504.0 | +0.156 | 0.6454 |
| via_violations | 0.0 | 0.0 | +0.000 | 1.0000 |
| vias | 227.5 | 233.5 | +0.125 | 0.7130 |
| skew | 42.7395 | 42.75915 | +0.172 | 0.5501 |
| length | 2497.20425 | 2482.83815 | +0.000 | 1.0000 |

Verdict: **REJECT** (accept = unrouted significantly lower and via_violations not significantly higher).

### A/B: cycle 105: pres_fac=0.7753 (2026-11-23)
- baseline: `rust/target/release/kopt-rs` --via-cost 5 --iterations 35 --pres-fac 0.303 --pres-growth 3 --hist-fac 0.4066 --bend-cost 0.3
- candidate: `rust/target/release/kopt-rs` --via-cost 5 --iterations 35 --pres-fac 0.7753 --pres-growth 3 --hist-fac 0.4066 --bend-cost 0.3
- common: `--layers F.Cu,In1.Cu,In4.Cu,B.Cu`; seeds 8, budget 150 s; failed runs: 0

| metric | median base | median cand | rank-biserial r (cand-base) | p (Mann-Whitney) |
|---|---|---|---|---|
| unrouted | 508.0 | 520.0 | +0.328 | 0.2933 |
| via_violations | 0.0 | 0.0 | +0.000 | 1.0000 |
| vias | 227.5 | 213.0 | -0.750 | 0.0134 |
| skew | 42.7395 | 43.251 | +1.000 | 0.0006 |
| length | 2497.20425 | 2431.36315 | -0.344 | 0.2786 |

Verdict: **REJECT** (accept = unrouted significantly lower and via_violations not significantly higher).

### A/B: cycle 106: iterations=20, pres_growth=2.0621 (2026-11-23)
- baseline: `rust/target/release/kopt-rs` --via-cost 5 --iterations 35 --pres-fac 0.303 --pres-growth 3 --hist-fac 0.4066 --bend-cost 0.3
- candidate: `rust/target/release/kopt-rs` --via-cost 5 --iterations 20 --pres-fac 0.303 --pres-growth 2.0621 --hist-fac 0.4066 --bend-cost 0.3
- common: `--layers F.Cu,In1.Cu,In4.Cu,B.Cu`; seeds 8, budget 150 s; failed runs: 0

| metric | median base | median cand | rank-biserial r (cand-base) | p (Mann-Whitney) |
|---|---|---|---|---|
| unrouted | 508.0 | 521.5 | +0.438 | 0.1559 |
| via_violations | 0.0 | 0.0 | +0.000 | 1.0000 |
| vias | 227.5 | 214.5 | -0.531 | 0.0827 |
| skew | 42.7395 | 42.7395 | +0.047 | 0.9020 |
| length | 2497.20425 | 2334.4065499999997 | -0.344 | 0.2786 |

Verdict: **REJECT** (accept = unrouted significantly lower and via_violations not significantly higher).

### A/B: cycle 107: hist_fac=1.0782 (2026-11-23)
- baseline: `rust/target/release/kopt-rs` --via-cost 5 --iterations 35 --pres-fac 0.303 --pres-growth 3 --hist-fac 0.4066 --bend-cost 0.3
- candidate: `rust/target/release/kopt-rs` --via-cost 5 --iterations 35 --pres-fac 0.303 --pres-growth 3 --hist-fac 1.0782 --bend-cost 0.3
- common: `--layers F.Cu,In1.Cu,In4.Cu,B.Cu`; seeds 8, budget 150 s; failed runs: 0

| metric | median base | median cand | rank-biserial r (cand-base) | p (Mann-Whitney) |
|---|---|---|---|---|
| unrouted | 508.0 | 505.0 | +0.094 | 0.7927 |
| via_violations | 0.0 | 0.0 | +0.000 | 1.0000 |
| vias | 227.5 | 232.0 | +0.000 | 1.0000 |
| skew | 42.7395 | 42.8345 | +1.000 | 0.0003 |
| length | 2497.20425 | 2590.2990499999996 | +0.344 | 0.2786 |

Verdict: **REJECT** (accept = unrouted significantly lower and via_violations not significantly higher).

### A/B: cycle 108: iterations=38, bend_cost=0.2166 (2026-11-23)
- baseline: `rust/target/release/kopt-rs` --via-cost 5 --iterations 35 --pres-fac 0.303 --pres-growth 3 --hist-fac 0.4066 --bend-cost 0.3
- candidate: `rust/target/release/kopt-rs` --via-cost 5 --iterations 38 --pres-fac 0.303 --pres-growth 3 --hist-fac 0.4066 --bend-cost 0.2166
- common: `--layers F.Cu,In1.Cu,In4.Cu,B.Cu`; seeds 8, budget 150 s; failed runs: 0

| metric | median base | median cand | rank-biserial r (cand-base) | p (Mann-Whitney) |
|---|---|---|---|---|
| unrouted | 508.0 | 504.0 | +0.094 | 0.7927 |
| via_violations | 0.0 | 0.0 | +0.000 | 1.0000 |
| vias | 227.5 | 235.0 | +0.188 | 0.5632 |
| skew | 42.7395 | 42.7788 | +0.625 | 0.0109 |
| length | 2497.20425 | 2503.0999 | +0.125 | 0.7209 |

Verdict: **REJECT** (accept = unrouted significantly lower and via_violations not significantly higher).

### A/B: cycle 109: via_cost=3.5961, iterations=91 (2026-11-23)
- baseline: `rust/target/release/kopt-rs` --via-cost 5 --iterations 35 --pres-fac 0.303 --pres-growth 3 --hist-fac 0.4066 --bend-cost 0.3
- candidate: `rust/target/release/kopt-rs` --via-cost 3.5961 --iterations 91 --pres-fac 0.303 --pres-growth 3 --hist-fac 0.4066 --bend-cost 0.3
- common: `--layers F.Cu,In1.Cu,In4.Cu,B.Cu`; seeds 8, budget 150 s; failed runs: 0

| metric | median base | median cand | rank-biserial r (cand-base) | p (Mann-Whitney) |
|---|---|---|---|---|
| unrouted | 508.0 | 518.5 | +0.219 | 0.4942 |
| via_violations | 0.0 | 0.0 | +0.000 | 1.0000 |
| vias | 227.5 | 226.0 | -0.094 | 0.7920 |
| skew | 42.7395 | 42.7395 | -0.375 | 0.0746 |
| length | 2497.20425 | 2436.21295 | -0.219 | 0.5054 |

Verdict: **REJECT** (accept = unrouted significantly lower and via_violations not significantly higher).

### A/B: cycle 110: iterations=58, pres_fac=0.4135, hist_fac=0.2671 (2026-11-23)
- baseline: `rust/target/release/kopt-rs` --via-cost 5 --iterations 35 --pres-fac 0.303 --pres-growth 3 --hist-fac 0.4066 --bend-cost 0.3
- candidate: `rust/target/release/kopt-rs` --via-cost 5 --iterations 58 --pres-fac 0.4135 --pres-growth 3 --hist-fac 0.2671 --bend-cost 0.3
- common: `--layers F.Cu,In1.Cu,In4.Cu,B.Cu`; seeds 8, budget 150 s; failed runs: 0

| metric | median base | median cand | rank-biserial r (cand-base) | p (Mann-Whitney) |
|---|---|---|---|---|
| unrouted | 508.0 | 514.0 | +0.188 | 0.5737 |
| via_violations | 0.0 | 0.0 | +0.000 | 1.0000 |
| vias | 227.5 | 222.5 | -0.391 | 0.2062 |
| skew | 42.7395 | 42.77885 | +0.312 | 0.2699 |
| length | 2497.20425 | 2484.0162 | -0.219 | 0.5054 |

Verdict: **REJECT** (accept = unrouted significantly lower and via_violations not significantly higher).

### A/B: cycle 111: pres_fac=0.7945, bend_cost=0.6748 (2026-11-23)
- baseline: `rust/target/release/kopt-rs` --via-cost 5 --iterations 35 --pres-fac 0.303 --pres-growth 3 --hist-fac 0.4066 --bend-cost 0.3
- candidate: `rust/target/release/kopt-rs` --via-cost 5 --iterations 35 --pres-fac 0.7945 --pres-growth 3 --hist-fac 0.4066 --bend-cost 0.6748
- common: `--layers F.Cu,In1.Cu,In4.Cu,B.Cu`; seeds 8, budget 150 s; failed runs: 0

| metric | median base | median cand | rank-biserial r (cand-base) | p (Mann-Whitney) |
|---|---|---|---|---|
| unrouted | 508.0 | 530.5 | +0.578 | 0.0585 |
| via_violations | 0.0 | 0.0 | +0.000 | 1.0000 |
| vias | 227.5 | 209.5 | -0.797 | 0.0086 |
| skew | 42.7395 | 43.3297 | +1.000 | 0.0004 |
| length | 2497.20425 | 2405.5558 | -0.375 | 0.2345 |

Verdict: **REJECT** (accept = unrouted significantly lower and via_violations not significantly higher).

### A/B: cycle 112: pres_fac=0.7169, pres_growth=2.2535 (2026-11-23)
- baseline: `rust/target/release/kopt-rs` --via-cost 5 --iterations 35 --pres-fac 0.303 --pres-growth 3 --hist-fac 0.4066 --bend-cost 0.3
- candidate: `rust/target/release/kopt-rs` --via-cost 5 --iterations 35 --pres-fac 0.7169 --pres-growth 2.2535 --hist-fac 0.4066 --bend-cost 0.3
- common: `--layers F.Cu,In1.Cu,In4.Cu,B.Cu`; seeds 8, budget 150 s; failed runs: 0

| metric | median base | median cand | rank-biserial r (cand-base) | p (Mann-Whitney) |
|---|---|---|---|---|
| unrouted | 508.0 | 538.0 | +0.703 | 0.0208 |
| via_violations | 0.0 | 0.0 | +0.000 | 1.0000 |
| vias | 227.5 | 203.0 | -0.922 | 0.0023 |
| skew | 42.7395 | 43.251 | +0.328 | 0.2752 |
| length | 2497.20425 | 2278.18765 | -0.688 | 0.0207 |

Verdict: **REJECT** (accept = unrouted significantly lower and via_violations not significantly higher).

### A/B: cycle 113: pres_fac=0.264 (2026-11-23)
- baseline: `rust/target/release/kopt-rs` --via-cost 5 --iterations 35 --pres-fac 0.303 --pres-growth 3 --hist-fac 0.4066 --bend-cost 0.3
- candidate: `rust/target/release/kopt-rs` --via-cost 5 --iterations 35 --pres-fac 0.264 --pres-growth 3 --hist-fac 0.4066 --bend-cost 0.3
- common: `--layers F.Cu,In1.Cu,In4.Cu,B.Cu`; seeds 8, budget 150 s; failed runs: 0

| metric | median base | median cand | rank-biserial r (cand-base) | p (Mann-Whitney) |
|---|---|---|---|---|
| unrouted | 508.0 | 496.5 | -0.031 | 0.9581 |
| via_violations | 0.0 | 0.0 | +0.000 | 1.0000 |
| vias | 227.5 | 235.0 | +0.109 | 0.7524 |
| skew | 42.7395 | 42.7788 | +0.625 | 0.0109 |
| length | 2497.20425 | 2571.7664 | +0.188 | 0.5737 |

Verdict: **REJECT** (accept = unrouted significantly lower and via_violations not significantly higher).

### A/B: cycle 114: via_cost=8.3145, iterations=20 (2026-11-23)
- baseline: `rust/target/release/kopt-rs` --via-cost 5 --iterations 35 --pres-fac 0.303 --pres-growth 3 --hist-fac 0.4066 --bend-cost 0.3
- candidate: `rust/target/release/kopt-rs` --via-cost 8.3145 --iterations 20 --pres-fac 0.303 --pres-growth 3 --hist-fac 0.4066 --bend-cost 0.3
- common: `--layers F.Cu,In1.Cu,In4.Cu,B.Cu`; seeds 8, budget 150 s; failed runs: 0

| metric | median base | median cand | rank-biserial r (cand-base) | p (Mann-Whitney) |
|---|---|---|---|---|
| unrouted | 508.0 | 514.5 | +0.188 | 0.5737 |
| via_violations | 0.0 | 0.0 | +0.000 | 1.0000 |
| vias | 227.5 | 231.0 | +0.094 | 0.7924 |
| skew | 42.7395 | 42.7395 | -0.250 | 0.2946 |
| length | 2497.20425 | 2525.93935 | +0.094 | 0.7984 |

Verdict: **REJECT** (accept = unrouted significantly lower and via_violations not significantly higher).

### A/B: cycle 115: via_cost=5.101, hist_fac=0.4547 (2026-11-23)
- baseline: `rust/target/release/kopt-rs` --via-cost 5 --iterations 35 --pres-fac 0.303 --pres-growth 3 --hist-fac 0.4066 --bend-cost 0.3
- candidate: `rust/target/release/kopt-rs` --via-cost 5.101 --iterations 35 --pres-fac 0.303 --pres-growth 3 --hist-fac 0.4547 --bend-cost 0.3
- common: `--layers F.Cu,In1.Cu,In4.Cu,B.Cu`; seeds 8, budget 150 s; failed runs: 0

| metric | median base | median cand | rank-biserial r (cand-base) | p (Mann-Whitney) |
|---|---|---|---|---|
| unrouted | 508.0 | 489.5 | -0.375 | 0.2268 |
| via_violations | 0.0 | 0.0 | +0.000 | 1.0000 |
| vias | 227.5 | 244.0 | +0.266 | 0.4001 |
| skew | 42.7395 | 42.7788 | +0.625 | 0.0109 |
| length | 2497.20425 | 2615.3013499999997 | +0.375 | 0.2345 |

Verdict: **REJECT** (accept = unrouted significantly lower and via_violations not significantly higher).

### A/B: cycle 116: bend_cost=0.2772 (2026-11-23)
- baseline: `rust/target/release/kopt-rs` --via-cost 5 --iterations 35 --pres-fac 0.303 --pres-growth 3 --hist-fac 0.4066 --bend-cost 0.3
- candidate: `rust/target/release/kopt-rs` --via-cost 5 --iterations 35 --pres-fac 0.303 --pres-growth 3 --hist-fac 0.4066 --bend-cost 0.2772
- common: `--layers F.Cu,In1.Cu,In4.Cu,B.Cu`; seeds 8, budget 150 s; failed runs: 0

| metric | median base | median cand | rank-biserial r (cand-base) | p (Mann-Whitney) |
|---|---|---|---|---|
| unrouted | 508.0 | 500.5 | -0.172 | 0.5992 |
| via_violations | 0.0 | 0.0 | +0.000 | 1.0000 |
| vias | 227.5 | 240.0 | +0.109 | 0.7524 |
| skew | 42.7395 | 42.7788 | +0.625 | 0.0109 |
| length | 2497.20425 | 2601.67655 | +0.312 | 0.3282 |

Verdict: **REJECT** (accept = unrouted significantly lower and via_violations not significantly higher).

### A/B: cycle 117: pres_fac=0.1136 (2026-11-23)
- baseline: `rust/target/release/kopt-rs` --via-cost 5 --iterations 35 --pres-fac 0.303 --pres-growth 3 --hist-fac 0.4066 --bend-cost 0.3
- candidate: `rust/target/release/kopt-rs` --via-cost 5 --iterations 35 --pres-fac 0.1136 --pres-growth 3 --hist-fac 0.4066 --bend-cost 0.3
- common: `--layers F.Cu,In1.Cu,In4.Cu,B.Cu`; seeds 8, budget 150 s; failed runs: 0

| metric | median base | median cand | rank-biserial r (cand-base) | p (Mann-Whitney) |
|---|---|---|---|---|
| unrouted | 508.0 | 503.5 | +0.047 | 0.9163 |
| via_violations | 0.0 | 0.0 | +0.000 | 1.0000 |
| vias | 227.5 | 239.0 | +0.188 | 0.5627 |
| skew | 42.7395 | 42.8575 | +0.859 | 0.0026 |
| length | 2497.20425 | 2451.264 | -0.125 | 0.7209 |

Verdict: **REJECT** (accept = unrouted significantly lower and via_violations not significantly higher).

### A/B: cycle 118: bend_cost=0.1672 (2026-11-23)
- baseline: `rust/target/release/kopt-rs` --via-cost 5 --iterations 35 --pres-fac 0.303 --pres-growth 3 --hist-fac 0.4066 --bend-cost 0.3
- candidate: `rust/target/release/kopt-rs` --via-cost 5 --iterations 35 --pres-fac 0.303 --pres-growth 3 --hist-fac 0.4066 --bend-cost 0.1672
- common: `--layers F.Cu,In1.Cu,In4.Cu,B.Cu`; seeds 8, budget 150 s; failed runs: 0

| metric | median base | median cand | rank-biserial r (cand-base) | p (Mann-Whitney) |
|---|---|---|---|---|
| unrouted | 508.0 | 506.0 | -0.125 | 0.7130 |
| via_violations | 0.0 | 0.0 | +0.000 | 1.0000 |
| vias | 227.5 | 233.5 | +0.188 | 0.5632 |
| skew | 42.7395 | 42.7788 | +0.625 | 0.0109 |
| length | 2497.20425 | 2603.8776 | +0.219 | 0.5054 |

Verdict: **REJECT** (accept = unrouted significantly lower and via_violations not significantly higher).

### A/B: cycle 119: bend_cost=0.239 (2026-11-23)
- baseline: `rust/target/release/kopt-rs` --via-cost 5 --iterations 35 --pres-fac 0.303 --pres-growth 3 --hist-fac 0.4066 --bend-cost 0.3
- candidate: `rust/target/release/kopt-rs` --via-cost 5 --iterations 35 --pres-fac 0.303 --pres-growth 3 --hist-fac 0.4066 --bend-cost 0.239
- common: `--layers F.Cu,In1.Cu,In4.Cu,B.Cu`; seeds 8, budget 150 s; failed runs: 0

| metric | median base | median cand | rank-biserial r (cand-base) | p (Mann-Whitney) |
|---|---|---|---|---|
| unrouted | 508.0 | 508.5 | +0.000 | 1.0000 |
| via_violations | 0.0 | 0.0 | +0.000 | 1.0000 |
| vias | 227.5 | 228.0 | -0.031 | 0.9581 |
| skew | 42.7395 | 42.7788 | +0.250 | 0.3640 |
| length | 2497.20425 | 2510.1300499999998 | +0.062 | 0.8785 |

Verdict: **REJECT** (accept = unrouted significantly lower and via_violations not significantly higher).

### A/B: cycle 120: pres_growth=1.2548 (2026-11-23)
- baseline: `rust/target/release/kopt-rs` --via-cost 5 --iterations 35 --pres-fac 0.303 --pres-growth 3 --hist-fac 0.4066 --bend-cost 0.3
- candidate: `rust/target/release/kopt-rs` --via-cost 5 --iterations 35 --pres-fac 0.303 --pres-growth 1.2548 --hist-fac 0.4066 --bend-cost 0.3
- common: `--layers F.Cu,In1.Cu,In4.Cu,B.Cu`; seeds 8, budget 150 s; failed runs: 0

| metric | median base | median cand | rank-biserial r (cand-base) | p (Mann-Whitney) |
|---|---|---|---|---|
| unrouted | 508.0 | 595.5 | +1.000 | 0.0002 |
| via_violations | 0.0 | 0.0 | +0.000 | 1.0000 |
| vias | 227.5 | 157.5 | -1.000 | 0.0009 |
| skew | 42.7395 | 42.8575 | +0.734 | 0.0111 |
| length | 2497.20425 | 1628.21585 | -1.000 | 0.0002 |

Verdict: **REJECT** (accept = unrouted significantly lower and via_violations not significantly higher).

### A/B: cycle 121: pres_fac=0.3354 (2026-11-23)
- baseline: `rust/target/release/kopt-rs` --via-cost 5 --iterations 35 --pres-fac 0.303 --pres-growth 3 --hist-fac 0.4066 --bend-cost 0.3
- candidate: `rust/target/release/kopt-rs` --via-cost 5 --iterations 35 --pres-fac 0.3354 --pres-growth 3 --hist-fac 0.4066 --bend-cost 0.3
- common: `--layers F.Cu,In1.Cu,In4.Cu,B.Cu`; seeds 8, budget 150 s; failed runs: 0

| metric | median base | median cand | rank-biserial r (cand-base) | p (Mann-Whitney) |
|---|---|---|---|---|
| unrouted | 508.0 | 497.5 | -0.219 | 0.4945 |
| via_violations | 0.0 | 0.0 | +0.000 | 1.0000 |
| vias | 227.5 | 242.5 | +0.266 | 0.3998 |
| skew | 42.7395 | 42.7788 | +0.391 | 0.1694 |
| length | 2497.20425 | 2584.8764 | +0.312 | 0.3282 |

Verdict: **REJECT** (accept = unrouted significantly lower and via_violations not significantly higher).

## 11. Step 2: connectivity audit (2026-11-23)

Question (from section 10): why did the kept copper not change the KiCad unconnected count (499 before and after)?

**Answer: the 499 was the wrong number.** `kicad-cli pcb drc --refill-zones` lists only some missing connections (5 nets
touched). The project's own count, `kopt/connectivity.py` `unrouted()` (pad clusters per net after a zone refill, the
same count as `conn::unrouted`), is the right KiCad-side reference. Run with `scripts/kicad_unrouted.py`:

| board | KiCad unconnected connections | nets |
|---|---|---|
| untouched rex (live board copy) | 1157 | 253 |
| + router output (single run, seed 0, best config, 150 s) | 965 | 172 |

The router's copper removes 192 connections, so it did connect things. Section 10's "adds nothing" was a DRC artefact.

Per net (250 attempted nets = 169 unrouted + 81 routed by the router):

| | KiCad connected | KiCad unrouted |
|---|---|---|
| router routed (81) | 81 | 0 |
| router unrouted (169) | 0 | 169 |

Agreement is exact on every attempted net. KiCad's unrouted count over the attempted nets is 508, the router's own
`unrouted` metric: 699 before routing, 508 after. The router's connectivity model is correct for the nets it tries.

The other 457 unconnected connections are on the zone nets the router skips by design: GND 354, +3V3 93, +1V5_DDR 10
(`--include-zone-nets` is off by default). So the router's `unrouted` metric cannot reach 0 while zone-net pads are
disconnected in KiCad. The loop's stop rule (unrouted 0) is reachable only for the attempted nets; the zone-net part is
a separate problem (plan step 3: are GND/+3V3 pads reaching their planes at all, through vias or thermal reliefs?).

Consequences:
- The optimisation target (`unrouted`) is correct for attempted nets and KiCad-verified.
- The loop's 487 median is attempted-net unrouted; the full KiCad count would add roughly 457 from zone nets.
- Next: step 3, diagnose the 169 unrouted nets (terminal cells, forbidden cells, clearance halo, window) and the GND/+3V3 zone-pad connections.

### A/B: cycle 122: hist_fac=0.95 (2026-11-23)
- baseline: `rust/target/release/kopt-rs` --via-cost 5 --iterations 35 --pres-fac 0.303 --pres-growth 3 --hist-fac 0.4066 --bend-cost 0.3
- candidate: `rust/target/release/kopt-rs` --via-cost 5 --iterations 35 --pres-fac 0.303 --pres-growth 3 --hist-fac 0.95 --bend-cost 0.3
- common: `--layers F.Cu,In1.Cu,In4.Cu,B.Cu`; seeds 8, budget 150 s; failed runs: 0

| metric | median base | median cand | rank-biserial r (cand-base) | p (Mann-Whitney) |
|---|---|---|---|---|
| unrouted | 508.0 | 503.5 | +0.000 | 1.0000 |
| via_violations | 0.0 | 0.0 | +0.000 | 1.0000 |
| vias | 227.5 | 231.0 | -0.109 | 0.7511 |
| skew | 42.7395 | 42.8345 | +1.000 | 0.0003 |
| length | 2497.20425 | 2533.5272 | +0.125 | 0.7209 |

Verdict: **REJECT** (accept = unrouted significantly lower and via_violations not significantly higher).

### A/B: cycle 123: bend_cost=0.4105 (2026-11-23)
- baseline: `rust/target/release/kopt-rs` --via-cost 5 --iterations 35 --pres-fac 0.303 --pres-growth 3 --hist-fac 0.4066 --bend-cost 0.3
- candidate: `rust/target/release/kopt-rs` --via-cost 5 --iterations 35 --pres-fac 0.303 --pres-growth 3 --hist-fac 0.4066 --bend-cost 0.4105
- common: `--layers F.Cu,In1.Cu,In4.Cu,B.Cu`; seeds 8, budget 150 s; failed runs: 0

| metric | median base | median cand | rank-biserial r (cand-base) | p (Mann-Whitney) |
|---|---|---|---|---|
| unrouted | 508.0 | 521.5 | +0.219 | 0.4942 |
| via_violations | 0.0 | 0.0 | +0.000 | 1.0000 |
| vias | 227.5 | 234.5 | +0.188 | 0.5632 |
| skew | 42.7395 | 42.7788 | +0.375 | 0.1607 |
| length | 2497.20425 | 2443.3791 | -0.156 | 0.6454 |

Verdict: **REJECT** (accept = unrouted significantly lower and via_violations not significantly higher).

### A/B: cycle 124: iterations=24, hist_fac=0.966, bend_cost=0.709 (2026-11-23)
- baseline: `rust/target/release/kopt-rs` --via-cost 5 --iterations 35 --pres-fac 0.303 --pres-growth 3 --hist-fac 0.4066 --bend-cost 0.3
- candidate: `rust/target/release/kopt-rs` --via-cost 5 --iterations 24 --pres-fac 0.303 --pres-growth 3 --hist-fac 0.966 --bend-cost 0.709
- common: `--layers F.Cu,In1.Cu,In4.Cu,B.Cu`; seeds 8, budget 150 s; failed runs: 0

| metric | median base | median cand | rank-biserial r (cand-base) | p (Mann-Whitney) |
|---|---|---|---|---|
| unrouted | 508.0 | 503.5 | -0.078 | 0.8334 |
| via_violations | 0.0 | 0.0 | +0.000 | 1.0000 |
| vias | 227.5 | 236.5 | +0.188 | 0.5629 |
| skew | 42.7395 | 42.7951 | +1.000 | 0.0005 |
| length | 2497.20425 | 2554.7031 | +0.219 | 0.5054 |

Verdict: **REJECT** (accept = unrouted significantly lower and via_violations not significantly higher).

### A/B: cycle 125: via_cost=4.7385, hist_fac=0.9768 (2026-11-23)
- baseline: `rust/target/release/kopt-rs` --via-cost 5 --iterations 35 --pres-fac 0.303 --pres-growth 3 --hist-fac 0.4066 --bend-cost 0.3
- candidate: `rust/target/release/kopt-rs` --via-cost 4.7385 --iterations 35 --pres-fac 0.303 --pres-growth 3 --hist-fac 0.9768 --bend-cost 0.3
- common: `--layers F.Cu,In1.Cu,In4.Cu,B.Cu`; seeds 8, budget 150 s; failed runs: 0

| metric | median base | median cand | rank-biserial r (cand-base) | p (Mann-Whitney) |
|---|---|---|---|---|
| unrouted | 508.0 | 514.0 | +0.094 | 0.7927 |
| via_violations | 0.0 | 0.0 | +0.000 | 1.0000 |
| vias | 227.5 | 222.0 | -0.453 | 0.1397 |
| skew | 42.7395 | 42.8345 | +1.000 | 0.0004 |
| length | 2497.20425 | 2502.02765 | -0.094 | 0.7984 |

Verdict: **REJECT** (accept = unrouted significantly lower and via_violations not significantly higher).

### A/B: cycle 126: bend_cost=0.2109 (2026-11-23)
- baseline: `rust/target/release/kopt-rs` --via-cost 5 --iterations 35 --pres-fac 0.303 --pres-growth 3 --hist-fac 0.4066 --bend-cost 0.3
- candidate: `rust/target/release/kopt-rs` --via-cost 5 --iterations 35 --pres-fac 0.303 --pres-growth 3 --hist-fac 0.4066 --bend-cost 0.2109
- common: `--layers F.Cu,In1.Cu,In4.Cu,B.Cu`; seeds 8, budget 150 s; failed runs: 0

| metric | median base | median cand | rank-biserial r (cand-base) | p (Mann-Whitney) |
|---|---|---|---|---|
| unrouted | 508.0 | 509.5 | +0.031 | 0.9581 |
| via_violations | 0.0 | 0.0 | +0.000 | 1.0000 |
| vias | 227.5 | 232.0 | +0.094 | 0.7920 |
| skew | 42.7395 | 42.7788 | +0.625 | 0.0109 |
| length | 2497.20425 | 2552.5935 | +0.219 | 0.5054 |

Verdict: **REJECT** (accept = unrouted significantly lower and via_violations not significantly higher).

### A/B: cycle 127: via_cost=8.4112, pres_fac=0.3359 (2026-11-23)
- baseline: `rust/target/release/kopt-rs` --via-cost 5 --iterations 35 --pres-fac 0.303 --pres-growth 3 --hist-fac 0.4066 --bend-cost 0.3
- candidate: `rust/target/release/kopt-rs` --via-cost 8.4112 --iterations 35 --pres-fac 0.3359 --pres-growth 3 --hist-fac 0.4066 --bend-cost 0.3
- common: `--layers F.Cu,In1.Cu,In4.Cu,B.Cu`; seeds 8, budget 150 s; failed runs: 0

| metric | median base | median cand | rank-biserial r (cand-base) | p (Mann-Whitney) |
|---|---|---|---|---|
| unrouted | 508.0 | 504.5 | +0.094 | 0.7984 |
| via_violations | 0.0 | 0.0 | +0.000 | 1.0000 |
| vias | 227.5 | 221.5 | -0.375 | 0.2244 |
| skew | 42.7395 | 42.7788 | +0.297 | 0.2888 |
| length | 2497.20425 | 2571.5348000000004 | +0.156 | 0.6454 |

Verdict: **REJECT** (accept = unrouted significantly lower and via_violations not significantly higher).

### A/B: cycle 128: pres_growth=1.4308, hist_fac=0.6595, bend_cost=0.3677 (2026-11-23)
- baseline: `rust/target/release/kopt-rs` --via-cost 5 --iterations 35 --pres-fac 0.303 --pres-growth 3 --hist-fac 0.4066 --bend-cost 0.3
- candidate: `rust/target/release/kopt-rs` --via-cost 5 --iterations 35 --pres-fac 0.303 --pres-growth 1.4308 --hist-fac 0.6595 --bend-cost 0.3677
- common: `--layers F.Cu,In1.Cu,In4.Cu,B.Cu`; seeds 8, budget 150 s; failed runs: 0

| metric | median base | median cand | rank-biserial r (cand-base) | p (Mann-Whitney) |
|---|---|---|---|---|
| unrouted | 508.0 | 577.0 | +1.000 | 0.0009 |
| via_violations | 0.0 | 0.0 | +0.000 | 1.0000 |
| vias | 227.5 | 181.0 | -1.000 | 0.0009 |
| skew | 42.7395 | 42.7788 | +0.016 | 1.0000 |
| length | 2497.20425 | 1906.1669499999998 | -1.000 | 0.0002 |

Verdict: **REJECT** (accept = unrouted significantly lower and via_violations not significantly higher).

### A/B: cycle 129: via_cost=2.2007, pres_fac=0.4118, hist_fac=0.1658 (2026-11-23)
- baseline: `rust/target/release/kopt-rs` --via-cost 5 --iterations 35 --pres-fac 0.303 --pres-growth 3 --hist-fac 0.4066 --bend-cost 0.3
- candidate: `rust/target/release/kopt-rs` --via-cost 2.2007 --iterations 35 --pres-fac 0.4118 --pres-growth 3 --hist-fac 0.1658 --bend-cost 0.3
- common: `--layers F.Cu,In1.Cu,In4.Cu,B.Cu`; seeds 8, budget 150 s; failed runs: 0

| metric | median base | median cand | rank-biserial r (cand-base) | p (Mann-Whitney) |
|---|---|---|---|---|
| unrouted | 508.0 | 512.0 | +0.141 | 0.6737 |
| via_violations | 0.0 | 0.0 | +0.000 | 1.0000 |
| vias | 227.5 | 242.5 | +0.234 | 0.4613 |
| skew | 42.7395 | 42.6051 | -1.000 | 0.0003 |
| length | 2497.20425 | 2546.4453000000003 | +0.188 | 0.5737 |

Verdict: **REJECT** (accept = unrouted significantly lower and via_violations not significantly higher).

### A/B: cycle 130: hist_fac=0.6136 (2026-11-23)
- baseline: `rust/target/release/kopt-rs` --via-cost 5 --iterations 35 --pres-fac 0.303 --pres-growth 3 --hist-fac 0.4066 --bend-cost 0.3
- candidate: `rust/target/release/kopt-rs` --via-cost 5 --iterations 35 --pres-fac 0.303 --pres-growth 3 --hist-fac 0.6136 --bend-cost 0.3
- common: `--layers F.Cu,In1.Cu,In4.Cu,B.Cu`; seeds 8, budget 150 s; failed runs: 0

| metric | median base | median cand | rank-biserial r (cand-base) | p (Mann-Whitney) |
|---|---|---|---|---|
| unrouted | 508.0 | 491.5 | -0.344 | 0.2786 |
| via_violations | 0.0 | 0.0 | +0.000 | 1.0000 |
| vias | 227.5 | 251.5 | +0.562 | 0.0655 |
| skew | 42.7395 | 42.7788 | +0.625 | 0.0109 |
| length | 2497.20425 | 2720.1907499999998 | +0.594 | 0.0499 |

Verdict: **REJECT** (accept = unrouted significantly lower and via_violations not significantly higher).

### A/B: cycle 131: via_cost=8.5949, pres_fac=0.7181, bend_cost=0.2734 (2026-11-23)
- baseline: `rust/target/release/kopt-rs` --via-cost 5 --iterations 35 --pres-fac 0.303 --pres-growth 3 --hist-fac 0.4066 --bend-cost 0.3
- candidate: `rust/target/release/kopt-rs` --via-cost 8.5949 --iterations 35 --pres-fac 0.7181 --pres-growth 3 --hist-fac 0.4066 --bend-cost 0.2734
- common: `--layers F.Cu,In1.Cu,In4.Cu,B.Cu`; seeds 8, budget 150 s; failed runs: 0

| metric | median base | median cand | rank-biserial r (cand-base) | p (Mann-Whitney) |
|---|---|---|---|---|
| unrouted | 508.0 | 507.5 | +0.125 | 0.7209 |
| via_violations | 0.0 | 0.0 | +0.000 | 1.0000 |
| vias | 227.5 | 216.0 | -0.531 | 0.0829 |
| skew | 42.7395 | 42.89685 | +1.000 | 0.0007 |
| length | 2497.20425 | 2508.86615 | -0.062 | 0.8785 |

Verdict: **REJECT** (accept = unrouted significantly lower and via_violations not significantly higher).

### A/B: cycle 132: iterations=47 (2026-11-23)
- baseline: `rust/target/release/kopt-rs` --via-cost 5 --iterations 35 --pres-fac 0.303 --pres-growth 3 --hist-fac 0.4066 --bend-cost 0.3
- candidate: `rust/target/release/kopt-rs` --via-cost 5 --iterations 47 --pres-fac 0.303 --pres-growth 3 --hist-fac 0.4066 --bend-cost 0.3
- common: `--layers F.Cu,In1.Cu,In4.Cu,B.Cu`; seeds 8, budget 150 s; failed runs: 0

| metric | median base | median cand | rank-biserial r (cand-base) | p (Mann-Whitney) |
|---|---|---|---|---|
| unrouted | 508.0 | 487.0 | -0.453 | 0.1406 |
| via_violations | 0.0 | 0.0 | +0.000 | 1.0000 |
| vias | 227.5 | 246.5 | +0.453 | 0.1403 |
| skew | 42.7395 | 42.7395 | +0.000 | 1.0000 |
| length | 2497.20425 | 2621.6306000000004 | +0.516 | 0.0922 |

Verdict: **REJECT** (accept = unrouted significantly lower and via_violations not significantly higher).

### A/B: cycle 133: via_cost=10.915 (2026-11-23)
- baseline: `rust/target/release/kopt-rs` --via-cost 5 --iterations 35 --pres-fac 0.303 --pres-growth 3 --hist-fac 0.4066 --bend-cost 0.3
- candidate: `rust/target/release/kopt-rs` --via-cost 10.915 --iterations 35 --pres-fac 0.303 --pres-growth 3 --hist-fac 0.4066 --bend-cost 0.3
- common: `--layers F.Cu,In1.Cu,In4.Cu,B.Cu`; seeds 8, budget 150 s; failed runs: 0

| metric | median base | median cand | rank-biserial r (cand-base) | p (Mann-Whitney) |
|---|---|---|---|---|
| unrouted | 508.0 | 504.0 | +0.078 | 0.8335 |
| via_violations | 0.0 | 0.0 | +0.000 | 1.0000 |
| vias | 227.5 | 224.5 | -0.344 | 0.2698 |
| skew | 42.7395 | 42.7788 | +0.547 | 0.0422 |
| length | 2497.20425 | 2514.41265 | +0.031 | 0.9591 |

Verdict: **REJECT** (accept = unrouted significantly lower and via_violations not significantly higher).

### A/B: cycle 134: via_cost=2.843, hist_fac=0.3188 (2026-11-23)
- baseline: `rust/target/release/kopt-rs` --via-cost 5 --iterations 35 --pres-fac 0.303 --pres-growth 3 --hist-fac 0.4066 --bend-cost 0.3
- candidate: `rust/target/release/kopt-rs` --via-cost 2.843 --iterations 35 --pres-fac 0.303 --pres-growth 3 --hist-fac 0.3188 --bend-cost 0.3
- common: `--layers F.Cu,In1.Cu,In4.Cu,B.Cu`; seeds 8, budget 150 s; failed runs: 0

| metric | median base | median cand | rank-biserial r (cand-base) | p (Mann-Whitney) |
|---|---|---|---|---|
| unrouted | 508.0 | 506.5 | +0.000 | 1.0000 |
| via_violations | 0.0 | 0.0 | +0.000 | 1.0000 |
| vias | 227.5 | 241.0 | +0.234 | 0.4613 |
| skew | 42.7395 | 42.7395 | -0.375 | 0.0746 |
| length | 2497.20425 | 2521.2391500000003 | +0.031 | 0.9591 |

Verdict: **REJECT** (accept = unrouted significantly lower and via_violations not significantly higher).

### A/B: cycle 135: iterations=95, hist_fac=0.2055 (2026-11-23)
- baseline: `rust/target/release/kopt-rs` --via-cost 5 --iterations 35 --pres-fac 0.303 --pres-growth 3 --hist-fac 0.4066 --bend-cost 0.3
- candidate: `rust/target/release/kopt-rs` --via-cost 5 --iterations 95 --pres-fac 0.303 --pres-growth 3 --hist-fac 0.2055 --bend-cost 0.3
- common: `--layers F.Cu,In1.Cu,In4.Cu,B.Cu`; seeds 8, budget 150 s; failed runs: 0

| metric | median base | median cand | rank-biserial r (cand-base) | p (Mann-Whitney) |
|---|---|---|---|---|
| unrouted | 508.0 | 496.5 | -0.016 | 1.0000 |
| via_violations | 0.0 | 0.0 | +0.000 | 1.0000 |
| vias | 227.5 | 237.5 | -0.016 | 1.0000 |
| skew | 42.7395 | 42.7395 | +0.000 | 1.0000 |
| length | 2497.20425 | 2566.1679999999997 | +0.125 | 0.7209 |

Verdict: **REJECT** (accept = unrouted significantly lower and via_violations not significantly higher).

### A/B: cycle 136: via_cost=11.2116, pres_growth=1.1597 (2026-11-23)
- baseline: `rust/target/release/kopt-rs` --via-cost 5 --iterations 35 --pres-fac 0.303 --pres-growth 3 --hist-fac 0.4066 --bend-cost 0.3
- candidate: `rust/target/release/kopt-rs` --via-cost 11.2116 --iterations 35 --pres-fac 0.303 --pres-growth 1.1597 --hist-fac 0.4066 --bend-cost 0.3
- common: `--layers F.Cu,In1.Cu,In4.Cu,B.Cu`; seeds 8, budget 150 s; failed runs: 0

| metric | median base | median cand | rank-biserial r (cand-base) | p (Mann-Whitney) |
|---|---|---|---|---|
| unrouted | 508.0 | 632.0 | +1.000 | 0.0009 |
| via_violations | 0.0 | 0.0 | +0.000 | 1.0000 |
| vias | 227.5 | 130.5 | -1.000 | 0.0009 |
| skew | 42.7395 | 0.6343 | -1.000 | 0.0003 |
| length | 2497.20425 | 1426.6662500000002 | -1.000 | 0.0002 |

Verdict: **REJECT** (accept = unrouted significantly lower and via_violations not significantly higher).

### A/B: cycle 137: pres_growth=1.6509 (2026-11-23)
- baseline: `rust/target/release/kopt-rs` --via-cost 5 --iterations 35 --pres-fac 0.303 --pres-growth 3 --hist-fac 0.4066 --bend-cost 0.3
- candidate: `rust/target/release/kopt-rs` --via-cost 5 --iterations 35 --pres-fac 0.303 --pres-growth 1.6509 --hist-fac 0.4066 --bend-cost 0.3
- common: `--layers F.Cu,In1.Cu,In4.Cu,B.Cu`; seeds 8, budget 150 s; failed runs: 0

| metric | median base | median cand | rank-biserial r (cand-base) | p (Mann-Whitney) |
|---|---|---|---|---|
| unrouted | 508.0 | 545.5 | +0.875 | 0.0037 |
| via_violations | 0.0 | 0.0 | +0.000 | 1.0000 |
| vias | 227.5 | 201.5 | -1.000 | 0.0009 |
| skew | 42.7395 | 42.7788 | +0.625 | 0.0109 |
| length | 2497.20425 | 2130.9984 | -0.969 | 0.0003 |

Verdict: **REJECT** (accept = unrouted significantly lower and via_violations not significantly higher).

### A/B: cycle 138: iterations=20, pres_growth=1.5635 (2026-11-23)
- baseline: `rust/target/release/kopt-rs` --via-cost 5 --iterations 35 --pres-fac 0.303 --pres-growth 3 --hist-fac 0.4066 --bend-cost 0.3
- candidate: `rust/target/release/kopt-rs` --via-cost 5 --iterations 20 --pres-fac 0.303 --pres-growth 1.5635 --hist-fac 0.4066 --bend-cost 0.3
- common: `--layers F.Cu,In1.Cu,In4.Cu,B.Cu`; seeds 8, budget 150 s; failed runs: 0

| metric | median base | median cand | rank-biserial r (cand-base) | p (Mann-Whitney) |
|---|---|---|---|---|
| unrouted | 508.0 | 567.5 | +1.000 | 0.0009 |
| via_violations | 0.0 | 0.0 | +0.000 | 1.0000 |
| vias | 227.5 | 194.0 | -1.000 | 0.0009 |
| skew | 42.7395 | 42.7001 | -0.500 | 0.0882 |
| length | 2497.20425 | 2069.17225 | -1.000 | 0.0002 |

Verdict: **REJECT** (accept = unrouted significantly lower and via_violations not significantly higher).

### A/B: cycle 139: via_cost=3.1024, iterations=48 (2026-11-23)
- baseline: `rust/target/release/kopt-rs` --via-cost 5 --iterations 35 --pres-fac 0.303 --pres-growth 3 --hist-fac 0.4066 --bend-cost 0.3
- candidate: `rust/target/release/kopt-rs` --via-cost 3.1024 --iterations 48 --pres-fac 0.303 --pres-growth 3 --hist-fac 0.4066 --bend-cost 0.3
- common: `--layers F.Cu,In1.Cu,In4.Cu,B.Cu`; seeds 8, budget 150 s; failed runs: 0

| metric | median base | median cand | rank-biserial r (cand-base) | p (Mann-Whitney) |
|---|---|---|---|---|
| unrouted | 508.0 | 504.0 | +0.047 | 0.9161 |
| via_violations | 0.0 | 0.0 | +0.000 | 1.0000 |
| vias | 227.5 | 242.5 | +0.250 | 0.4299 |
| skew | 42.7395 | 42.7395 | -0.203 | 0.4054 |
| length | 2497.20425 | 2511.87935 | +0.156 | 0.6454 |

Verdict: **REJECT** (accept = unrouted significantly lower and via_violations not significantly higher).

### A/B: cycle 140: iterations=53 (2026-11-23)
- baseline: `rust/target/release/kopt-rs` --via-cost 5 --iterations 35 --pres-fac 0.303 --pres-growth 3 --hist-fac 0.4066 --bend-cost 0.3
- candidate: `rust/target/release/kopt-rs` --via-cost 5 --iterations 53 --pres-fac 0.303 --pres-growth 3 --hist-fac 0.4066 --bend-cost 0.3
- common: `--layers F.Cu,In1.Cu,In4.Cu,B.Cu`; seeds 8, budget 150 s; failed runs: 0

| metric | median base | median cand | rank-biserial r (cand-base) | p (Mann-Whitney) |
|---|---|---|---|---|
| unrouted | 508.0 | 487.0 | -0.453 | 0.1406 |
| via_violations | 0.0 | 0.0 | +0.000 | 1.0000 |
| vias | 227.5 | 246.5 | +0.453 | 0.1403 |
| skew | 42.7395 | 42.7395 | +0.000 | 1.0000 |
| length | 2497.20425 | 2621.6306000000004 | +0.516 | 0.0922 |

Verdict: **REJECT** (accept = unrouted significantly lower and via_violations not significantly higher).

### A/B: cycle 141: bend_cost=0.1674 (2026-11-23)
- baseline: `rust/target/release/kopt-rs` --via-cost 5 --iterations 35 --pres-fac 0.303 --pres-growth 3 --hist-fac 0.4066 --bend-cost 0.3
- candidate: `rust/target/release/kopt-rs` --via-cost 5 --iterations 35 --pres-fac 0.303 --pres-growth 3 --hist-fac 0.4066 --bend-cost 0.1674
- common: `--layers F.Cu,In1.Cu,In4.Cu,B.Cu`; seeds 8, budget 150 s; failed runs: 0

| metric | median base | median cand | rank-biserial r (cand-base) | p (Mann-Whitney) |
|---|---|---|---|---|
| unrouted | 508.0 | 491.5 | -0.266 | 0.4001 |
| via_violations | 0.0 | 0.0 | +0.000 | 1.0000 |
| vias | 227.5 | 240.0 | +0.234 | 0.4613 |
| skew | 42.7395 | 42.7788 | +0.625 | 0.0109 |
| length | 2497.20425 | 2540.4554 | +0.219 | 0.5054 |

Verdict: **REJECT** (accept = unrouted significantly lower and via_violations not significantly higher).

### A/B: cycle 142: iterations=49, pres_fac=0.3374, bend_cost=0.1413 (2026-11-23)
- baseline: `rust/target/release/kopt-rs` --via-cost 5 --iterations 35 --pres-fac 0.303 --pres-growth 3 --hist-fac 0.4066 --bend-cost 0.3
- candidate: `rust/target/release/kopt-rs` --via-cost 5 --iterations 49 --pres-fac 0.3374 --pres-growth 3 --hist-fac 0.4066 --bend-cost 0.1413
- common: `--layers F.Cu,In1.Cu,In4.Cu,B.Cu`; seeds 8, budget 150 s; failed runs: 0

| metric | median base | median cand | rank-biserial r (cand-base) | p (Mann-Whitney) |
|---|---|---|---|---|
| unrouted | 508.0 | 511.5 | +0.016 | 1.0000 |
| via_violations | 0.0 | 0.0 | +0.000 | 1.0000 |
| vias | 227.5 | 227.0 | +0.016 | 1.0000 |
| skew | 42.7395 | 42.7788 | +0.375 | 0.1607 |
| length | 2497.20425 | 2408.63945 | -0.312 | 0.3282 |

Verdict: **REJECT** (accept = unrouted significantly lower and via_violations not significantly higher).

### A/B: cycle 143: pres_growth=1.8072, bend_cost=0.5462 (2026-11-23)
- baseline: `rust/target/release/kopt-rs` --via-cost 5 --iterations 35 --pres-fac 0.303 --pres-growth 3 --hist-fac 0.4066 --bend-cost 0.3
- candidate: `rust/target/release/kopt-rs` --via-cost 5 --iterations 35 --pres-fac 0.303 --pres-growth 1.8072 --hist-fac 0.4066 --bend-cost 0.5462
- common: `--layers F.Cu,In1.Cu,In4.Cu,B.Cu`; seeds 8, budget 150 s; failed runs: 0

| metric | median base | median cand | rank-biserial r (cand-base) | p (Mann-Whitney) |
|---|---|---|---|---|
| unrouted | 508.0 | 542.5 | +0.844 | 0.0030 |
| via_violations | 0.0 | 0.0 | +0.000 | 1.0000 |
| vias | 227.5 | 207.5 | -0.828 | 0.0062 |
| skew | 42.7395 | 42.7788 | +0.375 | 0.1607 |
| length | 2497.20425 | 2218.7650999999996 | -0.750 | 0.0104 |

Verdict: **REJECT** (accept = unrouted significantly lower and via_violations not significantly higher).

### A/B: cycle 144: iterations=68 (2026-11-23)
- baseline: `rust/target/release/kopt-rs` --via-cost 5 --iterations 35 --pres-fac 0.303 --pres-growth 3 --hist-fac 0.4066 --bend-cost 0.3
- candidate: `rust/target/release/kopt-rs` --via-cost 5 --iterations 68 --pres-fac 0.303 --pres-growth 3 --hist-fac 0.4066 --bend-cost 0.3
- common: `--layers F.Cu,In1.Cu,In4.Cu,B.Cu`; seeds 8, budget 150 s; failed runs: 0

| metric | median base | median cand | rank-biserial r (cand-base) | p (Mann-Whitney) |
|---|---|---|---|---|
| unrouted | 508.0 | 487.0 | -0.453 | 0.1406 |
| via_violations | 0.0 | 0.0 | +0.000 | 1.0000 |
| vias | 227.5 | 246.5 | +0.453 | 0.1403 |
| skew | 42.7395 | 42.7395 | +0.000 | 1.0000 |
| length | 2497.20425 | 2621.6306000000004 | +0.516 | 0.0922 |

Verdict: **REJECT** (accept = unrouted significantly lower and via_violations not significantly higher).

### A/B: cycle 145: via_cost=5.9504 (2026-11-23)
- baseline: `rust/target/release/kopt-rs` --via-cost 5 --iterations 35 --pres-fac 0.303 --pres-growth 3 --hist-fac 0.4066 --bend-cost 0.3
- candidate: `rust/target/release/kopt-rs` --via-cost 5.9504 --iterations 35 --pres-fac 0.303 --pres-growth 3 --hist-fac 0.4066 --bend-cost 0.3
- common: `--layers F.Cu,In1.Cu,In4.Cu,B.Cu`; seeds 8, budget 150 s; failed runs: 0

| metric | median base | median cand | rank-biserial r (cand-base) | p (Mann-Whitney) |
|---|---|---|---|---|
| unrouted | 508.0 | 501.5 | -0.125 | 0.7209 |
| via_violations | 0.0 | 0.0 | +0.000 | 1.0000 |
| vias | 227.5 | 234.0 | +0.047 | 0.9162 |
| skew | 42.7395 | 42.75915 | +0.125 | 0.6694 |
| length | 2497.20425 | 2552.2104 | +0.156 | 0.6454 |

Verdict: **REJECT** (accept = unrouted significantly lower and via_violations not significantly higher).

### A/B: cycle 146: iterations=58, hist_fac=0.2297 (2026-11-23)
- baseline: `rust/target/release/kopt-rs` --via-cost 5 --iterations 35 --pres-fac 0.303 --pres-growth 3 --hist-fac 0.4066 --bend-cost 0.3
- candidate: `rust/target/release/kopt-rs` --via-cost 5 --iterations 58 --pres-fac 0.303 --pres-growth 3 --hist-fac 0.2297 --bend-cost 0.3
- common: `--layers F.Cu,In1.Cu,In4.Cu,B.Cu`; seeds 8, budget 150 s; failed runs: 0

| metric | median base | median cand | rank-biserial r (cand-base) | p (Mann-Whitney) |
|---|---|---|---|---|
| unrouted | 508.0 | 496.5 | -0.156 | 0.6454 |
| via_violations | 0.0 | 0.0 | +0.000 | 1.0000 |
| vias | 227.5 | 238.0 | +0.219 | 0.4942 |
| skew | 42.7395 | 42.7395 | +0.000 | 1.0000 |
| length | 2497.20425 | 2557.2425000000003 | +0.375 | 0.2345 |

Verdict: **REJECT** (accept = unrouted significantly lower and via_violations not significantly higher).

### A/B: cycle 147: pres_growth=2.2024 (2026-11-23)
- baseline: `rust/target/release/kopt-rs` --via-cost 5 --iterations 35 --pres-fac 0.303 --pres-growth 3 --hist-fac 0.4066 --bend-cost 0.3
- candidate: `rust/target/release/kopt-rs` --via-cost 5 --iterations 35 --pres-fac 0.303 --pres-growth 2.2024 --hist-fac 0.4066 --bend-cost 0.3
- common: `--layers F.Cu,In1.Cu,In4.Cu,B.Cu`; seeds 8, budget 150 s; failed runs: 0

| metric | median base | median cand | rank-biserial r (cand-base) | p (Mann-Whitney) |
|---|---|---|---|---|
| unrouted | 508.0 | 521.0 | +0.312 | 0.3177 |
| via_violations | 0.0 | 0.0 | +0.000 | 1.0000 |
| vias | 227.5 | 213.0 | -0.750 | 0.0132 |
| skew | 42.7395 | 42.7395 | +0.000 | 1.0000 |
| length | 2497.20425 | 2283.55555 | -0.656 | 0.0281 |

Verdict: **REJECT** (accept = unrouted significantly lower and via_violations not significantly higher).

### A/B: cycle 148: pres_fac=0.3745, hist_fac=0.2086 (2026-11-23)
- baseline: `rust/target/release/kopt-rs` --via-cost 5 --iterations 35 --pres-fac 0.303 --pres-growth 3 --hist-fac 0.4066 --bend-cost 0.3
- candidate: `rust/target/release/kopt-rs` --via-cost 5 --iterations 35 --pres-fac 0.3745 --pres-growth 3 --hist-fac 0.2086 --bend-cost 0.3
- common: `--layers F.Cu,In1.Cu,In4.Cu,B.Cu`; seeds 8, budget 150 s; failed runs: 0

| metric | median base | median cand | rank-biserial r (cand-base) | p (Mann-Whitney) |
|---|---|---|---|---|
| unrouted | 508.0 | 498.5 | -0.047 | 0.9163 |
| via_violations | 0.0 | 0.0 | +0.000 | 1.0000 |
| vias | 227.5 | 237.0 | +0.031 | 0.9581 |
| skew | 42.7395 | 42.7395 | -0.250 | 0.2946 |
| length | 2497.20425 | 2548.1398 | +0.156 | 0.6454 |

Verdict: **REJECT** (accept = unrouted significantly lower and via_violations not significantly higher).

### A/B: cycle 149: via_cost=4.4293, pres_fac=0.1225, bend_cost=0.1225 (2026-11-23)
- baseline: `rust/target/release/kopt-rs` --via-cost 5 --iterations 35 --pres-fac 0.303 --pres-growth 3 --hist-fac 0.4066 --bend-cost 0.3
- candidate: `rust/target/release/kopt-rs` --via-cost 4.4293 --iterations 35 --pres-fac 0.1225 --pres-growth 3 --hist-fac 0.4066 --bend-cost 0.1225
- common: `--layers F.Cu,In1.Cu,In4.Cu,B.Cu`; seeds 8, budget 150 s; failed runs: 0

| metric | median base | median cand | rank-biserial r (cand-base) | p (Mann-Whitney) |
|---|---|---|---|---|
| unrouted | 508.0 | 511.0 | +0.094 | 0.7927 |
| via_violations | 0.0 | 0.0 | +0.000 | 1.0000 |
| vias | 227.5 | 231.0 | -0.047 | 0.9160 |
| skew | 42.7395 | 42.7395 | -0.125 | 0.6477 |
| length | 2497.20425 | 2466.3227500000003 | -0.094 | 0.7984 |

Verdict: **REJECT** (accept = unrouted significantly lower and via_violations not significantly higher).

### A/B: cycle 150: via_cost=8.5446, iterations=64, bend_cost=0.2868 (2026-11-23)
- baseline: `rust/target/release/kopt-rs` --via-cost 5 --iterations 35 --pres-fac 0.303 --pres-growth 3 --hist-fac 0.4066 --bend-cost 0.3
- candidate: `rust/target/release/kopt-rs` --via-cost 8.5446 --iterations 64 --pres-fac 0.303 --pres-growth 3 --hist-fac 0.4066 --bend-cost 0.2868
- common: `--layers F.Cu,In1.Cu,In4.Cu,B.Cu`; seeds 8, budget 150 s; failed runs: 0

| metric | median base | median cand | rank-biserial r (cand-base) | p (Mann-Whitney) |
|---|---|---|---|---|
| unrouted | 508.0 | 513.0 | +0.156 | 0.6363 |
| via_violations | 0.0 | 0.0 | +0.000 | 1.0000 |
| vias | 227.5 | 226.5 | -0.266 | 0.3987 |
| skew | 42.7395 | 42.7788 | +0.500 | 0.0527 |
| length | 2497.20425 | 2433.99835 | -0.094 | 0.7984 |

Verdict: **REJECT** (accept = unrouted significantly lower and via_violations not significantly higher).

### A/B: cycle 151: pres_fac=0.3249 (2026-11-23)
- baseline: `rust/target/release/kopt-rs` --via-cost 5 --iterations 35 --pres-fac 0.303 --pres-growth 3 --hist-fac 0.4066 --bend-cost 0.3
- candidate: `rust/target/release/kopt-rs` --via-cost 5 --iterations 35 --pres-fac 0.3249 --pres-growth 3 --hist-fac 0.4066 --bend-cost 0.3
- common: `--layers F.Cu,In1.Cu,In4.Cu,B.Cu`; seeds 8, budget 150 s; failed runs: 0

| metric | median base | median cand | rank-biserial r (cand-base) | p (Mann-Whitney) |
|---|---|---|---|---|
| unrouted | 508.0 | 498.5 | -0.172 | 0.5992 |
| via_violations | 0.0 | 0.0 | +0.000 | 1.0000 |
| vias | 227.5 | 234.5 | +0.141 | 0.6740 |
| skew | 42.7395 | 42.75915 | +0.172 | 0.5501 |
| length | 2497.20425 | 2545.1490000000003 | +0.375 | 0.2345 |

Verdict: **REJECT** (accept = unrouted significantly lower and via_violations not significantly higher).

### A/B: cycle 152: iterations=42, pres_fac=0.2399 (2026-11-23)
- baseline: `rust/target/release/kopt-rs` --via-cost 5 --iterations 35 --pres-fac 0.303 --pres-growth 3 --hist-fac 0.4066 --bend-cost 0.3
- candidate: `rust/target/release/kopt-rs` --via-cost 5 --iterations 42 --pres-fac 0.2399 --pres-growth 3 --hist-fac 0.4066 --bend-cost 0.3
- common: `--layers F.Cu,In1.Cu,In4.Cu,B.Cu`; seeds 8, budget 150 s; failed runs: 0

| metric | median base | median cand | rank-biserial r (cand-base) | p (Mann-Whitney) |
|---|---|---|---|---|
| unrouted | 508.0 | 526.0 | +0.469 | 0.1275 |
| via_violations | 0.0 | 0.0 | +0.000 | 1.0000 |
| vias | 227.5 | 222.0 | -0.359 | 0.2463 |
| skew | 42.7395 | 42.7788 | +0.375 | 0.1607 |
| length | 2497.20425 | 2318.9264 | -0.469 | 0.1304 |

Verdict: **REJECT** (accept = unrouted significantly lower and via_violations not significantly higher).

### A/B: cycle 153: via_cost=9.445, pres_growth=1.4012 (2026-11-23)
- baseline: `rust/target/release/kopt-rs` --via-cost 5 --iterations 35 --pres-fac 0.303 --pres-growth 3 --hist-fac 0.4066 --bend-cost 0.3
- candidate: `rust/target/release/kopt-rs` --via-cost 9.445 --iterations 35 --pres-fac 0.303 --pres-growth 1.4012 --hist-fac 0.4066 --bend-cost 0.3
- common: `--layers F.Cu,In1.Cu,In4.Cu,B.Cu`; seeds 8, budget 150 s; failed runs: 0

| metric | median base | median cand | rank-biserial r (cand-base) | p (Mann-Whitney) |
|---|---|---|---|---|
| unrouted | 508.0 | 604.0 | +1.000 | 0.0009 |
| via_violations | 0.0 | 0.0 | +0.000 | 1.0000 |
| vias | 227.5 | 148.0 | -1.000 | 0.0009 |
| skew | 42.7395 | 0.6343 | -0.750 | 0.0086 |
| length | 2497.20425 | 1614.8676500000001 | -1.000 | 0.0002 |

Verdict: **REJECT** (accept = unrouted significantly lower and via_violations not significantly higher).

### A/B: cycle 154: iterations=81, hist_fac=1.0037 (2026-11-23)
- baseline: `rust/target/release/kopt-rs` --via-cost 5 --iterations 35 --pres-fac 0.303 --pres-growth 3 --hist-fac 0.4066 --bend-cost 0.3
- candidate: `rust/target/release/kopt-rs` --via-cost 5 --iterations 81 --pres-fac 0.303 --pres-growth 3 --hist-fac 1.0037 --bend-cost 0.3
- common: `--layers F.Cu,In1.Cu,In4.Cu,B.Cu`; seeds 8, budget 150 s; failed runs: 0

| metric | median base | median cand | rank-biserial r (cand-base) | p (Mann-Whitney) |
|---|---|---|---|---|
| unrouted | 508.0 | 548.0 | +0.562 | 0.0653 |
| via_violations | 0.0 | 0.0 | +0.000 | 1.0000 |
| vias | 227.5 | 203.5 | -0.781 | 0.0100 |
| skew | 42.7395 | 42.8345 | +1.000 | 0.0003 |
| length | 2497.20425 | 2252.9694 | -0.562 | 0.0650 |

Verdict: **REJECT** (accept = unrouted significantly lower and via_violations not significantly higher).

### A/B: cycle 155: via_cost=9.2924, bend_cost=0.1143 (2026-11-23)
- baseline: `rust/target/release/kopt-rs` --via-cost 5 --iterations 35 --pres-fac 0.303 --pres-growth 3 --hist-fac 0.4066 --bend-cost 0.3
- candidate: `rust/target/release/kopt-rs` --via-cost 9.2924 --iterations 35 --pres-fac 0.303 --pres-growth 3 --hist-fac 0.4066 --bend-cost 0.1143
- common: `--layers F.Cu,In1.Cu,In4.Cu,B.Cu`; seeds 8, budget 150 s; failed runs: 0

| metric | median base | median cand | rank-biserial r (cand-base) | p (Mann-Whitney) |
|---|---|---|---|---|
| unrouted | 508.0 | 536.0 | +0.516 | 0.0924 |
| via_violations | 0.0 | 0.0 | +0.000 | 1.0000 |
| vias | 227.5 | 208.0 | -0.969 | 0.0013 |
| skew | 42.7395 | 42.7395 | -0.078 | 0.7963 |
| length | 2497.20425 | 2273.7973 | -0.594 | 0.0499 |

Verdict: **REJECT** (accept = unrouted significantly lower and via_violations not significantly higher).

### A/B: cycle 156: pres_growth=1.576 (2026-11-23)
- baseline: `rust/target/release/kopt-rs` --via-cost 5 --iterations 35 --pres-fac 0.303 --pres-growth 3 --hist-fac 0.4066 --bend-cost 0.3
- candidate: `rust/target/release/kopt-rs` --via-cost 5 --iterations 35 --pres-fac 0.303 --pres-growth 1.576 --hist-fac 0.4066 --bend-cost 0.3
- common: `--layers F.Cu,In1.Cu,In4.Cu,B.Cu`; seeds 8, budget 150 s; failed runs: 0

| metric | median base | median cand | rank-biserial r (cand-base) | p (Mann-Whitney) |
|---|---|---|---|---|
| unrouted | 508.0 | 568.0 | +0.969 | 0.0013 |
| via_violations | 0.0 | 0.0 | +0.000 | 1.0000 |
| vias | 227.5 | 192.5 | -1.000 | 0.0009 |
| skew | 42.7395 | 42.7001 | -1.000 | 0.0003 |
| length | 2497.20425 | 2041.6399999999999 | -1.000 | 0.0002 |

Verdict: **REJECT** (accept = unrouted significantly lower and via_violations not significantly higher).

### A/B: cycle 157: via_cost=2.0491, iterations=22, pres_growth=1.4098 (2026-11-23)
- baseline: `rust/target/release/kopt-rs` --via-cost 5 --iterations 35 --pres-fac 0.303 --pres-growth 3 --hist-fac 0.4066 --bend-cost 0.3
- candidate: `rust/target/release/kopt-rs` --via-cost 2.0491 --iterations 22 --pres-fac 0.303 --pres-growth 1.4098 --hist-fac 0.4066 --bend-cost 0.3
- common: `--layers F.Cu,In1.Cu,In4.Cu,B.Cu`; seeds 8, budget 150 s; failed runs: 0

| metric | median base | median cand | rank-biserial r (cand-base) | p (Mann-Whitney) |
|---|---|---|---|---|
| unrouted | 508.0 | 576.0 | +1.000 | 0.0002 |
| via_violations | 0.0 | 0.0 | +0.000 | 1.0000 |
| vias | 227.5 | 197.5 | -0.969 | 0.0013 |
| skew | 42.7395 | 42.6248 | -1.000 | 0.0006 |
| length | 2497.20425 | 2012.75045 | -1.000 | 0.0002 |

Verdict: **REJECT** (accept = unrouted significantly lower and via_violations not significantly higher).

### A/B: cycle 158: iterations=69, hist_fac=0.9209 (2026-11-23)
- baseline: `rust/target/release/kopt-rs` --via-cost 5 --iterations 35 --pres-fac 0.303 --pres-growth 3 --hist-fac 0.4066 --bend-cost 0.3
- candidate: `rust/target/release/kopt-rs` --via-cost 5 --iterations 69 --pres-fac 0.303 --pres-growth 3 --hist-fac 0.9209 --bend-cost 0.3
- common: `--layers F.Cu,In1.Cu,In4.Cu,B.Cu`; seeds 8, budget 150 s; failed runs: 0

| metric | median base | median cand | rank-biserial r (cand-base) | p (Mann-Whitney) |
|---|---|---|---|---|
| unrouted | 508.0 | 504.5 | +0.000 | 1.0000 |
| via_violations | 0.0 | 0.0 | +0.000 | 1.0000 |
| vias | 227.5 | 228.5 | +0.047 | 0.9159 |
| skew | 42.7395 | 42.8345 | +1.000 | 0.0003 |
| length | 2497.20425 | 2580.15355 | +0.250 | 0.4418 |

Verdict: **REJECT** (accept = unrouted significantly lower and via_violations not significantly higher).

### A/B: cycle 159: hist_fac=0.46 (2026-11-23)
- baseline: `rust/target/release/kopt-rs` --via-cost 5 --iterations 35 --pres-fac 0.303 --pres-growth 3 --hist-fac 0.4066 --bend-cost 0.3
- candidate: `rust/target/release/kopt-rs` --via-cost 5 --iterations 35 --pres-fac 0.303 --pres-growth 3 --hist-fac 0.46 --bend-cost 0.3
- common: `--layers F.Cu,In1.Cu,In4.Cu,B.Cu`; seeds 8, budget 150 s; failed runs: 0

| metric | median base | median cand | rank-biserial r (cand-base) | p (Mann-Whitney) |
|---|---|---|---|---|
| unrouted | 508.0 | 495.0 | -0.266 | 0.4005 |
| via_violations | 0.0 | 0.0 | +0.000 | 1.0000 |
| vias | 227.5 | 237.5 | +0.234 | 0.4616 |
| skew | 42.7395 | 42.7788 | +0.625 | 0.0109 |
| length | 2497.20425 | 2545.41485 | +0.125 | 0.7209 |

Verdict: **REJECT** (accept = unrouted significantly lower and via_violations not significantly higher).

### A/B: cycle 160: iterations=31, bend_cost=0.4647 (2026-11-23)
- baseline: `rust/target/release/kopt-rs` --via-cost 5 --iterations 35 --pres-fac 0.303 --pres-growth 3 --hist-fac 0.4066 --bend-cost 0.3
- candidate: `rust/target/release/kopt-rs` --via-cost 5 --iterations 31 --pres-fac 0.303 --pres-growth 3 --hist-fac 0.4066 --bend-cost 0.4647
- common: `--layers F.Cu,In1.Cu,In4.Cu,B.Cu`; seeds 8, budget 150 s; failed runs: 0

| metric | median base | median cand | rank-biserial r (cand-base) | p (Mann-Whitney) |
|---|---|---|---|---|
| unrouted | 508.0 | 515.5 | +0.234 | 0.4619 |
| via_violations | 0.0 | 0.0 | +0.000 | 1.0000 |
| vias | 227.5 | 228.5 | -0.094 | 0.7923 |
| skew | 42.7395 | 42.7395 | -0.375 | 0.0746 |
| length | 2497.20425 | 2469.9755 | -0.062 | 0.8785 |

Verdict: **REJECT** (accept = unrouted significantly lower and via_violations not significantly higher).

### A/B: cycle 161: iterations=46, pres_fac=0.5857, bend_cost=0.1425 (2026-11-23)
- baseline: `rust/target/release/kopt-rs` --via-cost 5 --iterations 35 --pres-fac 0.303 --pres-growth 3 --hist-fac 0.4066 --bend-cost 0.3
- candidate: `rust/target/release/kopt-rs` --via-cost 5 --iterations 46 --pres-fac 0.5857 --pres-growth 3 --hist-fac 0.4066 --bend-cost 0.1425
- common: `--layers F.Cu,In1.Cu,In4.Cu,B.Cu`; seeds 8, budget 150 s; failed runs: 0

| metric | median base | median cand | rank-biserial r (cand-base) | p (Mann-Whitney) |
|---|---|---|---|---|
| unrouted | 508.0 | 529.5 | +0.594 | 0.0519 |
| via_violations | 0.0 | 0.0 | +0.000 | 1.0000 |
| vias | 227.5 | 205.5 | -0.938 | 0.0019 |
| skew | 42.7395 | 43.3494 | +1.000 | 0.0006 |
| length | 2497.20425 | 2287.14445 | -0.469 | 0.1304 |

Verdict: **REJECT** (accept = unrouted significantly lower and via_violations not significantly higher).

### A/B: cycle 162: pres_fac=0.2519, bend_cost=0.3397 (2026-11-23)
- baseline: `rust/target/release/kopt-rs` --via-cost 5 --iterations 35 --pres-fac 0.303 --pres-growth 3 --hist-fac 0.4066 --bend-cost 0.3
- candidate: `rust/target/release/kopt-rs` --via-cost 5 --iterations 35 --pres-fac 0.2519 --pres-growth 3 --hist-fac 0.4066 --bend-cost 0.3397
- common: `--layers F.Cu,In1.Cu,In4.Cu,B.Cu`; seeds 8, budget 150 s; failed runs: 0

| metric | median base | median cand | rank-biserial r (cand-base) | p (Mann-Whitney) |
|---|---|---|---|---|
| unrouted | 508.0 | 498.0 | -0.172 | 0.5990 |
| via_violations | 0.0 | 0.0 | +0.000 | 1.0000 |
| vias | 227.5 | 250.0 | +0.484 | 0.1146 |
| skew | 42.7395 | 42.7788 | +0.500 | 0.0527 |
| length | 2497.20425 | 2688.9344499999997 | +0.531 | 0.0830 |

Verdict: **REJECT** (accept = unrouted significantly lower and via_violations not significantly higher).

### A/B: cycle 163: via_cost=4.6453, iterations=66, bend_cost=0.4385 (2026-11-23)
- baseline: `rust/target/release/kopt-rs` --via-cost 5 --iterations 35 --pres-fac 0.303 --pres-growth 3 --hist-fac 0.4066 --bend-cost 0.3
- candidate: `rust/target/release/kopt-rs` --via-cost 4.6453 --iterations 66 --pres-fac 0.303 --pres-growth 3 --hist-fac 0.4066 --bend-cost 0.4385
- common: `--layers F.Cu,In1.Cu,In4.Cu,B.Cu`; seeds 8, budget 150 s; failed runs: 0

| metric | median base | median cand | rank-biserial r (cand-base) | p (Mann-Whitney) |
|---|---|---|---|---|
| unrouted | 508.0 | 512.0 | +0.125 | 0.7209 |
| via_violations | 0.0 | 0.0 | +0.000 | 1.0000 |
| vias | 227.5 | 225.0 | -0.094 | 0.7923 |
| skew | 42.7395 | 42.7788 | +0.250 | 0.3640 |
| length | 2497.20425 | 2459.53865 | -0.125 | 0.7209 |

Verdict: **REJECT** (accept = unrouted significantly lower and via_violations not significantly higher).

### A/B: cycle 164: hist_fac=0.3109 (2026-11-23)
- baseline: `rust/target/release/kopt-rs` --via-cost 5 --iterations 35 --pres-fac 0.303 --pres-growth 3 --hist-fac 0.4066 --bend-cost 0.3
- candidate: `rust/target/release/kopt-rs` --via-cost 5 --iterations 35 --pres-fac 0.303 --pres-growth 3 --hist-fac 0.3109 --bend-cost 0.3
- common: `--layers F.Cu,In1.Cu,In4.Cu,B.Cu`; seeds 8, budget 150 s; failed runs: 0

| metric | median base | median cand | rank-biserial r (cand-base) | p (Mann-Whitney) |
|---|---|---|---|---|
| unrouted | 508.0 | 497.0 | -0.109 | 0.7525 |
| via_violations | 0.0 | 0.0 | +0.000 | 1.0000 |
| vias | 227.5 | 238.5 | +0.172 | 0.5990 |
| skew | 42.7395 | 42.7395 | +0.000 | 1.0000 |
| length | 2497.20425 | 2626.2587000000003 | +0.406 | 0.1949 |

Verdict: **REJECT** (accept = unrouted significantly lower and via_violations not significantly higher).

### A/B: cycle 165: via_cost=2.9736, pres_fac=0.337, hist_fac=0.7997 (2026-11-23)
- baseline: `rust/target/release/kopt-rs` --via-cost 5 --iterations 35 --pres-fac 0.303 --pres-growth 3 --hist-fac 0.4066 --bend-cost 0.3
- candidate: `rust/target/release/kopt-rs` --via-cost 2.9736 --iterations 35 --pres-fac 0.337 --pres-growth 3 --hist-fac 0.7997 --bend-cost 0.3
- common: `--layers F.Cu,In1.Cu,In4.Cu,B.Cu`; seeds 8, budget 150 s; failed runs: 0

| metric | median base | median cand | rank-biserial r (cand-base) | p (Mann-Whitney) |
|---|---|---|---|---|
| unrouted | 508.0 | 506.5 | +0.000 | 1.0000 |
| via_violations | 0.0 | 0.0 | +0.000 | 1.0000 |
| vias | 227.5 | 243.0 | +0.219 | 0.4936 |
| skew | 42.7395 | 42.7951 | +1.000 | 0.0004 |
| length | 2497.20425 | 2481.78715 | -0.125 | 0.7209 |

Verdict: **REJECT** (accept = unrouted significantly lower and via_violations not significantly higher).

### A/B: cycle 166: via_cost=12.6832, bend_cost=0.1311 (2026-11-23)
- baseline: `rust/target/release/kopt-rs` --via-cost 5 --iterations 35 --pres-fac 0.303 --pres-growth 3 --hist-fac 0.4066 --bend-cost 0.3
- candidate: `rust/target/release/kopt-rs` --via-cost 12.6832 --iterations 35 --pres-fac 0.303 --pres-growth 3 --hist-fac 0.4066 --bend-cost 0.1311
- common: `--layers F.Cu,In1.Cu,In4.Cu,B.Cu`; seeds 8, budget 150 s; failed runs: 0

| metric | median base | median cand | rank-biserial r (cand-base) | p (Mann-Whitney) |
|---|---|---|---|---|
| unrouted | 508.0 | 513.5 | +0.188 | 0.5737 |
| via_violations | 0.0 | 0.0 | +0.000 | 1.0000 |
| vias | 227.5 | 215.5 | -0.719 | 0.0180 |
| skew | 42.7395 | 43.1195 | +1.000 | 0.0004 |
| length | 2497.20425 | 2476.22095 | -0.062 | 0.8785 |

Verdict: **REJECT** (accept = unrouted significantly lower and via_violations not significantly higher).

### A/B: cycle 167: via_cost=4.7523 (2026-11-23)
- baseline: `rust/target/release/kopt-rs` --via-cost 5 --iterations 35 --pres-fac 0.303 --pres-growth 3 --hist-fac 0.4066 --bend-cost 0.3
- candidate: `rust/target/release/kopt-rs` --via-cost 4.7523 --iterations 35 --pres-fac 0.303 --pres-growth 3 --hist-fac 0.4066 --bend-cost 0.3
- common: `--layers F.Cu,In1.Cu,In4.Cu,B.Cu`; seeds 8, budget 150 s; failed runs: 0

| metric | median base | median cand | rank-biserial r (cand-base) | p (Mann-Whitney) |
|---|---|---|---|---|
| unrouted | 508.0 | 489.5 | -0.453 | 0.1412 |
| via_violations | 0.0 | 0.0 | +0.000 | 1.0000 |
| vias | 227.5 | 242.0 | +0.344 | 0.2691 |
| skew | 42.7395 | 42.7788 | +0.250 | 0.3640 |
| length | 2497.20425 | 2597.0527 | +0.500 | 0.1049 |

Verdict: **REJECT** (accept = unrouted significantly lower and via_violations not significantly higher).

## 12. Step 0 (measure) and step 1 (conflict legalizer) (2026-11-23)

### Implementation

- `kopt-rs route --diagnose DIR` writes `DIR/diagnose.json`. No routing decision changes with it: it probes masks after
  the fact (restored each time) and computes the legalizer on the side. Code: `rust/src/route/diagnose.rs`.
- Reason class of a failed net = the first counterfactual that connects, in this order (the masks are the real ones;
  forbid cells are BLOCK as in `route_net` unless stated):
  1. `window_limited`: connects on the whole grid with the window search.
  2. `forbid_masks_terminal`: connects when the net's forbid cells are not applied.
  3. `foreign_clearance_kernel`: connects when copper of other nets (owner >= 0, not this net) is freed.
  4. `block_edge_keepout_multi_owner`: connects when static BLOCK cells (edge, keepout, cells with two owners) are freed.
  5. `no_path_full_grid`: none of the above connects.
  6. `terminal_no_usable_cell`: fewer than two components with usable cells (construction).
  The via cap is not a PathFinder constraint (it lives in the ACO path and in `legal()`), so no class names it; the
  via-cap drops are counted separately as `padvia_nets` per iteration.
- Per iteration (`iterations[].conflict`): conflict nets, conflict-graph edges (same kernel rule as `net_conflicts`),
  degree histogram, components, the greedy (`mis`) drop set, and `mis_legal` (legal nets if that drop set were used,
  dry run) against `drop_all_legal` (legal nets under the default rule).
- Stage timings (`timing_s`, and `t_route`/`t_conf`/`t_legal`/`t_fb` in each `iter` log line).
- Legalizer `--legalizer mis`: `greedy_drop` removes the highest-degree conflict net, ties go to the net with fewer
  connections, then by name, until no edge is left; `legal()` then runs as before. Default stays `drop-all`.
- Tests: 37 pass (31 before). New: `terminal_without_usable_cell_is_classified` (a 4 mm foreign disc over a pad),
  `forbidden_terminal_is_classified_as_forbid`, `mis_keeps_two_where_drop_all_keeps_none`, `greedy_drop_prefers_fewer_connections_on_ties`,
  `greedy_drop_leaves_no_edge`, `conflict_edges_follow_the_kernel_on_a_synthetic_board` (three nets in a row; the
  kernel is the 3x3 neighbourhood, so the graph is the path A-B-C and mis keeps A and C).

### E4 (step 0, measured 2026-11-23): diagnose on rex, seed 0, 600 s

Command: `kopt-rs route --model <rex model.json> --work W --out O --time-limit 600 --seed 0 --quiet --layers F.Cu,In1.Cu,In4.Cu,B.Cu --via-cost 5 --iterations 35 --pres-fac 0.303 --pres-growth 3 --hist-fac 0.4066 --bend-cost 0.3 --diagnose DIR`
(model exported from a copy of the board; the KiCad project was only read). 23 iterations; output `DIR/diagnose.json`
(`scratchpad/diag1/diagnose.json`).

Reason-class histogram of the 69 failed nets (every one failed in iteration 0, so the classes are from the pristine masks):

| class | nets |
|---|---|
| foreign_clearance_kernel | 60 |
| block_edge_keepout_multi_owner | 9 |
| forbid_masks_terminal, window_limited, no_path_full_grid, terminal_no_usable_cell | 0 |

- Net class: Default 35 + 3 (BLOCK class), RGMII_TXD 5, RGMII_RXD 5, JTAG 4, SPI3 3, SD_CARD 2, Audio 2, USB0 2 + 1,
  LVDS 2, RGMII_MISC 2, ENET 1, HDMI 1, USB1 1.
- Pads per net: 2 (26 nets), 3 (28), 4 (10), 5 (2), 7 (1), 22 (1), 25 (1). Components = usable components for all 69
  (no construction-level unusable component). The two largest (22 and 25 pads) are in the refdes groups below.
- Pad groups (refdes of the net's pads): most nets touch U1 (the SoC) with one other part (U8 x4, U10 x2, U20 x2);
  a few nets have 20+ pads on U1 with many passives.

Conflict graph (per iteration; full table in `diagnose.json`):

| it | conflict nets | edges | max degree | components | largest component | mis_legal (dry) | drop_all_legal |
|---|---|---|---|---|---|---|---|
| 0 | 89 | 278 | 19 | 1 | 89 | 31 | 0 |
| 1 | 89 | 214 | 16 | 4 | 83 | 33 | 0 |
| 2 | 88 | 191 | 16 | 8 | 31 | 36 | 1 |
| 5 | 86 | 175 | 13 | 11 | 31 | 39 | 3 |
| 10 | 87 | 175 | 13 | 13 | 31 | 40 | 2 |
| 15 | 84 | 167 | 13 | 12 | 31 | 41 | 5 |
| 22 | 86 | 169 | 13 | 12 | 31 | 39 | 3 |

Range over iterations 2-22: conflict nets 84-88, edges 164-191, max degree 13-16, graph components 8-13, largest component
30-31 nets. The conflict graph is one big component early, then splits; the largest component stays around 31 nets.
mis legal count is 31-41; drop-all legal count is 0-5. Via-cap drops (`padvia_nets`) are 0 in every iteration.

Timings (whole run): classify (probes) 23.4 s, mis dry-run legal 0.26 s. Per-iteration stage times are in the `iter` log.

Reading:
- The unreachable nets are blocked by foreign copper and clearance around their own terminals, not by a missing grid
  path. Freeing the foreign copper, or the static BLOCK cells, connects them all. Nothing needs a grid or window change
  for this set. Step 2 should look at clearance around the terminals (which obstacles and which kernel) before anything else.
- All 69 failures exist before the first negotiation step, so they are not caused by congestion. Negotiation does not
  touch them, which is consistent with the flat unrouted count after iteration ~5.
- About 85 nets are in conflict every iteration, against 31-41 that a greedy legalizer could keep (the largest
  component alone holds 31). The drop-all rule keeps 0-5 of the 85. So step 1 has room to act, on the data here.

### E5: A/B step 1, `--legalizer mis` vs `drop-all` (2026-11-24)
- baseline: `--legalizer drop-all`; candidate: `--legalizer mis`; same binary (frozen copy of the step-1 build)
- common: `--layers F.Cu,In1.Cu,In4.Cu,B.Cu --via-cost 5 --iterations 35 --pres-fac 0.303 --pres-growth 3 --hist-fac 0.4066 --bend-cost 0.3`
- seeds 8 (0-7) per arm, budget 600 s, run serially (`--par 1`), machine otherwise idle; failed runs: 0
- command: `scripts/ab_test.py --model <rex model.json> --baseline-bin B --candidate-bin B --common "..." --baseline-flags "--legalizer drop-all" --candidate-flags "--legalizer mis" --seeds 8 --time-limit 600 --par 1 --out-dir <scratchpad>/ab_mis`
- raw: `scratchpad/ab_mis/ab.json`

| metric | median base (drop-all) | median cand (mis) | rank-biserial r (cand-base) | p (Mann-Whitney) |
|---|---|---|---|---|
| unrouted | 457.0 | 314.5 | -1.000 | 0.0009 |
| via_violations | 0.0 | 0.0 | +0.000 | 1.0000 |
| vias | 262.5 | 371.0 | +1.000 | 0.0009 |
| skew | 42.78 | 53.05 | +1.000 | 0.0004 |
| length | 3019.8 | 4221.3 | +1.000 | 0.0002 |

Verdict (rule: unrouted significantly lower and via_violations not significantly higher): **ACCEPT**. Default changed to
`mis` (`RouteOpts::default`, `--legalizer` default in `main.rs`). `drop-all` stays available.

Reading and caveats:
- The gain is large and fully separated: rank-biserial -1.000 means every mis seed has fewer unrouted than every
  drop-all seed (the asymptotic p is 0.0009; the exact p for 8 vs 8 is about 0.0002).
- The accept rule does not look at vias, length or skew, and these got worse: vias +41%, length +40%, skew +24%
  (median). Those costs are the next thing to weigh; the rule the owner set does not cover them.
- via_violations stays 0 in both arms (the per-pad cap is enforced by `legal()`).
- The default change does not alter the earlier A/B records; those used the same budget and flags on the drop-all rule.

### E6: step-2 E5, FreeForeign path checked with exact geometry (2026-11-24)

(Named E6 here; "E5" above is the legalizer A/B.) Run: `kopt-rs route ... --time-limit 120 --diagnose DIR` with the step-0
flags (the 69 failures are all first seen in iteration 0, before any legalizer effect, so 120 s covers them). Output:
`scratchpad/e5/diagnose.json`, field `nets[n].e5` and `e5_summary`. Method: for each failed net, FreeForeign mask
(other nets' copper freed, forbid applied) on the static masks, full-grid search; the path is realised and checked with
`check_new_copper` (fixed board copper), plus the per-pad via cap. Gap = rule clearance (`rules.clr(net, other)`) minus
edge-to-edge distance of the path to the worst foreign obstacle; `grid_sag_mm` is the kernel over-mark at that radius
(sqrt(r^2 + p^2/2) - r, p = cell pitch).

| | nets |
|---|---|
| foreign_clearance_kernel: connects under FreeForeign | 60 of 60 |
| of those, exact-legal after check | **0** |
| exact violations, worst obstacle is another net's pad | 55 |
| worst obstacle is a via / a track | 3 / 2 |
| block_edge_keepout_multi_owner nets (FreeForeign does not connect them; they need FreeBlock, not run) | 9 |

- Gap of the worst violation per net: min 0.002 mm, median 0.21 mm, max 0.59 mm (worst over all violations: 0.66 mm).
- Grid over-mark (kernel sag) at those radii: 0.0104 mm. The median gap is about 20 times that. Only one net's gap is
  within sag plus one cell.

Reading (per the step-2 rule): the grid kernel is not what blocks these nets. The paths that ignore foreign copper
cross other nets' pads at about 0.2 mm inside the rule clearance. E5 does not say whether any exact-legal path exists:
FreeForeign ignores the pads, and the path is one search result, not the best legal one. The owner decides whether the
blockage is the rules (pad-to-pad clearance around U1 and the connectors) or placement, since no grid change removes it.

Decision left open: no candidate flag has E5 support. A pitch change alters the sag by about 0.01 mm, and the
kernel is not conservative by that much. So no step-2 A/B was started; the first A/B needs a candidate that changes
pad clearance or escape, which is a rules or placement decision.

## 13. Existing copper: audit, prune, rip blockers (2026-11-24)

Plan (owner, 2026-11-24): (1) `audit-copper`, (2) `route --prune`, (3) A/B `--rip existing --prune`, (4) `--rip blockers`
with a FreeCopper probe, (5) shove only if step-4 data shows blockers within ~0.2 mm of legal, (6) fix the pcbnew crash,
apply the best config, DRC, write the board. Accept rule as in section 3 (unrouted significantly lower, via_violations
not significantly higher). Every A/B: 8 seeds, 600 s, `--par 1`, machine otherwise idle, common flags
`--layers F.Cu,In1.Cu,In4.Cu,B.Cu --via-cost 5 --iterations 35 --pres-fac 0.303 --pres-growth 3 --hist-fac 0.4066 --bend-cost 0.3 --legalizer mis`.
Model: a fresh export of the live board (`minimal/rex.kicad_pcb`, md5 382cfb6a..., unchanged since 2026-11-23 14:27),
now with zone fills: `kopt/model.py` refills in memory and exports `zones[].fills` and the zone clearance (ported from
the main kopt checkout). Board: 1957 tracks, 380 vias (all through, F.Cu-B.Cu), 5 zones (GND In1/In2/In4, +3V3 and
+1V5_DDR on In3). KiCad unrouted of the untouched copy (`scripts/kicad_unrouted.py`, zones refilled): **930** (161 nets).

### E7: step 1, `kopt-rs audit-copper` (no behaviour change)

Implementation: `rust/src/route/audit.rs`, CLI `kopt-rs audit-copper --model M --out audit.json [--blockers diagnose.json]`.
- Graph per net: pad nodes (all layers of one footprint pad), tracks, vias, zone-fill polygons (one node per polygon and
  layer). Joined by **KiCad's rule**: an anchor of one item (track end, via or pad position) inside the other's copper on
  a shared layer; a fill joins a pad or via whose copper overlaps it and a track whose end lies inside it.
- Classes: floating (group without a pad), dangling (repeated leaf peeling: degree <= 1, or a track with a free end whose
  removal splits no pad group), redundant (not peeled, removal alone keeps the pad groups), bridge (removal splits a group).
- Prune set (joint): floating + dangling, then redundant items one at a time, each only if still not a bridge in the
  pruned graph, then leaf peeling of what it exposes. Order: `--blockers` uuids first, vias, tracks by decreasing length,
  uuid. An assertion checks that the pad groups of every net are unchanged with the whole prune set removed.
- `route --diagnose`: the E5/E6 record now lists every foreign blocker of the FreeForeign path (`e5.blockers`, with uuid
  for tracks/vias) and the worst one (`e5.worst`), not only the first 6 violations.
- Tests: `audit_classes_stub_loop_bridge_floating_and_zone` (stub off a junction + via: dangling; a loop of 4 tracks
  between 2 pads: redundant; lone track: floating; zone net pad-track-via-fill-via-track-pad: all bridges; joint prune
  keeps one path; the prefer list changes which path survives), `prune_keeps_components_identical` (conn::components and
  conn::unrouted unchanged after removing the prune set).

First attempt (plain overlap, the `conn::components` rule): prune 246 tracks + 21 vias; KiCad unrouted 930 -> **935**.
It found cycles KiCad does not see (tracks crossing or overlapping mid-segment are not connected
in KiCad). Nets that rose: +5V_LDO1 0->1, DRAM_DQS1_P 0->1, GND 354->357. Switched to KiCad's anchor rule (above).

Result with the anchor rule (`scratchpad/audit/audit.json`, 0.1 s):

| nets | bridge (tracks/vias) | dangling | floating | redundant | prune set |
|---|---|---|---|---|---|
| all | 1836 / 359 | 0 / 0 | 0 / 0 | 121 / 21 | 117 / 19 |
| selected (301 nets) | 1733 / 253 | 0 / 0 | 0 / 0 | 83 / 0 | 83 / 0 |
| zone nets (GND, +3V3, +1V5_DDR) | 103 / 106 | 0 / 0 | 0 / 0 | 38 / 21 | 34 / 19 |

- Pruned tracks are short: 117 tracks, median 0.14 mm, max 2.2 mm, 25.8 mm in total (jogs and overlaps at pads).
- KiCad check: the 136 prune items deleted on a copy (`rs_bridge apply` with `rip_uuids`), zones refilled:
  `kicad_unrouted.py` **930 -> 930** (no net changed). `kicad-cli pcb drc --refill-zones`: errors 0 -> 0, warnings
  229 -> 228, unconnected items 499 -> 499.
- Overlap with the E6 blockers (re-run of the E6 diagnose, 120 s, seed 0, new model; `scratchpad/e6b/diagnose.json`):
  worst blocker per failed net, now over all violations: via 28, pad 26, track 6 (E6 counted the first 6 violations
  only: via 33, pad 17, track 10). **All 34 worst track/via blockers are bridges.** Over all 247 foreign track/via
  blocker items: 234 bridges, 13 redundant (all 13 in the prune set).

Reading: the board has no floating or dangling copper. Pruning removes 136 items of no value, but almost none of the
copper that blocks the failed nets: the blockers carry their own net's connections. So step 2 is expected to change
little; the blockers need ripping and re-routing of their nets (steps 3-4).

### E8: step 6 first part, the pcbnew crash (`scratchpad/step6/rex.kicad_pcb.new`)

Bisection (subagent, `scratchpad/crash/`): there is **no bad item**. The `.new` board loads in pcbnew (Python and GUI
under Xvfb), fills, and passes `kicad-cli pcb drc` exactly like the original (it differs by 78 added items: 67 segments,
11 vias; none degenerate). The crash: KiCad selects the reader by file extension, so `pcbnew.LoadBoard('rex.kicad_pcb.new')`
returns **None**, and `scripts/kicad_unrouted.py` passed it to `ZONE_FILLER(None)`, which segfaults
(`coredumpctl`: two python3.14 SIGSEGVs at 23:00:48/54 on 2026-11-23, stack `BOARD::GetDesignSettings` <-
`ZONE_FILLER::ZONE_FILLER`). The GUI shows "File format is not supported" for the `.new` name.

Fix: `kopt.project.load_board(path)` raises ValueError for a non-`.kicad_pcb` path or a None board; used by
`scripts/kicad_unrouted.py`, `project.fill_zones` and `rs_bridge.apply_edits` (which also refuses an output path that is
not `.kicad_pcb`); `connectivity.pad_components` raises on a None board. Test `tests/test_load_board.py` (failed before
the fix: `assert -11 not in (-11, 139)`; passes after): load_board refuses `x.kicad_pcb.new`; `kicad_unrouted.py` on a
`.kicad_pcb.new` exits with a message, not SIGSEGV; `connectivity.unrouted(None)` raises.

### E9: step 2, A/B `--prune` vs the mis baseline

Implementation: `route --prune` runs the audit on the model, removes its prune set (136 items) from the obstacles and from
the kept-copper metrics (`general::rip_with_uuids`) and emits the uuids as `rip_uuids` (applied by
`rs_bridge.apply_edits`). The checkpoint re-score now rebuilds the obstacles from each edits file's own `rip_mode` and
`rip_uuids`. Test: `prune_keeps_components_identical` (E7). One frozen binary for all section-13 A/Bs:
`scratchpad/bin/kopt-rs-ab` (md5 5f3cc918...), which also contains the step-4 code (off by default). The baseline arm
reproduces E5's mis arm exactly (same 8 unrouted values, seed 0: 312 / 383 vias / 4256.3392 mm).

- baseline: common flags only (`--legalizer mis`); candidate: `--prune`; 8 seeds, 600 s, `--par 1`, idle machine; failed runs 0
- raw: `scratchpad/ab_prune/ab.json`

| metric | median base | median cand (--prune) | rank-biserial r | p |
|---|---|---|---|---|
| unrouted | 314.5 | 314.0 | -0.297 | 0.330 |
| via_violations | 0 | 0 | 0 | 1.000 |
| vias | 371.0 | 371.5 | +0.156 | 0.633 |
| skew | 53.047 | 53.047 | -0.047 | 0.914 |
| length | 4221.2 | 4218.8 | +0.125 | 0.721 |

Verdict: **REJECT** (no significant change; seed by seed the two arms differ by 0-2 connections). As E7 predicted: the
prune set holds 13 of 247 blocker items. Winner of step 2: the baseline (no `--prune`). `--prune` stays available (off).

### E10: step 3, A/B `--rip existing --prune` vs the step-2 winner (mis baseline)

- baseline: the baseline arm of E9 reused (`ab_test.py --baseline-from ab_prune/ab.json:base`; the script checks that
  binary, flags, model and budget match); candidate: `--rip existing --prune`; 8 seeds, 600 s, `--par 1`; failed runs 0
- raw: `scratchpad/ab_ripex/ab.json`

| metric | median base | median cand | rank-biserial r | p |
|---|---|---|---|---|
| unrouted | 314.5 | 338.0 | +0.984 | 0.0010 |
| via_violations | 0 | 0 | 0 | 1.000 |
| vias | 371.0 | 307.5 | -1.000 | 0.0009 |
| skew | 53.05 | 54.56 | +0.250 | 0.430 |
| length | 4221.2 | 3603.7 | -1.000 | 0.0002 |

Verdict: **REJECT**: unrouted is significantly *worse* (+23.5 median; candidate seeds 317-361). With all 301 selected
nets ripped, an iteration takes about 27 s instead of about 14 s (seed 0: 13 iterations in 355 s), and the negotiation
does not get back the 143 nets the existing copper already connected. Fewer vias and less length, because less copper
survives. Ripping everything costs too much run time, so step 4 (`--rip blockers`) applies.

### E11: step 4, `--rip blockers` with the FreeCopper probe, A/B vs the best so far (mis baseline)

Implementation (`rust/src/route/general.rs` `route_blockers`, `pads_only_grid`; `rust/src/route/diagnose.rs`
`Router::free_copper` / `free_copper_gap`; CLI `--rip blockers [--blocker-cap 8 --blocker-first-s 150 --blocker-round-s 110]`):
- Rounds of `route()`. Round 0 keeps the existing copper. After each round every failed net gets the **FreeCopper
  probe** next to FreeForeign: the class masks are swapped for a grid built without any selected net's existing
  tracks/vias (pads, pad holes, zone-net and no-net copper, edge and keepouts stay), the net is connected (window search,
  then full grid), the path is realised and checked exactly against the real obstacles. Result: the foreign nets whose
  existing tracks/vias the path violates, or None if there is no path or it hits a pad, fixed copper, the edge, a
  keepout or the per-pad via cap. Probe budget 30 s per round (fewest missing connections first).
- The next round rips those nets entirely (all their existing tracks/vias, by uuid, at most `cap` = 8 nets per round,
  nets needing the fewest rips first), routes the unblocked failed nets first, then the ripped nets, then the rest, with
  the usual negotiation + `mis`. A round that does not improve the runner's best is undone (its new rips dropped, those
  nets not tried again). Edits carry `rip_mode: none` + `rip_uuids`; the checkpoint re-score rebuilds the obstacles from
  each edits file's own `rip_uuids`. `RouteOpts::first` / `round_s` / `probe_blockers` / `probe_s` are new.
- Tests: `free_copper_connects_when_foreign_track_freed_not_through_pad` (one-layer board: net A walled off by net F's
  U-shaped track: route_net fails, FreeCopper names {F}; with a tall foreign pad as the wall: None),
  `rip_blockers_routes_blocked_net_and_reroutes_foreign_net` (same board: route_blockers rips F's 3 tracks, routes A,
  reroutes F, unrouted 0, result clean under `check_new_copper`, `conn::unrouted` empty). cargo test: 41 pass.
- Smoke run (seed 0, 330 s): probe 16-29 s per round over ~118 failed nets, a FreeCopper path for 49-51 of them.

A/B: baseline = E9 baseline arm reused; candidate `--rip blockers` (defaults above); 8 seeds, 600 s, `--par 1`; failed 0.
Raw: `scratchpad/ab_blk/ab.json`.

| metric | median base | median cand (--rip blockers) | rank-biserial r | p |
|---|---|---|---|---|
| unrouted | 314.5 | 311.0 | -0.719 | **0.0172** |
| via_violations | 0 | 0 | 0 | 1.000 |
| vias | 371.0 | 371.0 | -0.062 | 0.874 |
| skew | 53.05 | 53.07 | -0.031 | 0.958 |
| length | 4221.2 | 4249.7 | +0.250 | 0.442 |

Candidate per seed (unrouted): 311, 312, 288, 312, 313, 308, 311, 308 (baseline 312, 315, 314, 317, 315, 314, 305, 315).
Verdict: **ACCEPT**. Rounds (unrouted at the end of each round; 150 s first round, then 110 s): round 0 gives 313-319;
the first rip round improves in 6 of 8 seeds (seed 2: 315 -> 288); later rounds rarely improve; the last round is cut
by the 600 s limit (about 40 s, never useful). Every round restarts the negotiation from a fresh Router (history lost).
The gain is small in the median (-3.5) and large in one seed: the search is noisy, not converged.

### E12: step 5, shove or not (decided from data: **no shove built**)

Data: one `--rip blockers` run with the current build, which also logs the FreeCopper gap per failed net (rule
clearance minus edge distance to the foreign copper the path would rip; `blocker_gaps` events), seed 2, 600 s,
`scratchpad/gaps/w/progress.jsonl`:

| round | failed nets | FreeCopper path | path already legal (gap <= 0) | gap <= 0.2 mm | gap > 0.2 mm | median gap |
|---|---|---|---|---|---|---|
| 0 | 121 | 50 | 7 | 3 | 40 | 0.59 mm |
| 1 | 119 | 49 | 18 | 0 | 31 | 0.56 mm |
| 2 | 120 | 51 | 8 | 0 | 43 | 0.56 mm |
| 3 | 121 | 52 | 11 | 1 | 40 | 0.61 mm |

Reading: per round at most 3 nets have their remaining blockers within 0.2 mm of legal; the median push would be about
0.6 mm, i.e. the FreeCopper path runs through the foreign copper, not beside it. A shove by the gap would rarely pass
`check_new_copper`; ripping (step 4) is the matching tool. The 7-18 nets whose FreeCopper path is already legal fail on
congestion with the new copper of other nets, not on existing copper. About 70 of the ~120 failed nets have no
FreeCopper path at all (pads, zone-net copper or the via cap block them): that is the E6 pad clearance problem, left to
the owner (rules or placement). Run-to-run noise: this seed reached 311 (the frozen A/B binary reached 288 on seed 2;
the rounds differ because round boundaries are time-based).

### E13: step 6, hand-off

- Config: `--rip blockers` with the common flags (E11 winner), 600 s. Output used: the A/B candidate run of seed 2
  (`scratchpad/ab_blk/cand/s2/edits.json`, router unrouted 288, the best of the 8 seeds; 46 routed nets, 968 tracks,
  143 vias, 126 existing items ripped from 8 nets: +5V_LDO2, P1_TCT, PHASE1_2V5, CSPI3_CS2, Net-(U13-BOOT1), RSTINn,
  SD3_CD, SD3_DATA2).
- Gate script: `scripts/handoff.py` (applies the edits to a copy with the project's `.kicad_pro`/`.kicad_dru`, refills
  zones, KiCad unrouted before/after, `kicad-cli pcb drc --refill-zones --severity-all` before/after compared by
  violation signature, reload of the result in a fresh pcbnew process).
- First try: unrouted 930 -> 745, but **1 new DRC error**, `starved_thermal`: U12 pad 11 (GND PTH, 63.0/138.55) on
  GND_FILL_L2 (In1.Cu) got 1 spoke instead of 2. Cause: the new In1.Cu segment of net `Net-(U12-~{SLEEP})`
  (65.075,139.175)-(63.65,137.75), about 1.0 mm from the pad: the router ignores zone fills and thermal spokes
  (`--zone-fills ignore`). That net was not ripped, so its 9 new segments and 3 vias were dropped from the edits
  (`scratchpad/edits_final.json`); the net goes back to its previous state.
- Second try (`scratchpad/handoff_final/handoff.json`): KiCad unrouted **930 -> 746** (161 -> 124 nets); DRC errors
  0 -> 0, warnings 229 -> 229, **no new violation of any severity** (0 new, 0 gone signatures), unconnected items
  499 -> 499 (the kicad-cli list, see section 11); the result reloads in pcbnew (3310 tracks+vias).
  Placement unchanged (no footprint moves), through vias only (all new vias are F.Cu-B.Cu through).
- Written: backup `minimal/rex.kicad_pcb.bak-20261125-0117-pre-blockers` (md5 382cfb6a..., the pre-run board), then
  `minimal/rex.kicad_pcb` = the gated copy (md5 5589f139...). KiCad was not running (stale `~rex.kicad_pcb.lck` and
  `~rex.kicad_pro.lck` from 2026-11-23 21:34 are still there, no KiCad process). `rex.kicad_pro` not touched.
  `kicad_unrouted.py` on the written board: 746.

Open items:
- Thermal spokes: the router should keep zone-net PTH pads' spoke corridors on fill layers clear (or route with
  `--zone-fills obstacle`); today it needs the hand-off gate to catch it.
- `--rip blockers`: the probe can overrun the time limit (one probe took 68 s with a 30 s budget, the run ended at
  637 s): a full-grid search per net is not interruptible. Rounds lose the negotiation history; the last round is
  usually cut short; cap/round lengths were not tuned (one A/B only).
- About 70 failed nets per round have no FreeCopper path: pad clearance (E6), not existing copper.
- The audit uses KiCad's anchor rule, the router's `conn::components` still uses overlap; a net can look connected to
  the router through overlapping copper that KiCad does not count.

## 14. Placement shove: `kopt-rs place` (2026-11-25)

Owner's brief (2026-11-25): lower KiCad unrouted (746, 124 nets, live board md5 5589f139) by moving footprints; top-side
assembly only (U1/U2 stay on the bottom, nothing else goes there), through vias only, connectors / MH1-4 / board-edge
parts / U1, U2, DDR, PHY fixed, decoupling caps not pulled more than ~2-3 mm from their pins; every step exact-legal,
A/B 8 seeds x 600 s `--par 1`, hand-off gate with no new DRC violation of any severity.

### E14: where the 746 are (measured before building anything)

- KiCad connectivity of the live board, zones refilled (`kopt.connectivity.pad_components`, `scratchpad/zcomp.py`):
  **457 of the 746 are zone-net pads with no path to their plane**: GND 354 (U1 78 balls, C 156, R 55, U-other 28,
  Q/J/Y/D/SW/TP 37), +3V3 93 (R 54, C 19, U1 10 ...), +1V5_DDR 10. The +3V3 plane on In3 fills 8395 mm2 but only 4 pads
  reach it. The router selects no zone net (`select_nets` skips them), so no router change touches this part; the
  signal nets hold the other 289.
- `route --diagnose` on the live board (150 s, seed 0, common flags, `scratchpad/p0/diag/diagnose.json`): 114 failed nets,
  `foreign_clearance_kernel` 87, `block_edge_keepout_multi_owner` 27. E5 FreeForeign blockers of the 87: tracks 1105,
  pads 182, vias 182, holes 139. Pad blockers by footprint (nets blocked): **U1 68**, C134 5, U8 4, C149/C64/C135 3,
  about 50 passives with 1-2. No single passive blocks many signal nets; U1 (fixed, bottom BGA) dominates.

Reading: the large, placement-shaped lever is the plane connection of zone-net pads (a via next to the pad, or a part
moved so that one fits), not the signal corridors. Both were built; the fan-out first.

### Implementation (`rust/src/place.rs`, CLI `kopt-rs place`)

- Plane groups (`plane_nets`): per zone net, union-find of its copper components (KiCad anchor-free overlap, as
  `conn::components`) and its filled zone pieces (model `zones[].fills`); a via, pad or track end inside a piece on that
  layer joins them. Main group = the group of the largest piece. Count = groups among pad components - 1. On the live
  board: GND 364 / +3V3 93 / +1V5_DDR 10 against KiCad 354 / 93 / 10.
- Fan-out (`find_fanout`): per group outside the main one, its SMD pads smallest footprint first; through via (net-class
  size) on rings around the pad (r step 0.025 mm, 32 angles, reach `--fanout-reach`), first legal one: `check_via` on
  all layers + edge + keepout, straight stub `check_track` on the pad layer, gap >= clearance to its own pad, centre more
  than VIA_IN_PAD_MM from every other same-net pad (one via per pad), `--thermal-keep` 0.5 mm from through-hole pads of
  other zone nets (spokes on the plane layers), centre inside a main-group fill piece at >= via radius from its edge.
- Join (`--join-reach`): when no via fits, one straight exact-legal track on the pad layer to the nearest plane-connected
  same-net pad or via (main group) within reach.
- Shove (default on): when neither fits and the pad's footprint is movable (`--movable`, default `^(C|R|L|FB|D|TP)\d+$`,
  top side, not locked, no through-hole pad): translations 8 directions x 0.1 .. `--max-move` (1.0 mm), smallest first.
  `settle`: neighbours whose courtyard the moved one hits are pushed by the box MTV (+0.01 mm), repeatedly
  (position-based rigid-body separation); a fixed footprint in the way, or a push past max_move, rejects the step.
  `candidate`: copper attached to a moved footprint follows it (track ends inside a same-net pad, vias inside a pad and
  the track ends on them; arcs only rigidly). `legal`: exact courtyard non-overlap (polygons, same side), courtyard inside
  the board and outside footprint keepouts, every moved pad / dragged track / moved via exact-legal against the moved
  board, signal pads of moved footprints at most `--max-stretch` (1.0 mm) further from their nearest same-net pad. The
  step is kept if the fan-out via then fits.
- Signal shove (`--signal`, before the fan-out): every selected net that does not connect on the static router masks
  (one-net router on a window of its pads + 3 mm, pitch of the full run, `probe(AsRouted, full)`); candidates = movable
  footprints with a pad on the net, then the movable footprints whose pads the FreeMovable path violates (window grid
  built without movable pads, path realised, exact check). A legal step is kept when the net becomes connectable and no
  nearby not-yet-connected net loses its static path.
- Edits: `moves`, `copper_moves` (rigidly moved tracks/vias), `rip_uuids` + `routes` for stretched tracks, `routes` for
  new stubs/vias/joins; applied by `rs_bridge.apply_edits` unchanged. `scripts/ab_test.py --candidate-model --interleave`,
  `scripts/ab_kicad.py` (KiCad unrouted per A/B run on the arm's board).
- Tests (cargo test: 49 pass, 41 before): `plane_groups_count_unconnected_pads`, `fanout_connects_every_group_legally`,
  `fanout_needs_fill_under_the_via`, `join_reaches_plane_connected_neighbour_when_no_via_fits`,
  `shove_moves_a_walled_passive_and_drags_its_track` (no via fits in a box of walls; C1 moves 0.2-0.4 mm right, its SIG
  track's end follows the pad, the result passes `check_new_copper`), `settle_pushes_movable_neighbour_and_stops_at_fixed`,
  `signal_shove_opens_a_gap_blocked_by_a_passive` (a passive closing the only gap in a wall moves <= 0.3 mm, the net
  becomes connectable), `courtyard_overlap_exact`.

### E15: placement alone, KiCad gate (deterministic; no router run)

Each config applied to a copy of the live board with `scripts/handoff.py` (refill, `kicad_unrouted.py`, `kicad-cli pcb drc
--refill-zones --severity-all` compared by signature, reload). "zone" = `place`'s own plane-group count after the run.

| config (`kopt-rs place ...`) | vias | joins | shove fan-outs | moved fps | zone | KiCad unrouted | new DRC |
|---|---|---|---|---|---|---|---|
| live board | - | - | - | - | 467 | 746 | - |
| `--no-shove` (fan-out reach 1.0) | 239 | 0 | 0 | 0 | 228 | 509 | 0 |
| `--no-shove --join-reach 2` | 239 | 34 | 0 | 0 | 197 | 478 | 0 |
| `--join-reach 2` (shove max-move 1.0), pl4 | 241 | 51 | 8 | 8 | 175 | 456 | 0 |
| same, `--max-move 1.5` / `2.0` | 242 / 243 | 51 | 9 / 10 | 9 / 12 | 174 / 173 | not gated | - |
| `--no-shove --join-reach 3` / `5` | 239 | 38 / 40 | 0 | 0 | 193 / 191 | not gated | - |
| `--no-shove --join-reach 3 --fanout-reach 2` / `3` | 250 / 253 | 47 / 44 | 0 | 0 | 173 / 173 | not gated | - |
| **sg2**: `--signal --join-reach 3 --fanout-reach 2` (shove 1.0) | 256 | 67 | 4 | 6 | 152 | **433** | **0** |

- Shove rejects (R/C only, 67 targets that reached the shove): moved pad hits foreign copper 2529, no via after the move
  2193, settle (fixed neighbour) 256, past max_move 241, dragged track 104, moved via 27, courtyard 10. The shove is
  limited by dense foreign routing around the parts, not by courtyards; a larger max_move buys 1-2 connections (above),
  so 1.0 mm stays (decaps move <= 1 mm).
- Signal shove (sg2, 2400 s budget, exhausted): static failures 114 -> 113 (one net, `BOARD_VARIANT_0`, by moving C89
  0.6 mm and C128 0.04 mm). Matches E14: passives are rarely what blocks a signal net.
- sg2 moves: C89 (+0.6, 0), C1 (-0.07, +0.07), C128 (+0.04, 0), R47 (+1.0, 0), C133 (+0.07, +0.07), C156 (0, +0.4) mm.
  Position file of the copy: only U1, U2 on the bottom (490 parts).

### E16: A/B `route --rip blockers` on the placed board (sg2) vs the live board

- baseline: live board model (`scratchpad/p0/model.json`, md5 5589f139 board); candidate: model exported from the gated
  sg2 copy (`scratchpad/sg2/model_k.json`); same frozen binary `scratchpad/bin/kopt-rs-ab14` (md5 95676810...), common
  flags + `--rip blockers`; 8 seeds, 600 s, `--par 1`, arms interleaved per seed (`--interleave`); failed runs 0.
  Machine not idle: an unrelated nix aarch64 build kept the load at about 20-25 on 20 cores during the whole run; the
  interleaving puts it on both arms alike. A first A/B with the pl4 placement was stopped after 3 runs, when sg2 gated better.
- KiCad unrouted per run: `scripts/ab_kicad.py` (edits applied to the arm's board, zones refilled). Raw: `scratchpad/ab_place2/ab.json`.

| metric | median base | median cand | rank-biserial r | p |
|---|---|---|---|---|
| unrouted (router, signal nets) | 281.0 | 278.5 | -1.000 | 0.0004 |
| via_violations | 0 | 0 | 0 | 1.000 |
| vias | 377.0 | 381.5 | +1.000 | 0.0007 |
| skew | 52.99 | 52.99 | 0 | 1.000 |
| length | 4323.8 | 4362.4 | +1.000 | 0.0008 |
| **kicad_unrouted** | **738** | **422.5** | -1.000 | 0.0004 |

Per seed, cand router / KiCad: 279/423, 278/422, 278/422, 279/423, 279/423, 275/419, 277/421, 279/423 (base 281/738 on
every seed: the live board is already converged under `--rip blockers`). Verdict: **ACCEPT**. The fan-out copper does
not hurt the signal routing. The router does about 2.5 connections better on the placed board (the moved parts), at
+4.5 vias and +39 mm of track (median).

### E17: hand-off

- Two stages: the sg2 placement edits on a copy of the live board (E15 gate: 746 -> 433, 0 new violations), then the
  routing edits of candidate seed 5 (the best: KiCad 419) on that copy (`scripts/handoff.py --board sg2/gate/rex.kicad_pcb`):
  433 -> **419**, 0 new violations, reload OK (4021 tracks + vias). Direct comparison of the live board and the final
  DRC (`scripts/drc_diff.py`): warnings 229 -> 229, errors 0 -> 0, **0 new and 0 gone signatures, any severity**
  (courtyard, silk and starved_thermal included). Unconnected items in the DRC list: 499 (capped) -> 419. All 783 vias are
  through vias. Position file (`kicad-cli pcb export pos`): 490 parts, only U1 and U2 on the bottom.
- Written: backup `minimal/rex.kicad_pcb.bak-20261125-0556-pre-place` (md5 5589f139), then `minimal/rex.kicad_pcb` = the
  gated copy (md5 d83a5c47). `rex.kicad_pro` not touched. `kicad_unrouted.py` on the written board: **419** (114 nets).
- Moved footprints (all top side, passives): C89 0.6 mm, R47 1.0 mm, C156 0.4 mm, C1 0.1 mm, C133 0.1 mm, C128 0.04 mm.

Remaining 419: zone nets 144 (GND 113, +3V3 28, +1V5_DDR 3) and signal nets 275. The zone groups with no fan-out: C 58,
U1 balls 54, other ICs 17, connectors 8, R 6, Q 3, Y 1. Around them, the spots a via needs are taken by foreign routed
copper (shove rejects: the moved pad hits foreign copper, or there is still no via spot). U1 is a bottom BGA whose
escape vias fill the dogbone spots. Signal nets: U1 (fixed) is the blocker of 68 of 87 nets (E14), and the signal shove
won 1 net in 40 min.
Next levers, not built: plane fan-out with a small maze search instead of a straight stub; fan-out that may rip foreign
signal copper and hand those nets to `--rip blockers`; zone nets as router targets.

## 15. Region rules, plane fan-out v2, repeatable search (2026-11-25)

Plan (owner, 2026-11-25): (0) measure, (1) region rules in `route`, (2) plane fan-out v2 in `place`, (3) fan-out with rip,
(4) repeatable search in `route_blockers`, (5) correctness gaps (thermal spokes, anchor rule), (6) U1 escape pre-pass only
if step 1 leaves U1-blocked nets, (7) hand-off. Board: live `minimal/rex.kicad_pcb` md5 d83a5c47 (KiCad unrouted 419,
114 nets: 275 signal connections in 111 nets, 144 zone-net groups). Constraints: through vias only, only U1/U2 on the
bottom, net-class values untouched, no commits. The number that counts is KiCad unrouted after refill. Raw evidence per
entry: `archive/E<n>/`.

Hypothesis (lesson 5): `kopt.toml` has a `bga-fanout` region for U1/U2 (width 0.076, via 0.35/0.15, `vip = true`), but
`route` and `place` took one width and one via per net from the net class and were never given the config (`route` was
run without `--config`; `place` used `Config::default()`). Class Default is 0.254 / via 0.889/0.635: such a via needs
0.5175 mm from hole centre to foreign copper edge (0.3175 + hole clearance 0.2), a pocket centre between four 0.35 mm
balls at 0.8 mm pitch has 0.391 mm, so no Default via fits inside U1.

### E18 (step 0, measured 2026-11-25): `kopt-rs diagnose-regions`, nothing changed

Command (150 s in total, deterministic, no routing):
`kopt-rs diagnose-regions --model <live model.json> --config minimal/kopt.toml --out step0.json`
(defaults: layers F.Cu,In1.Cu,In4.Cu,B.Cu; `--region-alt 0.4,0.2`; `--alt-vias "0.6,0.3;0.4,0.2"`; `--fanout-reach 2`;
`--maze-cap 3`). Code: `route/diagnose.rs` `region_report`, `Router::probe_exact`, `Router::flood`; `place.rs`
`fanout_report`. Raw: `archive/E18/step0.json` (per net and per group), `step0.txt` (counts).

Signal nets. Method: every selected net that is not connected on the board, alone on the static masks (window search,
then the whole grid). A net that fails gets (a) a flood from each terminal component on the class masks (a component
whose flood stays under 20000 cells is walled in; "in region" = one of its cells lies in the `bga-fanout` rectangles),
(b) the same one-net probe on a grid built with the region rules (region width / via inside the region, see step 1),
realised and checked with `check_new_copper` + the per-pad via cap, up to 6 tries with forbid feedback, (c) the same
with 0.4/0.2 as the region via.

| | nets | connections |
|---|---|---|
| not connected on the board | 111 | 275 |
| connects alone with the class rules (exact-legal) | 1 | 2 |
| fails with the class rules | 110 | 273 |
| of those: a walled-in terminal inside `bga-fanout` | 88 | 206 |
| of those: walled-in terminal outside the region | 22 | 67 |
| **connects exact-legal with the region rules (0.076, via 0.35/0.15)** | **71** | **155** |
| connects exact-legal with region via 0.4/0.2 | 71 | 155 |
| terminal in the region, no path even with the region rules | 17 | 51 |

- All 110 failing nets are 0.254 / 0.889-0.635 classes (Default 72, SD_CARD 6, RGMII_TXD 5, RGMII_RXD 5, JTAG 4, ...).
- All 71 are nets with a walled-in terminal in the region; the first path found was exact-legal for each.
  Region vias used per net: 0 (11 nets), 1 (24), 2 (21), 3 (10), 4 (4), 7 (1).
- The 17 that still fail: +1V1_VDDSOC_CAP, BOOT_CFG03/13/26/29/30, RGMII_INT, RGMII_RXD0-3, RGMII_RXDV, RGMII_TXD0-2,
  RGMII_TXEN, USB0_N (their other end is also walled in, or the ball's own pocket and channels are taken).
- One net at a time: an upper bound. The nets compete for channels and pockets in the real run.

Zone-net pads. Method: `place::plane_nets` groups (152; 8 of them hold only through-hole pads, J4.SH x4, J5.SH x3,
J10.3, which KiCad connects through the plane itself: 152 - 8 = 144 = KiCad's count: GND 113, +3V3 28, +1V5_DDR 3).
Per group and method, judged alone on the board as it is: straight stub + via (`stub_*`), maze stub on the pad layer
(grid search on a window, <= 3 mm, to a via site or to plane-connected same-net copper; `maze_*`), via in pad (`vip_*`),
and the same finders with every selected net's tracks and vias removed (`rip_*`, with the foreign nets the result hits).
Via: `region` = 0.35/0.15 with 0.076 stub for pads in `bga-fanout`; outside: `class` (0.889/0.635), 0.6/0.3, 0.4/0.2.

Groups by kind: in the region 106 (GND U1/U2 balls 45, GND caps tied to balls 39, +3V3 caps 11, +3V3 balls 10,
+1V5_DDR 1); outside 38 SMD (other ICs 16, C 7, R 6, J 4, Q 3, Y 1, SW 1) + the 8 through-hole groups.

Cascade (first method that works), plan order: region via -> maze -> via in pad; outside the region class via -> maze ->
via in pad (0.4/0.2) -> rip:

| | region (106) | outside (38 + 8 TH) |
|---|---|---|
| straight stub + via | 92 | 6 |
| maze stub | 9 | 3 |
| via in pad | 2 | 15 |
| only after ripping foreign nets (1 / 2 / 3+ nets) | 2 / 0 / 0 | 1 / 7 / 4 |
| none | 1 (C172.1) | 2 (R59.2, U11.10) + 8 TH (already connected in KiCad) |

- With smaller vias outside the region tried before a via in pad (0.6/0.3, then 0.4/0.2): stub 6 + 7 + 5, maze 3 + 1,
  via in pad 8, rip 7, none 1 + 8 TH. So a smaller via replaces 7 of the 15 via-in-pad cases and 5 of the 12 rip cases.
- With 0.4/0.2 as the region via: stub 84, maze 15, via in pad 2, rip 4, none 1: the same total as 0.35/0.15, 8 groups
  move from a straight stub to a maze stub.
- Independent counts (each method alone): stub_region 92, maze_region 101, vip_region 25, stub_class 6, maze_class 9,
  stub 0.6 14, stub 0.4 22, vip 0.4 23, rip_class 34.
- Judged per group: two groups can want the same site; the counts are upper bounds.
- The 6 `stub_class` groups are pads the old fan-out never tried: footprints with several pads of the same number
  (J7.SH x3, J9.MP, SW1.2) were looked up by number, so only the first one was tried (fixed in step 2), and R186.2.

Verdict: **lesson 5 confirmed.** With the region rules 155 of 275 signal connections become connectable one at a time
(0 with the class rules besides 2), and 92 + 9 + 2 = 103 of 106 region groups get a plane via (0 with the class via).
Order of work from the counts: step 1 (up to 155 connections), step 2 (up to 103 + 24 = 127 of 144 groups; 129 with
smaller vias outside the region), step 3 (rip: 14 groups at most by the plan cascade, 9 with smaller vias). The safer
0.4/0.2 region via loses nothing in these counts.

### Implementation of steps 1 and 2

Step 1, region rules in `route` (active whenever `--config` names a kopt.toml with `[[rules.region]]`; without it the
router is unchanged: seed 0, 3 iterations on the live model gives the same routes as the frozen E16 binary):
- `rules.rs` / `config.rs`: regions parse `via = [d, drill]`, `vip`, `escape_layers`; `Rules::via_at` next to `width_at`
  (both never below the board minimums), `region_rects`, `regions_of(net)`.
- `grid.rs`: per routing class three cell maps: `areg` (cell in a region with a width, per layer), `breg` (`areg` eroded
  by one cell), `vreg` (cell in a region with a via). Obstacle kernel of a track cell: region width where `breg` is set
  (every step at such a cell is narrow), else the class width; via footprint and via mask: the region via where `vreg`
  is set. The pitch stays that of the classes (0.095 mm on rex).
- `general.rs` `realise`: a step between two cells of the same region gets the region width, any other step the class
  width, so a path is split where it leaves the region (neck-down within one cell of the border); a layer change at a
  `vreg` cell is a region-size via. `check_new_copper` already checks every segment and via with its own size.
- Conflicts between new nets (`pathfinder.rs` `KSel`): narrow cells and region vias use region kernels (track-track,
  via-track, via-via from the region width / via and the worst class clearance); a pair with one wide member needs the
  global kernel. Both sides see such a pair: wide occupancy is kept separately (`occ_tw`, `occ_vw`) and counted in
  the ring between the two kernels, and narrow copper adds an extra pressure field (`press_xt`, `press_xv`) that only
  wide searchers pay. Without this the wide net had a conflict it could not see in its cost (first smoke run:
  conflicts stuck at 55 nets).
- `route()`: a net that found no path is not searched again in that call (static masks, forbid cells only grow): an
  iteration on rex went from about 60 s to about 5 s after the first.
- `obstacles.rs` `hole_conflicts`: hole-to-hole now also holds between holes of one net (only the item's own hole is
  exempt). Found by the step-2 gate: 4 new `hole_to_hole` errors, new GND vias on existing GND vias.
- Tests: `region_width_and_via_from_config`, `net_between_balls_routes_only_with_the_region` (0.3 mm class track
  between 0.35 mm balls at 0.8 mm: no route; with the region: narrow inside, wide outside, joint within one cell of
  the border, exact-legal, connected), `region_via_fits_a_pocket_and_adjacent_pockets_do_not_conflict`,
  `narrow_and_wide_copper_see_each_other`, `hole_to_hole_holds_within_one_net`, `step0_counts_on_a_synthetic_bga`.

Step 2, plane fan-out v2 in `place` (`--config kopt.toml --assign [--maze-cap MM] [--fanout-vias "d,dr;..."]
[--vip-refs REGEX --vip-via d,dr]`):
- Candidates per unconnected group and pad (`group_cands`): in a region the region via and width (up to 6 straight
  stubs with vias >= 0.25 mm apart, a maze stub when no straight one fits, a via in the pad when the region has
  `vip = true`); outside the class via, then the `--fanout-vias` sizes, then a via in the pad for `--vip-refs`
  footprints on the top side. Cost = stub length + 1 (maze) + 2 per smaller via step, 5 (via in pad in a region),
  20 (via in pad outside).
- Maze stub (`find_maze`): one-net grid on a window around the pad (pad layer only, pitch 0.05 mm, the router's mask
  builder with the stub width and via as the net's class), Dijkstra from the pad, at most `--maze-cap` mm; the first
  cell where a fan-out via passes every check, or that lies on plane-connected copper of the same net (a join), ends
  it; the path is realised as merged segments and exact-checked.
- Assignment (`assign_rounds`, `assign_min_cost`): candidate vias of all groups are clustered into slots (two vias
  that cannot coexist share a slot); groups are matched to slots by min-cost flow (most groups first, then lowest
  cost); each match is re-checked exactly on the board with the earlier commits and committed. Rounds repeat until one
  commits nothing: a group that lost its spot sees the new copper next round and can join a same-net via there.
- Pads are found by reference, number and position (`group_pads`): J7.SH and similar pads with one number were never
  tried before.
- Tests: `min_cost_assignment_prefers_more_groups_then_lower_cost`, `maze_stub_reaches_a_site_a_straight_stub_cannot`
  (L-shaped corridor; cap 3 mm leaves it unconnected), `via_in_pad_in_a_region_when_no_pocket_is_free`,
  `assignment_connects_both_where_first_fit_blocks_one`, `pads_with_one_number_are_all_tried`.

### E20: step 2, fan-out v2 on the live board, KiCad gate (deterministic; no router run, no A/B)

Each config: `kopt-rs place --model <live model> --config kopt.toml --assign --fanout-reach 2 --no-shove ...`, edits
applied to a copy with `scripts/handoff.py` (refill, KiCad unrouted, DRC `--severity-all` by signature, reload).
Run time 21-52 s. Raw: `archive/E20/<config>/` (report, edits, handoff.json, KiCad per-net counts).

| config | new vias / segs | region: stub / maze+join / via in pad | outside: class stub / maze+join / small via / via in pad | KiCad unrouted | new DRC |
|---|---|---|---|---|---|
| live board | - | - | - | 419 | - |
| p1: `--maze-cap 3 --vip-refs '^C\d+$'` (plan order), before the hole fix | 104 / 176 | 80 / 14 / 8 | 6 / 5 / 0 / 3 | 302 | **4** `hole_to_hole` |
| p1b: same, hole-to-hole within a net checked | 102 / 190 | 79 / 15 / 8 | 5 / 6 / 0 / 3 | 302 | 0 |
| p2: p1b + `--fanout-vias "0.6,0.3;0.4,0.2"` | 112 / 204 | 79 / 15 / 8 | 5 / 7 / 12 / 1 | 291 | 0 |
| p3: p2 with the old join (reach 3) and shove passes after it | 112 / 204 | as p2 | as p2 | 291 | 0 |
| p4: p1b with 0.4/0.2 as the region via (config copy) | 86 / 211 | 61 / 28 / 10 | 5 / 6 / 0 / 3 | 306 | 0 |
| **p5**: p2 with `--maze-cap 5` | 113 / 230 | 79 / 17 / 8 | 5 / 9 / 12 / 1 | **287** | **0** |

- Zone groups left in KiCad: live 144 (GND 113, +3V3 28, +1V5_DDR 3); p1b 27; p2 16; p5 **12** (GND 7, +3V3 3,
  +1V5_DDR 2). Signal connections unchanged at 275 in every config.
- Step 0 predicted 127 groups for the plan cascade (independent per group); p1b connects 117. With smaller vias
  outside the region the prediction was 129; p2 connects 128, p5 (longer maze stubs) 132.
- Smaller vias outside the region (0.6/0.3, then 0.4/0.2; net classes untouched, both above the board minimum
  0.35/0.15) win 11 connections and replace 2 of the 3 via-in-pad cases on capacitors outside the region. This is a
  choice beyond the plan text (which names the region via and via in pad); it was decided by the gate: 291 vs 302.
- 0.4/0.2 as the region via (p4) loses 4 connections against 0.35/0.15 (306 vs 302): step 0 judged every group alone
  and saw no loss; in the assignment the larger via costs pockets. 0.35/0.15 stays (it is the size of the 163 vias
  already on the board).
- Via in pad in p5: 8 with the region via (U1.G14, U1.H8 and six pads of C100, C146, C147, C154, C166, top-side caps
  inside the U1 rectangle) and one 0.4/0.2 on C178.2 (top side, outside the region). All through vias; they need the
  filled and capped option.
- Maze and join stubs in p5: 26, median 1.9 mm, longest 4.3 mm.
- The shove and old join passes add nothing after v2 (p3 = p2).
- The 12 groups left in p5: 11 have a site only under foreign signal copper (1 net to rip: U13.30, R46.2, C97.2, U11.21;
  2 nets: R195.2, U11.8, U11.22, U11.29, U11.33; 3 nets: U11.10, C190.2), R59.2 has none. That sizes step 3.

Order of the two tools (one seed, KiCad counts): fan-out v2 on the board after a region-rules route run (seed 0, KiCad
255: 111 signal + 144 zone) leaves 35 zone groups (255 -> 146, `archive/E20/y1`), against 12 when the fan-out runs
first: signal copper takes the pockets the plane vias need.

### Implementation of steps 3, 4 and 5

Step 3, fan-out with rip (`place --assign --rip-fanout N`, `place.rs` `rip_rounds`): for the groups the assignment
leaves, the same candidate finders run on the obstacles without the selected signal nets' tracks and vias
(`free_obstacles`); `foreign_hits` lists the nets a candidate violates on the real board. The candidate with the
fewest nets (at most N), then the lowest cost, is taken, one group per pass: those nets lose all their unlocked tracks
and vias (emitted as `rip_uuids`; `Placer::edits` now lists copper of the input that is gone), the new copper is
re-checked exactly on the board without them and committed; an assignment round follows for sites the rip opened.
The ripped nets are ordinary unconnected nets for the next `route` run. `scripts/pipeline.py` chains `place` and
`route` stages on copies and keeps a stage only when KiCad's count drops (`--keep-if-drops`).
`--rip-max-pads N` leaves nets with more pads alone (a rail costs more connections than a group gains). A stage
written `place+:` / `route+:` in `pipeline.py` is judged together with the stages up to the next one without `+`.
Also for the staging experiments: `--fanout-scope all|outside|region`, `--region-vip-only`.
Tests: `fanout_with_rip_takes_a_site_under_foreign_signal_copper`, `scope_and_region_vip_only_limit_what_the_fanout_takes`.

Step 4, repeatable search in `route_blockers`:
- `--blocker-first-iters N --blocker-round-iters N`: a round ends after N iterations (`RouteOpts::round_iters`), not
  after seconds; in this mode every failed net is probed (no probe budget) and the finishing round always runs. Only
  the run's time limit still depends on the clock.
- `pathfinder.rs` `Params::deadline` / `State::aborted`: a search checks its deadline every 4096 expansions and gives
  up with "aborted", which is not "no path". `route_adopt` sets the run's time limit as the deadline of every search
  and the probe budget as the deadline of each probe search, so a probe can no longer overrun by a full-grid search
  (E13: 68 s with a 30 s budget).
- `--blocker-keep none|hist|state`: `Router::snapshot` / `Router::adopt`. `hist`: the next round's router starts with
  the congestion history of the previous round (history always carries on, also from a rejected round). `state`: it
  also takes the routed paths of the last accepted round for every net it does not rip, so its first iteration routes
  only the unblocked, the ripped and the unrouted nets. The masks are rebuilt per round (the ripped copper is gone
  from them), which costs about 1 s on rex.
- Tests: `same_seed_same_result_with_iteration_rounds` (two runs per keep mode, the second next to a busy thread:
  identical routes, rips and round logs), `a_round_ends_after_its_iterations_and_state_is_adopted`,
  `search_stops_at_its_deadline`.

Step 5, correctness gaps:
- Thermal spokes (`obstacles.rs` `spoke_items`, always on when the model has the thermal fields): `kopt/model.py` now
  exports `zones[].thermal_gap / thermal_width / pad_connection` and `pads[].spoke_angle / zone_conn`. For every
  through-hole pad of a zone net with a thermal connection, on every fill layer of that zone, each live spoke (its
  outer end, pad half size + gap + spoke width from the centre, lies in a fill polygon) is an obstacle of the zone's
  net: a segment as wide as the spoke, with the zone clearance. Foreign tracks and vias (router and `place`) keep
  clear of it, so the fill keeps the spoke. Not an item for connectivity (`conn::components` skips it).
- `conn::components` joins items by KiCad's anchor rule (`conn::touches`, the rule of `audit.rs`): an anchor of one
  item (track end, via or pad position) lies in the other's copper; a fill joins a track ending in it and any pad or
  via overlapping it. Two tracks that only cross are no longer one component for the router, `place` and the
  checkpoint re-score.
- Tests: `thermal_spokes_of_zone_pads_are_obstacles`, `components_follow_the_anchor_rule`.

Two router changes found while measuring step 4 (not in the plan; both measured before they were used):
- Pockets (`Router::pockets`, `flood_set`): each terminal component of a net is flooded on the net's masks (every
  move the search allows) with a cap of 4000 cells. A flood that ends below the cap is a walled-in area; components
  in different areas have no path. `route_net` then fails without a search. Before, each such net cost a full-grid
  search (about 1.2 s on rex) in every iteration and every round: 39 nets, 60 s of the first iteration of each round.
  The routes are unchanged (live model, no regions, 3 iterations: identical to the frozen E16 binary, 4.7 s -> 1.05 s).
- `route --partial` (default off): a net with a walled-in terminal used to be all or nothing, although KiCad counts
  every connection. With `--partial` the components of each area are joined among themselves; the net is routed with
  `missing[n]` connections left open, which the unrouted count of the run includes, and it stays on the probe list of
  `--rip blockers`. Tests: `walled_terminal_is_found_without_a_search_and_partial_routes_the_rest`,
  `route_counts_the_open_connection_of_a_partial_net`.
- `--blocker-skip-dead`: a net with no path in a round is not searched in the next one unless one of the nets on its
  FreeCopper path, or the net itself, is ripped in between. Test: `skip_dead_still_routes_the_net_whose_blocker_is_ripped`.
- `route --complete` (default off), the completion pass of the legalizer (`Router::complete`): after the conflict
  legalizer has chosen the nets it keeps, every routed net it drops is taken off the board and routed once more with
  the kept nets' copper as walls (`Params::hard`: a cell or via inside their conflict kernels is not entered, the
  net's own terminals excepted; window search only, 40 cells or half the extent as margin). A net that finds a path is
  kept as well; one that does not gets its old path back, so the negotiation goes on unchanged for it.
  Test: `completion_routes_the_dropped_net_around_the_kept_one`.
- The `iter` log line now says where the overused cells are (`over_by`: layer, `/region` for narrow region copper).

### E19: step 1, A/B region rules (`--config kopt.toml`) vs the current `--rip blockers`

- baseline: common flags (`--layers F.Cu,In1.Cu,In4.Cu,B.Cu --via-cost 5 --iterations 35 --pres-fac 0.303 --pres-growth 3
  --hist-fac 0.4066 --bend-cost 0.3 --legalizer mis --rip blockers --rank unrouted,via_violations,drc,vias,skew,bends,length,area`);
  candidate: the same + `--config minimal/kopt.toml` (the `bga-fanout` region). The explicit `--rank` keeps the
  rank order equal in both arms (kopt.toml has its own `[rank]`).
- one frozen binary `kopt-rs-ab19` (step-1 code, hole-to-hole fix; no pockets, no step 4/5 code), live board model,
  8 seeds, 600 s, `--par 1`, arms interleaved, KiCad unrouted per run on a copy of the live board
  (`ab_test.py --kicad-base`), load gate `--max-load 4` (waited 800 s in total; load at each start 2.0 - 4.0).
- raw: `archive/E19/ab.json`; the two smoke runs before it: `archive/E19/smoke_r1`, `smoke_r2`.

| metric | median base | median cand (region rules) | rank-biserial r | p |
|---|---|---|---|---|
| unrouted (router, signal nets) | 273.0 | 128.5 | -1.000 | 0.0007 |
| via_violations | 0 | 0 | 0 | 1.000 |
| vias | 402.0 | 649.5 | +1.000 | 0.0009 |
| skew | 52.99 | 42.78 | -0.875 | 0.0012 |
| length | 4459.6 | 6624.3 | +1.000 | 0.0009 |
| **kicad_unrouted** | **417** | **272.5** | -1.000 | 0.0007 |

Per seed 0-7, router / KiCad: base 273/417, 268/412, 273/417, 273/417, 273/417, 273/417, 273/417, 260/404;
cand 113/257, 129/273, 131/275, 135/279, 114/258, 128/272, 114/258, 166/310. Failed runs: 0.
Verdict (KiCad count significantly lower, via_violations not higher): **ACCEPT**. Every candidate seed is below every
baseline seed. The live board is converged without the region (2 to 15 connections per run); with it the router
connects about 145 more.

Caveat, candidate seed 7: during that run the machine's load went to 150 - 211 (snapd and disk writeback, not this
work; the gate checks the load only before a run starts). Its 166/310 is the worst candidate value. The seed was run
again at normal load: see the rerun line below.

### E21: order of the tools, partial routing, completion pass, staged pipeline (scouting, one seed each)

Single runs, seed 0, 600 s per route stage, KiCad counts after refill; the differences between single runs of the
same seed are large (three runs of the plain region config, seed 0: 111, 126, 136 router unrouted, depending on how
many iterations fit a time-based round), so only large effects count here. Raw: `archive/E21/`, `archive/E22/`.

Where the signal failures are after a region-rules run (`diagnose-regions` on the routed board of smoke run r2,
router 111, `archive/E21/diagnose_after_region_route.json`): 47 nets / 111 connections unconnected; 25 nets / 44
connections have a walled-in terminal in `bga-fanout` (8 nets / 12 connections connect alone with the region rules and
were lost in the negotiation, 17 nets / 32 connections have no path); 22 nets / 67 connections are walled in outside
the region: 16 of them at U8 (QFN-64, 0.4 mm pitch: +2V5_ETH_DVDDH 20 connections, +1V2_ETH_DVDDL 14,
+1V2_ETH_AVDDL 9, MDI pairs), the rest at U11 / U13 (QFN-32).

Three findings behind the numbers below:
1. All or nothing. A net with one walled-in terminal was dropped whole. `--partial` on the live model with the class
   rules alone, 3 iterations, 30 s: router 273 -> 171, **KiCad 419 -> 315** (`archive/E21/partial_smoke_edits.json`).
2. The negotiation does not converge with the region nets: about 74 of 90 routed nets stay in conflict, one conflict
   graph component of 66 - 74 nets, 190 edges, the greedy legalizer keeps 46 (`archive/E21/dg/diagnose.json`).
   60 % of the overused cells are narrow copper on B.Cu inside the region (`over_by`, `progress_w2.jsonl`: 919 of
   1493 at iteration 7). A sweep of `pres_growth` 1.3 - 3 x `hist_fac` 0.4 - 3 (12 configs, 300 s, no blockers)
   gives 112 - 147 with no pattern (`sweep.json`): not a parameter problem. The completion pass (`--complete`)
   routes the dropped nets around the kept ones: 8 iterations, seed 0: unrouted 125 -> 100, legal nets 46 -> 58.
3. Signal copper and plane vias compete for the U1 pockets. Fan-out v2 first, then route: 163 signal + 12 zone = 175.
   Route first, then fan-out v2: 111 + 35 = 146 (E20); with `--partial --complete`: 95 + 46 = 141.

| pipeline (seed 0) | signal | zone groups | KiCad unrouted |
|---|---|---|---|
| X: fan-out v2 (p5), route (region rules) | 163 | 12 | 175 |
| Y: route (region rules), fan-out v2 | 111 | 35 | 146 |
| Y with `--partial --complete`, iteration rounds, state kept (M2) | 95 | 46 | 141 |
| **Z**: fan-out stage A (`--region-vip-only`: via in pad in the region, all methods outside: 419 -> 368), route (as M2), fan-out v2 | 103 | 24 | **127** |
| Z + fan-out with rip (1 net per group, 16 groups, 16 nets ripped: 127 -> 230), route seed 0, fan-out | 90 | 5 | **95** |
| + route seed 1 | 72 | 5 | 77 |
| + fan-out with rip (nothing left to rip under 4 pads), route seed 2, fan-out | 67 | 4 | **71** |

- Stage A takes no pocket or channel from the signal escape (25 vias in pads in the region, 27 groups outside it).
- The fan-out with rip pays: its 16 ripped nets (rails among them: +VIN, +5V_LDO1, +1V375) cost 103 connections,
  the route run after it put them back and ended 32 below where it started (127 -> 95). Judged as one group
  (`place+` / `route+` in `pipeline.py`), kept because the count dropped.
- Every further route stage on the routed board still gains (95 -> 77 -> 72): each run is a new set of blocker
  rounds on top of what is there.
- The 95 board passes every hand-off gate (`archive/E21/pz2/final_gate.json`: 0 new DRC violations of any
  severity, reload, only U1/U2 on the bottom, 1189 vias all through, no footprint moved).
- A crash found here: a net that was both unblocked and ripped came twice in the `first` list and the completion
  pass took its saved path twice (`Option::unwrap` on `None`); the list is now deduplicated (test extended).

Round settings (step 4), seed 0, live board, router unrouted / KiCad (zone 144 untouched), `archive/E22/`:

| run | flags (besides region rules) | router | KiCad |
|---|---|---|---|
| T0 | time rounds 150/110 s (step-1 code + steps 4-5 code, no pockets) | 111 | 255 |
| I1 | iteration rounds 14/10, keep none | 136 | 280 |
| L0 | time rounds, with pockets | 126 | 270 |
| L1 | `--partial`, time rounds | 125 | 269 |
| L3 | `--partial`, iteration rounds 14/10, keep state, skip-dead | 114 | 258 |
| M1 | `--partial --complete`, time rounds | 100 | 244 |
| M2 | `--partial --complete`, iteration 14/10, keep state, skip-dead | 95 | 239 |
| M3 | as M2 with rounds 8/5 | 98 | 242 |
| M4 | as M3 with `--blocker-cap 16` | 100 | 244 |

- With `--partial --complete` round 0 already gives 99 - 100; a time-based rip round with a fresh router does not get
  back there in 110 s (M1: rounds 1-3 gave 130, 159, 122, all rejected). With the state kept a round continues from
  the accepted paths (M2: 99 -> 95).
- An iteration with the completion pass takes 15 - 25 s (10 s of it the pass), so 14 + 10 iterations per round leave
  two to three rounds in 600 s.
Rerun of candidate seed 7 (same binary, flags and model, load 3.9 at the start, 2.1 at the end;
`archive/E19/cand_s7_rerun/`): router 113, **KiCad 257** (166 / 310 under the load spike). With it the candidate
arm is 257, 273, 275, 279, 258, 272, 258, 257 (median 265; router median 121). The verdict does not depend on it.
`ab_test.py` now runs a seed again when the load at its end is above 3 x `--max-load` and keeps both records.

### E23: step 5, correctness gaps (deterministic: tests and gates, no A/B)

- Thermal spokes. The board has 16 through-hole pads on a zone net (all GND): J4.SH x4, J5.SH x4 (spoke angle 90),
  J10.3, U12.11 x3 (45), and MH1-4 with a solid connection (no spokes). A fresh model export
  (`live2/model.json`, the thermal fields are the only change) gives **137 spoke obstacles** (12 pads x 3 GND fill
  layers x up to 4 spokes; 7 spokes are already dead in the fill). U12.11 is the pad whose spoke the hand-off of E13
  lost (`starved_thermal`, one routed net had to be dropped).
- Same routes with and without the two changes where nothing depends on them: live model, class rules, seed 0,
  3 iterations: identical to the frozen E16 binary with the old model and with the new one (spokes + anchor rule on).
- Anchor rule. The router's count of missing connections on the live board is 275 in 111 nets, KiCad's count of the
  signal nets is 275: equal before and after (this board has no crossing-only joins left; the first prune attempt of
  E7 is the case it guards against).
- Gates: every board gated after the change (fan-out stages and the pipeline boards of E21, among them the 95 board
  with 6023 tracks) has 0 new DRC violations of any severity, so no `starved_thermal`, and no net had to be dropped.

### E24: measurement only, a neck-down region at U8 / U11 / U13 (not applied)

After E21 the largest group of walled-in nets outside `bga-fanout` sits at the QFNs (U8: QFN-64, 0.4 mm pitch, 0.2 mm
pads; U11, U13: QFN-32, 0.5 mm pitch). The same step-0 measurement with one more region in a copy of the config
(`archive/E24/kopt_u8.toml`: `footprints = "U8|U11|U13"`, margin 1.0, width 0.15, via 0.4/0.2), live model:

| one net at a time, exact-legal | nets | connections |
|---|---|---|
| `bga-fanout` only (E18) | 71 | 155 |
| `bga-fanout` + `ic-fanout` | 85 | 194 |

Up to 39 more connections (14 nets), an upper bound as in E18. Not used: it changes the track width at three more
parts (rails and the MDI pairs of the PHY among them), which the plan did not cover; it is the owner's call.
Raw: `archive/E24/diagnose_with_ic_region.json`.

Continuation of the Z lineage (`archive/E21/pz3b`, `pz4b`; every stage kept only when KiCad's count dropped):
route seed 3: 71 -> 66; route seed 4: 66 -> 58; fan-out with rip (nets of at most 4 pads) + route seed 5: 58, dropped;
route seed 6: 58, dropped; no fan-out stage after 71 changed the count. The last route stages end by themselves after
2 - 7 minutes (every rip the probe proposes has been tried). **58** = 54 signal connections + 4 zone groups, 50 nets.
All hand-off gates pass on this board (`archive/E21/pz4b/final_gate.json`): 0 new DRC violations of any severity
(229 warnings before and after, same signatures), reload, position file with only U1 and U2 on the bottom (490 parts),
1283 vias all through (465 of 0.35/0.15, 745 of 0.889/0.635, 60 of 0.4/0.2, 13 of 0.6/0.3), no footprint moved.
What is left (`kicad_per_net.json`): 31 nets / 38 connections at U8 (RGMII, MDI pairs, LEDs, the three ETH rails;
11 of these nets also end at U1), 9 nets / 9 connections at U11 / U13 (the walled-in group of E24), 7 nets / 7
connections between U1 and other parts (BOOT_CFG11/12/14, UART3_TXD, CSPI3_MOSI, CSPI3_CLK_R, RGMII_RXCLK), and
4 zone groups (+3V3 2, GND 1, +1V5_DDR 1).

### E25: step 6, U1 escape pre-pass: not built as a min-cost-flow; the completion pass took its place

Trigger (plan: only if step 1's diagnose data leaves U1-blocked nets): it does. After a region-rules run 25 nets / 44
connections still have a walled-in terminal in `bga-fanout` (E21): 17 nets / 32 connections with no path on the static
masks (existing copper in the way: a matter for the rip rounds, an escape order cannot open them) and 8 nets / 12
connections that connect alone and lose in the negotiation. The conflicts sit where an escape pre-pass would work:
60 % of the overused cells are narrow copper on B.Cu in the region (E21).
What was built instead: the completion pass (`--complete`), which routes each net the legalizer dropped around the
kept ones with their copper as walls. It needs no slot model of the ball field and also works outside it. Measured:
8 iterations, seed 0, 125 -> 100 unrouted (E21); A/B in E22.
Why no min-cost-flow assignment of balls to boundary slots: at most 12 connections were its own (the 8 nets), and the
final lineage (E21) ends with 54 signal connections, 47 of them in nets at U8 / U11 / U13 and 7 in nets that only
involve U1; the U1 part is no longer what limits the count. Not verified: how many of those last U1 connections a flow assignment would add.

Nets that got worse (58 board against the live board, KiCad per net): 75 of the 114 nets with open connections are
now complete; **11 nets that were complete on the live board now miss one connection each**: RGMII_RXCLK,
RGMII_R_RXCLK, RGMII_TXD3, P1_TRXD_P, P2_TRXC_P, SW_LED1_0, SW_LED2_0 (all at U8), UGATE1_3V3, LGATE1_3V3, +5V_PVCC1
(U11), Net-(U13-ILIM2). They were ripped (rip rounds or the fan-out with rip) and not completely routed again.
`kopt-rs restore` (new: a net with more open connections than on a reference board gets its reference copper back
when that is still exact-legal; test `a_ripped_net_gets_its_old_copper_back_when_it_is_still_legal`) restores
**0 of the 11**: in every case copper of another net that gained connections now lies on the old path
(`archive/E21/restore/report.json`). They are trades inside the count, not losses on top of it; the count is the
plan's measure, the list is here because a net-by-net view differs.

Second lineage and a gate failure it found (`archive/E26/lb1`, `lb2`): the same pipeline from the live board with
other seeds (10 - 21): 419 -> 367 (stage A) -> 202 (route) -> 141 (fan-out) -> 246 (fan-out with rip) -> 100 (route)
-> 81 -> 76 -> 70 -> 69 -> 63 -> 61 -> 56 -> 55 -> 54 -> **53**; three further route stages on the first lineage
(seeds 7 - 9) stay at 58. Two lineages, 58 and 53.
The 53 board failed the DRC gate with **one new warning**, `track_dangling` on a 0.095 mm BOOT_CFG03 segment on In4.Cu
(`final_gate_before_tidy.json`). Cause: the second path of the net branches off the middle of a merged diagonal
segment of the first; the branch's first segment is one grid step long, shorter than half its width, and KiCad's
dangling test measures such a segment against the end points of the track it lands on, so the connected end counts
as free. Fix in three places:
- `realise` splits a net's segments where another of its segments ends on them (`split_at_junctions`);
- `Edits::no_merge` (set by `route` and `tidy`): `kopt.writer.add_routes` merged collinear neighbours again, which
  undid the split (first tidy attempt: warning still there);
- `kopt-rs tidy` does the same split on a finished board for tracks that a short segment (shorter than half its
  width) of their net ends on: 2 tracks on the 53 board (BOOT_CFG03 on In4.Cu, BOARD_VARIANT_1 on B.Cu). After it:
  warnings 230 -> 229, the same 229 signatures as the live board, unrouted 53 (`final_gate.json`).
Tests: `a_trunk_is_split_where_a_branch_ends_on_it`, `tidy_splits_existing_tracks_only_at_junctions`.

### E22: A/B `--partial --complete` vs region rules (not in the plan; the levers of E21)

- board: the stage-A board (live board + fan-out stage A, KiCad 367, `archive/E21/a2`), model with thermal fields;
  baseline: region rules, time rounds; candidate: the same + `--partial --complete`; one frozen binary `kopt-rs-s9`
  (pockets, steps 4-5 code, duplicate-`first` fix), 8 seeds, 600 s, `--par 1`, interleaved, KiCad count per run,
  load gate 4 (waited 200 s, load at each start 2.1 - 4.0). Failed runs 0. Raw: `archive/E22/ab_partial.json`.

| metric | median base | median cand | rank-biserial r | p |
|---|---|---|---|---|
| unrouted (router) | 127.5 | 110.5 | -0.750 | 0.0133 |
| via_violations | 0 | 0 | 0 | 1.000 |
| vias | 673.0 | 699.0 | +0.719 | 0.0148 |
| skew | 42.85 | 49.21 | +0.328 | 0.290 |
| length | 6536.5 | 6861.3 | +0.844 | 0.0030 |
| **kicad_unrouted** | **219.5** | **203.0** | -0.750 | 0.0133 |

Per seed KiCad: base 219, 219, 231, 228, 213, 220, 231, 196; cand 186, 204, 215, 202, 195, 204, 198, 215.
Per seed router: base 127, 127, 139, 136, 121, 128, 139, 104; cand 94, 112, 123, 109, 103, 112, 106, 123
(log without the pcbnew image-handler lines: `archive/E22/ab_partial.log`).
Verdict: **ACCEPT** (KiCad count significantly lower, via_violations equal). Median gain 16.5 connections, not fully
separated (base seed 7 at 196 is better than six candidate seeds). The gain is what round 0 gives; with time rounds
and a fresh router the later rip rounds of the candidate are mostly rejected (E21, run M1).

### E26: step 7, hand-off (2026-11-25 22:19)

- Third lineage (seeds 30 - 37, final binary with the junction split, `archive/E26/lc1`): 419 -> 367 -> 214 -> 158
  -> 342 (fan-out with rip) -> 83 -> 69 -> 60 -> 57, then two route stages without a gain; it was stopped from
  outside before its last stages and was not gated. Three lineages: 58, 53, 57.
- Board handed off: the second lineage after `tidy` (E21 addendum), md5 2e8d4f5d. Gates, run once more against the
  live board right before writing (`scripts/final_gate.py`, `archive/E26/handoff_gate.json`, exit 0):
  KiCad unrouted **419 -> 53** (114 -> 48 nets); DRC with the project rules 229 warnings -> 229, 0 errors, **0 new
  and 0 gone signatures of any severity**; reload in pcbnew OK; position file 490 parts, only U1 and U2 on the bottom;
  1317 vias, all through (478 of 0.35/0.15, 769 of 0.889/0.635, 58 of 0.4/0.2, 12 of 0.6/0.3); no footprint moved.
- Written: backup `minimal/rex.kicad_pcb.bak-20261125-2219-pre-regions` (md5 d83a5c47, the board before), then
  `minimal/rex.kicad_pcb` = the gated board. `rex.kicad_pro` unchanged (checksum compared), `rex.kicad_dru` and
  `kopt.toml` not touched. No KiCad process was running. `kicad_unrouted.py` on the written file: **53** (48 nets).
- Left: 51 signal connections in 46 nets (44 connections / 39 nets at U8, U11, U13, see E24; 7 single connections
  at U1: BOOT_CFG04/11/14, CSPI3_MOSI, TEST_MODE, SD3_DATA0, SD3_CLK_R) and 2 zone groups (+3V3 1, +1V5_DDR 1).
- Ten nets that were complete before now miss one connection each: RGMII_R_RXCLK, RGMII_TXD3, P2_TRXC_P, SW_LED1_0,
  SW_PME_N, +3V3_ETH_AVDDH, LGATE1_3V3, ON_5V_LDO, +5V_PVCC1, Net-(U13-ILIM2) (`restore` was run on the 58 board
  only, where it restored 0 of 11; not run on this one).
- Via in pad (`scripts/via_in_pad.py`: via centre inside an SMD pad of its own net): written board 148 at U1/U2 and
  178 at 148 other parts (45 of 0.35/0.15, 8 of 0.4/0.2, 125 of 0.889/0.635); the board before had 128 and 96 (at 80
  parts). C178.2 is one of the 82 new ones outside U1/U2 (0.4/0.2, from fan-out v2, E20). Via in pad on top-side
  SMD parts needs filled and capped vias at JLC (or the pad wicks solder); the owner has not decided that yet.
- Recheck (2026-11-25 22:20, later session): live md5 2e8d4f5d, backup `...bak-20261125-2219-pre-regions` md5
  d83a5c47; `final_gate.py` with the written board as live and the evidence copy as final: unrouted 53 / 53, 0 new
  DRC signatures, reload OK, only U1/U2 on the bottom, 1317 through vias, exit 0
  (`archive/E26/boards/lb2_tidy_53/recheck_gate_vs_written_live.json`). Evidence: the 53 board with project files,
  DRC, per-net, pos and both pipeline.json in `archive/E26/boards/lb2_tidy_53/`; the 58 board in
  `archive/E26/boards/pz4b_58/`; lineage C's stage-13 board (57, **not gated**) in `archive/E26/lc1/`.

Not done:
- The A/B of step 4 (iteration rounds 14/10, state kept, skip-dead vs time rounds) and the A/B of step 3 (fan-out
  with rip then route vs route) were queued behind E22 and were stopped from outside before they started. What
  exists for them: the single-seed table of E21 (no clear difference between round settings) and the three
  lineages, where the fan-out with rip plus the route run after it took 127 -> 95, 141 -> 100 and 158 -> 83 and was
  kept each time by the count rule. Neither is an A/B.
- The pipeline that made the board used the step-4 candidate flags (`--blocker-first-iters 14 --blocker-round-iters 10
  --blocker-keep state --blocker-skip-dead`) with `--partial --complete`; only `--partial --complete` (E22) and the
  region rules (E19) have an A/B behind them.
