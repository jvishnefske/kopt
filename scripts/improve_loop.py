#!/usr/bin/env python3
"""Autonomous improvement loop (plan step 8), rewritten 2026-11-23.

v1 read a fixed queue and stopped with "candidate queue empty" after 5 candidates (25 min of a 24 h budget). The
loop now GENERATES its own candidates from the current best, so it only stops for a real reason:

  * goal: best.unrouted == 0 and best.via_violations == 0 (medians), and the last PATIENCE candidates were not
    significantly better on unrouted (no gain left in the neighbourhood that matters);
  * budget: MAX_HOURS since start (default 24 h);
  * error: the router or the A/B harness fails (stop, report, do not silently skip).

Candidates: a neighbourhood of the best's knobs (each numeric knob x0.5 and x2, within bounds), untried first,
then a seeded random perturbation of 1-3 knobs when the neighbourhood is exhausted. The per-pad via limit
(--max-vias-per-pad) is NOT a knob (explicit override, DESIGN section 6). Every cycle is appended to the design doc.

Usage (one long process, run in the background):
  improve_loop.py --state S.json --model M.json --best-bin BIN --common "--layers ..." --out-dir D --design DOC \
                  [--hours 24] [--seeds 8] [--time-limit 150] [--par 8]
Nothing is committed to git. Nothing is applied to any board.
"""
import argparse
import datetime
import json
import math
import random
import shlex
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
sys.path.insert(0, str(Path(__file__).resolve().parent))
import ab_test  # noqa: E402
from kopt.safe_paths import checked_path, checked_program  # noqa: E402

PATIENCE = 3

# knob -> (flag, lower, upper, integer?)
KNOBS = {
    "via_cost": ("--via-cost", 1.0, 40.0, False),
    "iterations": ("--iterations", 20, 400, True),
    "pres_fac": ("--pres-fac", 0.05, 5.0, False),
    "pres_growth": ("--pres-growth", 1.05, 3.0, False),
    "hist_fac": ("--hist-fac", 0.1, 5.0, False),
    "bend_cost": ("--bend-cost", 0.0, 3.0, False),
}


def load(p, default):
    return json.loads(p.read_text()) if p.exists() else default


def flags_to_knobs(flags):
    """current knob values from a flag list (defaults of kopt-rs route when absent)"""
    defaults = {"via_cost": 10.0, "iterations": 60, "pres_fac": 0.5, "pres_growth": 1.6, "hist_fac": 1.0, "bend_cost": 0.3}
    out = dict(defaults)
    for k, (flag, _, _, isint) in KNOBS.items():
        if flag in flags:
            v = flags[flags.index(flag) + 1]
            out[k] = int(v) if isint else float(v)
    return out


def non_knob_flags(flags):
    """the flags that are not tuning knobs (kept as they are on every candidate)"""
    names = {f for f, _, _, _ in KNOBS.values()}
    out, skip = [], False
    for x in flags:
        if skip:
            skip = False
            continue
        if x in names:
            skip = True
            continue
        out.append(x)
    return out


def knobs_to_flags(kn, extra):
    fl = list(extra)
    for k, (flag, _, _, isint) in KNOBS.items():
        v = kn[k]
        fl += [flag, str(int(round(v))) if isint else f"{v:g}"]
    return fl


def clamp(k, v):
    _, lo, hi, isint = KNOBS[k]
    v = min(max(v, lo), hi)
    return int(round(v)) if isint else round(v, 4)


def key(kn):
    return tuple(sorted((k, round(float(v), 4)) for k, v in kn.items()))


def neighbourhood(kn):
    out = []
    for k in KNOBS:
        for f in (0.5, 2.0):
            n = dict(kn)
            n[k] = clamp(k, kn[k] * f if not KNOBS[k][3] else max(1, kn[k] * f))
            if key(n) != key(kn):
                out.append((k, n))
    return out


def generate(kn, tried, cycle, rng):
    """untried neighbour first (fixed order), else a seeded random perturbation of 1-3 knobs (never empty)"""
    for _, n in neighbourhood(kn):
        if key(n) not in tried:
            return n
    for _ in range(1000):
        n = dict(kn)
        for k in rng.sample(list(KNOBS), rng.randint(1, 3)):
            lo, hi = KNOBS[k][1], KNOBS[k][2]
            n[k] = clamp(k, n[k] * math.exp(rng.uniform(-1.0, 1.0)) if n[k] > 0 else rng.uniform(lo, hi))
        if key(n) not in tried:
            return n
    return None  # only if the space is saturated after 1000 tries; the caller reports it


def sig_better(res):
    u = next(s for s in res["stats"] if s["metric"] == "unrouted")
    return u["p"] < ab_test.ALPHA and u["r"] < 0


def decide(state, now):
    bm = state.get("best_metrics")
    if bm and bm.get("unrouted") == 0 and bm.get("via_violations") == 0:
        recent = state["history"][-PATIENCE:]
        if len(recent) == PATIENCE and not any(h["sig_better"] for h in recent):
            return "all nets routed, no via violations, and no significant gain in the last 3 candidates"
    started = datetime.datetime.fromisoformat(state["started"])
    if (now - started).total_seconds() > state["max_hours"] * 3600:
        return f"{state['max_hours']:g} h budget used"
    return None


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--state", required=True)
    ap.add_argument("--model", required=True)
    ap.add_argument("--best-bin", required=True)
    ap.add_argument("--best-flags", default="")
    ap.add_argument("--common", default="")
    ap.add_argument("--out-dir", required=True)
    ap.add_argument("--design", required=True)
    ap.add_argument("--hours", type=float, default=24.0)
    ap.add_argument("--seeds", type=int, default=8)
    ap.add_argument("--time-limit", type=int, default=150)
    ap.add_argument("--par", type=int, default=16)
    ap.add_argument("--rng-seed", type=int, default=1)
    a = ap.parse_args()

    state_file, design = Path(checked_path(a.state)), checked_path(a.design)
    model, best_bin = checked_path(a.model), checked_program(a.best_bin)
    state = load(state_file, None)
    if state is None:
        base_flags = shlex.split(a.best_flags)
        kn = flags_to_knobs(base_flags)
        state = {"started": datetime.datetime.now().isoformat(timespec="seconds"), "max_hours": a.hours,
                 "best": {"label": "initial", "binary": best_bin, "flags": base_flags}, "best_metrics": None,
                 "history": [], "tried": [key(kn)], "done": False, "stop": None}
    rng = random.Random(a.rng_seed + len(state["history"]))
    common = shlex.split(a.common)
    out_dir = Path(checked_path(a.out_dir))

    while True:
        now = datetime.datetime.now()
        reason = decide(state, now)
        if reason:
            state["done"], state["stop"] = True, reason
            break
        best = state["best"]
        kn_best = flags_to_knobs(best["flags"])
        tried = {tuple(map(tuple, t)) for t in state["tried"]}
        cand_kn = generate(kn_best, tried, len(state["history"]), rng)
        if cand_kn is None:
            state["done"], state["stop"] = True, "search space saturated (no untried candidate in 1000 draws)"
            break
        label = f"cycle {len(state['history']) + 1}: " + ", ".join(f"{k}={cand_kn[k]:g}" for k in KNOBS if cand_kn[k] != kn_best[k])
        cand_flags = knobs_to_flags(cand_kn, non_knob_flags(best['flags']))
        state["tried"].append(key(cand_kn))
        try:
            res = ab_test.run_ab(model, (best["binary"], best["flags"]), (best["binary"], cand_flags),
                                 common, a.seeds, a.time_limit, a.par, out_dir / f"c{len(state['history']) + 1}",
                                 base_cache=out_dir / "basecache")
        except Exception as e:  # stop, do not skip: a silent skip would hide a broken harness
            state["done"], state["stop"] = True, f"A/B harness error: {e!r}"
            state_file.write_text(json.dumps(state, indent=1))
            break
        md = ab_test.markdown(label, res, (best["binary"], best["flags"]), (best["binary"], cand_flags), common)
        with open(design, "a") as f:
            f.write("\n" + md)
        if res["accept"]:
            state["best"] = {"label": label, "binary": best["binary"], "flags": cand_flags}
            state["best_metrics"] = {s["metric"]: s["median_cand"] for s in res["stats"]}
        elif state["best_metrics"] is None:
            state["best_metrics"] = {s["metric"]: s["median_base"] for s in res["stats"]}
        state["history"].append({"label": label, "accept": res["accept"], "sig_better": sig_better(res),
                                 "at": datetime.datetime.now().isoformat(timespec="seconds")})
        state_file.write_text(json.dumps(state, indent=1))
        print(f"{label} -> {'ACCEPT' if res['accept'] else 'REJECT'}  best={state['best']['label']} "
              f"{state['best_metrics']}", flush=True)
    state_file.write_text(json.dumps(state, indent=1))
    print(f"STATUS: stop {state['stop']}", flush=True)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
