#!/usr/bin/env python3
"""A/B test of two kopt-rs router configurations over N seeds with identical budgets (plan step 5).

Each arm runs `kopt-rs route --seed s` for s in 0..N-1. Metrics come from the edits file the runner writes at its
best checkpoint. Per metric: two-sided Mann-Whitney U (scipy) and the rank-biserial effect size
(r = 2U/(n1 n2) - 1 for the candidate; r > 0 means the candidate is larger). Lower is better for every metric
here; the direction is applied when judging.

Accept rule: candidate significantly better on the unrouted count (p < 0.05, lower median) AND not significantly
worse on `via_violations` (no significant increase). With --kicad-base the unrouted count is KiCad's own
(`kicad_unrouted`: the run's edits applied to a copy of the arm's board, zones refilled); the router's `unrouted`
(signal nets on its own model) is then reported only.

Load gate: the script waits before every run until the 1-minute load average is below --max-load (it gives up after
--load-wait seconds), so that a busy machine does not shorten what a time-limited run can do. A run that ends with
the load above 3 x --max-load is run once more (after the gate); the spoiled result stays in the record
(`rerun_after_load_spike`) and its directory is kept as `s<seed>.loaded`.

Usage:
  ab_test.py --model model.json --baseline-bin B --candidate-bin C --common "--layers F.Cu,In1.Cu,In4.Cu,B.Cu" \
             --baseline-flags "--max-vias-per-pad 99" --candidate-flags "" --seeds 8 --time-limit 150 \
             --out-dir DIR --design ../DESIGN-AUTOROUTER.md --label "per-pad via limit 1"
A placement change: --candidate-model (the placed board's model); scripts/ab_kicad.py then adds KiCad's own unrouted
count per run (edits applied to the arm's board, zones refilled). --interleave alternates the arms per seed.
Set KOPT_BOARD_PY to a python with scipy (the flake's boardPy env) if the running interpreter lacks it.
"""
import argparse
import concurrent.futures as cf
import datetime
import json
import shlex
import subprocess
from pathlib import Path

METRICS = ["unrouted", "via_violations", "vias", "skew", "length"]
ALPHA = 0.05


LOAD = {"max": None, "wait": 3600.0, "waited_s": 0.0, "at_start": []}


def wait_for_load():
    """Block until the 1-min load is below LOAD['max']; SystemExit after LOAD['wait'] seconds."""
    import os
    import time
    if LOAD["max"] is None:
        return
    t0 = time.time()
    while True:
        l1 = os.getloadavg()[0]
        if l1 < LOAD["max"]:
            LOAD["waited_s"] += time.time() - t0
            LOAD["at_start"].append(round(l1, 2))
            return
        if time.time() - t0 > LOAD["wait"]:
            raise SystemExit(f"ab_test: 1-min load {l1:.1f} stayed above --max-load {LOAD['max']} for {LOAD['wait']:.0f} s; not starting")
        time.sleep(10)


def run_one(binary, model, arm, seed, time_limit, flags, outdir, board=None, _retry=False):
    d = outdir / arm / f"s{seed}"
    d.mkdir(parents=True, exist_ok=True)
    edits = d / "edits.json"
    wait_for_load()
    cmd = [binary, "route", "--model", str(model), "--work", str(d / "work"), "--out", str(edits),
           "--time-limit", str(time_limit), "--seed", str(seed), "--quiet"] + flags
    import time
    t0 = time.time()
    p = subprocess.run(cmd, capture_output=True, text=True)
    wall = round(time.time() - t0, 1)
    if p.returncode != 0 or not edits.exists():
        return {"arm": arm, "seed": seed, "error": (p.stderr or p.stdout)[-400:]}
    mt = json.loads(edits.read_text()).get("metrics", {})
    res = {"arm": arm, "seed": seed, "wall_s": wall, **{k: mt.get(k) for k in METRICS}}
    # a load spike during the run (the gate only looks before it): run the seed once more and keep both records
    import os
    l_end = os.getloadavg()[0]
    res["load_end"] = round(l_end, 2)
    if LOAD["max"] is not None and l_end > 3.0 * LOAD["max"] and not _retry:
        spoiled = dict(res)
        import shutil
        shutil.move(str(d), str(d) + ".loaded")
        r2 = run_one(binary, model, arm, seed, time_limit, flags, outdir, board, _retry=True)
        r2["rerun_after_load_spike"] = spoiled
        return r2
    if board:
        import sys
        sys.path.insert(0, str(Path(__file__).resolve().parent))
        import ab_kicad
        res["kicad_unrouted"] = ab_kicad.kicad_count(board, edits, d / "kicad")
    return res


def compare(base, cand, metric):
    from scipy.stats import mannwhitneyu
    xa = [r[metric] for r in base if r.get(metric) is not None]
    xb = [r[metric] for r in cand if r.get(metric) is not None]
    out = {"metric": metric, "n_base": len(xa), "n_cand": len(xb),
           "median_base": _median(xa), "median_cand": _median(xb)}
    if not xa or not xb or (min(xa + xb) == max(xa + xb)):
        out.update(p=1.0, r=0.0)
        return out
    res = mannwhitneyu(xb, xa, alternative="two-sided")
    out.update(p=float(res.pvalue), r=2.0 * float(res.statistic) / (len(xb) * len(xa)) - 1.0)
    return out


def _median(xs):
    if not xs:
        return None
    s = sorted(xs)
    m = len(s) // 2
    return s[m] if len(s) % 2 else 0.5 * (s[m - 1] + s[m])


def judge(stats):
    """Accept iff unrouted (KiCad's count when measured) is significantly lower and via_violations is not significantly higher."""
    by = {s["metric"]: s for s in stats}
    u = by["kicad_unrouted"] if by.get("kicad_unrouted", {}).get("n_cand") else by["unrouted"]
    better_unrouted = u["p"] < ALPHA and u["r"] < 0
    v = by["via_violations"]
    worse_vias = v["p"] < ALPHA and v["r"] > 0
    return bool(better_unrouted and not worse_vias)


def _cache_path(cache, model, binary, flags, seed, time_limit):
    import hashlib
    key = json.dumps([str(model), binary, flags, seed, time_limit])
    return Path(cache) / (hashlib.sha256(key.encode()).hexdigest()[:24] + ".json")


def run_ab(model, baseline, candidate, common, seeds, time_limit, par, outdir, base_cache=None, base_from=None, cand_model=None,
           interleave=False, boards=None):
    """baseline/candidate: (binary, flag list). Returns dict with raw runs, per-metric stats and the verdict.

    base_cache: directory where successful baseline-arm runs are stored, keyed by (model, binary, flags, seed,
    time_limit). The baseline is the unchanged best in most cycles, so re-running it wasted half of every cycle."""
    outdir = Path(outdir)
    cand_model = cand_model or model
    jobs, cached = [], []
    if base_from is not None:
        # reuse the runs of an arm of an earlier A/B with the same binary, flags, model, seeds and budget
        path, arm0 = base_from
        prev = json.loads(Path(path).read_text())
        want = {"bin": baseline[0], "flags": common + baseline[1], "model": str(model), "time_limit": time_limit}
        got = prev.get("arms", {}).get(arm0)
        if got != want:
            raise SystemExit(f"--baseline-from {path}:{arm0}: arm {got} does not match {want}")
        cached = [dict(r, arm="base", reused_from=f"{path}:{arm0}") for r in prev["runs"] if r["arm"] == arm0 and r["seed"] < seeds]
        if len(cached) != seeds or any("error" in r for r in cached):
            raise SystemExit(f"--baseline-from: {len(cached)} usable runs, need {seeds}")
    for arm, (binary, flags) in (("base", baseline), ("cand", candidate)):
        if arm == "base" and base_from is not None:
            continue
        for s in range(seeds):
            if arm == "base" and base_cache is not None:
                cp = _cache_path(base_cache, model, binary, common + flags, s, time_limit)
                if cp.exists():
                    cached.append(json.loads(cp.read_text()))
                    continue
            jobs.append((binary, cand_model if arm == "cand" else model, arm, s, time_limit, common + flags, outdir,
                         (boards or {}).get(arm)))
    if interleave:
        # base s0, cand s0, base s1, ...: a slow drift of the machine load hits both arms alike
        jobs.sort(key=lambda j: (j[3], j[2] != "base"))
    with cf.ThreadPoolExecutor(max_workers=par) as ex:
        runs = list(ex.map(lambda a: run_one(*a), jobs))
    if base_cache is not None:
        Path(base_cache).mkdir(parents=True, exist_ok=True)
        for r in runs:
            if r["arm"] == "base" and "error" not in r:
                cp = _cache_path(base_cache, model, baseline[0], common + baseline[1], r["seed"], time_limit)
                cp.write_text(json.dumps(r))
    runs = runs + cached
    base = [r for r in runs if r["arm"] == "base"]
    cand = [r for r in runs if r["arm"] == "cand"]
    stats = [compare(base, cand, m) for m in METRICS + (["kicad_unrouted"] if boards else [])]
    res = {"runs": runs, "stats": stats, "accept": judge(stats), "time_limit": time_limit, "seeds": seeds,
           "boards": boards, "load": {"max": LOAD["max"], "waited_s": round(LOAD["waited_s"], 1), "at_start": LOAD["at_start"]},
           "arms": {"base": {"bin": baseline[0], "flags": common + baseline[1], "model": str(model), "time_limit": time_limit},
                    "cand": {"bin": candidate[0], "flags": common + candidate[1], "model": str(cand_model), "time_limit": time_limit}}}
    outdir.mkdir(parents=True, exist_ok=True)
    (outdir / "ab.json").write_text(json.dumps(res, indent=1))
    return res


def markdown(label, res, baseline, candidate, common):
    today = datetime.date.today().isoformat()
    errs = [r for r in res["runs"] if "error" in r]
    lines = [f"### A/B: {label} ({today})",
             f"- baseline: `{baseline[0]}` {' '.join(baseline[1])}",
             f"- candidate: `{candidate[0]}` {' '.join(candidate[1])}",
             f"- common: `{' '.join(common)}`; seeds {res['seeds']}, budget {res['time_limit']} s; "
             f"failed runs: {len(errs)}",
             "",
             "| metric | median base | median cand | rank-biserial r (cand-base) | p (Mann-Whitney) |",
             "|---|---|---|---|---|"]
    for s in res["stats"]:
        lines.append(f"| {s['metric']} | {s['median_base']} | {s['median_cand']} | {s['r']:+.3f} | {s['p']:.4f} |")
    lines.append(f"\nVerdict: **{'ACCEPT' if res['accept'] else 'REJECT'}** "
                 "(accept = unrouted, KiCad's count when measured, significantly lower and via_violations not significantly higher).\n")
    return "\n".join(lines)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--model", required=True)
    ap.add_argument("--baseline-bin", required=True)
    ap.add_argument("--candidate-bin", required=True)
    ap.add_argument("--common", default="", help="flags for both arms, e.g. '--layers F.Cu,B.Cu'")
    ap.add_argument("--baseline-flags", default="")
    ap.add_argument("--candidate-flags", default="")
    ap.add_argument("--seeds", type=int, default=8)
    ap.add_argument("--time-limit", type=int, default=150)
    ap.add_argument("--par", type=int, default=8)
    ap.add_argument("--out-dir", required=True)
    ap.add_argument("--design", help="docs/design/DESIGN-AUTOROUTER.md to append the section 6 entry to")
    ap.add_argument("--label", default="unlabelled")
    ap.add_argument("--candidate-model", help="model of the candidate arm (default --model): a placement change")
    ap.add_argument("--interleave", action="store_true", help="run base/cand alternately per seed (with --par 1)")
    ap.add_argument("--baseline-from", help="AB.json:ARM (base|cand): reuse that arm's runs as the baseline (must match bin, flags, model, budget)")
    ap.add_argument("--kicad-base", help="board (.kicad_pcb) of the baseline arm: KiCad unrouted per run, used by the accept rule")
    ap.add_argument("--kicad-cand", help="board of the candidate arm (default --kicad-base)")
    ap.add_argument("--max-load", type=float, default=4.0, help="wait before each run until the 1-min load is below this (0 = no gate)")
    ap.add_argument("--load-wait", type=float, default=3600.0, help="give up after waiting this many seconds for the load")
    a = ap.parse_args()
    LOAD["max"] = a.max_load if a.max_load > 0 else None
    LOAD["wait"] = a.load_wait
    if a.par > 1 and LOAD["max"] is not None:
        ap.error("--max-load needs --par 1 (the runs themselves raise the load); pass --max-load 0 to switch the gate off")
    boards = {"base": a.kicad_base, "cand": a.kicad_cand or a.kicad_base} if a.kicad_base else None
    if a.seeds < 8:
        ap.error("the plan requires at least 8 seeds per arm")
    common = shlex.split(a.common)
    baseline = (a.baseline_bin, shlex.split(a.baseline_flags))
    candidate = (a.candidate_bin, shlex.split(a.candidate_flags))
    bf = tuple(a.baseline_from.rsplit(":", 1)) if a.baseline_from else None
    res = run_ab(a.model, baseline, candidate, common, a.seeds, a.time_limit, a.par, a.out_dir, base_from=bf,
                 cand_model=a.candidate_model, interleave=a.interleave, boards=boards)
    md = markdown(a.label, res, baseline, candidate, common)
    print(md)
    if a.design:
        with open(a.design, "a") as f:
            f.write("\n" + md)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
