#!/usr/bin/env python3
"""Run many routing methods against one model and store every result, safe for concurrent writers.

Store (SQLite, WAL mode, one file):
  blobs(sha PRIMARY KEY, data BLOB)            content-addressed, zlib-compressed: the model JSON is stored
                                                once no matter how many runs use it; edits JSON likewise.
  runs(cfg_key UNIQUE, model_sha, cfg_json, status, metrics_json, edits_sha, error, t_start, t_end)
Each worker opens its own connection and commits one row per finished run, so hundreds of runs can write at the
same time (WAL serialises writers; busy_timeout waits instead of failing). Completed configs are skipped on rerun.

Usage:
  batch_store.py run    --store S --model M.json --n 150 --time-limit 120 --par 10 [--seed-base 0]
  batch_store.py report --store S [--top 15]
"""
import argparse
import concurrent.futures as cf
import hashlib
import itertools
import json
import os
import random
import sqlite3
import subprocess
import tempfile
import time
import zlib
from pathlib import Path

KOPT_RS = os.environ.get("KOPT_RS", str(Path(__file__).resolve().parent.parent / "rust" / "target" / "release" / "kopt-rs"))
# routing layers passed to `kopt-rs route --layers` (empty: the router's default, every copper layer)
LAYERS = os.environ.get("KOPT_LAYERS", "")

SPACE = {
    "aco": [False, True],
    "aco_ants": [8, 24],
    "via_cost": [5.0, 10.0, 20.0],
    "bend_cost": [0.1, 0.3, 0.6],
    "pres_growth": [1.3, 1.6, 2.0],
    "hist_fac": [0.5, 1.0, 2.0],
    "seed": [0, 1, 2],
    "max_vias_per_pad": [1],
}


def connect(path):
    con = sqlite3.connect(path, timeout=120, isolation_level=None)
    con.execute("PRAGMA journal_mode=WAL")
    con.execute("PRAGMA busy_timeout=120000")
    con.execute("CREATE TABLE IF NOT EXISTS blobs(sha TEXT PRIMARY KEY, data BLOB)")
    con.execute("""CREATE TABLE IF NOT EXISTS runs(
        cfg_key TEXT UNIQUE, model_sha TEXT, cfg_json TEXT, status TEXT, metrics_json TEXT,
        edits_sha TEXT, error TEXT, t_start REAL, t_end REAL)""")
    return con


def put_blob(con, data: bytes) -> str:
    sha = hashlib.sha256(data).hexdigest()
    con.execute("INSERT OR IGNORE INTO blobs(sha, data) VALUES (?, ?)", (sha, zlib.compress(data, 6)))
    return sha


def get_blob(con, sha) -> bytes:
    (blob,) = con.execute("SELECT data FROM blobs WHERE sha=?", (sha,)).fetchone()
    return zlib.decompress(blob)


def configs(n, seed_base):
    keys = list(SPACE)
    combos = []
    for vals in itertools.product(*(SPACE[k] for k in keys)):
        c = dict(zip(keys, vals))
        if not c["aco"]:
            c["aco_ants"] = 0  # ants unused without aco: one canonical config
        if c not in combos:
            combos.append(c)
    rng = random.Random(seed_base)
    rng.shuffle(combos)
    return combos[:n]


def cfg_key(model_sha, cfg):
    return hashlib.sha256((model_sha + json.dumps(cfg, sort_keys=True)).encode()).hexdigest()


def flags(cfg):
    f = (["--layers", LAYERS] if LAYERS else []) + ["--via-cost", str(cfg["via_cost"]), "--bend-cost", str(cfg["bend_cost"]),
         "--pres-growth", str(cfg["pres_growth"]), "--hist-fac", str(cfg["hist_fac"]),
         "--max-vias-per-pad", str(cfg["max_vias_per_pad"]), "--seed", str(cfg["seed"])]
    if cfg["aco"]:
        f += ["--aco", "--aco-ants", str(cfg["aco_ants"])]
    return f


def run_one(store, model_path, model_sha, cfg, time_limit, workdir):
    key = cfg_key(model_sha, cfg)
    con = connect(store)
    if con.execute("SELECT 1 FROM runs WHERE cfg_key=? AND status='ok'", (key,)).fetchone():
        con.close()
        return "skipped"
    t0 = time.time()
    d = Path(workdir) / key[:16]
    d.mkdir(parents=True, exist_ok=True)
    edits = d / "edits.json"
    cmd = [KOPT_RS, "route", "--model", str(model_path), "--work", str(d / "work"), "--out", str(edits),
           "--time-limit", str(time_limit), "--quiet"] + flags(cfg)
    p = subprocess.run(cmd, capture_output=True, text=True)
    status, metrics, edits_sha, err = "error", None, None, None
    if p.returncode == 0 and edits.exists():
        data = edits.read_bytes()
        metrics = json.loads(data).get("metrics", {})
        status = "ok"
        edits_sha = put_blob(con, data)
    else:
        err = (p.stderr or p.stdout)[-500:]
    con.execute("BEGIN IMMEDIATE")
    con.execute("""INSERT OR REPLACE INTO runs(cfg_key, model_sha, cfg_json, status, metrics_json, edits_sha, error, t_start, t_end)
                   VALUES (?,?,?,?,?,?,?,?,?)""",
                (key, model_sha, json.dumps(cfg, sort_keys=True), status, json.dumps(metrics), edits_sha, err, t0, time.time()))
    con.execute("COMMIT")
    con.close()
    return status


def cmd_run(a):
    model_bytes = Path(a.model).read_bytes()
    con = connect(a.store)
    model_sha = put_blob(con, model_bytes)
    con.close()
    cfgs = configs(a.n, a.seed_base)
    print(f"model {model_sha[:12]}  configs {len(cfgs)}  par {a.par}  budget {a.time_limit}s")
    with tempfile.TemporaryDirectory(prefix="batch_") as tmp:
        model_path = Path(tmp) / "model.json"
        model_path.write_bytes(model_bytes)
        work = Path(a.store).with_suffix("") / "runs"
        work.mkdir(parents=True, exist_ok=True)
        counts = {}
        with cf.ThreadPoolExecutor(max_workers=a.par) as ex:
            futs = {ex.submit(run_one, a.store, model_path, model_sha, c, a.time_limit, work): i for i, c in enumerate(cfgs)}
            for f in cf.as_completed(futs):
                st = f.result()
                counts[st] = counts.get(st, 0) + 1
                print(f"[{sum(counts.values())}/{len(cfgs)}] {st}", flush=True)
    print("done", counts)


def cmd_report(a):
    con = connect(a.store)
    rows = con.execute("SELECT cfg_json, metrics_json, status FROM runs WHERE status='ok'").fetchall()
    nfail = con.execute("SELECT COUNT(*) FROM runs WHERE status!='ok'").fetchone()[0]
    print(f"ok runs: {len(rows)}  failed: {nfail}")
    key = lambda m: (m["unrouted"], m["via_violations"], m["vias"], m["skew"], m["length"])
    rows = sorted(rows, key=lambda r: key(json.loads(r[1])))
    for cfg, met, _ in rows[: a.top]:
        m = json.loads(met)
        print(f"unrouted={m['unrouted']:.0f} viol={m['via_violations']:.0f} vias={m['vias']:.0f} "
              f"skew={m['skew']:.2f} len={m['length']:.0f} | {cfg}")


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = ap.add_subparsers(dest="cmd", required=True)
    r = sub.add_parser("run")
    r.add_argument("--store", required=True)
    r.add_argument("--model", required=True)
    r.add_argument("--n", type=int, default=150)
    r.add_argument("--time-limit", type=int, default=120)
    r.add_argument("--par", type=int, default=10)
    r.add_argument("--seed-base", type=int, default=0)
    r.set_defaults(fn=cmd_run)
    p = sub.add_parser("report")
    p.add_argument("--store", required=True)
    p.add_argument("--top", type=int, default=15)
    p.set_defaults(fn=cmd_report)
    a = ap.parse_args()
    a.fn(a)


if __name__ == "__main__":
    main()
