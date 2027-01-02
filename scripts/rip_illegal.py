#!/usr/bin/env python3
"""Rip illegal router copper, then re-check with KiCad DRC (loop until no copper errors).

Input : edits.json from `kopt-rs route` (new copper only), the board the edits apply to (copy), kicad-cli.
Method: each iteration applies the edits with the bridge, runs DRC, and maps every error that involves new copper
(`Via [net]` / `Track [net] on layer, length L`) back to the net. Every net with any such error is ripped entirely
(all its new tracks and vias), so no dangling stubs are left; the net becomes unrouted. Repeat until no error
involves new copper or no progress is made.

Usage: rip_illegal.py --board board.kicad_pcb --edits edits.json --out-dir DIR --kicad-cli PATH --bridge-dir DIR
"""
import argparse
import json
import re
import shutil
import subprocess
import sys
from collections import Counter
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

from kopt.safe_paths import checked_path, checked_program  # noqa: E402

NET_ITEM = re.compile(r"^(Via|Track) \[(.*?)\]")
TRACK_LEN = re.compile(r"length ([0-9.]+) mm")


def apply(bridge_dir, board, edits, out):
    subprocess.run(["bin/kpy-rs", "-m", "kopt.rs_bridge", "apply", str(board), str(edits), str(out)],
                   cwd=bridge_dir, check=True, capture_output=True)


def drc(cli, pcb):
    d = pcb.parent
    subprocess.run([cli, "pcb", "drc", "--format", "json", "--output", str(d / "drc.json"), str(pcb)],
                   check=False, capture_output=True)
    return json.loads((d / "drc.json").read_text())["violations"]


def flagged_nets(violations):
    nets = Counter()
    for v in violations:
        if v["severity"] != "error":
            continue
        for it in v["items"]:
            m = NET_ITEM.match(it["description"])
            if m:
                nets[m.group(2)] += 1
    return nets


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--board", required=True, help="copy of the board (its .kicad_pro/.kicad_dru must sit beside it)")
    ap.add_argument("--edits", required=True)
    ap.add_argument("--out-dir", required=True)
    ap.add_argument("--kicad-cli", required=True)
    ap.add_argument("--bridge-dir", required=True, help="kopt-rs checkout (contains bin/kpy-rs)")
    ap.add_argument("--max-iter", type=int, default=10)
    a = ap.parse_args()

    board, edits = Path(checked_path(a.board)), Path(checked_path(a.edits))
    bridge_dir, cli = checked_path(a.bridge_dir), checked_program(a.kicad_cli)
    out = Path(checked_path(a.out_dir))
    out.mkdir(parents=True, exist_ok=True)
    for ext in (".kicad_pro", ".kicad_dru"):
        src = board.with_suffix(ext)
        if src.exists():
            shutil.copy(src, out / (board.stem + ext))
    ed = json.loads(edits.read_text())
    ripped = {}
    for it in range(a.max_iter):
        pcb = out / board.name
        edf = out / f"edits_{it}.json"
        edf.write_text(json.dumps(ed))
        apply(bridge_dir, board, edf, pcb)
        viol = drc(cli, pcb)
        bad = flagged_nets(viol)
        errs = sum(1 for v in viol if v["severity"] == "error")
        print(f"iter {it}: routes={len(ed['routes'])} errors={errs} nets_with_new_copper_errors={len(bad)}")
        if not bad:
            break
        for n in bad:
            if n in ed["routes"]:
                ripped[n] = ed["routes"].pop(n)
    else:
        print("max iterations reached")
    (out / "ripped_nets.json").write_text(json.dumps(sorted(ripped)))
    (out / "final_edits.json").write_text(json.dumps(ed))
    print(f"ripped {len(ripped)} nets; final routes {len(ed['routes'])}; output {out / board.name}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
