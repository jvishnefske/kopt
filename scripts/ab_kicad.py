#!/usr/bin/env python3
"""KiCad unrouted per A/B run (DESIGN-AUTOROUTER section 14): the router's `unrouted` counts the selected (non-zone)
nets on its own model; with a placement change the arms start from different boards, so the comparable number is
KiCad's own count on the arm's board with the run's edits applied (zones refilled, `kopt.connectivity.unrouted`).

  ab_kicad.py AB.json --board-base BASE.kicad_pcb --board-cand CAND.kicad_pcb [--work DIR]

Adds `kicad_unrouted` to every run of AB.json, a Mann-Whitney comparison of it to `stats`, and prints the table.
Run with the board-env python (bin/kpy-rs) so pcbnew, kopt and scipy import.
"""
import argparse
import json
import shutil
import subprocess
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(HERE))
sys.path.insert(0, str(HERE / 'scripts'))


def kicad_count(board, edits, work):
    from kopt import rs_bridge
    work.mkdir(parents=True, exist_ok=True)
    for ext in ('.kicad_pro', '.kicad_dru'):
        src = Path(board).with_suffix(ext)
        if src.exists():
            shutil.copy(src, work / (Path(board).stem + ext))
    out = work / Path(board).name
    rs_bridge.apply_edits(str(board), str(edits), str(out))
    p = subprocess.run([sys.executable, str(HERE / 'scripts' / 'kicad_unrouted.py'), str(out), str(work / 'per.json')], capture_output=True, text=True)
    if p.returncode != 0:
        raise SystemExit(f'kicad_unrouted failed: {p.stderr[-400:]}')
    return int(p.stdout.split('total')[1].split()[0])


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('ab')
    ap.add_argument('--board-base', required=True)
    ap.add_argument('--board-cand', required=True)
    ap.add_argument('--work')
    a = ap.parse_args()
    import ab_test
    abp = Path(a.ab)
    res = json.loads(abp.read_text())
    work = Path(a.work) if a.work else abp.parent / 'kicad'
    for r in res['runs']:
        if 'error' in r or r.get('kicad_unrouted') is not None:
            continue
        ed = abp.parent / r['arm'] / f"s{r['seed']}" / 'edits.json'
        if r.get('reused_from'):
            prev, arm0 = r['reused_from'].rsplit(':', 1)
            ed = Path(prev).parent / arm0 / f"s{r['seed']}" / 'edits.json'
        board = a.board_base if r['arm'] == 'base' else a.board_cand
        r['kicad_unrouted'] = kicad_count(board, ed, work / r['arm'] / f"s{r['seed']}")
        print(r['arm'], r['seed'], 'router', r.get('unrouted'), 'kicad', r['kicad_unrouted'], flush=True)
    base = [r for r in res['runs'] if r['arm'] == 'base']
    cand = [r for r in res['runs'] if r['arm'] == 'cand']
    st = ab_test.compare(base, cand, 'kicad_unrouted')
    res['stats'] = [s for s in res['stats'] if s['metric'] != 'kicad_unrouted'] + [st]
    res['boards'] = {'base': a.board_base, 'cand': a.board_cand}
    abp.write_text(json.dumps(res, indent=1))
    print(f"| kicad_unrouted | {st['median_base']} | {st['median_cand']} | {st['r']:+.3f} | {st['p']:.4f} |")
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
