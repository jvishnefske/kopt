#!/usr/bin/env python3
"""Golden E2E: `kopt route --preset fast` on the redistributable fixture boards of tests/golden/boards/, checked
against tests/golden/baseline.json (KiCad unrouted after <= baseline, 0 new DRC errors, gate pass, write-back
self-check 0, input untouched). Needs KiCad 10 (kicad-cli + pcbnew), found the way `kopt` finds it.

  python3 tests/golden/run_golden.py [--kopt PATH] [--work DIR] [--update] [--boards a,b]

--update rewrites the baseline from this run (review the diff before committing it).
"""
import argparse
import gzip
import hashlib
import json
import os
import shutil
import subprocess
import sys
import tempfile
import time
from pathlib import Path

HERE = os.path.dirname(os.path.abspath(__file__))
BOARDS = os.path.join(HERE, 'boards')
BASELINE = os.path.join(HERE, 'baseline.json')


def stage(name, dst):
    os.makedirs(dst, exist_ok=True)
    for f in sorted(os.listdir(os.path.join(BOARDS, name))):
        if f.endswith('.gz'):
            with gzip.open(os.path.join(BOARDS, name, f), 'rb') as i, open(os.path.join(dst, f[:-3]), 'wb') as o:
                shutil.copyfileobj(i, o)
    return os.path.join(dst, name + '.kicad_pcb')


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--kopt', default=os.environ.get('KOPT', 'kopt'))
    ap.add_argument('--work')
    ap.add_argument('--update', action='store_true')
    ap.add_argument('--boards')
    a = ap.parse_args()
    base = json.loads(Path(BASELINE).read_text())
    names = a.boards.split(',') if a.boards else sorted(base['boards'])
    work = a.work or tempfile.mkdtemp(prefix='kopt-golden-')
    fails, results = [], {}
    for n in names:
        spec = base['boards'][n]
        d = os.path.join(work, n)
        shutil.rmtree(d, ignore_errors=True)
        pcb = stage(n, os.path.join(d, 'in'))
        before = hashlib.sha256(Path(pcb).read_bytes()).hexdigest()
        out = os.path.join(d, 'routed.kicad_pcb')
        cmd = [a.kopt, 'route', pcb, '--preset', base['preset'], '--budget', base['budget'], '--seed', '0',
               '--out', out, '--work', os.path.join(d, 'work'), '--json']
        t0 = time.time()
        p = subprocess.run(cmd, capture_output=True, text=True)
        wall = time.time() - t0
        sys.stderr.write(p.stderr[-4000:])
        try:
            r = json.loads(p.stdout)
        except ValueError:
            fails.append(f'{n}: not JSON (exit {p.returncode}): {p.stdout[-2000:]}')
            continue
        got = {'unrouted_before': r['unrouted']['before'], 'unrouted_after': r['unrouted']['after'],
               'drc_new': r['drc']['new'], 'board_out': r.get('board_out'), 'wall_s': round(wall, 1)}
        results[n] = got
        print(f"{n}: exit {p.returncode}, status {r.get('status')}, KiCad unrouted {got['unrouted_before']} -> "
              f"{got['unrouted_after']} (baseline {spec['unrouted_after']}), new DRC errors {got['drc_new']}, "
              f"{wall:.0f} s", flush=True)
        if spec.get('board_out') and got['board_out'] != spec['board_out']:
            print(f'  note: zoo output hash differs from the baseline run (routing changed; not a failure)')
        if p.returncode != 0 or r.get('status') != 'ok':
            fails.append(f'{n}: exit {p.returncode}, status {r.get("status")}')
        if r['writeback']['check'] != 0:
            fails.append(f'{n}: write-back self-check {r["writeback"]["check"]}')
        if got['drc_new'] != 0:
            fails.append(f'{n}: {got["drc_new"]} new DRC errors')
        if got['unrouted_after'] > spec['unrouted_after']:
            fails.append(f'{n}: KiCad unrouted {got["unrouted_after"]} > baseline {spec["unrouted_after"]}')
        if hashlib.sha256(Path(pcb).read_bytes()).hexdigest() != before:
            fails.append(f'{n}: the input board changed')
        if not os.path.exists(out):
            fails.append(f'{n}: no output board')
    if a.update:
        for n, g in results.items():
            base['boards'][n].update({'unrouted_before': g['unrouted_before'], 'unrouted_after': g['unrouted_after'],
                                      'board_out': g['board_out']})
        with open(BASELINE, 'w') as f:
            json.dump(base, f, indent=2)
            f.write('\n')
    if fails:
        print('GOLDEN FAIL\n' + '\n'.join(fails))
        return 1
    print(f'golden ok: {len(results)} boards')
    return 0


if __name__ == '__main__':
    sys.exit(main())
