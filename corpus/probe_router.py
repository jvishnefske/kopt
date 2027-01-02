#!/usr/bin/env python3
"""Sanity probe: run the existing router (`kopt-rs route`, no board config) on corpus models and record
before / after. Board env (bin/kpy-rs) when --apply is used.

  probe_router.py --out probe.json [--time-limit 60] [--apply] MODEL.json [MODEL.json ...]

before: real boards: KiCad unrouted of that state (state.json next to the model); synthetic: the corpus-gen
checker's count. after: the router's own count (report metrics.unrouted, routed nets only) and, with --apply
for real boards, KiCad's count on a copy of the board with the router's edits applied (zones refilled).
Crashes and loader errors are recorded with the stderr tail.
"""
import argparse
import json
import os
import shutil
import subprocess
import sys
import time
from pathlib import Path

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent
KOPT_RS = os.environ.get('KOPT_RS', str(ROOT / 'rust' / 'target' / 'release' / 'kopt-rs'))
CG = ROOT / 'corpus-gen' / 'target' / 'release' / 'corpus-gen'
sys.path.insert(0, str(ROOT))

from kopt.safe_paths import checked_path, checked_seconds  # noqa: E402


def before(model):
    st = model.parent / 'state.json'
    if st.exists():
        s = json.loads(st.read_text())
        return {'kicad_unrouted': s['kicad_unrouted'], 'kicad_unrouted_non_zone': s['kicad_unrouted_non_zone'], 'connections': s['connections']}
    r = subprocess.run([str(CG), 'check', '--no-clearance', str(model)], capture_output=True, text=True, timeout=600)
    if r.returncode == 0:
        j = json.loads(r.stdout)
        return {'checker_unrouted': j['unrouted_total'], 'connections': j['connections']}
    return {'error': r.stderr[-300:]}


def kicad_after(model, edits, work):
    from kopt import connectivity, rs_bridge
    from kopt.project import load_board
    name = model.name[:-len('.model.json')]
    src = model.parent / (name + '.kicad_pcb')
    d = work / 'applied'
    d.mkdir(parents=True, exist_ok=True)
    for ext in ('.kicad_pro', '.kicad_dru'):
        if src.with_suffix(ext).exists():
            shutil.copy(src.with_suffix(ext), d / (name + ext))
    shutil.copy(src, d / 'in.kicad_pcb')
    out = d / (name + '.kicad_pcb')
    rs_bridge.apply_edits(str(d / 'in.kicad_pcb'), str(edits), str(out))
    b = load_board(str(out))
    total, per = connectivity.unrouted(b, None, fill=True)
    return total


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('models', nargs='+')
    ap.add_argument('--out', required=True)
    ap.add_argument('--time-limit', type=float, default=60)
    ap.add_argument('--apply', action='store_true')
    ap.add_argument('--work', default=None)
    a = ap.parse_args()
    out = Path(checked_path(a.out))
    work = Path(checked_path(a.work or out.parent / 'probe-work'))
    time_limit = checked_seconds(a.time_limit)
    res = []
    for m in a.models:
        m = Path(checked_path(m))
        name = m.name.replace('.model.json', '').replace('.json', '')
        w = work / f'{m.parent.parent.name}-{name}'
        if w.exists():
            shutil.rmtree(w)
        w.mkdir(parents=True)
        rec = {'model': str(m), 'name': name, 'before': before(m)}
        cmd = [KOPT_RS, 'route', '--model', str(m), '--time-limit', time_limit, '--work', str(w / 'rs'),
               '--out', str(w / 'edits.json'), '--json-report', str(w / 'report.json'), '--quiet', '--seed', '0']
        t = time.time()
        try:
            p = subprocess.run(cmd, capture_output=True, text=True, timeout=a.time_limit * 3 + 120)
            rec['rc'] = p.returncode
            rec['stderr_tail'] = p.stderr.strip().splitlines()[-4:]
        except subprocess.TimeoutExpired:
            rec['rc'] = 'timeout'
        rec['seconds'] = round(time.time() - t, 1)
        rp = w / 'report.json'
        if rp.exists():
            r = json.loads(rp.read_text())
            rec['router'] = {'selected': r.get('selected'), 'to_route': r.get('to_route'), 'routed_legal': r.get('routed_legal'),
                             'reason': r.get('reason'), 'unrouted_after': r.get('metrics', {}).get('unrouted'),
                             'vias': r.get('metrics', {}).get('vias'), 'length': r.get('metrics', {}).get('length'),
                             'grid': r.get('grid')}
        if a.apply and rec.get('rc') == 0 and (w / 'edits.json').exists() and (m.parent / 'state.json').exists():
            try:
                rec['kicad_unrouted_after'] = kicad_after(m, w / 'edits.json', w)
            except Exception as e:  # noqa: BLE001
                rec['kicad_unrouted_after'] = f'apply failed: {type(e).__name__}: {e}'
        res.append(rec)
        print(json.dumps({k: v for k, v in rec.items() if k not in ('stderr_tail', 'model')}), flush=True)
        out.write_text(json.dumps(res, indent=1))


if __name__ == '__main__':
    main()
