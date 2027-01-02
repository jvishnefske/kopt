#!/usr/bin/env python3
"""Step-6 hand-off check (DESIGN-AUTOROUTER section 13): apply router edits to a COPY of the board, refill zones,
then gate it before anyone writes the live board.

  handoff.py --board LIVE.kicad_pcb --edits edits.json --out-dir DIR --kicad-cli PATH [--max-unrouted 0]

Writes DIR/<board name> (the live board's file name) (+ the project's .kicad_pro/.kicad_dru copied beside it) and DIR/handoff.json:
- unrouted: KiCad-side count (`kopt.connectivity.unrouted`, zones refilled) before and after;
- drc: `kicad-cli pcb drc --refill-zones` on the original copy and on the result, with the project rules; new
  violations = signatures (type + item descriptions) present after and not before; errors before/after;
- load: the result reloaded with pcbnew in a fresh process (must not return None or crash).
Exit 0 only when: no new DRC violation of any severity, unrouted after < --max-unrouted + 1, and the reload works.
Run with the board-env python (bin/kpy-rs) so pcbnew and kopt import.
"""
import argparse
import collections
import json
import shutil
import subprocess
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(HERE))

from kopt.safe_paths import checked_path, checked_program  # noqa: E402


def drc(cli, pcb):
    out = pcb.parent / (pcb.stem + '.drc.json')
    subprocess.run([cli, 'pcb', 'drc', '--format', 'json', '--refill-zones', '--severity-all', '--output', str(out), str(pcb)],
                   check=False, capture_output=True)
    d = json.loads(out.read_text())
    sigs = collections.Counter()
    sev = collections.Counter()
    for v in d['violations']:
        sev[v['severity']] += 1
        sigs[(v['severity'], v['type'], tuple(sorted(i['description'] for i in v['items'])))] += 1
    return d, sigs, sev


def unrouted(pcb):
    p = subprocess.run([sys.executable, str(HERE / 'scripts' / 'kicad_unrouted.py'), str(pcb), str(pcb.parent / (pcb.stem + '.per.json'))],
                       capture_output=True, text=True)
    if p.returncode != 0:
        raise SystemExit(f'kicad_unrouted failed ({p.returncode}): {p.stderr[-400:]}')
    return int(p.stdout.split('total')[1].split()[0])


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--board', required=True)
    ap.add_argument('--edits', required=True)
    ap.add_argument('--out-dir', required=True)
    ap.add_argument('--kicad-cli', required=True)
    ap.add_argument('--max-unrouted', type=int, default=0)
    a = ap.parse_args()
    from kopt import rs_bridge, project
    board = Path(checked_path(a.board))
    out = Path(checked_path(a.out_dir))
    cli = checked_program(a.kicad_cli)
    (out / 'orig').mkdir(parents=True, exist_ok=True)
    for ext in ('.kicad_pro', '.kicad_dru'):
        src = board.with_suffix(ext)
        if src.exists():
            shutil.copy(src, out / (board.stem + ext))
            shutil.copy(src, out / 'orig' / (board.stem + ext))
    orig = out / 'orig' / board.name
    shutil.copy(board, orig)
    res = out / board.name
    applied = rs_bridge.apply_edits(str(orig), checked_path(a.edits), str(res))
    project.fill_zones(str(res))
    u0, u1 = unrouted(orig), unrouted(res)
    d0, s0, sev0 = drc(cli, orig)
    d1, s1, sev1 = drc(cli, res)
    new = s1 - s0
    new_err = sum(c for k, c in new.items() if k[0] == 'error')
    p = subprocess.run([sys.executable, '-c', 'import sys, pcbnew; b = pcbnew.LoadBoard(sys.argv[1]); '
                        'assert b is not None; b.BuildConnectivity(); print(len(list(b.GetTracks())))', str(res)],
                       capture_output=True, text=True)
    load_ok = p.returncode == 0
    rep = {'applied': applied, 'unrouted_before': u0, 'unrouted_after': u1,
           'drc_before': dict(sev0), 'drc_after': dict(sev1),
           'unconnected_before': len(d0.get('unconnected_items', [])), 'unconnected_after': len(d1.get('unconnected_items', [])),
           'new_violations': [{'severity': k[0], 'type': k[1], 'items': list(k[2]), 'n': c} for k, c in new.items()],
           'new_errors': new_err, 'gone_violations': sum((s0 - s1).values()),
           'reload_ok': load_ok, 'reload_tracks': p.stdout.strip(), 'reload_rc': p.returncode,
           'pass': bool(sum(new.values()) == 0 and u1 <= a.max_unrouted and load_ok)}
    (out / 'handoff.json').write_text(json.dumps(rep, indent=1))
    print(json.dumps({k: v for k, v in rep.items() if k != 'new_violations'}, indent=1))
    print('new violations by type:', collections.Counter(v['type'] for v in rep['new_violations'] for _ in range(v['n'])))
    return 0 if rep['pass'] else 1


if __name__ == '__main__':
    raise SystemExit(main())
