#!/usr/bin/env python3
"""Hand-off gates of a finished board against the live board (DESIGN-AUTOROUTER section 15, step 7). Reads both, writes
only into --out-dir.

  final_gate.py --live LIVE.kicad_pcb --final FINAL.kicad_pcb --kicad-cli PATH --out-dir DIR [--max-unrouted 0]
                [--bottom-allow 'REGEX'] [--bottom-allow-current] [--config kopt.toml] [--max-move 1.0] [--movable '^(C|R|L|FB|D|TP)\\d+$']

Gates (all must hold, DIR/gate.json has the details):
- drc: `kicad-cli pcb drc --refill-zones --severity-all` on copies of both boards with the live project's .kicad_pro
  and .kicad_dru; no violation signature (severity, type, item descriptions) that the live board does not have;
- unrouted: KiCad's count on the final board (zones refilled) <= --max-unrouted;
- reload: the final board loads in a fresh pcbnew process;
- sides: the position file of the final board (`kicad-cli pcb export pos`) has only allowed parts on the bottom, and no
  footprint changed side against the live board. Allowed: --bottom-allow (a regex on references; default the
  config's `[gate] bottom_allow`, else none) and, with --bottom-allow-current, every part already on the bottom of the
  live board;
- vias: every via is a through via;
- moves: every footprint that moved matches --movable, is on the top side and moved at most --max-move mm.
Exit 0 only when every gate passes. Run with the board-env python (bin/kpy-rs).
"""
import argparse
import collections
import csv
import json
import math
import re
import shutil
import subprocess
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(HERE))

from kopt.safe_paths import checked_path, checked_program  # noqa: E402


def drc(cli, pcb):
    out = pcb.parent / 'drc.json'
    subprocess.run([cli, 'pcb', 'drc', '--format', 'json', '--refill-zones', '--severity-all', '--output', str(out), str(pcb)],
                   check=False, capture_output=True)
    d = json.loads(out.read_text())
    sigs = collections.Counter()
    sev = collections.Counter()
    typ = collections.Counter()
    for v in d['violations']:
        sev[v['severity']] += 1
        typ[v['type']] += 1
        sigs[(v['severity'], v['type'], tuple(sorted(i['description'] for i in v['items'])))] += 1
    return d, sigs, sev, typ


def unrouted(pcb):
    p = subprocess.run([sys.executable, str(HERE / 'scripts' / 'kicad_unrouted.py'), str(pcb), str(pcb.parent / 'per.json')],
                       capture_output=True, text=True)
    if p.returncode != 0:
        raise SystemExit(f'kicad_unrouted failed ({p.returncode}): {p.stderr[-400:]}')
    return int(p.stdout.split('total')[1].split()[0]), json.loads((pcb.parent / 'per.json').read_text())


BOARD_INFO = r'''
import sys, json, pcbnew
b = pcbnew.LoadBoard(sys.argv[1])
assert b is not None
b.BuildConnectivity()
vias = [t for t in b.GetTracks() if t.GetClass() == 'PCB_VIA']
kinds = {}
sizes = {}
for v in vias:
    k = int(v.GetViaType())
    kinds[k] = kinds.get(k, 0) + 1
    s = '%.3f/%.3f' % (pcbnew.ToMM(v.GetWidth(pcbnew.F_Cu)), pcbnew.ToMM(v.GetDrill()))
    sizes[s] = sizes.get(s, 0) + 1
fps = {f.GetReference(): [pcbnew.ToMM(f.GetPosition().x), pcbnew.ToMM(f.GetPosition().y), 'B' if f.IsFlipped() else 'F', f.GetOrientationDegrees()] for f in b.GetFootprints()}
widths = {}
for t in b.GetTracks():
    if t.GetClass() != 'PCB_VIA':
        w = '%.3f' % pcbnew.ToMM(t.GetWidth())
        widths[w] = widths.get(w, 0) + 1
print(json.dumps({'through': int(pcbnew.VIATYPE_THROUGH), 'via_kinds': kinds, 'via_sizes': sizes, 'tracks': len(b.GetTracks()) - len(vias), 'vias': len(vias), 'footprints': fps, 'track_widths': widths}))
'''


def board_info(pcb):
    p = subprocess.run([sys.executable, '-c', BOARD_INFO, str(pcb)], capture_output=True, text=True)
    if p.returncode != 0:
        return None, p.stderr[-400:]
    return json.loads(p.stdout.strip().splitlines()[-1]), ''


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--live', required=True)
    ap.add_argument('--final', required=True)
    ap.add_argument('--kicad-cli', required=True)
    ap.add_argument('--out-dir', required=True)
    ap.add_argument('--max-unrouted', type=int, default=0)
    ap.add_argument('--bottom-allow', default=None, help="regex of references allowed on the bottom (default: the config's [gate] bottom_allow, else none)")
    ap.add_argument('--bottom-allow-current', action='store_true', help='also allow every part that is on the bottom of the live board')
    ap.add_argument('--config', help="kopt.toml (read for [gate] bottom_allow)")
    ap.add_argument('--max-move', type=float, default=1.0)
    ap.add_argument('--movable', default=r'^(C|R|L|FB|D|TP)\d+$')
    a = ap.parse_args()
    live = Path(checked_path(a.live))
    final = Path(checked_path(a.final))
    out = Path(checked_path(a.out_dir))
    cli = checked_program(a.kicad_cli)
    boards = {}
    for tag, src in (('live', live), ('final', final)):
        d = out / tag
        d.mkdir(parents=True, exist_ok=True)
        for ext in ('.kicad_pro', '.kicad_dru'):
            s = live.with_suffix(ext)
            if s.exists():
                shutil.copy(s, d / (live.stem + ext))
        shutil.copy(src, d / live.name)
        boards[tag] = d / live.name
    rep = {'live': str(live), 'final': str(final)}
    # info before the DRC run (kicad-cli --refill-zones does not save, but keep the order explicit)
    info0, e0 = board_info(boards['live'])
    info1, e1 = board_info(boards['final'])
    rep['reload_ok'] = info1 is not None
    rep['reload_error'] = e1
    u0, per0 = unrouted(boards['live'])
    u1, per1 = unrouted(boards['final'])
    rep['unrouted'] = {'live': u0, 'final': u1, 'max': a.max_unrouted, 'nets_live': len(per0), 'nets_final': len(per1)}
    d0, s0, sev0, typ0 = drc(cli, boards['live'])
    d1, s1, sev1, typ1 = drc(cli, boards['final'])
    new = s1 - s0
    gone = s0 - s1
    rep['drc'] = {'live': dict(sev0), 'final': dict(sev1), 'new': sum(new.values()), 'gone': sum(gone.values()),
                  'new_by_type': dict(collections.Counter(k[1] for k, c in new.items() for _ in range(c))),
                  'types_live': dict(typ0), 'types_final': dict(typ1),
                  'unconnected_live': len(d0.get('unconnected_items', [])), 'unconnected_final': len(d1.get('unconnected_items', [])),
                  'new_violations': [{'severity': k[0], 'type': k[1], 'items': list(k[2]), 'n': c} for k, c in new.items()]}
    # position file
    pos = out / 'final' / 'pos.csv'
    subprocess.run([cli, 'pcb', 'export', 'pos', '--format', 'csv', '--units', 'mm', '--side', 'both', '--output', str(pos), str(boards['final'])],
                   check=False, capture_output=True)
    allow_re = a.bottom_allow
    if allow_re is None and a.config:
        import tomllib
        allow_re = tomllib.loads(Path(checked_path(a.config)).read_text()).get('gate', {}).get('bottom_allow')
    allow_re = allow_re or ''
    live_bottom = {r for r, v in (info0 or {}).get('footprints', {}).items() if v[2] == 'B'} if a.bottom_allow_current else set()
    allow_rx = re.compile(f'^(?:{allow_re})$') if allow_re else None

    class _Allow:
        @staticmethod
        def match(ref):
            return ref in live_bottom or bool(allow_rx and allow_rx.match(ref))
    allow = _Allow
    bottom, rows = [], 0
    if pos.exists():
        for r in csv.DictReader(Path(pos).read_text().splitlines(keepends=True)):
            rows += 1
            if r.get('Side', '').lower().startswith('bot'):
                bottom.append(r['Ref'])
    bad_bottom = sorted(x for x in bottom if not allow.match(x))
    rep['sides'] = {'pos_rows': rows, 'bottom': sorted(bottom), 'bottom_not_allowed': bad_bottom, 'bottom_allow': allow_re,
                    'bottom_allow_current': sorted(live_bottom)}
    movable = re.compile(a.movable)
    moved, bad_moves, flipped = [], [], []
    if info0 and info1:
        for ref, (x, y, side, rot) in info1['footprints'].items():
            o = info0['footprints'].get(ref)
            if o is None:
                bad_moves.append({'ref': ref, 'why': 'not on the live board'})
                continue
            if o[2] != side:
                flipped.append(ref)
            dist = math.hypot(x - o[0], y - o[1])
            if dist > 1e-6 or abs(rot - o[3]) > 1e-6:
                m = {'ref': ref, 'mm': round(dist, 4), 'side': side}
                moved.append(m)
                if dist > a.max_move + 1e-6 or not movable.match(ref) or side != 'F' or abs(rot - o[3]) > 1e-6:
                    bad_moves.append(m)
        rep['vias'] = {'count': info1['vias'], 'kinds': info1['via_kinds'], 'sizes': info1['via_sizes'],
                       'all_through': set(info1['via_kinds']) <= {str(info1['through'])}, 'live_count': info0['vias']}
        rep['tracks'] = {'live': info0['tracks'], 'final': info1['tracks'], 'widths_final': info1['track_widths']}
    rep['moves'] = {'moved': moved, 'not_allowed': bad_moves, 'changed_side': flipped}
    gates = {
        'drc_no_new_violation': rep['drc']['new'] == 0,
        'unrouted_below_max': u1 <= a.max_unrouted,
        'reload': rep['reload_ok'],
        'only_allowed_parts_on_bottom': rows > 0 and not bad_bottom and not flipped,
        'all_vias_through': bool(rep.get('vias', {}).get('all_through')),
        'moves_allowed': not bad_moves,
    }
    rep['gates'] = gates
    rep['pass'] = all(gates.values())
    (out / 'gate.json').write_text(json.dumps(rep, indent=1))
    short = {k: v for k, v in rep.items() if k not in ('drc',)}
    short['drc'] = {k: v for k, v in rep['drc'].items() if k != 'new_violations'}
    print(json.dumps(short, indent=1))
    return 0 if rep['pass'] else 1


if __name__ == '__main__':
    raise SystemExit(main())
