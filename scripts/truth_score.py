#!/usr/bin/env python3
"""KiCad truth score of a board (board env: bin/kpy-rs). Reads the board, writes only into the --out directory.

  truth_score.py BOARD.kicad_pcb [--base BASE.kicad_pcb] --out score.json [--kicad-cli PATH] [--keep]

- a copy of the board (with its .kicad_pro / .kicad_dru, so DRC uses the board's own rules) is refilled
  (kopt.project.fill_zones);
- KiCad unrouted per net and total (kopt.connectivity.unrouted, the count behind scripts/kicad_unrouted.py);
- DRC with `kicad-cli pcb drc --refill-zones --severity-all` (scripts/handoff.py::drc), violation counts by
  severity and type, unconnected items;
- with --base: the base board is scored the same way and the DRC signatures are diffed
  (scripts/drc_diff.py signature = severity, type, sorted item descriptions): new / gone violations;
- via count (by type), track count, track length (arcs by their arc length).
"""
import argparse
import collections
import json
import os
import shutil
import sys
import tempfile
from pathlib import Path

HERE = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(HERE))
sys.path.insert(0, str(HERE / 'scripts'))

import drc_diff  # noqa: E402
import handoff  # noqa: E402
from kopt.safe_paths import checked_path, checked_program  # noqa: E402


def stage(board, d):
    """copy board + project files into d (same stem), return the copy's path"""
    board = Path(board).resolve()
    d.mkdir(parents=True, exist_ok=True)
    dst = d / board.name
    shutil.copy(board, dst)
    for ext in ('.kicad_pro', '.kicad_dru'):
        s = board.with_suffix(ext)
        if s.exists():
            shutil.copy(s, dst.with_suffix(ext))
    return dst


def metrics(pcb):
    import pcbnew
    from kopt.project import load_board
    b = load_board(str(pcb))
    vias = collections.Counter()
    n_t = 0
    length = 0.0
    names = {int(pcbnew.VIATYPE_THROUGH): 'through', int(pcbnew.VIATYPE_MICROVIA): 'micro'}
    for t in b.GetTracks():
        if t.GetClass() == 'PCB_VIA':
            vias[names.get(int(t.GetViaType()), 'blind')] += 1
        else:
            n_t += 1
            length += pcbnew.ToMM(t.GetLength())
    return {'vias': sum(vias.values()), 'via_types': dict(vias), 'tracks': n_t, 'length_mm': round(length, 3)}


def score(board, work, cli):
    from kopt import connectivity, project
    pcb = stage(board, work)
    project.fill_zones(str(pcb))
    from kopt.project import load_board
    b = load_board(str(pcb))
    total, per = connectivity.unrouted(b, None, fill=False)
    d, sigs, sev = handoff.drc(cli, pcb)
    types = collections.Counter(v['type'] for v in d['violations'])
    drc_json = pcb.parent / (pcb.stem + '.drc.json')
    return {
        'board': str(Path(board).resolve()),
        'unrouted_total': total, 'unrouted_nets': len(per), 'unrouted_per_net': per,
        'drc': {'by_severity': dict(sev), 'by_type': dict(types), 'unconnected_items': len(d.get('unconnected_items', [])),
                'errors': sev.get('error', 0)},
        **metrics(pcb),
    }, drc_json


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('board')
    ap.add_argument('--base')
    ap.add_argument('--out', required=True)
    ap.add_argument('--kicad-cli', default=None)
    ap.add_argument('--keep', action='store_true', help='keep the refilled copies and DRC reports next to --out')
    a = ap.parse_args()
    from kopt.project import kicad_cli
    cli = checked_program(a.kicad_cli or kicad_cli())
    out = Path(checked_path(a.out))
    root = Path(tempfile.mkdtemp(prefix='truth-', dir=str(out.parent)))
    try:
        res, drc_b = score(checked_path(a.board), root / 'board', cli)
        if a.base:
            base, drc_a = score(checked_path(a.base), root / 'base', cli)
            sa, _, _ = drc_diff.sigs(str(drc_a))
            sb, _, _ = drc_diff.sigs(str(drc_b))
            new, gone = sb - sa, sa - sb
            res['base'] = {k: base[k] for k in ('board', 'unrouted_total', 'unrouted_nets', 'drc', 'vias', 'tracks', 'length_mm')}
            res['drc_diff'] = {'new': sum(new.values()), 'gone': sum(gone.values()),
                               'new_violations': [{'severity': k[0], 'type': k[1], 'items': list(k[2]), 'n': c} for k, c in new.items()]}
            res['delta'] = {'unrouted': res['unrouted_total'] - base['unrouted_total'], 'vias': res['vias'] - base['vias'],
                            'length_mm': round(res['length_mm'] - base['length_mm'], 3)}
        out.write_text(json.dumps(res, indent=1))
        brief = {k: v for k, v in res.items() if k not in ('unrouted_per_net',)}
        if 'drc_diff' in brief:
            brief['drc_diff'] = {k: v for k, v in brief['drc_diff'].items() if k != 'new_violations'}
        print(json.dumps(brief, indent=1))
    finally:
        if a.keep:
            print('kept', root)
        else:
            shutil.rmtree(root, ignore_errors=True)


if __name__ == '__main__':
    main()
