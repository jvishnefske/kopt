# SPDX-License-Identifier: MIT
"""kopt-kicad helper: the pcbnew side of the `kopt` CLI. Internal: run by `kopt` with KiCad's own Python, never by
users. The `kopt` binary embeds this file and the `kopt` package modules it wraps (model, writer, connectivity,
project, rules, sexpr, geom, config, rs_bridge) and writes them to a cache directory before the first call.

  python3 kopt_kicad.py version
  python3 kopt_kicad.py extract  BOARD.kicad_pcb OUT.json            BoardModel JSON (kopt.model.extract; zones refilled)
  python3 kopt_kicad.py apply    BOARD.kicad_pcb EDITS.json OUT.kicad_pcb   teardrops + kopt.rs_bridge.apply_edits
  python3 kopt_kicad.py refill   BOARD.kicad_pcb                       ZONE_FILLER + save (kopt.project.fill_zones)
  python3 kopt_kicad.py unrouted BOARD.kicad_pcb [--no-fill]          KiCad connectivity (scripts/kicad_unrouted.py)
  python3 kopt_kicad.py info     BOARD.kicad_pcb                       reload check, vias, footprints (final_gate.py)
  python3 kopt_kicad.py power_dump BOARD.kicad_pcb NETS.json OUT.json  copper of power nets (kopt_power.py; P3b)
  python3 kopt_kicad.py <power edit op> ...                            `kopt power` board edits (kopt_power_edit.py; P4)

Contract: the result is one line `KOPT-JSON <json>` on stdout (pcbnew may print other lines); on failure the line is
`KOPT-JSON {"error": "..."}` and the exit code is 1.
"""
import json
import os
import sys
from pathlib import Path

HELPER_VERSION = 2

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))


def _out(obj, code=0):
    sys.stdout.write('\nKOPT-JSON ' + json.dumps(obj) + '\n')
    sys.stdout.flush()
    sys.exit(code)


def op_version(_a):
    import pcbnew
    return {'kicad': pcbnew.Version(), 'helper': HELPER_VERSION, 'python': sys.version.split()[0]}


def op_extract(a):
    from kopt import model as M
    from kopt.project import load_board
    load_board(a[0])  # the loud failure modes (suffix, None) before extract
    m = M.extract(a[0])
    M.save(m, a[1])
    return {'footprints': len(m['footprints']), 'tracks': len(m['tracks']), 'vias': len(m['vias']), 'zones': len(m.get('zones', []))}


def remove_teardrops(pcb, tds):
    """delete the teardrop zones (net + outline bbox, mm) that went with ripped tracks (scripts/zoo_truth.py)"""
    from kopt.project import load_board
    from kopt.rs_bridge import _save
    if not tds:
        return 0
    b = load_board(str(pcb))
    want = {(t['net'], tuple(round(v * 1e6) for v in t['bbox'])) for t in tds}
    rm = []
    for z in b.Zones():
        try:
            if not z.IsTeardropArea():
                continue
        except Exception:  # noqa: BLE001
            continue
        bb = z.Outline().BBox()
        k = (z.GetNetname(), (bb.GetLeft(), bb.GetTop(), bb.GetRight(), bb.GetBottom()))
        if k in want:
            rm.append(z)
    for z in rm:  # collected first: no Remove() while iterating (E48)
        b.Delete(z)
    _save(b, str(pcb))
    return len(rm)


def op_apply(a):
    import shutil
    from kopt import rs_bridge
    src, edits, out = a
    if not out.endswith('.kicad_pcb'):
        raise ValueError(f'output must be a .kicad_pcb path: {out}')
    ed = json.loads(Path(edits).read_text())
    if os.path.abspath(src) != os.path.abspath(out):
        shutil.copy(src, out)
    td = remove_teardrops(out, ed.get('rip_teardrops', []))
    res = rs_bridge.apply_edits(out, edits, out)
    res['teardrops_removed'] = td
    return res


def op_refill(a):
    from kopt import project
    project.fill_zones(a[0])
    return {'refilled': a[0]}


def op_unrouted(a):
    from kopt import connectivity as C
    from kopt.project import load_board
    b = load_board(a[0])
    total, per = C.unrouted(b, None, fill='--no-fill' not in a)
    return {'total': total, 'nets': len(per), 'per_net': per}


def op_info(a):
    import pcbnew
    from kopt.project import load_board
    b = load_board(a[0])
    b.BuildConnectivity()
    tracks = list(b.GetTracks())
    vias = [t for t in tracks if t.GetClass() == 'PCB_VIA']
    kinds, sizes, widths = {}, {}, {}
    names = {int(pcbnew.VIATYPE_THROUGH): 'through', int(pcbnew.VIATYPE_MICROVIA): 'micro'}
    for v in vias:
        k = names.get(int(v.GetViaType()), 'blind')
        kinds[k] = kinds.get(k, 0) + 1
        s = '%.3f/%.3f' % (pcbnew.ToMM(v.GetWidth(pcbnew.F_Cu)), pcbnew.ToMM(v.GetDrill()))
        sizes[s] = sizes.get(s, 0) + 1
    length = 0.0
    for t in tracks:
        if t.GetClass() != 'PCB_VIA':
            w = '%.3f' % pcbnew.ToMM(t.GetWidth())
            widths[w] = widths.get(w, 0) + 1
            length += pcbnew.ToMM(t.GetLength())
    fps = {f.GetReference(): [pcbnew.ToMM(f.GetPosition().x), pcbnew.ToMM(f.GetPosition().y), 'B' if f.IsFlipped() else 'F',
                              f.GetOrientationDegrees()] for f in b.GetFootprints()}
    return {'via_kinds': kinds, 'via_sizes': sizes, 'tracks': len(tracks) - len(vias), 'vias': len(vias), 'length_mm': round(length, 3),
            'footprints': fps, 'track_widths': widths, 'zones': len(list(b.Zones()))}


OPS = {'version': op_version, 'extract': op_extract, 'apply': op_apply, 'refill': op_refill, 'unrouted': op_unrouted, 'info': op_info}


def _power_ops():
    """the power ops (P3b / P4) live in their own modules"""
    import kopt_power
    import kopt_power_edit
    ops = dict(kopt_power.OPS)
    ops.update(kopt_power_edit.OPS)
    return ops


def main(argv):
    ops = dict(OPS)
    if argv and argv[0] not in OPS:
        ops.update(_power_ops())
    if not argv or argv[0] not in ops:
        _out({'error': 'usage: kopt_kicad.py ' + '|'.join(ops) + ' ARGS'}, 2)
    try:
        res = ops[argv[0]](argv[1:])
    except SystemExit:
        raise
    except Exception as e:
        import traceback
        _out({'error': f'{type(e).__name__}: {e}', 'trace': traceback.format_exc()[-2000:]}, 1)
    else:
        _out(res)


if __name__ == '__main__':
    main(sys.argv[1:])
