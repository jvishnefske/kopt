"""Bridge to the Rust engine (rust/ -> kopt-rs): KiCad I/O stays here, compute runs in Rust.

  python -m kopt.rs_bridge model  BOARD.kicad_pcb MODEL.json          export the BoardModel
  python -m kopt.rs_bridge apply  BOARD.kicad_pcb EDITS.json OUT.kicad_pcb
  python -m kopt.rs_bridge route  PROJECT --work DIR [kopt-rs route flags...]   model -> kopt-rs -> board
  python -m kopt.rs_bridge explode PROJECT --work DIR [kopt-rs explode flags...]

Edits JSON (written by kopt-rs): rip_nets/rip_mode, rip_uuids, no_merge, moves [{ref,x,y,rot,side}], copper_moves [{uuid,dx,dy}],
routes {net: {segs:[{layer,a,b,w}], vias:[{xy,d,drill,layers}]}}, outline [x0,y0,x1,y1] | null.
The original .kicad_pro bytes are restored after every save (pcbnew rewrites it).
"""
import json
import os
import shutil
import subprocess
import sys


def binary():
    p = os.environ.get('KOPT_RS')
    if p:
        return p
    here = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
    for c in ('rust/target/release/kopt-rs', 'rust/target/debug/kopt-rs'):
        q = os.path.join(here, c)
        if os.path.exists(q):
            return q
    q = shutil.which('kopt-rs')
    if q:
        return q
    raise SystemExit('kopt-rs binary not found: cargo build --release in rust/ or set KOPT_RS')


def export_model(pcb, out):
    from . import model as M
    m = M.extract(pcb)
    M.save(m, out)
    return out


def _save(board, path):
    import pcbnew
    pro = os.path.splitext(path)[0] + '.kicad_pro'
    keep = open(pro, 'rb').read() if os.path.exists(pro) else None
    tmp = path + '.tmp.kicad_pcb'
    pcbnew.SaveBoard(tmp, board, True)
    os.replace(tmp, path)
    for ext in ('.kicad_pro', '.kicad_prl'):
        junk = tmp[:-len('.kicad_pcb')] + ext
        if os.path.exists(junk):
            os.remove(junk)
    if keep is not None:
        open(pro, 'wb').write(keep)


def apply_edits(pcb_in, edits_path, pcb_out):
    import pcbnew
    from . import writer
    from .project import load_board
    if not str(pcb_out).endswith('.kicad_pcb'):
        raise ValueError(f'output must be a .kicad_pcb path, pcbnew cannot reopen {pcb_out}')
    ed = json.load(open(edits_path))
    b = load_board(pcb_in)
    mode = ed.get('rip_mode') or 'none'
    if ed.get('rip_nets') and mode != 'none':
        if mode == 'existing':
            writer.rip(b, nets=set(ed['rip_nets']))
        elif mode.startswith('area:'):
            writer.rip(b, nets=set(ed['rip_nets']), area=tuple(map(float, mode[5:].split(','))))
    if ed.get('rip_uuids'):
        want = set(ed['rip_uuids'])
        for t in [t for t in b.GetTracks() if t.m_Uuid.AsString() in want]:
            b.Delete(t)
    for mv in ed.get('moves', []):
        writer.move_footprint(b, mv['ref'], mv['x'], mv['y'], mv.get('rot'), mv.get('side'))
    cm = {c['uuid']: (c['dx'], c['dy']) for c in ed.get('copper_moves', [])}
    if cm:
        for t in b.GetTracks():
            d = cm.get(t.m_Uuid.AsString())
            if d:
                t.Move(pcbnew.VECTOR2I(pcbnew.FromMM(d[0]), pcbnew.FromMM(d[1])))
    routes = {}
    for net, r in ed.get('routes', {}).items():
        routes[net] = {'segs': [(s['layer'], tuple(s['a']), tuple(s['b']), s['w']) for s in r['segs']],
                       'vias': [(tuple(v['xy']), v['d'], v['drill'], v.get('layers')) for v in r['vias']]}
    # `no_merge`: the engine's segments are final (it has merged them itself and split trunks at T junctions)
    nt, nv = writer.add_routes(b, routes, merge=not ed.get('no_merge', False)) if routes else (0, 0)
    if ed.get('outline'):
        writer.set_rect_outline(b, *ed['outline'])
    _save(b, pcb_out)
    return {'tracks': nt, 'vias': nv, 'moves': len(ed.get('moves', [])), 'copper_moves': len(cm)}


def run(cmd, project, work, rs_args, out=None):
    from . import project as P
    ws = P.Workspace(project, work)
    os.makedirs(work, exist_ok=True)
    mpath = os.path.join(work, 'model.json')
    export_model(ws.pcb, mpath)
    edits = os.path.join(work, 'edits.json')
    argv = [binary(), cmd, '--model', mpath, '--work', os.path.join(work, 'rs'), '--out', edits] + list(rs_args)
    print('$ ' + ' '.join(argv), file=sys.stderr, flush=True)
    rc = subprocess.call(argv)
    if rc != 0:
        raise SystemExit(rc)
    dst = out or os.path.join(work, 'result.kicad_pcb')
    if dst.endswith('.kicad_pcb') and os.path.dirname(os.path.abspath(dst)) != ws.proj:
        tmp_in = ws.pcb
    else:
        tmp_in = ws.pcb
    res = apply_edits(tmp_in, edits, ws.pcb)
    if out:
        shutil.copy2(ws.pcb, out)
    print(json.dumps({'applied': res, 'board': ws.pcb}), file=sys.stderr)
    return ws


def main(argv=None):
    argv = list(sys.argv[1:] if argv is None else argv)
    if not argv:
        raise SystemExit(__doc__)
    cmd = argv.pop(0)
    if cmd == 'model':
        export_model(argv[0], argv[1])
    elif cmd == 'apply':
        print(json.dumps(apply_edits(argv[0], argv[1], argv[2])))
    elif cmd in ('route', 'explode'):
        project = argv.pop(0)
        work = 'work-rs'
        out = None
        if '--work' in argv:
            i = argv.index('--work'); work = argv[i + 1]; del argv[i:i + 2]
        if '--out' in argv:
            i = argv.index('--out'); out = argv[i + 1]; del argv[i:i + 2]
        run(cmd, project, os.path.abspath(work), argv, out)
    else:
        raise SystemExit(__doc__)


if __name__ == '__main__':
    main()
