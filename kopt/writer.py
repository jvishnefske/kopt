"""Board edits (board env, pcbnew): rip-up, add tracks/vias, move/flip footprints, rectangular outline.
Port of tools/bus/build_lat.py + topo/realize.py writers, with no net-name or ref knowledge."""
import math

import pcbnew

from .geom import snap, merge_collinear

MM = pcbnew.FromMM


def layer_ids(board):
    return {board.GetStandardLayerName(l): l for l in board.GetEnabledLayers().CuStack()}


def V(p):
    return pcbnew.VECTOR2I(MM(snap(p[0])), MM(snap(p[1])))


def rip(board, nets=None, area=None, layers=None, keep=None):
    """Remove tracks/vias of `nets` (set of names; None = all) inside `area` (x0,y0,x1,y1; None = anywhere) on
    `layers` (canonical names; None = all). keep(item) -> True protects an item (locked items are kept)."""
    L = {v: k for k, v in layer_ids(board).items()}
    rm = []
    for t in board.GetTracks():
        if nets is not None and t.GetNetname() not in nets:
            continue
        if t.IsLocked():
            continue
        if keep and keep(t):
            continue
        if t.GetClass() == 'PCB_VIA':
            p = t.GetPosition()
            if area and not _in(area, p):
                continue
        else:
            if layers and L.get(t.GetLayer()) not in layers:
                continue
            if area and not (_in(area, t.GetStart()) and _in(area, t.GetEnd())):
                continue
        rm.append(t)
    for t in rm:
        # Delete, not Remove: after Remove() the dropped Python proxies corrupt SWIG's type map and every later
        # pcbnew.LoadBoard() in the process returns a raw SwigPyObject (KiCad 10.0.8)
        board.Delete(t)
    return len(rm)


def _in(area, p):
    x, y = pcbnew.ToMM(p.x), pcbnew.ToMM(p.y)
    return area[0] <= x <= area[2] and area[1] <= y <= area[3]


def add_routes(board, routes, merge=True):
    """routes: {net: {'segs': [(layer, a, b, w)], 'vias': [((x,y), d, drill, layers|None)]}}"""
    ids = layer_ids(board)
    nets = {str(k): v for k, v in board.GetNetsByName().items()}
    nt = nv = 0
    for name, r in routes.items():
        net = nets.get(name)
        if net is None:
            raise KeyError(f'net not on board: {name}')
        segs = r['segs']
        if merge:
            segs = merge_segments(segs)
        for l, a, b, w in segs:
            if tuple(a) == tuple(b):
                continue
            tr = pcbnew.PCB_TRACK(board)
            tr.SetStart(V(a)); tr.SetEnd(V(b)); tr.SetWidth(MM(w)); tr.SetLayer(ids[l]); tr.SetNet(net)
            board.Add(tr); nt += 1
        for xy, d, drill, ls in r['vias']:
            v = pcbnew.PCB_VIA(board)
            v.SetViaType(pcbnew.VIATYPE_THROUGH)
            v.SetPosition(V(xy)); v.SetWidth(MM(d)); v.SetDrill(MM(drill)); v.SetNet(net)
            if ls and len(ls) >= 2 and (ls[0] != 'F.Cu' or ls[-1] != 'B.Cu'):
                v.SetViaType(pcbnew.VIATYPE_BLIND)
                v.SetLayerPair(ids[ls[0]], ids[ls[-1]])
            board.Add(v); nv += 1
    return nt, nv


def merge_segments(segs):
    """Chain consecutive same-layer same-width segments and merge collinear runs."""
    out = []
    run = None
    for l, a, b, w in segs:
        a, b = tuple(a), tuple(b)
        if run and run[0] == l and run[2] == w and run[1][-1] == a:
            run[1].append(b)
        else:
            if run:
                out.append(run)
            run = [l, [a, b], w]
    if run:
        out.append(run)
    res = []
    for l, pts, w in out:
        pts = merge_collinear(pts)
        res += [(l, p, q, w) for p, q in zip(pts, pts[1:])]
    return res


def move_footprint(board, ref, x=None, y=None, rot=None, side=None):
    f = board.FindFootprintByReference(ref)
    if f is None:
        raise KeyError(ref)
    if side is not None and (side == 'B') != f.IsFlipped():
        f.Flip(f.GetPosition(), pcbnew.FLIP_DIRECTION_TOP_BOTTOM if hasattr(pcbnew, 'FLIP_DIRECTION_TOP_BOTTOM') else False)
    if rot is not None:
        f.SetOrientationDegrees(rot)
    if x is not None:
        f.SetPosition(V((x, y)))
    return f


def set_rect_outline(board, x0, y0, x1, y1, width=0.05):
    """Replace Edge.Cuts graphics (board-level, not footprint-owned) by one rectangle."""
    rm = [d for d in board.GetDrawings() if d.GetLayer() == pcbnew.Edge_Cuts]
    for d in rm:
        board.Remove(d)
    s = pcbnew.PCB_SHAPE(board)
    s.SetShape(pcbnew.SHAPE_T_RECT)
    s.SetStart(V((x0, y0))); s.SetEnd(V((x1, y1)))
    s.SetLayer(pcbnew.Edge_Cuts); s.SetWidth(MM(width))
    board.Add(s)
    return len(rm)
