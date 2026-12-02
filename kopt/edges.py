"""Edge-connector rules (board env). Generalises check_edges.TABLE: the mating direction comes from
[edge_footprints] in kopt.toml keyed by a regex on the footprint name (lib id without the library):

    [edge_footprints]
    "USB_C_Receptacle_.*" = { mate = [0, 1], face = "fab" }      # local unit vector; face = number | fab | crt
    "RJ45_.*"             = { mate = [0, -1], face = "fab", tol = [-0.6, 0.3] }

Parts not in the table can be named explicitly (--edge REF:N|S|E|W, or REF:auto = nearest side), or picked by a
config regex on the reference ([edges] auto = "regex") among parts whose courtyard touches the outline bounding
box within `auto_margin`: mate = outward normal of that edge, face = courtyard extreme. Nothing is auto-detected
without being asked (`kopt inspect` lists candidates).
Rule: the mating vector rotated by the part's orientation points out through the nearest outline side and
the front face sits within tol of that side (negative = recessed, positive = overhang). Pads keep the board
copper-to-edge clearance (checked by DRC).
"""
import math
import re

import pcbnew

from .geom import rot_pt

MM = pcbnew.ToMM
DEFAULT_TOL = (-0.6, 0.3)
SIDES = {'W': (-1, 0), 'E': (1, 0), 'N': (0, -1), 'S': (0, 1)}


def rot(u, deg):
    t = math.radians(deg); c, s = math.cos(t), math.sin(t)
    return (u[0] * c + u[1] * s, -u[0] * s + u[1] * c)


def local_extreme(f, layer, u):
    """Max over the footprint's graphics on `layer` of (local point . u), at orientation 0, unflipped."""
    g = pcbnew.FOOTPRINT(f)
    if g.IsFlipped():
        g.Flip(g.GetPosition(), pcbnew.FLIP_DIRECTION_TOP_BOTTOM)
    g.SetOrientationDegrees(0); g.SetPosition(pcbnew.VECTOR2I(0, 0))
    best = None
    for it in g.GraphicalItems():
        if it.GetLayer() != layer or not isinstance(it, pcbnew.PCB_SHAPE):
            continue
        pts = []
        try:
            for p in it.GetCorners() if it.GetShape() == pcbnew.SHAPE_T_RECT else [it.GetStart(), it.GetEnd()]:
                pts.append(p)
        except Exception:
            q = it.GetBoundingBox(); pts = [q.GetOrigin(), q.GetEnd()]
        if it.GetShape() not in (pcbnew.SHAPE_T_SEGMENT, pcbnew.SHAPE_T_RECT, pcbnew.SHAPE_T_POLY):
            q = it.GetBoundingBox(); hw = it.GetWidth() / 2
            pts = [pcbnew.VECTOR2I(int(q.GetLeft() + hw), int(q.GetTop() + hw)),
                   pcbnew.VECTOR2I(int(q.GetRight() - hw), int(q.GetBottom() - hw))]
        for p in pts:
            d = MM(p.x) * u[0] + MM(p.y) * u[1]
            best = d if best is None else max(best, d)
    return best


def table_entry(cfg, fp_name):
    for pat, e in (cfg.get('edge_footprints') or {}).items():
        if re.fullmatch(pat, fp_name):
            return e
    return None


def candidates(board, margin=0.5):
    """Footprints whose courtyard touches the outline bounding box within margin: {ref: side}."""
    E = board.GetBoardEdgesBoundingBox()
    X0, Y0, X1, Y1 = MM(E.GetLeft()), MM(E.GetTop()), MM(E.GetRight()), MM(E.GetBottom())
    out = {}
    for f in board.GetFootprints():
        cy = f.GetCourtyard(pcbnew.B_CrtYd if f.IsFlipped() else pcbnew.F_CrtYd)
        if not cy.OutlineCount():
            continue
        bb = cy.BBox()
        d = {'W': MM(bb.GetLeft()) - X0, 'E': X1 - MM(bb.GetRight()), 'N': MM(bb.GetTop()) - Y0, 'S': Y1 - MM(bb.GetBottom())}
        side = min(d, key=d.get)
        if d[side] <= margin:
            out[f.GetReference()] = side
    return out


def parse_edge_args(specs):
    """['J1:N', 'J2:auto'] -> {ref: side|'auto'}"""
    out = {}
    for s in specs or []:
        for t in s.split(','):
            if ':' in t:
                r, sd = t.split(':', 1)
                out[r] = sd.upper() if sd.lower() != 'auto' else 'auto'
    return out


def survey(board, cfg, explicit=None, auto_margin=0.5, only=None):
    """{ref: {fp, pos, rot, faces, edge, over, ok, source, mate_world, face_offset}} for edge parts."""
    E = board.GetBoardEdgesBoundingBox()
    X0, Y0, X1, Y1 = MM(E.GetLeft()), MM(E.GetTop()), MM(E.GetRight()), MM(E.GetBottom())
    rows = {}
    for f in board.GetFootprints():
        ref = f.GetReference()
        if only is not None and ref not in only:
            continue
        name = f.GetFPID().GetLibItemName().wx_str() if hasattr(f.GetFPID().GetLibItemName(), 'wx_str') else str(f.GetFPID().GetLibItemName())
        e = table_entry(cfg, name)
        px, py = MM(f.GetPosition().x), MM(f.GetPosition().y)
        flipped = f.IsFlipped()
        source = 'table'
        want = (explicit or {}).get(ref)
        auto_rx = (cfg.get('edges') or {}).get('auto')
        if e is None and want is None and not (auto_rx and re.fullmatch(auto_rx, ref)):
            continue
        if e is None:
            cy = f.GetCourtyard(pcbnew.B_CrtYd if flipped else pcbnew.F_CrtYd)
            if not cy.OutlineCount():
                continue
            bb = cy.BBox()
            bx0, by0, bx1, by1 = MM(bb.GetLeft()), MM(bb.GetTop()), MM(bb.GetRight()), MM(bb.GetBottom())
            d = {'W': bx0 - X0, 'E': X1 - bx1, 'N': by0 - Y0, 'S': Y1 - by1}
            side = min(d, key=d.get) if want in (None, 'auto') else want
            if want is None and d[side] > auto_margin:
                continue
            source = 'explicit' if want else 'auto'
            dw = SIDES[side]
            ext = {'W': -bx0, 'E': bx1, 'N': -by0, 'S': by1}[side]
            off = ext - (px * dw[0] + py * dw[1])
            tol = DEFAULT_TOL
        else:
            u = tuple(e['mate'])
            if isinstance(e['mate'], (int, float)):
                u = (math.cos(math.radians(e['mate'])), -math.sin(math.radians(e['mate'])))
            face = e.get('face', 'fab')
            if isinstance(face, str):
                lay = pcbnew.F_Fab if face == 'fab' else pcbnew.F_CrtYd
                off = local_extreme(f, lay, u)
                if off is None:
                    continue
            else:
                off = float(face)
            uu = (u[0] * (-1 if flipped else 1), u[1])
            dw = rot(uu, f.GetOrientationDegrees())
            tol = tuple(e.get('tol', DEFAULT_TOL))
        fx, fy = px + off * dw[0], py + off * dw[1]
        dist = {'W': fx - X0, 'E': X1 - fx, 'N': fy - Y0, 'S': Y1 - fy}
        side = min(dist, key=dist.get)
        out = SIDES[side]
        dot = dw[0] * out[0] + dw[1] * out[1]
        over = -dist[side]
        facing = {(-1, 0): 'W', (1, 0): 'E', (0, -1): 'N', (0, 1): 'S'}.get((round(dw[0]), round(dw[1])), f'{dw[0]:.2f},{dw[1]:.2f}')
        ok = dot > 0.999 and tol[0] - 1e-6 <= over <= tol[1] + 1e-6
        rows[ref] = {'fp': name, 'pos': (round(px, 4), round(py, 4)), 'rot': f.GetOrientationDegrees(), 'faces': facing,
                     'edge': side, 'over': round(over, 4), 'ok': ok, 'source': source, 'mate_world': dw,
                     'face_offset': off, 'tol': tol}
    return rows
