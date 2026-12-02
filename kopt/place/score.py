"""Placement metrics (board env). The same functions score an in-memory state (moved model copy) and a
written board (re-score guard), so the two agree except for float rounding.

  overlaps   same-side courtyard overlaps (kopt.metrics.overlaps)
  copper     movable parts whose courtyard touches existing tracks/vias (+ clearance) on their side
  outside    movable non-edge parts whose courtyard leaves the outline (inset by copper-to-edge)
  edge_fail  edge parts not mating outward / not flush within tolerance
  side_fail  parts on the bottom against the side rule
  hpwl       kopt.metrics.hpwl (all nets)
  area       outline bbox area
  moved      footprints whose position / orientation / side changed vs the input
"""
import copy
import math

import shapely

from .. import metrics
from ..config import rx
from ..edges import rot, SIDES
from .prep import outline_geom

PLACE_RANK = 'overlaps,copper,outside,edge_fail,side_fail,hpwl,area'
SHRINK_RANK = 'overlaps,copper,outside,edge_fail,side_fail,area,hpwl'


def moved_model(model, parts, state, outline_rect=None):
    """Shallow model copy with footprints moved to `state` (courtyards + pad centres + side)."""
    m = dict(model)
    fps = []
    for f in model['footprints']:
        r = f['ref']
        x, y, d = state[r]
        p = parts[r]
        if (x, y, d) == (p.x, p.y, 0) and not p.flip:
            fps.append(f); continue
        g = dict(f)
        g['x'], g['y'] = x, y
        g['rot'] = ((p.rot + d + 180) % 360) - 180
        g['side'] = p.side
        g['courtyard'] = [{'outer': [list(q) for q in poly], 'holes': []} for poly in p.geom(x, y, d)]
        pp = p.pad_pos(x, y, d)
        g['pads'] = [dict(pd, x=q[1], y=q[2], poly=None) for pd, q in zip(f['pads'], pp)]
        fps.append(g)
    m['footprints'] = fps
    if outline_rect:
        x0, y0, x1, y1 = outline_rect
        m['outline'] = [{'outer': [[x0, y0], [x1, y0], [x1, y1], [x0, y1]], 'holes': []}]
        m['outline_bbox'] = [x0 - 0.025, y0 - 0.025, x1 + 0.025, y1 + 0.025]
    return m


def outside_count(model, movable, edge_refs, margin):
    board = outline_geom(model)
    inner = (board.buffer(-margin, join_style='mitre') if margin > 0 else board).buffer(1e-6)
    n = 0
    for f in model['footprints']:
        if f['ref'] not in movable or f['ref'] in edge_refs:
            continue
        for c in f['courtyard']:
            if not inner.contains(shapely.Polygon(c['outer']).buffer(0)):
                n += 1; break
    return n


def edge_fail_state(model, parts, state):
    """Edge rule on a state, same semantics as kopt.edges.survey."""
    X0, Y0, X1, Y1 = model['outline_bbox']
    bad = []
    for r, p in parts.items():
        E = p.edge
        if not E:
            continue
        x, y, d = state[r]
        dw = rot(tuple(E['mate_world']), d)
        fx, fy = x + E['face_offset'] * dw[0], y + E['face_offset'] * dw[1]
        dist = {'W': fx - X0, 'E': X1 - fx, 'N': fy - Y0, 'S': Y1 - fy}
        side = min(dist, key=dist.get)
        out = SIDES[side]
        ok = dw[0] * out[0] + dw[1] * out[1] > 0.999 and E['tol'][0] - 1e-6 <= -dist[side] <= E['tol'][1] + 1e-6
        if not ok:
            bad.append(r)
    return bad


def edge_fail_model(model, parts):
    """Edge rule evaluated from footprint positions in a model (re-score path), same math as edge_fail_state."""
    state = {}
    for f in model['footprints']:
        p = parts.get(f['ref'])
        if p is None or not p.edge:
            continue
        d = int(round(((f['rot'] - p.rot) % 360) / 90.0)) * 90 % 360
        state[f['ref']] = (f['x'], f['y'], d)
    return edge_fail_state(model, {r: parts[r] for r in state}, state)


def side_fail(model, rule, allow):
    if rule != 'top-only':
        return 0
    a = rx(allow) if allow else None
    return sum(1 for f in model['footprints'] if f['side'] == 'B' and not (a and a.fullmatch(f['ref']))
               and not f['attrs'].get('board_only'))


def moved_count(model, model0):
    p0 = {f['ref']: (f['x'], f['y'], f['rot'], f['side']) for f in model0['footprints']}
    n = 0
    for f in model['footprints']:
        a = p0.get(f['ref'])
        if a is None:
            continue
        if abs(a[0] - f['x']) > 1e-4 or abs(a[1] - f['y']) > 1e-4 or abs(((a[2] - f['rot'] + 180) % 360) - 180) > 1e-3 or a[3] != f['side']:
            n += 1
    return n


def copper_hits(m, movable, copper):
    from shapely import STRtree
    if not copper:
        return 0
    trees = {s: STRtree(g) if g else None for s, g in copper.items()}
    n = 0
    for f in m['footprints']:
        if f['ref'] not in movable:
            continue
        tht = f['attrs'].get('tht')
        sides = ('F', 'B') if tht else (f['side'],)
        hit = False
        for c in f['courtyard']:
            G = shapely.Polygon(c['outer']).buffer(0)
            for s in sides:
                if trees.get(s) is not None and len(trees[s].query(G, predicate='intersects')):
                    hit = True
        n += hit
    return n


def score(m, model0, movable, edge_refs, margin, side_rule, bottom_allow, edge_fail, copper=None):
    ov, pairs = metrics.overlaps(m)
    return {'overlaps': ov, 'copper': copper_hits(m, movable, copper), 'outside': outside_count(m, movable, edge_refs, margin), 'edge_fail': edge_fail,
            'side_fail': side_fail(m, side_rule, bottom_allow), 'hpwl': metrics.hpwl(m),
            'area': metrics.area(m), 'moved': moved_count(m, model0)}
