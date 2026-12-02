"""Placement preparation (board env): parts with local geometry, movable set, edge parts, items for the
CP-SAT model, rasterised fixed obstacles, objective nets, and the conversion back to footprint positions.

Frames: every Part keeps its geometry relative to its reference point in its *base* frame = the orientation
it will have at delta 0 (current orientation, after a side flip when the side rule moves it). A placement
state is {ref: (x, y, delta)}: absolute reference position + rotation delta (multiple of 90 deg) vs base.
"""
import collections
import math
import re

import shapely
from shapely import STRtree

from ..geom import rot_pt, snap
from ..config import rx, net_match
from .cluster import rot_bb

ROT_ALL = (0, 90, 180, 270)


def norm_deg(d):
    d = ((d + 180.0) % 360.0) - 180.0
    return 180.0 if abs(d + 180.0) < 1e-6 else round(d, 6)


class Part:
    __slots__ = ('ref', 'x', 'y', 'rot', 'side', 'side0', 'tht', 'flip', 'movable', 'edge', 'sheet', 'court',
                 'pads', 'bbox', 'halo', 'lib_id', 'npads', 'why_frozen')

    def __repr__(self):
        return f'Part({self.ref} {self.x:.2f},{self.y:.2f} r{self.rot} {self.side} mov={self.movable})'

    def geom(self, x, y, delta):
        """Courtyard polygons (board coords) for a state."""
        return [[(x + q[0], y + q[1]) for q in (rot_pt(p, delta) for p in poly)] for poly in self.court]

    def pad_pos(self, x, y, delta):
        return [(n, x + q[0], y + q[1]) for n, q in ((n, rot_pt((dx, dy), delta)) for n, dx, dy in self.pads)]

    def bbox_at(self, x, y, delta):
        b = rot_bb(self.bbox, delta)
        return (x + b[0], y + b[1], x + b[2], y + b[3])


def _rel_from_model(f):
    x, y = f['x'], f['y']
    court = [[(p[0] - x, p[1] - y) for p in c['outer']] for c in f['courtyard']]
    if not court:
        bx0, by0, bx1, by1 = f['fp_bbox']
        court = [[(bx0 - x, by0 - y), (bx1 - x, by0 - y), (bx1 - x, by1 - y), (bx0 - x, by1 - y)]]
    pads = [(p['net'], p['x'] - x, p['y'] - y) for p in f['pads']]
    return court, pads


def _rel_flipped(board, ref):
    """Geometry after a top/bottom flip, read from pcbnew on a copy (same call the writer uses)."""
    import pcbnew
    from ..model import _poly_set
    f = board.FindFootprintByReference(ref)
    g = pcbnew.FOOTPRINT(f)
    g.Flip(g.GetPosition(), pcbnew.FLIP_DIRECTION_TOP_BOTTOM)
    MM = pcbnew.ToMM
    x, y = MM(g.GetPosition().x), MM(g.GetPosition().y)
    cy = g.GetCourtyard(pcbnew.B_CrtYd if g.IsFlipped() else pcbnew.F_CrtYd)
    polys = _poly_set(cy) if cy.OutlineCount() else []
    court = [[(p[0] - x, p[1] - y) for p in c['outer']] for c in polys]
    if not court:
        bb = g.GetBoundingBox(False)
        bx0, by0, bx1, by1 = MM(bb.GetLeft()), MM(bb.GetTop()), MM(bb.GetRight()), MM(bb.GetBottom())
        court = [[(bx0 - x, by0 - y), (bx1 - x, by0 - y), (bx1 - x, by1 - y), (bx0 - x, by1 - y)]]
    pads = [(p.GetNetname(), MM(p.GetPosition().x) - x, MM(p.GetPosition().y) - y) for p in g.Pads()]
    return court, pads, g.GetOrientationDegrees()


def _sheet_match(spec, f):
    name = spec[len('sheet:'):]
    return name in (f.get('sheet') or '') or name == f.get('sheetfile')


def frozen_set(model, a, cfg, routed):
    """Refs that must not move, with the reason."""
    why = {}
    specs = list(getattr(a, 'freeze', None) or [])
    mode_routed = True
    regs = []
    for s in specs:
        if s in ('routed', 'none'):
            mode_routed = s == 'routed'
            continue
        regs.append(s)
    if not specs:
        mode_routed = True
    free = rx(a.free) if getattr(a, 'free', None) else None
    areas = []
    for fa in getattr(a, 'freeze_area', None) or []:
        if re.fullmatch(r'[-0-9.]+(,[-0-9.]+){3}', fa):
            areas.append(shapely.box(*map(float, fa.split(','))))
        else:
            for ra in model['rule_areas']:
                if ra['name'] == fa:
                    areas.append(shapely.union_all([shapely.Polygon(o['outer'], o['holes']) for o in ra['outline']]))
    for f in model['footprints']:
        r = f['ref']
        reason = None
        if f['locked']:
            reason = 'locked'
        elif mode_routed and r in routed:
            reason = 'routed'
        else:
            for s in regs:
                if s.startswith('sheet:'):
                    if _sheet_match(s, f):
                        reason = s
                elif rx(s).fullmatch(r):
                    reason = 'freeze'
                if reason:
                    break
            if not reason and areas:
                pt = shapely.Point(f['x'], f['y'])
                if any(g.contains(pt) for g in areas):
                    reason = 'freeze-area'
        if reason and free is not None and free.fullmatch(r) and reason != 'locked':
            reason = None
        if reason:
            why[r] = reason
    return why


def build_parts(model, board, a, cfg, routed, edge_rows):
    """{ref: Part}. edge_rows: kopt.edges.survey output."""
    why = frozen_set(model, a, cfg, routed)
    side_rule = getattr(a, 'side', None) or cfg.get('side', {}).get('rule', 'any')
    allow = rx(getattr(a, 'bottom_allow', None) or cfg.get('side', {}).get('bottom_allow'))
    parts = {}
    for f in model['footprints']:
        if f['attrs'].get('board_only') and not f['pads']:
            # graphics-only footprints (logos) stay put
            pass
        p = Part()
        p.ref, p.x, p.y, p.rot = f['ref'], f['x'], f['y'], f['rot']
        p.side0 = f['side']; p.side = f['side']
        p.tht = bool(f['attrs']['tht']) or any(pd['type'] in ('pth', 'npth') for pd in f['pads'])
        p.lib_id = f['lib_id']
        p.sheet = f.get('sheet')
        p.movable = f['ref'] not in why
        p.why_frozen = why.get(f['ref'])
        p.edge = edge_rows.get(f['ref'])
        p.flip = False
        court, pads = _rel_from_model(f)
        if p.movable and side_rule == 'top-only' and f['side'] == 'B' and not (allow and allow.fullmatch(f['ref'])):
            court, pads, newrot = _rel_flipped(board, f['ref'])
            p.flip, p.side, p.rot = True, 'F', newrot
            p.edge = None
        p.court, p.pads = court, pads
        p.npads = len(pads)
        xs = [q[0] for c in court for q in c]; ys = [q[1] for c in court for q in c]
        p.bbox = (min(xs), min(ys), max(xs), max(ys))
        p.halo = {s: 0.0 for s in 'NSEW'}
        parts[p.ref] = p
    return parts


def initial_state(parts):
    return {r: (p.x, p.y, 0) for r, p in parts.items()}


# ---------------------------------------------------------------- rasterisation of fixed obstacles
def rasterize(geoms, O, g, nx, ny, pad=2):
    """Disjoint grid rects [x, y, w, h] covering every cell that meets the interior of any geometry."""
    cells = set()
    for G in geoms:
        if G is None or G.is_empty:
            continue
        x0, y0, x1, y1 = G.bounds
        i0 = max(-pad, int(math.floor((x0 - O[0]) / g))); i1 = min(nx + pad, int(math.ceil((x1 - O[0]) / g)))
        j0 = max(-pad, int(math.floor((y0 - O[1]) / g))); j1 = min(ny + pad, int(math.ceil((y1 - O[1]) / g)))
        if i1 <= i0 or j1 <= j0:
            continue
        ii, jj, boxes = [], [], []
        e = 1e-6
        for i in range(i0, i1):
            for j in range(j0, j1):
                ii.append(i); jj.append(j)
                boxes.append(shapely.box(O[0] + i * g + e, O[1] + j * g + e, O[0] + (i + 1) * g - e, O[1] + (j + 1) * g - e))
        hit = shapely.intersects(boxes, G)
        for i, j, h in zip(ii, jj, hit):
            if h:
                cells.add((i, j))
    return cells_to_rects(cells)


def cells_to_rects(cells):
    rows = collections.defaultdict(list)
    for i, j in cells:
        rows[j].append(i)
    runs = collections.defaultdict(list)           # (i0, len) -> [j...]
    for j, xs in rows.items():
        xs.sort()
        s = xs[0]; prev = s
        for x in xs[1:] + [None]:
            if x is not None and x == prev + 1:
                prev = x; continue
            runs[(s, prev - s + 1)].append(j)
            if x is not None:
                s = prev = x
    rects = []
    for (i0, w), js in runs.items():
        js.sort()
        s = js[0]; prev = s
        for j in js[1:] + [None]:
            if j is not None and j == prev + 1:
                prev = j; continue
            rects.append([i0, s, w, prev - s + 1])
            if j is not None:
                s = prev = j
    return rects


def outline_geom(model):
    if not model['outline']:
        return shapely.box(*model['outline_bbox'])
    return shapely.union_all([shapely.Polygon(o['outer'], o['holes']) for o in model['outline']])


def copper_geoms(model, clearance):
    """Existing tracks / vias as keep-out geometry per side: {'F': [...], 'B': [...]} (vias on both).
    Inflated by w/2 + clearance so a courtyard that avoids them keeps its pads clear."""
    out = {'F': [], 'B': []}
    for t in model['tracks']:
        s = 'F' if t['layer'] == 'F.Cu' else ('B' if t['layer'] == 'B.Cu' else None)
        if s is None:
            continue
        G = shapely.LineString([t['a'], t['b']]) if t['a'] != t['b'] else shapely.Point(t['a'])
        out[s].append(G.buffer(t['w'] / 2 + clearance, quad_segs=4))
    for v in model['vias']:
        G = shapely.Point(v['x'], v['y']).buffer(v['d'] / 2 + clearance, quad_segs=4)
        out['F'].append(G); out['B'].append(G)
    return out


def forbidden_geoms(model, parts, state, frame, margin, fixed_refs, clip=None, copper=None):
    """{'F': [geoms], 'B': [geoms]}: courtyards of fixed_refs (THT on both sides), no-footprint keepouts and
    the area outside the outline inset by margin (copper-to-edge). clip: shapely box limiting the result."""
    O, g, nx, ny = frame['O'], frame['g'], frame['nx'], frame['ny']
    board = outline_geom(model)
    # only the non-rectangular part of the outline: the bbox margin is a containment constraint in the model,
    # and edge parts may overhang the bbox
    bb = shapely.box(*board.bounds)
    outside = bb.difference(board)
    if not outside.is_empty and outside.area > 1e-6:
        outside = outside.buffer(margin, join_style='mitre').intersection(bb)
    else:
        outside = shapely.Polygon()
    out = {}
    for s, layer in (('F', 'F.Cu'), ('B', 'B.Cu')):
        geoms = [outside]
        for r in fixed_refs:
            p = parts[r]
            if p.side != s and not p.tht:
                continue
            x, y, d = state[r]
            for poly in p.geom(x, y, d):
                G = shapely.Polygon(poly)
                geoms.append(G if G.is_valid else G.buffer(0))
        for ra in model['rule_areas']:
            if ra.get('no_footprints') and layer in ra['layers']:
                geoms.append(shapely.union_all([shapely.Polygon(o['outer'], o['holes']) for o in ra['outline']]))
        if copper:
            geoms += copper[s]
        if clip is not None:
            geoms = [G.intersection(clip) for G in geoms]
        out[s] = [G for G in geoms if not G.is_empty]
    return out


def frame_for(model, g, bbox=None):
    x0, y0, x1, y1 = bbox or outline_geom(model).bounds
    O = (x0, y0)
    return {'O': O, 'g': g, 'nx': int(math.ceil((x1 - x0) / g)), 'ny': int(math.ceil((y1 - y0) / g)),
            'x1': (x1 - x0) / g, 'y1': (y1 - y0) / g}


# ---------------------------------------------------------------- items
class Item:
    def __init__(self, iid, anchor, members, side):
        self.id, self.anchor, self.members, self.side = iid, anchor, members, side
        self.rel_rect = None        # base frame bbox incl. halo (rel to anchor ref)
        self.pins = []              # [(ref, pad_index, net, dx, dy)] rel to anchor ref, base frame
        self.deltas = [0]
        self.rot_data = []          # per delta: (rx0, ry0, w, h)


def make_items(parts, clusters, movable_refs, rot_abs, grid):
    """Items: clusters (anchor + members, rigid) and single movable parts."""
    in_cluster = {m[0] for mem in clusters.values() for m in mem}
    items = []
    for r in sorted(movable_refs):
        if r in in_cluster:
            continue
        p = parts[r]
        members = [(r, 0.0, 0.0, 0)] + [m for m in clusters.get(r, [])]
        side = 'both' if p.tht else p.side
        it = Item(r, r, members, side)
        # base rect: anchor bbox + halo, members' bboxes
        ax0, ay0, ax1, ay1 = p.bbox
        h = p.halo
        rects = [(ax0 - h['W'], ay0 - h['N'], ax1 + h['E'], ay1 + h['S'])]
        for (mr, dx, dy, drot) in members[1:]:
            b = rot_bb(parts[mr].bbox, drot)
            rects.append((dx + b[0], dy + b[1], dx + b[2], dy + b[3]))
            if parts[mr].tht:
                it.side = 'both'
        it.rel_rect = (min(q[0] for q in rects), min(q[1] for q in rects), max(q[2] for q in rects), max(q[3] for q in rects))
        for (mr, dx, dy, drot) in members:
            for k, (net, px, py) in enumerate(parts[mr].pads):
                q = rot_pt((px, py), drot)
                it.pins.append((mr, k, net, dx + q[0], dy + q[1]))
        if rot_abs == 'keep':
            deltas = [0]
        else:
            deltas = sorted({int(round((ra - p.rot) % 360)) % 360 for ra in rot_abs} | {0})
            deltas = [d for d in deltas if d % 90 == 0] or [0]
        if p.edge:
            deltas = [d for d in deltas if _edge_ok(p.edge, d)] or [0]
        it.deltas = deltas
        for d in deltas:
            b = rot_bb(it.rel_rect, d)
            w = int(math.ceil((b[2] - b[0]) / grid - 1e-9)); hh = int(math.ceil((b[3] - b[1]) / grid - 1e-9))
            it.rot_data.append((b[0], b[1], max(1, w), max(1, hh)))
        items.append(it)
    return items


SIDE_N = {'W': (-1, 0), 'E': (1, 0), 'N': (0, -1), 'S': (0, 1)}


def _edge_dir(edge, delta):
    from ..edges import rot
    return rot(tuple(edge['mate_world']), delta)


def _edge_ok(edge, delta):
    u = _edge_dir(edge, delta)
    n = SIDE_N[edge['edge']]
    return u[0] * n[0] + u[1] * n[1] > 0.999


def item_state_to_parts(it, parts, X, Y, k, frame):
    """Corner (grid) + rotation index -> {ref: (x, y, delta)} for all members."""
    rx0, ry0, w, h = it.rot_data[k]
    d = it.deltas[k]
    O, g = frame['O'], frame['g']
    ax, ay = O[0] + X * g - rx0, O[1] + Y * g - ry0
    out = {}
    for (mr, dx, dy, drot) in it.members:
        q = rot_pt((dx, dy), d)
        out[mr] = (snap(ax + q[0]), snap(ay + q[1]), (drot + d) % 360)
    return out


def part_corner(it, parts, state, frame):
    """Current corner (grid, rounded) + rotation index of an item, from the anchor's state."""
    ax, ay, ad = state[it.anchor]
    try:
        k = it.deltas.index(ad % 360)
    except ValueError:
        k = 0
    rx0, ry0, w, h = it.rot_data[k]
    O, g = frame['O'], frame['g']
    return [int(round((ax + rx0 - O[0]) / g)), int(round((ay + ry0 - O[1]) / g)), k]


def edge_spec(it, parts, k, frame, edges_var):
    """Integer [lo, hi] for the edge constraint of an edge item at rotation k (see cpsat_place)."""
    p = parts[it.anchor]
    E = p.edge
    if not E:
        return None
    d = it.deltas[k]
    u = _edge_dir(E, d)
    rx0, ry0, w, h = it.rot_data[k]
    g = frame['g']
    off = E['face_offset']
    side = E['edge']
    lo_mm, hi_mm = E['tol'][0] + 0.03, E['tol'][1] - 0.03      # margin for the Edge.Cuts line width
    # face coordinate relative to the item corner (mm)
    c = (off * u[0] - rx0) if side in ('W', 'E') else (off * u[1] - ry0)
    if side in ('N', 'W'):
        # over = e*g - (V*g + c) in [lo, hi]  ->  e - V in [(lo + c)/g, (hi + c)/g]
        lo, hi = (lo_mm + c) / g, (hi_mm + c) / g
    else:
        # over = V*g + c - e*g in [lo, hi]   ->  V - e in [(lo - c)/g, (hi - c)/g]
        lo, hi = (lo_mm - c) / g, (hi_mm - c) / g
    if edges_var:
        return {'side': side, 'lo': int(math.ceil(lo - 1e-9)), 'hi': int(math.floor(hi + 1e-9))}
    # constant edges: the solver folds floats; keep floats (exact)
    return {'side': side, 'lo': lo, 'hi': hi}


def objective_nets(model, parts, items, frame, state, max_net_pads=40, zone_weight=0.0, skip=None):
    """Nets for the HPWL objective in job format + pin tables per item. Pins of frozen parts are constants."""
    zone_nets = {z['net'] for z in model['zones'] if z['net']}
    owner = {}
    for idx, it in enumerate(items):
        for (mr, k, net, dx, dy) in it.pins:
            owner.setdefault(mr, idx)
    by_net = collections.defaultdict(list)
    for r, p in parts.items():
        for k, (net, dx, dy) in enumerate(p.pads):
            if net:
                by_net[net].append((r, k))
    pin_index = [dict() for _ in items]       # (ref, pad_k) -> pin idx
    pin_list = [[] for _ in items]
    nets = []
    O, g = frame['O'], frame['g']
    for net, pins in by_net.items():
        if len(pins) < 2 or len(pins) > max_net_pads:
            continue
        if skip is not None and net_match(skip, net):
            continue
        w = zone_weight if net in zone_nets else 1.0
        if w <= 0:
            continue
        out = []
        seen_items = set()
        consts = set()
        for r, k in pins:
            if r in owner:
                idx = owner[r]
                key = (r, k)
                if key not in pin_index[idx]:
                    pin_index[idx][key] = len(pin_list[idx]); pin_list[idx].append(key)
                out.append([idx, pin_index[idx][key]]); seen_items.add(idx)
            else:
                x, y, d = state[r]
                _, px, py = parts[r].pad_pos(x, y, d)[k]
                c = (round((px - O[0]) / g, 3), round((py - O[1]) / g, 3))
                if c not in consts:
                    consts.add(c); out.append(['c', c[0], c[1]])
        if not seen_items or (len(seen_items) == 1 and not consts):
            continue
        nets.append({'w': w, 'pins': out, 'net': net})
    return nets, pin_list


def item_rots_json(it, parts, pin_list, frame, edges_var):
    pinrel = {(mr, k): (dx, dy) for (mr, k, net, dx, dy) in it.pins}
    g = frame['g']
    rots = []
    for k, d in enumerate(it.deltas):
        rx0, ry0, w, h = it.rot_data[k]
        pins = []
        for key in pin_list:
            q = rot_pt(pinrel[key], d)
            pins.append([int(round((q[0] - rx0) / g)), int(round((q[1] - ry0) / g))])
        r = {'k': d, 'w': w, 'h': h, 'pins': pins}
        es = edge_spec(it, parts, k, frame, edges_var)
        if es:
            r['edge'] = es
        rots.append(r)
    return rots
