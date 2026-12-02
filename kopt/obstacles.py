"""ONE obstacle model for every stage (board env: shapely).

Every copper item is (base geometry, radius): a track is its centreline + w/2, a via or round pad a point +
d/2, a polygon pad its exact (ERROR_OUTSIDE) polygon + 0. Clearance between two items is then exact:

    shapely.distance(a.base, b.base) - a.r - b.r >= clearance(a.net, b.net)

with no buffering error. Holes are separate items (point + drill/2) checked against copper with the board
hole clearance and against holes with hole-to-hole. Board edge and rule areas are checked the same way.
"""
import math
from dataclasses import dataclass, field

import numpy as np
import shapely
from shapely import STRtree

from .config import rx, net_match

TOL = 1e-6   # mm; 1 nm grid + float noise


@dataclass
class Item:
    base: object          # shapely geometry (Point / LineString / Polygon)
    r: float              # inflation radius (mm)
    net: str              # '' = no net
    layer: str            # canonical layer name, '*' = all copper layers
    kind: str             # pad|track|via|hole|edge|keepout|new
    ref: str = ''         # footprint ref or owner id
    tag: object = None


def _poly(pts):
    g = shapely.Polygon(pts)
    return g if g.is_valid else g.buffer(0)


def pad_items(fp, p):
    """Copper + hole items for a pad (dict from model)."""
    out = []
    if p['layers']:
        if p.get('poly') and len(p['poly']) >= 3:
            base, r = _poly(p['poly']), 0.0
        else:
            base, r = shapely.Point(p['x'], p['y']), max(p['w'], p['h']) / 2
        for l in p['layers']:
            out.append(Item(base, r, p['net'], l, 'pad', fp['ref'], p['num']))
    if p.get('drill', 0) > 0:
        out.append(Item(shapely.Point(p['x'], p['y']), max(p['drill'], p.get('drill_y', 0)) / 2, p['net'],
                        '*', 'hole', fp['ref'], p['num']))
    return out


def track_base(t):
    if 'mid' in t:
        (ax, ay), (mx, my), (bx, by) = t['a'], t['mid'], t['b']
        return shapely.LineString(_arc_pts((ax, ay), (mx, my), (bx, by)))
    return shapely.LineString([t['a'], t['b']]) if t['a'] != t['b'] else shapely.Point(t['a'])


def _arc_pts(a, m, b, n=16):
    # circle through three points; sample n segments (chords inside the arc: we add the sagitta to r below)
    ax, ay = a; bx, by = b; mx, my = m
    d = 2 * (ax * (my - by) + mx * (by - ay) + bx * (ay - my))
    if abs(d) < 1e-12:
        return [a, b]
    ux = ((ax * ax + ay * ay) * (my - by) + (mx * mx + my * my) * (by - ay) + (bx * bx + by * by) * (ay - my)) / d
    uy = ((ax * ax + ay * ay) * (bx - mx) + (mx * mx + my * my) * (ax - bx) + (bx * bx + by * by) * (mx - ax)) / d
    R = math.hypot(ax - ux, ay - uy)
    t0 = math.atan2(ay - uy, ax - ux); tm = math.atan2(my - uy, mx - ux); t1 = math.atan2(by - uy, bx - ux)
    def norm(t):
        return (t - t0) % (2 * math.pi)
    sweep = norm(t1)
    if norm(tm) > sweep:
        sweep = sweep - 2 * math.pi
    return [(ux + R * math.cos(t0 + sweep * k / n), uy + R * math.sin(t0 + sweep * k / n)) for k in range(n + 1)]


class Obstacles:
    """Fixed copper + holes + edge + keepouts of a BoardModel, minus ripped items.

    rip(item) -> bool decides which existing tracks/vias are removed (e.g. nets being rerouted).
    """

    def __init__(self, model, rules, rip=None, layers=None, include_tracks=True):
        self.m = model
        self.rules = rules
        self.layers = layers or [L['name'] for L in model['layers']]
        rip = rip or (lambda kind, item: False)
        self.items = []
        for fp in model['footprints']:
            for p in fp['pads']:
                self.items += pad_items(fp, p)
        if include_tracks:
            for t in model['tracks']:
                if not rip('track', t):
                    self.items.append(Item(track_base(t), t['w'] / 2, t['net'], t['layer'], 'track', '', t.get('uuid')))
            for v in model['vias']:
                if rip('via', v):
                    continue
                vl = self._via_layers(v)
                pt = shapely.Point(v['x'], v['y'])
                for l in vl:
                    self.items.append(Item(pt, v['d'] / 2, v['net'], l, 'via', '', v.get('uuid')))
                self.items.append(Item(pt, v['drill'] / 2, v['net'], '*', 'hole', '', v.get('uuid')))
        # board edge: the outline boundary as zero-width lines (copper-to-edge applies)
        self.edge = []
        for o in model['outline']:
            self.edge.append(shapely.LinearRing(o['outer']))
            for h in o['holes']:
                self.edge.append(shapely.LinearRing(h))
        self.edge_geom = shapely.union_all(self.edge) if self.edge else None
        self.inside = shapely.union_all([shapely.Polygon(o['outer'], o['holes']) for o in model['outline']]) \
            if model['outline'] else None
        self.keepouts = []
        for ra in model['rule_areas']:
            g = shapely.union_all([shapely.Polygon(o['outer'], o['holes']) for o in ra['outline']])
            self.keepouts.append((g, ra))
        self._build()

    def _via_layers(self, v):
        names = self.layers
        try:
            i0, i1 = names.index(v['top']), names.index(v['bot'])
        except ValueError:
            return names
        return names[min(i0, i1):max(i0, i1) + 1]

    def _build(self):
        self.by_layer = {}
        for l in self.layers:
            its = [it for it in self.items if it.layer == l and it.kind != 'hole']
            self.by_layer[l] = (STRtree([it.base for it in its]) if its else None, its)
        holes = [it for it in self.items if it.kind == 'hole']
        self.holes = (STRtree([it.base for it in holes]) if holes else None, holes)
        self.max_r = max([it.r for it in self.items] + [0.0])
        self.max_clr = max(self.rules.max_clearance(), self.rules.hole_clearance, self.rules.hole_to_hole,
                           self.rules.copper_edge)

    def add(self, items):
        self.items += items
        self._build()

    # ---------------------------------------------------------------- exact checks
    def _near(self, tree_items, base, reach):
        tree, its = tree_items
        if tree is None:
            return []
        idx = tree.query(base, predicate='dwithin', distance=reach)
        return [its[i] for i in idx]

    def copper_conflicts(self, base, r, net, layer, clearance=None, first=False):
        """Items violating clearance against a new copper item (base, r, net) on layer. Same-net copper never
        conflicts. clearance overrides the rule lookup (e.g. fan-out regions)."""
        bad = []
        reach = r + self.max_r + self.max_clr + TOL
        for it in self._near(self.by_layer.get(layer, (None, [])), base, reach):
            if it.net == net and net:
                continue
            c = self.rules.clearance(net, it.net or None) if clearance is None else clearance
            if shapely.distance(base, it.base) - r - it.r < c - TOL:
                bad.append(it)
                if first:
                    return bad
        # our copper vs other holes
        for it in self._near(self.holes, base, reach):
            if it.net == net and net:
                continue
            if shapely.distance(base, it.base) - r - it.r < self.rules.hole_clearance - TOL:
                bad.append(it)
                if first:
                    return bad
        return bad

    def hole_conflicts(self, center, drill_r, net, layers):
        """New hole vs other copper (hole clearance) and other holes (hole-to-hole)."""
        bad = []
        pt = shapely.Point(center) if not hasattr(center, 'geom_type') else center
        reach = drill_r + self.max_r + self.max_clr + TOL
        for l in layers:
            for it in self._near(self.by_layer.get(l, (None, [])), pt, reach):
                if it.net == net and net:
                    continue
                if shapely.distance(pt, it.base) - drill_r - it.r < self.rules.hole_clearance - TOL:
                    bad.append(it)
        for it in self._near(self.holes, pt, reach):
            if it.net == net and net and it.kind != 'hole':
                continue
            if it.tag is not None and it.net == net:
                continue
            if shapely.distance(pt, it.base) - drill_r - it.r < self.rules.hole_to_hole - TOL:
                bad.append(it)
        return bad

    def edge_ok(self, base, r):
        if self.edge_geom is None:
            return True
        if self.inside is not None and not self.inside.buffer(TOL).contains(base):
            return False
        return shapely.distance(base, self.edge_geom) - r >= self.rules.copper_edge - TOL

    def keepout_ok(self, base, r, layer, kind):
        """kind: track|via|pad|footprint."""
        for g, ra in self.keepouts:
            if layer not in ra['layers'] and layer != '*':
                continue
            flag = {'track': 'no_tracks', 'via': 'no_vias', 'pad': 'no_pads', 'footprint': 'no_footprints'}[kind]
            if ra.get(flag) and shapely.distance(base, g) - r < TOL:
                return False
        return True

    def check_track(self, a, b, w, net, layer, clearance=None):
        base = shapely.LineString([a, b]) if a != b else shapely.Point(a)
        bad = self.copper_conflicts(base, w / 2, net, layer, clearance)
        ok = not bad and self.edge_ok(base, w / 2) and self.keepout_ok(base, w / 2, layer, 'track')
        return ok, bad

    def check_via(self, xy, d, drill, net, layers, clearance=None):
        pt = shapely.Point(xy)
        bad = []
        for l in layers:
            bad += self.copper_conflicts(pt, d / 2, net, l, clearance)
        bad += self.hole_conflicts(pt, drill / 2, net, layers)
        ok = not bad and self.edge_ok(pt, d / 2) and all(self.keepout_ok(pt, d / 2, l, 'via') for l in layers)
        return ok, bad


def new_items(net, segs, vias, layers_all):
    """Items for new copper: segs [(layer, a, b, w)], vias [((x,y), d, drill, layers)]."""
    out = []
    for l, a, b, w in segs:
        base = shapely.LineString([a, b]) if tuple(a) != tuple(b) else shapely.Point(a)
        out.append(Item(base, w / 2, net, l, 'new', 'new'))
    for xy, d, drill, ls in vias:
        pt = shapely.Point(xy)
        for l in (ls or layers_all):
            out.append(Item(pt, d / 2, net, l, 'new', 'newvia'))
        out.append(Item(pt, drill / 2, net, '*', 'hole', 'newvia'))
    return out


def check_new_copper(obs, routes, rules):
    """Exact clearance check of new copper against fixed copper and each other.

    routes: {net: {'segs': [(layer, a, b, w)], 'vias': [((x,y), d, drill, layers)]}}
    Returns {net: [reasons]} for violating nets (empty = clean).
    """
    bad = {}
    layers_all = obs.layers
    for net, r in routes.items():
        for l, a, b, w in r['segs']:
            ok, why = obs.check_track(tuple(a), tuple(b), w, net, l)
            if not ok:
                bad.setdefault(net, []).append(('fixed', l, tuple(a), tuple(b), [(i.kind, i.net, i.ref) for i in why[:3]]))
        for xy, d, drill, ls in r['vias']:
            ok, why = obs.check_via(tuple(xy), d, drill, net, ls or layers_all)
            if not ok:
                bad.setdefault(net, []).append(('fixed-via', tuple(xy), [(i.kind, i.net, i.ref) for i in why[:3]]))
    # new vs new
    items = []
    for net, r in routes.items():
        items += new_items(net, r['segs'], r['vias'], layers_all)
    if not items:
        return bad
    by_l = {}
    for k, it in enumerate(items):
        by_l.setdefault(it.layer, []).append(k)
    holes = [k for k, it in enumerate(items) if it.kind == 'hole']
    for l, ks in by_l.items():
        if l == '*':
            continue
        geoms = [items[k].base for k in ks]
        tree = STRtree(geoms)
        maxr = max(items[k].r for k in ks)
        reach = 2 * maxr + rules.max_clearance(set(routes)) + TOL
        a_idx, b_idx = tree.query(geoms, predicate='dwithin', distance=reach)
        for ai, bi in zip(a_idx, b_idx):
            if ai >= bi:
                continue
            A, B = items[ks[ai]], items[ks[bi]]
            if A.net == B.net:
                continue
            if shapely.distance(A.base, B.base) - A.r - B.r < rules.clearance(A.net, B.net) - TOL:
                bad.setdefault(A.net, []).append(('new', l, B.net)); bad.setdefault(B.net, []).append(('new', l, A.net))
    # new holes vs new copper / holes
    if holes:
        cu = [k for k, it in enumerate(items) if it.layer != '*']
        hg = [items[k].base for k in holes]
        htree = STRtree(hg)
        maxr = max(it.r for it in items)
        reach = 2 * maxr + max(rules.hole_clearance, rules.hole_to_hole) + TOL
        a_idx, b_idx = htree.query([items[k].base for k in cu], predicate='dwithin', distance=reach)
        for ai, bi in zip(a_idx, b_idx):
            it, H = items[cu[ai]], items[holes[bi]]
            if H.net == it.net:
                continue
            if shapely.distance(H.base, it.base) - H.r - it.r < rules.hole_clearance - TOL:
                bad.setdefault(H.net, []).append(('new-hole', it.net)); bad.setdefault(it.net, []).append(('new-hole', H.net))
        a_idx, b_idx = htree.query(hg, predicate='dwithin', distance=reach)
        for ai, bi in zip(a_idx, b_idx):
            A, B = items[holes[ai]], items[holes[bi]]
            # DRC hole_to_hole applies to same-net holes too; only the same via (same centre) is exempt
            if ai >= bi or (A.net == B.net and shapely.distance(A.base, B.base) < TOL):
                continue
            if shapely.distance(A.base, B.base) - A.r - B.r < rules.hole_to_hole - TOL:
                bad.setdefault(A.net, []).append(('h2h', B.net)); bad.setdefault(B.net, []).append(('h2h', A.net))
    return bad
