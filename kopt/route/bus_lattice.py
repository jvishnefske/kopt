"""Exact lattice tables for a bus between two end parts (board env: shapely). Generalises tools/bus/lattice.py.

Frame (derived, never hard-coded):
  * axis: the direction between the two end parts' bus-pad bounding boxes (x or y, whichever separates them);
    local v runs from end A to end B (routes are monotone in v), u is lateral.
  * lattice step: [bus.X].step, or the largest pitch/k (pitch = end-A pad pitch) <= (track+clearance)/2 (+10%),
    so terminals sit exactly on lattice nodes. Origin u0 = an A terminal (snapped to 1 nm).
  * rows: fine rows (one step) through the two fan-out fields, coarse bands (band_steps * step) across the gap.
    Field A ends field_margin[0] past A's last bus pad row, field B starts field_margin[1] before B's first.
Tables (exact, from the project's rules through kopt.obstacles' (base, radius) model):
  seg[l,r,i,D]     fine step (row r -> r+1, lateral D in -1..1) on layer l: conflicting nets ('*' = foreign)
  band[l,k,i,dX]   band k step, 45 deg first then vertical, |dX| <= band_steps
  via[r,i]         through via at node (r, i)
  spacing          kopt.rules.lattice_tables(step, ...) from the bus net classes
"""
import collections
import json
import math
import re

import numpy as np
import shapely
from shapely import STRtree

from ..config import rx, net_match
from ..geom import snap
from ..obstacles import Obstacles, TOL
from ..rules import lattice_tables
from . import diffpairs

DEFAULTS = {
    'nets': None, 'netclass': None, 'exclude': None, 'ends': None,
    'layers': None,            # field layers (default: all copper layers)
    'gap_layers': None,        # layers allowed in the gap bands (default: inner layers of `layers`, else all)
    'keep_layers': [],         # bus-net copper on these layers is kept as fixed copper (e.g. terminator stubs)
    'step': None, 'band_steps': 5, 'field_margin': [1.0, 1.0], 'field_width': None,
    'via_zones': None,         # [[v0, v1], ...] in world coordinates along the axis; None = anywhere in the fields
    'max_vias': 2, 'window': 2.0, 'pairs': [], 'pair_max_dx': None, 'order': 'lateral',
    'escape': None,            # {layer, max_total, max_outside}: per-end length limit on a layer (mm)
    'concessions': {},         # {nets: regex, max_vias, gap_layers, window, relax_escape}
}


def spec(cfg, name):
    b = (cfg.get('bus') or {}).get(name)
    if b is None:
        raise SystemExit(f'--bus {name}: no [bus.{name}] in config (have: {", ".join(cfg.get("bus", {})) or "none"})')
    s = dict(DEFAULTS); s.update(b); s['name'] = name
    return s


def pads_by_net(model):
    out = collections.defaultdict(list)
    for f in model['footprints']:
        for p in f['pads']:
            if p['net']:
                out[p['net']].append((f['ref'], p))
    return out


def select(model, s):
    """Bus nets: matched by regex / net class, with exactly one pad on each end part."""
    r = rx(s['nets']) if s.get('nets') else None
    ex = rx(s['exclude']) if s.get('exclude') else None
    cls = s.get('netclass')
    cls = {cls} if isinstance(cls, str) else (set(cls) if cls else None)
    A, B = s['ends']
    pb = pads_by_net(model)
    nets, term = [], {}
    for n, info in model['nets'].items():
        if r is not None and not net_match(r, n):
            continue
        if cls is not None and info['class'] not in cls:
            continue
        if ex is not None and net_match(ex, n):
            continue
        if r is None and cls is None:
            continue
        pa = [p for ref, p in pb.get(n, []) if ref == A]
        pb_ = [p for ref, p in pb.get(n, []) if ref == B]
        if len(pa) != 1 or len(pb_) != 1:
            continue
        nets.append(n); term[n] = (pa[0], pb_[0])
    return sorted(nets), term


class Frame:
    """World <-> local (u lateral, v along A->B) <-> lattice (i, r)."""

    def __init__(self, axis, sign, step, u0, v0):
        self.axis, self.sign, self.step, self.u0, self.v0 = axis, sign, step, u0, v0

    def local(self, x, y):
        return (x, self.sign * y) if self.axis == 'y' else (y, self.sign * x)

    def world(self, u, v):
        return (snap(u), snap(self.sign * v)) if self.axis == 'y' else (snap(self.sign * v), snap(u))

    def i_of(self, u):
        return (u - self.u0) / self.step

    def u_of(self, i):
        return snap(self.u0 + self.step * i)

    def v_of(self, r):
        return snap(self.v0 + self.step * r)

    def d(self):
        return {'axis': self.axis, 'sign': self.sign, 'step': self.step, 'u0': self.u0, 'v0': self.v0}


def auto_step(need, pitch):
    best = None
    for k in range(1, 200):
        st = pitch / k
        if st <= need / 2 * 1.1 + 1e-9:
            best = st; break
    return snap(best if best else need / 2)


def pad_pitch(us):
    us = sorted(set(round(u, 4) for u in us))
    d = [b - a for a, b in zip(us, us[1:]) if b - a > 1e-3]
    return min(d) if d else 1.0


def make_frame(model, rules, s, nets, term):
    pa = [term[n][0] for n in nets]; pb = [term[n][1] for n in nets]
    ax = (np.mean([p['x'] for p in pa]), np.mean([p['y'] for p in pa]))
    bx = (np.mean([p['x'] for p in pb]), np.mean([p['y'] for p in pb]))
    def ext(ps, k):
        return min(p[k] for p in ps), max(p[k] for p in ps)
    # separation along y vs x (gap between the two pad boxes)
    ay, by_ = ext(pa, 'y'), ext(pb, 'y'); axx, bxx = ext(pa, 'x'), ext(pb, 'x')
    gap_y = max(by_[0] - ay[1], ay[0] - by_[1]); gap_x = max(bxx[0] - axx[1], axx[0] - bxx[1])
    axis = s.get('axis') or ('y' if gap_y >= gap_x else 'x')
    if axis == 'y':
        sign = 1 if bx[1] > ax[1] else -1
    else:
        sign = 1 if bx[0] > ax[0] else -1
    f0 = Frame(axis, sign, 1.0, 0.0, 0.0)
    la = [f0.local(p['x'], p['y']) for p in pa]
    lb = [f0.local(p['x'], p['y']) for p in pb]
    w_gap = max(rules.width(n) for n in nets)
    w_field = s.get('field_width') or w_gap
    clr = max(rules.clearance(n, m) for n in nets for m in nets[:1] + nets[-1:])
    clr = max([clr] + [rules.clearance(n) for n in nets])
    need = max(w_gap, w_field) + clr
    step = s.get('step') or auto_step(need, pad_pitch([u for u, v in la]))
    u0 = snap(la[0][0])
    v0 = snap(min(v for u, v in la))
    fr = Frame(axis, sign, step, u0, v0)
    off = []
    for (u, v) in la + lb:
        i, r = fr.i_of(u), (v - v0) / step
        if abs(i - round(i)) * step > 1e-3 or abs(r - round(r)) * step > 1e-3:
            off.append((u, v))
    if off:
        raise SystemExit(f'bus terminals not on the {step} mm lattice (e.g. local {off[0]}); set [bus.X].step')
    return fr, la, lb, w_gap, w_field, clr


def rows(fr, la, lb, s):
    """Global node rows: list of (local v, is_fine_row_index r)."""
    st = fr.step
    vA = max(v for u, v in la); vBmin = min(v for u, v in lb); vmax = max(v for u, v in lb)
    m = s['field_margin']; m = m if isinstance(m, (list, tuple)) else [m, m]
    rA = int(math.ceil((vA + m[0] - fr.v0) / st - 1e-3))
    rB = int(math.floor((vBmin - m[1] - fr.v0) / st + 1e-3))
    bs = int(s['band_steps'])
    nb = max(0, (rB - rA) // bs)
    rmax = int(round((vmax - fr.v0) / st))
    rB = rA + nb * bs
    rr = list(range(0, rA + 1)) + [rA + bs * k for k in range(1, nb + 1)] + list(range(rB + 1, rmax + 1))
    return rr, rA, rB, nb


def build(model, rules, cfg, name, extra_gap_layers=(), overrides=None, keep_nets=(), log=print):
    s = spec(cfg, name)
    s.update({k: v for k, v in (overrides or {}).items() if v is not None})
    nets, term = select(model, s)
    keep_nets = set(keep_nets)
    nets = [n for n in nets if n not in keep_nets]
    if not nets:
        raise SystemExit(f'[bus.{name}]: no nets with one pad on each of {s["ends"]}')
    fr, la, lb, w_gap, w_field, clr = make_frame(model, rules, s, nets, term)
    rr, rA, rB, nb = rows(fr, la, lb, s)
    st, bs = fr.step, int(s['band_steps'])
    all_layers = [L['name'] for L in model['layers']]
    LAY = list(s.get('layers') or all_layers)
    gapL = list(s.get('gap_layers') or ([l for l in LAY if l not in ('F.Cu', 'B.Cu')] or LAY))
    for l in extra_gap_layers:
        if l not in gapL:
            gapL.append(l)
        if l not in LAY:
            LAY.append(l)
    us = [u for u, v in la + lb]
    win = int(round(float(s['window']) / st))
    imin = int(math.floor(fr.i_of(min(us)))) - win - 2
    imax = int(math.ceil(fr.i_of(max(us)))) + win + 2
    NX = imax - imin + 1
    # shift so i=0 is imin
    fr.u0 = fr.u_of(imin)
    NR = rr[-1] + 1
    us_i = np.arange(NX)
    log(f'bus {name}: {len(nets)} nets, axis {fr.axis}{"+" if fr.sign > 0 else "-"}, step {st}, {NX}x{NR} lattice, '
        f'{nb} gap bands of {bs * st:.3f} mm, layers {LAY} gap {gapL}')

    # ---------------------------------------------------------------- obstacles (bus copper ripped except kept)
    keepL = set(s.get('keep_layers') or [])
    busset = set(nets)
    kept_tr = [t for t in model['tracks'] if t['net'] in busset and t['layer'] in keepL]
    def attached(v):
        for t in kept_tr:
            if t['net'] == v['net'] and any(math.hypot(v['x'] - p[0], v['y'] - p[1]) <= v['d'] / 2 + 1e-3 for p in (t['a'], t['b'])):
                return True
        return False
    kept_v = [v for v in model['vias'] if v['net'] in busset and attached(v)]
    kept_ids = {id(v) for v in kept_v}

    def rip(kind, it):
        if it['net'] not in busset or it['net'] in keep_nets:
            return False
        if kind == 'track':
            return it['layer'] not in keepL
        return id(it) not in kept_ids
    ob = Obstacles(model, rules, rip=rip, layers=all_layers)

    clr_cache = {}
    def thr(net):
        if net not in clr_cache:
            clr_cache[net] = max(rules.clearance(n, net or None) for n in nets)
        return clr_cache[net]

    def layer_items(l):
        tree, its = ob.by_layer.get(l, (None, []))
        hits = list(its) + list(ob.holes[1])
        bases = np.array([it.base for it in hits], dtype=object)
        rad = np.array([it.r for it in hits])
        th = np.array([rules.hole_clearance if it.kind == 'hole' else thr(it.net) for it in hits])
        nm = [('*' if not it.net else it.net) for it in hits]
        return (STRtree(bases) if len(hits) else None), bases, rad, th, nm

    edge = ob.edge_geom
    inside = ob.inside.buffer(TOL) if ob.inside is not None else None

    def conflicts(geoms, hw, l, kind='track'):
        """For candidate geometries (centrelines / points) with half width hw (array), return {idx: set(nets)}."""
        out = collections.defaultdict(set)
        tree, bases, rad, th, nm = LI[l]
        if tree is not None and len(geoms):
            reach = float(np.max(hw) + (rad.max() if len(rad) else 0) + (th.max() if len(th) else 0) + TOL)
            a, b = tree.query(geoms, predicate='dwithin', distance=reach)
            if len(a):
                d = shapely.distance(geoms[a], bases[b])
                bad = d - hw[a] - rad[b] < th[b] - TOL
                for ai, bi in zip(a[bad], b[bad]):
                    out[int(ai)].add(nm[bi])
        if edge is not None:
            d = shapely.distance(geoms, edge)
            for k in np.nonzero(d - hw < rules.copper_edge - TOL)[0]:
                out[int(k)].add('*')
            if inside is not None:
                for k in np.nonzero(~shapely.contains(inside, geoms))[0]:
                    out[int(k)].add('*')
        for g, ra in ob.keepouts:
            flag = 'no_vias' if kind == 'via' else 'no_tracks'
            if ra.get(flag) and l in ra['layers']:
                d = shapely.distance(geoms, g)
                for k in np.nonzero(d - hw < TOL)[0]:
                    out[int(k)].add('*')
        return out

    LI = {l: layer_items(l) for l in set(LAY) | set(all_layers)}

    def wpt(i, r):
        return fr.world(fr.u_of(i), fr.v_of(r))

    def width_at(ra, rb):
        if rb <= rA or ra >= rB:
            return w_field
        return w_gap

    # ---------------------------------------------------------------- fine segments
    seg = {}
    fine_steps = [r for r in rr[:-1] if not (rA <= r < rB)]
    for li, l in enumerate(LAY):
        geoms, keys, hws = [], [], []
        for r in fine_steps:
            w = width_at(r, r + 1)
            for i in range(NX):
                for D in (-1, 0, 1):
                    j = i + D
                    if 0 <= j < NX:
                        geoms.append(shapely.LineString([wpt(i, r), wpt(j, r + 1)]))
                        keys.append((r, i, D)); hws.append(w / 2)
        geoms = np.array(geoms, dtype=object); hws = np.array(hws)
        conf = conflicts(geoms, hws, l)
        for k, c in conf.items():
            r, i, D = keys[k]
            seg[f'{li},{r},{i},{D}'] = sorted(c)
        log(f'  {l}: {len(keys)} fine segments, {len(conf)} blocked')

    # ---------------------------------------------------------------- gap bands
    band = {}
    conc_gap = [l for l in ((s.get('concessions') or {}).get('gap_layers') or []) if l in LAY]
    band_layers = [l for l in LAY if l in gapL or l in conc_gap]
    for li, l in enumerate(LAY):
        if l not in band_layers:
            continue
        geoms, keys = [], []
        for k in range(nb):
            ra = rA + bs * k
            for i in range(NX):
                for dX in range(-bs, bs + 1):
                    j = i + dX
                    if not 0 <= j < NX:
                        continue
                    pts = [wpt(i, ra), wpt(j, ra + abs(dX)), wpt(j, ra + bs)] if dX else [wpt(i, ra), wpt(i, ra + bs)]
                    pts = [p for q, p in enumerate(pts) if q == 0 or p != pts[q - 1]]
                    geoms.append(shapely.LineString(pts)); keys.append((k, i, dX))
        geoms = np.array(geoms, dtype=object)
        conf = conflicts(geoms, np.full(len(geoms), w_gap / 2), l)
        for q, c in conf.items():
            k, i, dX = keys[q]
            band[f'{li},{k},{i},{dX}'] = sorted(c)
        log(f'  {l}: {len(keys)} band paths, {len(conf)} blocked')

    # ---------------------------------------------------------------- via nodes
    vd, vdr = max(rules.via(n)[0] for n in nets), max(rules.via(n)[1] for n in nets)
    if not rules.via_type_ok('through'):
        raise SystemExit('the project disallows through vias; the bus router only places through vias')
    pts, keys = [], []
    for r in range(NR):
        if rA < r < rB:
            continue
        for i in range(NX):
            pts.append(shapely.Point(wpt(i, r))); keys.append((r, i))
    P = np.array(pts, dtype=object)
    vconf = collections.defaultdict(set)
    for l in all_layers:
        for k, c in conflicts(P, np.full(len(P), vd / 2), l, kind='via').items():
            vconf[k] |= c
    # our hole vs other copper (hole clearance) and other holes (hole to hole)
    for l in all_layers:
        tree, its = ob.by_layer.get(l, (None, []))
        if tree is None:
            continue
        bases = np.array([it.base for it in its], dtype=object); rad = np.array([it.r for it in its])
        a, b = tree.query(P, predicate='dwithin', distance=vdr / 2 + rad.max() + rules.hole_clearance + TOL)
        if len(a):
            d = shapely.distance(P[a], bases[b])
            bad = d - vdr / 2 - rad[b] < rules.hole_clearance - TOL
            for ai, bi in zip(a[bad], b[bad]):
                vconf[int(ai)].add(its[bi].net or '*')
    htree, hits = ob.holes
    if htree is not None:
        bases = np.array([it.base for it in hits], dtype=object); rad = np.array([it.r for it in hits])
        a, b = htree.query(P, predicate='dwithin', distance=vdr / 2 + rad.max() + rules.hole_to_hole + TOL)
        if len(a):
            d = shapely.distance(P[a], bases[b])
            bad = d - vdr / 2 - rad[b] < rules.hole_to_hole - TOL
            for ai, bi, dd in zip(a[bad], b[bad], d[bad]):
                # DRC hole-to-hole holds for same-net holes too; only a hole at the very same spot (a kept VIP the
                # route lands on) is exempt for its own net
                vconf[int(ai)].add((hits[bi].net or '*') if dd < TOL else '*')
    zones = s.get('via_zones')
    via = {}
    for k, (r, i) in enumerate(keys):
        if vconf.get(k):
            via[f'{r},{i}'] = sorted(vconf[k])
    via_rows = []
    for r in range(NR):
        if rA < r < rB:
            continue
        if zones:
            wv = fr.world(0.0, fr.v_of(r))
            coord = wv[1] if fr.axis == 'y' else wv[0]
            if not any(min(z) - 1e-6 <= coord <= max(z) + 1e-6 for z in zones):
                continue
        via_rows.append(r)
    log(f'  via nodes {len(keys)}, blocked {len(via)}, via rows {len(via_rows)}')

    # ---------------------------------------------------------------- terminals, pairs, fixed VIPs
    terms = {}
    for n in nets:
        a, b = term[n]
        (ua, va), (ub, vb) = fr.local(a['x'], a['y']), fr.local(b['x'], b['y'])
        terms[n] = {'i1': int(round(fr.i_of(ua))), 'r1': int(round((va - fr.v0) / st)),
                    'i2': int(round(fr.i_of(ub))), 'r2': int(round((vb - fr.v0) / st)),
                    'l1': [LAY.index(l) for l in a['layers'] if l in LAY], 'l2': [LAY.index(l) for l in b['layers'] if l in LAY]}
    # escape-rule blocks: contiguous pad rows of each end (gaps > 1.5 pitch split a field, e.g. a centre gap)
    def blocks(vs, pr):
        vs = sorted(set(round(v, 4) for v in vs)); out = [[vs[0], vs[0]]]
        pitch = pad_pitch(vs)
        for v in vs[1:]:
            if v - out[-1][1] > 1.5 * pitch + 1e-6:
                out.append([v, v])
            else:
                out[-1][1] = v
        return [[a - pr, b + pr] for a, b in out]
    prad = max(max(p['w'], p['h']) / 2 for n in nets for p in term[n])
    bA = blocks([v for u, v in la], prad); bB = blocks([v for u, v in lb], prad)
    for n in nets:
        a, b = term[n]
        va, vb = fr.local(a['x'], a['y'])[1], fr.local(b['x'], b['y'])[1]
        ka = next(k for k in bA if k[0] - 1e-6 <= va <= k[1] + 1e-6)
        kb = next(k for k in bB if k[0] - 1e-6 <= vb <= k[1] + 1e-6)
        terms[n]['esc_in1'] = (ka[1] - fr.v0) / st - 1e-6
        terms[n]['esc_in2'] = (kb[0] - fr.v0) / st + 1e-6
    fixed_vip = collections.defaultdict(list)
    for v in kept_v:
        u, vv = fr.local(v['x'], v['y'])
        i, r = fr.i_of(u), (vv - fr.v0) / st
        if abs(i - round(i)) * st < 1e-3 and abs(r - round(r)) * st < 1e-3:
            fixed_vip[v['net']].append([int(round(i)), int(round(r))])
    pairs = [list(p) for p in diffpairs.detect(nets, s.get('pairs'))]
    tabs = lattice_tables(st, st, max(w_gap, w_field), max(w_gap, w_field), clr, vd, vdr,
                          rules.hole_clearance, rules.hole_to_hole)
    dp_w, dp_gap = rules.diff_pair(nets[0])
    pmax = s.get('pair_max_dx') or max(tabs['tt'] + 1, int(math.ceil(((dp_w or w_gap) + (dp_gap or clr)) / st - 1e-9)))
    conc = s.get('concessions') or {}
    lat = {
        'kopt_bus': 1, 'name': name, 'frame': fr.d(), 'NX': NX, 'NR': NR, 'rows': rr, 'rA': rA, 'rB': rB, 'nb': nb,
        'band_steps': bs, 'layers': LAY, 'gap_layers': [LAY.index(l) for l in gapL],
        'band_layers': [LAY.index(l) for l in band_layers], 'w_field': w_field,
        'w_gap': w_gap, 'clr': clr, 'via_d': vd, 'via_drill': vdr, 'all_layers': all_layers,
        'hole_clearance': rules.hole_clearance, 'hole_to_hole': rules.hole_to_hole,
        'h2h_rows': int(math.ceil((vdr + rules.hole_to_hole) / st - 1e-9)),
        'tables': {'tt': tabs['tt'], 't45': tabs['t45'], 'vt': {str(k): v for k, v in tabs['vt'].items()},
                   'vv': {str(k): v for k, v in tabs['vv'].items()}},
        'seg': seg, 'band': band, 'via': via, 'via_rows': via_rows, 'term': terms, 'fixed_vip': dict(fixed_vip),
        'pairs': pairs, 'pair_max_dx': pmax, 'nets': nets, 'max_vias': int(s['max_vias']), 'win': win,
        'escape': s.get('escape'), 'order': s.get('order', 'lateral'),
        'concessions': {'nets': conc.get('nets'), 'max_vias': conc.get('max_vias'),
                        'gap_layers': [LAY.index(l) for l in conc.get('gap_layers', []) if l in LAY],
                        'window': int(round(conc['window'] / st)) if conc.get('window') else None,
                        'relax_escape': bool(conc.get('relax_escape'))},
        'kept': {'tracks': len(kept_tr), 'vias': len(kept_v)},
        'kept_vias': [[v['x'], v['y']] for v in kept_v], 'keep_layers': sorted(keepL), 'ends': list(s['ends']),
        'kept_nets': sorted(keep_nets),
        'end_bbox': {k: [min(u for u, v in L_), min(v for u, v in L_), max(u for u, v in L_), max(v for u, v in L_)]
                     for k, L_ in (('A', la), ('B', lb))},
    }
    return lat, ob


def to_world_routes(lat, sol, rules=None):
    """Lattice solution -> {net: {'segs': [(layer, a, b, w)], 'vias': [((x,y), d, drill, None)]}} in world mm."""
    F = lat['frame']
    fr = Frame(F['axis'], F['sign'], F['step'], F['u0'], F['v0'])
    LAY, rows_ = lat['layers'], lat['rows']
    rA, rB, bs = lat['rA'], lat['rB'], lat['band_steps']
    out = {}
    for n, p in sol['nets'].items():
        if 'segs' in p:      # explicit geometry (geomopt) already in world coords
            out[n] = {'segs': [(l, tuple(a), tuple(b), w) for l, a, b, w in p['segs']],
                      'vias': [(tuple(v), lat['via_d'], lat['via_drill'], None) for v in p['vias']]}
            continue
        j1, j2 = p['j1'], p['j2']
        segs, keys = [], []
        for q in range(j2 - j1):
            j = j1 + q
            ra, rb = rows_[j], rows_[j + 1]
            ia, ib = p['x'][q], p['x'][q + 1]
            l = LAY[p['layer'][q]] if isinstance(p['layer'][q], int) else p['layer'][q]
            band = rb - ra > 1
            w = lat['w_gap'] if (band or not (rb <= rA or ra >= rB)) else lat['w_field']
            A = fr.world(fr.u_of(ia), fr.v_of(ra)); B = fr.world(fr.u_of(ib), fr.v_of(rb))
            li = p['layer'][q] if isinstance(p['layer'][q], int) else LAY.index(p['layer'][q])
            key = ('band', f'{li},{(ra - rA) // bs},{ia},{ib - ia}') if band else ('seg', f'{li},{ra},{ia},{ib - ia}')
            if band and ia != ib:
                M = fr.world(fr.u_of(ib), fr.v_of(ra + abs(ib - ia)))
                if M != B:
                    segs += [(l, A, M, w), (l, M, B, w)]; keys += [key, key]
                else:
                    segs.append((l, A, B, w)); keys.append(key)
            else:
                segs.append((l, A, B, w)); keys.append(key)
        vias, vkeys = [], []
        kept = {(round(x, 4), round(y, 4)) for x, y in lat.get('kept_vias', [])}
        for j in p['vias']:
            q = j - j1
            xy = fr.world(fr.u_of(p['x'][q]), fr.v_of(rows_[j]))
            if (round(xy[0], 4), round(xy[1], 4)) in kept:
                continue                     # a kept (fixed) VIP already sits there
            vias.append((xy, lat['via_d'], lat['via_drill'], None)); vkeys.append(('via', f'{rows_[j]},{p["x"][q]}'))
        out[n] = {'segs': segs, 'vias': vias, 'keys': keys, 'vkeys': vkeys}
    return out


def save(lat, path):
    with open(path + '.tmp', 'w') as f:
        json.dump(lat, f)
    import os
    os.replace(path + '.tmp', path)
