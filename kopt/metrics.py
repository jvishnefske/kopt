"""Board metrics (board env). Every command reports all of them every time (lesson: bus regularisation raised
parallelism but worsened bends, and only measuring bends caught it).

  unrouted        missing connections (KiCad connectivity, zones filled), in scope
  unrouted_nets   nets with any missing connection, in scope
  vias, length    via count, track length (mm), in scope
  bends           direction changes at degree-2 track joints, in scope
  skew            max over length groups of the worst deviation (mm) from the group reference / spread
  skew_violations nets over their group tolerance
  hpwl            sum of per-net pad bounding-box half perimeters (placement wirelength)
  area            outline bounding-box area (mm^2)
  overlaps        same-side courtyard overlaps
"""
import collections
AREA_EPS = 1e-12   # KiCad flags any positive-area courtyard overlap (1 nm slivers included)
import heapq
import math
import re

from .config import rx, net_match
from .geom import dist


def _pip(pt, poly):
    x, y = pt; inside = False
    n = len(poly)
    for i in range(n):
        x1, y1 = poly[i]; x2, y2 = poly[(i + 1) % n]
        if (y1 > y) != (y2 > y) and x < (x2 - x1) * (y - y1) / (y2 - y1 + 1e-300) + x1:
            inside = not inside
    return inside


def in_pad(pt, pad, tol=1e-4):
    if pad.get('poly'):
        if _pip(pt, pad['poly']):
            return True
        from .geom import pseg
        P = pad['poly']
        return min(pseg(pt, P[i], P[(i + 1) % len(P)]) for i in range(len(P))) <= tol
    return dist(pt, (pad['x'], pad['y'])) <= max(pad['w'], pad['h']) / 2 + tol


def scope_filter(model, nets=None):
    if nets is None:
        return lambda n: True
    s = set(nets)
    return lambda n: n in s


def track_stats(model, nets=None):
    keep = scope_filter(model, nets)
    length = 0.0
    nvia = sum(1 for v in model['vias'] if keep(v['net']))
    ends = collections.defaultdict(list)       # (net, layer, point) -> [direction away from point]
    for t in model['tracks']:
        if not keep(t['net']):
            continue
        a, b = tuple(t['a']), tuple(t['b'])
        if 'mid' in t:
            m = tuple(t['mid'])
            length += dist(a, m) + dist(m, b)   # chord approx is enough for a metric
            da, db = (m[0] - a[0], m[1] - a[1]), (m[0] - b[0], m[1] - b[1])
        else:
            length += dist(a, b)
            da, db = (b[0] - a[0], b[1] - a[1]), (a[0] - b[0], a[1] - b[1])
        ends[(t['net'], t['layer'], (round(a[0], 4), round(a[1], 4)))].append(da)
        ends[(t['net'], t['layer'], (round(b[0], 4), round(b[1], 4)))].append(db)
    bends = 0
    for k, ds in ends.items():
        if len(ds) != 2:
            continue
        (ax, ay), (bx, by) = ds
        la, lb = math.hypot(ax, ay), math.hypot(bx, by)
        if la < 1e-9 or lb < 1e-9:
            continue
        cos = (ax * bx + ay * by) / (la * lb)
        if cos > -1 + 1e-6:                     # not straight-through
            bends += 1
    return {'vias': nvia, 'length': round(length, 4), 'bends': bends}


def hpwl(model, nets=None, skip=None):
    keep = scope_filter(model, nets)
    pts = collections.defaultdict(list)
    for f in model['footprints']:
        for p in f['pads']:
            if p['net'] and keep(p['net']) and not (skip and net_match(skip, p['net'])):
                pts[p['net']].append((p['x'], p['y']))
    tot = 0.0
    for n, ps in pts.items():
        if len(ps) < 2:
            continue
        xs = [p[0] for p in ps]; ys = [p[1] for p in ps]
        tot += (max(xs) - min(xs)) + (max(ys) - min(ys))
    return round(tot, 4)


def overlaps(model, side_aware=True):
    import shapely
    from shapely import STRtree
    geoms, meta = [], []
    for f in model['footprints']:
        for c in f['courtyard']:
            g = shapely.Polygon(c['outer'])
            if not g.is_valid:
                g = g.buffer(0)
            geoms.append(g); meta.append((f['ref'], f['side'], f['attrs']['tht']))
    if not geoms:
        return 0, []
    tree = STRtree(geoms)
    a, b = tree.query(geoms, predicate='intersects')
    pairs = set()
    for i, j in zip(a, b):
        if i >= j:
            continue
        (ra, sa, ta), (rb, sb, tb) = meta[i], meta[j]
        if ra == rb or (side_aware and sa != sb and not (ta or tb)):
            continue
        if geoms[i].intersection(geoms[j]).area > AREA_EPS:
            pairs.add(tuple(sorted((ra, rb))))
    return len(pairs), sorted(pairs)


def path_length(model, net, src_ref=None, dst_ref=None):
    """Stackup-aware shortest copper path (mm) between the net's pads on src_ref and dst_ref (or between the two
    farthest-apart pads). Track length + via barrel |dz| between the layers actually used. Port of ddr_lenrpt."""
    z = {L['name']: L['z'] for L in model['layers']}
    pads = [(f['ref'], p) for f in model['footprints'] for p in f['pads'] if p['net'] == net]
    if len(pads) < 2:
        return None
    if src_ref and dst_ref:
        S = [p for r, p in pads if r == src_ref]; T = [p for r, p in pads if r == dst_ref]
    else:
        best = None
        for i in range(len(pads)):
            for j in range(i + 1, len(pads)):
                d = dist((pads[i][1]['x'], pads[i][1]['y']), (pads[j][1]['x'], pads[j][1]['y']))
                if best is None or d > best[0]:
                    best = (d, pads[i][1], pads[j][1])
        S, T = [best[1]], [best[2]]
    if not S or not T:
        return None
    trk = [t for t in model['tracks'] if t['net'] == net]
    vias = [v for v in model['vias'] if v['net'] == net]
    if not trk:
        return None
    g = collections.defaultdict(list)
    k = lambda p: (round(p[0], 4), round(p[1], 4))
    ends = collections.defaultdict(set)
    for t in trk:
        a, b = (k(t['a']), t['layer']), (k(t['b']), t['layer'])
        L = dist(t['a'], t.get('mid', t['a'])) + dist(t.get('mid', t['a']), t['b']) if 'mid' in t else dist(t['a'], t['b'])
        g[a].append((b, L)); g[b].append((a, L))
        ends[a[0]].add(t['layer']); ends[b[0]].add(t['layer'])
    for v in vias:
        r = v['d'] / 2 + 1e-3
        near = [(p, l) for p, ls in ends.items() for l in ls if dist(p, (v['x'], v['y'])) <= r]
        for i in range(len(near)):
            for j in range(i + 1, len(near)):
                (pa, la), (pb, lb) = near[i], near[j]
                c = abs(z[la] - z[lb]) + dist(pa, pb)
                g[near[i]].append((near[j], c)); g[near[j]].append((near[i], c))
    src, dst = ('SRC', ''), ('DST', '')
    for P, node in ((S, src), (T, dst)):
        for p in P:
            for pt, ls in ends.items():
                for l in ls:
                    if l in p['layers'] and in_pad(pt, p):
                        g[node].append(((pt, l), 0.0)); g[(pt, l)].append((node, 0.0))
            for v in vias:
                if in_pad((v['x'], v['y']), p, tol=0.0):      # via-in-pad: barrel to the pad's layer
                    for pt, ls in ends.items():
                        if dist(pt, (v['x'], v['y'])) <= v['d'] / 2 + 1e-3:
                            for l in ls:
                                c = abs(z[l] - z[p['layers'][0]])
                                g[node].append(((pt, l), c)); g[(pt, l)].append((node, c))
    best = {src: 0.0}
    h = [(0.0, 0, src)]
    cnt = 0
    while h:
        d, _, u = heapq.heappop(h)
        if u == dst:
            return round(d, 4)
        if d > best.get(u, math.inf):
            continue
        for w, c in g[u]:
            nd = d + c
            if nd < best.get(w, math.inf) - 1e-12:
                best[w] = nd; cnt += 1
                heapq.heappush(h, (nd, cnt, w))
    return None


def skew(model, cfg):
    """Length groups from config: {name: {nets, ref, tol_mm, a, b}}. Returns (worst deviation, violations, report)."""
    groups = cfg.get('length_groups', {}) if cfg else {}
    worst, viol, rep = 0.0, 0, {}
    for name, g in groups.items():
        r = rx(g['nets'])
        mem = [n for n in model['nets'] if net_match(r, n)]
        L = {n: path_length(model, n, g.get('a'), g.get('b')) for n in mem}
        have = {n: v for n, v in L.items() if v is not None}
        if not have:
            rep[name] = {'nets': len(mem), 'routed': 0}
            continue
        if g.get('ref'):
            rr = rx(g['ref'])
            refs = [n for n in have if net_match(rr, n)]
            base = have[refs[0]] if refs else max(have.values())
        else:
            base = None
        tol = g.get('tol_mm', 0.0)
        if base is None:
            dev = {n: v - min(have.values()) for n, v in have.items()}
        else:
            dev = {n: v - base for n, v in have.items()}
        w = max(abs(v) for v in dev.values())
        nv = sum(1 for v in dev.values() if abs(v) > tol + 1e-9)
        worst = max(worst, w); viol += nv
        rep[name] = {'nets': len(mem), 'routed': len(have), 'worst': round(w, 4), 'violations': nv,
                     'lengths': {n: round(v, 4) for n, v in have.items()}}
    return round(worst, 4), viol, rep


def area(model):
    x0, y0, x1, y1 = model['outline_bbox']
    return round((x1 - x0) * (y1 - y0), 3)


def compute(model, board=None, cfg=None, nets=None, connectivity=True, fill=False):
    """All metrics. `board` (pcbnew BOARD) is needed for unrouted; pass the same board the model came from."""
    m = {}
    if connectivity and board is not None:
        from .connectivity import unrouted
        tot, per = unrouted(board, set(nets) if nets is not None else None, fill=fill)
        m['unrouted'] = tot
        m['unrouted_nets'] = len(per)
        m['_unrouted_per_net'] = per
    m.update(track_stats(model, nets))
    s, sv, rep = skew(model, cfg)
    m['skew'] = s; m['skew_violations'] = sv
    if rep:
        m['_skew'] = rep
    m['hpwl'] = hpwl(model)
    m['area'] = area(model)
    ov, pairs = overlaps(model)
    m['overlaps'] = ov
    if pairs:
        m['_overlap_pairs'] = pairs[:50]
    return m


def public(m):
    """Metrics without the bulky '_' detail keys."""
    return {k: v for k, v in m.items() if not k.startswith('_')}
