# SPDX-License-Identifier: MIT
"""kopt-kicad power edit ops (P4: `kopt power widen | strips | pour`), run by kopt_kicad.py with KiCad's own Python.

  power_widen   BOARD JOB.json OUT.kicad_pcb    split power tracks at courtyard crossings, widen to the rule width
  power_strips  BOARD JOB.json OUT.kicad_pcb    width-violating track clusters -> zone strips (tracks deleted)
  power_pour    BOARD SPEC.json OUT.kicad_pcb [--unfill]   zones / vias / via fields / tracks, deletions (build.py)
  power_analyze BOARD CL.json OUT.json           fill islands + copper cross-section along centre lines (analyze.py)

Ports of rex-complete scripts/rex_complete/{pwr/widen.py, b3/strips.py, pour/build.py, pour/analyze.py, pour/geom.py}.
Boards are never filled here (E56: kopt refills with kicad-cli afterwards). Deletions are text edits of the saved
file (collect first, delete last; no pcbnew Remove: Remove + Save segfaults and breaks later SWIG wrappers, E48 / E71).
All lengths in JOB / SPEC / results are mm.
"""
import collections
import json
import math
import re
import uuid as uuidlib

MM = 1e6


def _load(path):
    from kopt.project import load_board
    return load_board(path)


def _save(b, path):
    from kopt.rs_bridge import _save as save
    save(b, str(path))


def _write(path, text):
    import os
    tmp = str(path) + '.kopt-tmp'
    with open(tmp, 'w') as f:
        f.write(text)
    os.replace(tmp, str(path))


def _V(x, y):
    import pcbnew
    return pcbnew.VECTOR2I(int(round(x * MM)), int(round(y * MM)))


def _cu(b):
    return list(b.GetEnabledLayers().CuStack())


def _is_outer(L):
    import pcbnew
    return L in (pcbnew.F_Cu, pcbnew.B_Cu)


# ---------------------------------------------------------------------------------------------------- text edits

_BLOCK = re.compile(r'\n\t\((segment|via|arc)\n')


def text_blocks(t):
    """uuid -> (start, end, kind) of every top-level segment / via / arc block of a .kicad_pcb text"""
    out = {}
    for m in _BLOCK.finditer(t):
        s = m.start() + 1
        e = t.find('\n\t)', s)
        if e < 0:
            continue
        e += 3
        u = re.search(r'\n\t\t\(uuid "([^"]+)"\)', t[s:e])
        if u:
            out[u.group(1)] = (s, e, m.group(1))
    return out


def text_delete(t, uuids):
    """t without the segment / via / arc blocks of `uuids`; (new text, deleted uuids, missing uuids)"""
    bl = text_blocks(t)
    hit = sorted((bl[u][0], bl[u][1], u) for u in set(uuids) if u in bl)
    miss = sorted(set(uuids) - set(bl))
    parts, pos = [], 0
    for s, e, _ in hit:
        parts.append(t[pos:s])
        pos = e + 1 if t[e:e + 1] == '\n' else e
    parts.append(t[pos:])
    return ''.join(parts), [u for _, _, u in hit], miss


def text_insert_zones(t, zones_txt):
    if not zones_txt:
        return t
    k = t.find('\n\t(zone\n')
    if k < 0:
        k = t.find('\n\t(embedded_fonts')
    if k < 0:
        k = t.rstrip().rfind('\n)')
    return t[:k + 1] + ''.join(zones_txt) + t[k + 1:]


def zone_text(net, layer, name, prio, outline, clearance=0.1, min_w=0.1):
    pts = ' '.join('(xy %.4f %.4f)' % p for p in outline)
    return ('\t(zone\n\t\t(net "%s")\n\t\t(layer "%s")\n\t\t(uuid "%s")\n\t\t(name "%s")\n\t\t(hatch edge 0.5)\n\t\t(priority %d)\n'
            '\t\t(connect_pads yes\n\t\t\t(clearance %g)\n\t\t)\n\t\t(min_thickness %g)\n'
            '\t\t(fill yes\n\t\t\t(thermal_gap 0.5)\n\t\t\t(thermal_bridge_width 0.5)\n\t\t\t(island_removal_mode 0)\n\t\t)\n'
            '\t\t(polygon\n\t\t\t(pts\n\t\t\t\t%s\n\t\t\t)\n\t\t)\n\t)\n') % (net.replace('"', '\\"'), layer, uuidlib.uuid4(), name, prio, clearance, min_w, pts)


# ---------------------------------------------------------------------------------------------------- widen

def op_power_widen(a):
    """JOB: {"targets": {net: {"outer", "inner", "current"}}, "split": bool, "freeze": [[net, x, y, r]],
    "cl": 0.1, "hcl": 0.2, "ecl": 0.3, "step": 0.01, "split_min_current": 0.1}"""
    import pcbnew
    src, job, out = a
    J = json.load(open(job))
    b = _load(src)
    FM = lambda v: int(round(v * MM))  # noqa: E731
    T = J['targets']
    CL, HCL, ECL, STEP = FM(J.get('cl', 0.1)), FM(J.get('hcl', 0.2)), FM(J.get('ecl', 0.3)), FM(J.get('step', 0.01))
    freeze = [(n, x, y, r) for n, x, y, r in J.get('freeze', [])]
    CY = []
    for f in b.GetFootprints():
        for side in (pcbnew.F_CrtYd, pcbnew.B_CrtYd):
            c = f.GetCourtyard(side)
            if c.OutlineCount():
                CY.append((f.GetReference(), c, c.BBox()))

    def in_cy(t):
        s = pcbnew.SEG(t.GetStart(), t.GetEnd())
        for r, c, bb in CY:
            if c.Collide(s, t.GetWidth() // 2):
                return r
        return None

    def target(t):
        g = T.get(t.GetNetname())
        if not g:
            return 0
        return FM(g['outer'] if _is_outer(t.GetLayer()) else g['inner'])

    def frozen(t):
        n = t.GetNetname()
        ax, ay, bx, by = t.GetStart().x / MM, t.GetStart().y / MM, t.GetEnd().x / MM, t.GetEnd().y / MM
        for fn, x, y, r in freeze:
            if fn != n:
                continue
            dx, dy = bx - ax, by - ay
            l2 = dx * dx + dy * dy
            u = max(0.0, min(1.0, ((x - ax) * dx + (y - ay) * dy) / l2)) if l2 > 0 else 0.0
            if math.hypot(ax + u * dx - x, ay + u * dy - y) <= r + t.GetWidth() / MM / 2:
                return True
        return False

    tracks = [t for t in b.GetTracks() if t.GetClass() == 'PCB_TRACK' and t.GetNetname() in T]
    nsplit = 0
    if J.get('split'):
        for t in tracks:
            if T[t.GetNetname()].get('current', 1.0) <= J.get('split_min_current', 0.1):
                continue
            a0 = pcbnew.VECTOR2I(int(t.GetStart().x), int(t.GetStart().y))
            e0 = pcbnew.VECTOR2I(int(t.GetEnd().x), int(t.GetEnd().y))
            L = math.hypot(e0.x - a0.x, e0.y - a0.y)
            if L < FM(1.0):
                continue
            n = max(2, int(L / FM(0.05)))

            def inside(u):
                p = pcbnew.VECTOR2I(int(a0.x + (e0.x - a0.x) * u), int(a0.y + (e0.y - a0.y) * u))
                return any(bb.Contains(p) and c.Contains(p) for r, c, bb in CY)
            flags = [inside(i / n) for i in range(n + 1)]
            cuts = []
            for i in range(n):
                if flags[i] != flags[i + 1]:
                    # the outside piece starts clear of the courtyard by half the target width + 0.05 (E46)
                    off = (max(t.GetWidth(), target(t)) / 2 + FM(0.05)) / L
                    u = (i + 1) / n + off if flags[i] else i / n - off
                    cuts.append(min(max(u, 0.0), 1.0))
            cuts = sorted(set(u for u in cuts if FM(0.2) / L < u < 1 - FM(0.2) / L))
            if not cuts:
                continue
            pts = [a0] + [pcbnew.VECTOR2I(int(a0.x + (e0.x - a0.x) * u), int(a0.y + (e0.y - a0.y) * u)) for u in cuts] + [e0]
            t.SetEnd(pts[1])
            for i in range(1, len(pts) - 1):
                nt = pcbnew.PCB_TRACK(b)
                nt.SetLayer(t.GetLayer())
                nt.SetNet(t.GetNet())
                nt.SetWidth(t.GetWidth())
                nt.SetStart(pts[i])
                nt.SetEnd(pts[i + 1])
                b.Add(nt)
                nsplit += 1
    # obstacle index (2 mm grid)
    GS = FM(2.0)
    grid = collections.defaultdict(list)

    def keys(bb):
        for gx in range(bb.GetX() // GS, bb.GetRight() // GS + 1):
            for gy in range(bb.GetY() // GS, bb.GetBottom() // GS + 1):
                yield (gx, gy)
    items = [('trk' if t.GetClass() != 'PCB_VIA' else 'via', t) for t in b.GetTracks()]
    items += [('pad', p) for f in b.GetFootprints() for p in f.Pads()]
    for i, (k, o) in enumerate(items):
        for key in keys(o.GetBoundingBox()):
            grid[key].append(i)
    holes, hgrid = [], collections.defaultdict(list)
    for k, o in items:
        if k == 'via':
            holes.append((o.GetPosition(), o.GetDrill() // 2, o.GetNetCode()))
        elif k == 'pad' and o.GetDrillSize().x > 0:
            holes.append((o.GetPosition(), max(o.GetDrillSize().x, o.GetDrillSize().y) // 2, o.GetNetCode()))
    for i, (p, r, n) in enumerate(holes):
        hgrid[(p.x // GS, p.y // GS)].append(i)
    edges = [d.GetEffectiveShape() for d in b.GetDrawings() if d.GetLayer() == pcbnew.Edge_Cuts]

    def fits(t, w):
        L, net = t.GetLayer(), t.GetNetCode()
        sh = pcbnew.SHAPE_SEGMENT(t.GetStart(), t.GetEnd(), int(w))
        bb = pcbnew.BOX2I(t.GetStart(), pcbnew.VECTOR2L(0, 0))
        bb.Merge(t.GetEnd())
        bb.Inflate(int(w // 2 + HCL + FM(0.5)))
        seen = set()
        for key in keys(bb):
            for i in grid.get(key, ()):
                if i in seen:
                    continue
                seen.add(i)
                k, o = items[i]
                if o is t or o.GetNetCode() == net:
                    continue
                if k == 'trk' and o.GetLayer() != L:
                    continue
                if k != 'trk' and not o.IsOnLayer(L):
                    continue
                if not o.GetBoundingBox().Intersects(bb):
                    continue
                if sh.Collide(o.GetEffectiveShape(L), CL):
                    return False
            for i in hgrid.get(key, ()):
                p, r, n = holes[i]
                if n != net and sh.Collide(pcbnew.SHAPE_CIRCLE(p, int(r)), HCL):
                    return False
        for e in edges:
            if sh.Collide(e, ECL):
                return False
        return True

    stat = collections.defaultdict(lambda: [0, 0, 0, 0.0, 0.0])
    changed, nfrozen = [], 0
    order = sorted([t for t in b.GetTracks() if t.GetClass() == 'PCB_TRACK' and target(t) > 0], key=lambda t: -T[t.GetNetname()].get('current', 0))
    for t in order:
        tw = target(t)
        if t.GetWidth() >= tw or in_cy(t):
            continue
        if freeze and frozen(t):
            nfrozen += 1
            continue
        s = stat[t.GetNetname()]
        s[0] += 1
        s[3] += t.GetLength() / MM
        w0 = t.GetWidth()
        if fits(t, tw):
            best = tw
        else:
            lo, hi = w0, tw
            while hi - lo > STEP:
                mid = (lo + hi) // 2
                if fits(t, mid):
                    lo = mid
                else:
                    hi = mid
            best = max((lo // STEP) * STEP if lo > w0 else w0, w0)
        if best > w0:
            t.SetWidth(int(best))
            s[2] += 1
            changed.append({'net': t.GetNetname(), 'x': t.GetStart().x / MM, 'y': t.GetStart().y / MM, 'w0': w0 / MM, 'w1': best / MM})
        if best >= tw:
            s[1] += 1
        else:
            s[4] += t.GetLength() / MM
    _save(b, out)
    nets = {n: {'checked': s[0], 'at_target': s[1], 'widened': s[2], 'len_below_before': round(s[3], 3), 'len_below_after': round(s[4], 3)} for n, s in stat.items()}
    return {'split': nsplit, 'widened': len(changed), 'frozen': nfrozen, 'nets': nets, 'changed': changed}


# ---------------------------------------------------------------------------------------------------- strips

def _capsule(pcbnew, a_, b_, w, n=8):
    (x1, y1), (x2, y2) = a_, b_
    h = w / 2
    L = math.hypot(x2 - x1, y2 - y1)
    ang = math.atan2(y2 - y1, x2 - x1) if L > 1e-9 else 0.0
    pts = []
    for k in range(n + 1):
        t = ang - math.pi / 2 + math.pi * k / n
        pts.append((x2 + h * math.cos(t), y2 + h * math.sin(t)))
    for k in range(n + 1):
        t = ang + math.pi / 2 + math.pi * k / n
        pts.append((x1 + h * math.cos(t), y1 + h * math.sin(t)))
    s = pcbnew.SHAPE_POLY_SET()
    s.NewOutline()
    for x, y in pts:
        s.Append(int(round(x * MM)), int(round(y * MM)))
    return s


def _union(pcbnew, polys):
    u = pcbnew.SHAPE_POLY_SET()
    for p in polys:
        u.BooleanAdd(p)
    u.Simplify()
    return u


def op_power_strips(a):
    """JOB: {"want": {uuid: rule min width | null}, "cap_outer": 3.4, "cap_inner": 1.2, "prio0": 40, "gap": 0.2,
    "carve": regex of zone names the strips may overlap (not avoided) | null, "prefix": "KOPT_STRIP"}"""
    import pcbnew
    src, job, out = a
    J = json.load(open(job))
    want = J['want']
    CAPO, CAPI, PRIO0, GAP = J.get('cap_outer', 3.4), J.get('cap_inner', 1.2), int(J.get('prio0', 40)), J.get('gap', 0.2)
    carve = re.compile(J['carve']) if J.get('carve') else None
    prefix = J.get('prefix', 'KOPT_STRIP')
    b = _load(src)
    segs = []
    for t in b.GetTracks():
        u = t.m_Uuid.AsString()
        if u in want and t.GetClass() == 'PCB_TRACK':
            segs.append(dict(u=u, net=t.GetNetname(), L=t.GetLayer(), a=(t.GetStart().x / MM, t.GetStart().y / MM), b=(t.GetEnd().x / MM, t.GetEnd().y / MM),
                             w=t.GetWidth() / MM, rule=want[u]))
    par = list(range(len(segs)))

    def f(i):
        while par[i] != i:
            par[i] = par[par[i]]
            i = par[i]
        return i
    key = lambda p: (round(p[0], 3), round(p[1], 3))  # noqa: E731
    ends = collections.defaultdict(list)
    for i, s in enumerate(segs):
        for p in (s['a'], s['b']):
            ends[(s['net'], s['L'], key(p))].append(i)
    for l in ends.values():
        for j in l[1:]:
            par[f(j)] = f(l[0])
    cl = collections.defaultdict(list)
    for i in range(len(segs)):
        cl[f(i)].append(segs[i])
    t = open(src).read()
    blocks = text_blocks(t)

    def lname(s):
        m = re.search(r'\(layer "([^"]+)"\)', t[blocks[s['u']][0]:blocks[s['u']][1]])
        return m.group(1)
    freeze = J.get('freeze', [])

    def dseg(x, y, s):
        (ax, ay), (bx, by) = s['a'], s['b']
        dx, dy = bx - ax, by - ay
        l2 = dx * dx + dy * dy
        u = max(0.0, min(1.0, ((x - ax) * dx + (y - ay) * dy) / l2)) if l2 > 0 else 0.0
        return math.hypot(ax + u * dx - x, ay + u * dy - y)
    zones_txt, rm, rep, frozen = [], [], [], []
    for k, (r, ss) in enumerate(sorted(cl.items(), key=lambda kv: (kv[1][0]['net'], kv[1][0]['L']))):
        net, L = ss[0]['net'], ss[0]['L']
        ln = lname(ss[0])
        W = min(max(s['rule'] or 0 for s in ss) or 1.0, CAPO if _is_outer(L) else CAPI)
        # repair: a cluster whose strip copper is at a new DRC error keeps its tracks
        if any((fn is None or fn == net) and dseg(x, y, s) <= rr + max(W, s['w']) / 2 + GAP for fn, x, y, rr in freeze for s in ss):
            frozen.append({'net': net, 'layer': ln, 'segs': len(ss)})
            continue
        thin = _union(pcbnew, [_capsule(pcbnew, s['a'], s['b'], s['w'] + 0.002) for s in ss])
        fat = _union(pcbnew, [_capsule(pcbnew, s['a'], s['b'], max(W, s['w'])) for s in ss])
        av = pcbnew.SHAPE_POLY_SET()
        for z in b.Zones():
            if z.GetIsRuleArea() or z.GetNetname() == net or not z.IsOnLayer(L) or (carve and carve.search(z.GetZoneName() or '')):
                continue
            o = pcbnew.SHAPE_POLY_SET(z.Outline())
            o.Inflate(int(GAP * MM), pcbnew.CORNER_STRATEGY_ROUND_ALL_CORNERS, int(0.005 * MM))
            av.BooleanAdd(o)
        fat.BooleanSubtract(av)
        fat.BooleanAdd(thin)
        fat.Simplify()
        tag = re.sub(r'[^A-Za-z0-9]+', '_', net.split('/')[-1]).strip('_')
        for i in range(fat.OutlineCount()):
            o = fat.Outline(i)
            zones_txt.append(zone_text(net, ln, '%s_%s_%d' % (prefix, tag, k), PRIO0 + len(zones_txt), [(o.CPoint(j).x / MM, o.CPoint(j).y / MM) for j in range(o.PointCount())]))
        rm += [s['u'] for s in ss]
        rep.append({'net': net, 'layer': ln, 'segs': len(ss), 'length': round(sum(math.dist(s['a'], s['b']) for s in ss), 3), 'w': W, 'outlines': fat.OutlineCount()})
    t, gone, miss = text_delete(t, rm)
    if miss:
        raise RuntimeError('segments not found in the board text: %s' % miss[:5])
    t = text_insert_zones(t, zones_txt)
    _write(out, t)
    return {'wanted': len(want), 'found': len(segs), 'removed': len(gone), 'zones': len(zones_txt), 'strips': rep, 'frozen': frozen}


# ---------------------------------------------------------------------------------------------------- pour

def _sps(pcbnew, *polys):
    s = pcbnew.SHAPE_POLY_SET()
    for poly in polys:
        s.NewOutline()
        for x, y in poly:
            s.Append(int(round(x * MM)), int(round(y * MM)))
    return s


def _circle(x, y, r, n=24):
    return [(x + r * math.cos(2 * math.pi * k / n), y + r * math.sin(2 * math.pi * k / n)) for k in range(n)]


def _slot(a, b, w):
    (x1, y1), (x2, y2) = a, b
    L = math.hypot(x2 - x1, y2 - y1) or 1e-9
    nx, ny = -(y2 - y1) / L * w / 2, (x2 - x1) / L * w / 2
    return [(x1 + nx, y1 + ny), (x2 + nx, y2 + ny), (x2 - nx, y2 - ny), (x1 - nx, y1 - ny)]


def _nearest_on_poly(x, y, poly):
    best = None
    for (x1, y1), (x2, y2) in zip(poly, poly[1:] + poly[:1]):
        dx, dy = x2 - x1, y2 - y1
        t = max(0, min(1, ((x - x1) * dx + (y - y1) * dy) / (dx * dx + dy * dy or 1e-12)))
        px, py = x1 + t * dx, y1 + t * dy
        d = math.hypot(px - x, py - y)
        if best is None or d < best[0]:
            best = (d, px, py)
    return best


def inpoly(x, y, poly):
    c = False
    for (x1, y1), (x2, y2) in zip(poly, poly[1:] + poly[:1]):
        if (y1 > y) != (y2 > y) and x < x1 + (y - y1) * (x2 - x1) / (y2 - y1):
            c = not c
    return c


class Checker:
    """Other-net copper per layer and all holes, for the legality of new items (zones ignored: fills re-flow)."""

    def __init__(self, b, cl=0.1, hole_cl=0.2, h2h=0.25, edge=0.3):
        self.b, self.cl, self.hcl, self.h2h = b, cl, hole_cl, h2h
        self.cu = _cu(b)
        self.items, self.holes = [], []
        for t in b.GetTracks():
            self.items.append(t)
            if t.GetClass() == 'PCB_VIA':
                p = t.GetPosition()
                self.holes.append((p.x / MM, p.y / MM, t.GetDrill() / MM / 2, t.GetNetname()))
        for f in b.GetFootprints():
            for p in f.Pads():
                self.items.append(p)
                if p.HasHole():
                    q = p.GetPosition()
                    self.holes.append((q.x / MM, q.y / MM, max(p.GetDrillSize().x, p.GetDrillSize().y) / MM / 2, p.GetNetname()))
        self.edge = b.GetBoardEdgesBoundingBox()
        self.ecl = edge

    def via_problems(self, x, y, d, drill, net):
        import pcbnew
        out = []
        pos = _V(x, y)
        R = d / 2
        for it in self.items:
            if it.GetNetname() == net:
                continue
            bb = it.GetBoundingBox()
            if bb.GetLeft() / MM - 1.5 > x or bb.GetRight() / MM + 1.5 < x or bb.GetTop() / MM - 1.5 > y or bb.GetBottom() / MM + 1.5 < y:
                continue
            for L in self.cu:
                if not it.IsOnLayer(L):
                    continue
                sh = it.GetEffectiveShape(L)
                if sh.Collide(pcbnew.SHAPE_CIRCLE(pos, int(R * MM)), int(self.cl * MM)):
                    out.append(('cu', L, it.GetNetname()))
                    break
                if sh.Collide(pcbnew.SHAPE_CIRCLE(pos, int(drill / 2 * MM)), int(self.hcl * MM)):
                    out.append(('hole-cu', L, it.GetNetname()))
                    break
        for hx, hy, hr, hn in self.holes:
            if math.hypot(hx - x, hy - y) - hr - drill / 2 < self.h2h:
                out.append(('h2h', hx, hy))
        e = self.edge
        if x - R < e.GetLeft() / MM + self.ecl or x + R > e.GetRight() / MM - self.ecl or y - R < e.GetTop() / MM + self.ecl or y + R > e.GetBottom() / MM - self.ecl:
            out.append(('edge',))
        return out

    def seg_problems(self, a, b_, w, L, net):
        import pcbnew
        seg = pcbnew.SHAPE_SEGMENT(_V(*a), _V(*b_), int(w * MM))
        out = []
        x0, x1 = min(a[0], b_[0]) - 2, max(a[0], b_[0]) + 2
        y0, y1 = min(a[1], b_[1]) - 2, max(a[1], b_[1]) + 2
        for it in self.items:
            if it.GetNetname() == net or not it.IsOnLayer(L):
                continue
            bb = it.GetBoundingBox()
            if bb.GetLeft() / MM > x1 or bb.GetRight() / MM < x0 or bb.GetTop() / MM > y1 or bb.GetBottom() / MM < y0:
                continue
            if it.GetEffectiveShape(L).Collide(seg, int(self.cl * MM)):
                out.append((it.GetClass(), it.GetNetname()))
        for hx, hy, hr, hn in self.holes:
            if hn != net and seg.Collide(pcbnew.SHAPE_CIRCLE(_V(hx, hy), int(hr * MM)), int(self.hcl * MM)):
                out.append(('hole', hx, hy))
        return out


def _layer(b, name):
    L = b.GetLayerID(name)
    if L < 0:
        raise ValueError('unknown layer %r' % name)
    return L


def _via(pcbnew, b, net, x, y, d, drill):
    v = pcbnew.PCB_VIA(b)
    v.SetPosition(_V(x, y))
    v.SetViaType(pcbnew.VIATYPE_THROUGH)
    v.SetLayerPair(pcbnew.F_Cu, pcbnew.B_Cu)
    v.SetWidth(int(round(d * MM)))
    v.SetDrill(int(round(drill * MM)))
    v.SetNet(net)
    b.Add(v)
    return v


def op_power_pour(a):
    """SPEC keys (build.py): del_uuids, del_tracks [{net, layer, inside}], tracks [{net, layer, pts, w}],
    vias [{net, x, y, d, drill, check}], via_fields [{name, net, box, n, d, drill, pitch, gap, prefer}],
    zones [{name, net, layer, prio, poly, clearance, min_w, avoid, cut, notch}]. Flags: --unfill (E71)."""
    import pcbnew
    src, spec, out = a[:3]
    flags = a[3:]
    S = json.load(open(spec))
    rep = {'deleted': 0, 'deleted_mm': 0.0, 'problems': [], 'via_fields': [], 'zones': [], 'vias': 0, 'tracks': 0, 'notches': []}
    cur = src
    # 1. deletions: collect, then delete by text (no pcbnew Remove; E48 / E71)
    if S.get('del_uuids') or S.get('del_tracks'):
        b = _load(src)
        rm = set(S.get('del_uuids', []))
        for d in S.get('del_tracks', []):
            L = _layer(b, d['layer'])
            for t in b.GetTracks():
                if t.GetClass() != 'PCB_VIA' and t.GetNetname() == d['net'] and t.GetLayer() == L:
                    p, e = t.GetStart(), t.GetEnd()
                    if inpoly(p.x / MM, p.y / MM, d['inside']) and inpoly(e.x / MM, e.y / MM, d['inside']):
                        rm.add(t.m_Uuid.AsString())
        for t in b.GetTracks():
            if t.m_Uuid.AsString() in rm and t.GetClass() != 'PCB_VIA':
                rep['deleted_mm'] += t.GetLength() / MM
        del b
        txt, gone, miss = text_delete(open(src).read(), rm)
        rep['deleted'] = len(gone)
        rep['deleted_missing'] = miss
        _write(out, txt)
        cur = out
    rest = any(S.get(k) for k in ('vias', 'via_fields', 'tracks', 'zones'))
    if not rest and '--unfill' not in flags:
        if cur != out:
            _write(out, open(cur).read())
        return rep
    b = _load(cur)
    if '--unfill' in flags:  # E71: stale fills of other nets re-net new free vias on Save
        for z in b.Zones():
            z.UnFill()
    nets = b.GetNetsByName()

    def net(n):
        try:
            return nets[n]
        except Exception:  # noqa: BLE001
            raise ValueError('unknown net %r' % n) from None
    C = Checker(b)
    for v in S.get('vias', []):
        pr = C.via_problems(v['x'], v['y'], v['d'], v['drill'], v['net'])
        if pr:
            rep['problems'].append({'via': [v['net'], v['x'], v['y']], 'problems': [str(p) for p in pr[:3]]})
            if v.get('check') == 'skip':
                continue
        _via(pcbnew, b, net(v['net']), v['x'], v['y'], v['d'], v['drill'])
        rep['vias'] += 1
    for vf in S.get('via_fields', []):  # greedy legal grid points in a box, spacing >= d + gap
        x0, y0, x1, y1 = vf['box']
        pitch = vf.get('pitch', 0.1)
        got = []
        cands = [(x0 + i * pitch, y0 + j * pitch) for j in range(int((y1 - y0) / pitch) + 1) for i in range(int((x1 - x0) / pitch) + 1)]
        cx, cy = vf.get('prefer', ((x0 + x1) / 2, (y0 + y1) / 2))
        cands.sort(key=lambda p: math.hypot(p[0] - cx, p[1] - cy))
        for x, y in cands:
            if len(got) >= vf['n']:
                break
            if any(math.hypot(x - gx, y - gy) < vf['d'] + vf.get('gap', 0.25) for gx, gy in got):
                continue
            if C.via_problems(x, y, vf['d'], vf['drill'], vf['net']):
                continue
            got.append((x, y))
            via = _via(pcbnew, b, net(vf['net']), x, y, vf['d'], vf['drill'])
            C.holes.append((x, y, vf['drill'] / 2, vf['net']))
            C.items.append(via)
        rep['vias'] += len(got)
        rep['via_fields'].append({'name': vf.get('name', ''), 'net': vf['net'], 'placed': len(got), 'n': vf['n'], 'at': [[round(x, 3), round(y, 3)] for x, y in got]})
    for t in S.get('tracks', []):
        L = _layer(b, t['layer'])
        for p, e in zip(t['pts'], t['pts'][1:]):
            pr = C.seg_problems(p, e, t['w'], L, t['net'])
            if pr:
                rep['problems'].append({'track': [t['net'], t['layer'], p, e], 'problems': [str(x) for x in pr[:3]]})
            s = pcbnew.PCB_TRACK(b)
            s.SetStart(_V(*p))
            s.SetEnd(_V(*e))
            s.SetWidth(int(round(t['w'] * MM)))
            s.SetLayer(L)
            s.SetNet(net(t['net']))
            b.Add(s)
            rep['tracks'] += 1
    for zs in S.get('zones', []):
        L = _layer(b, zs['layer'])
        poly = _sps(pcbnew, zs['poly'])
        for av in zs.get('avoid', []):
            for z in b.Zones():
                if z.GetNetname() == av['net'] and z.IsOnLayer(L):
                    o = pcbnew.SHAPE_POLY_SET(z.Outline())
                    o.Inflate(int(av['gap'] * MM), pcbnew.CORNER_STRATEGY_CHAMFER_ALL_CORNERS, int(0.005 * MM))
                    poly.BooleanSubtract(o)
        for c in zs.get('cut', []):
            poly.BooleanSubtract(_sps(pcbnew, c))
        nt = zs.get('notch')
        if nt and not nt.get('skip_all'):
            its = []
            for t in b.GetTracks():
                if t.GetClass() == 'PCB_VIA' and t.GetNetname() in nt['nets']:
                    its.append((t.GetPosition(), t.GetWidth(pcbnew.F_Cu) / MM / 2))
            for f in b.GetFootprints():
                for p in f.Pads():
                    if p.GetNetname() in nt['nets'] and p.IsOnLayer(L):
                        its.append((p.GetPosition(), max(p.GetBoundingBox().GetWidth(), p.GetBoundingBox().GetHeight()) / MM / 2))
            for pos, rad in its:
                x, y = pos.x / MM, pos.y / MM
                if not poly.Contains(pos, -1, int(rad * MM + nt['r'] * MM)) and not poly.Contains(pos):
                    continue
                k = '%g,%g' % (round(x, 2), round(y, 2))
                if k in nt.get('skip', []) or ('only' in nt and k not in nt['only']):
                    continue
                if k in nt.get('to', {}):
                    px, py = nt['to'][k]
                elif k in nt.get('dir', {}):
                    dx, dy = nt['dir'][k]
                    d = math.hypot(dx, dy)
                    px, py = x + dx / d * 40, y + dy / d * 40
                elif 'away_from' in nt:
                    best = None
                    for (ax, ay), (bx, by) in zip(nt['away_from'], nt['away_from'][1:]):
                        dx, dy = bx - ax, by - ay
                        u = max(0, min(1, ((x - ax) * dx + (y - ay) * dy) / (dx * dx + dy * dy)))
                        qx, qy = ax + u * dx, ay + u * dy
                        d = math.hypot(x - qx, y - qy)
                        if best is None or d < best[0]:
                            best = (d, qx, qy, dx, dy)
                    d, qx, qy, dx, dy = best
                    Ls = math.hypot(dx, dy)
                    nx, ny = -dy / Ls, dx / Ls
                    if (x - qx) * nx + (y - qy) * ny < 0:
                        nx, ny = -nx, -ny
                    px, py = x + nx * 40, y + ny * 40
                else:
                    _, px, py = _nearest_on_poly(x, y, zs['poly'])
                    d = math.hypot(px - x, py - y) or 1e-6
                    px, py = px + (px - x) / d * 1.0, py + (py - y) / d * 1.0
                cutp = _sps(pcbnew, _circle(x, y, rad + nt['r']), _slot((x, y), (px, py), nt['w']))
                cutp.Simplify()
                poly.BooleanSubtract(cutp)
                rep['notches'].append({'zone': zs['name'], 'at': k, 'r': round(rad, 3)})
        poly.Simplify()
        for i in range(poly.OutlineCount()):
            z = pcbnew.ZONE(b)
            z.SetLayer(L)
            z.SetNet(net(zs['net']))
            z.SetAssignedPriority(zs['prio'])
            z.SetLocalClearance(int(zs.get('clearance', 0.1) * MM))
            z.SetMinThickness(int(zs.get('min_w', 0.15) * MM))
            z.SetPadConnection(pcbnew.ZONE_CONNECTION_FULL)
            z.SetIslandRemovalMode(pcbnew.ISLAND_REMOVAL_MODE_ALWAYS)
            z.SetZoneName(zs['name'])
            o = z.Outline()
            o.RemoveAllContours()
            o.AddOutline(poly.Outline(i))
            for h in range(poly.HoleCount(i)):
                o.AddHole(poly.CHole(i, h))
            b.Add(z)
        rep['zones'].append({'name': zs['name'], 'net': zs['net'], 'layer': zs['layer'], 'prio': zs['prio'], 'outlines': poly.OutlineCount(), 'area': round(poly.Area() / MM / MM, 2)})
    _save(b, out)
    rep['deleted_mm'] = round(rep['deleted_mm'], 3)
    return rep


# ---------------------------------------------------------------------------------------------------- analyze

def op_power_analyze(a):
    """CL.json: {NET: {"layer", "line": [[x, y], ..], "step": 0.25, "half": 12, "I": 5, "t": 0.0175}} on a board whose
    fills are kicad-cli's (kopt refills first). Per net: fill islands and the narrowest cut (neck) along the line."""
    src, clj, out = a
    b = _load(src)
    CLS = json.load(open(clj))

    def pts(chain):
        return [(chain.CPoint(k).x / MM, chain.CPoint(k).y / MM) for k in range(chain.PointCount())]

    def dT(w, I, t=0.0175, k=0.024):
        A = (w / 0.0254) * (t / 0.0254)
        return (I / (k * A ** 0.725)) ** (1 / 0.44)

    def wmin(I, dt=10, t=0.0175, k=0.024):
        return (I / (k * dt ** 0.44)) ** (1 / 0.725) / (t / 0.0254) * 0.0254
    import pcbnew
    res = {}
    for net, c in CLS.items():
        L = _layer(b, c['layer'])
        outer = _is_outer(L)
        k = c.get('k', 0.048 if outer else 0.024)
        isl, polys = [], []
        for z in b.Zones():
            if z.GetNetname() != net or not z.IsOnLayer(L):
                continue
            fp = z.GetFilledPolysList(L)
            polys.append(fp)
            for i in range(fp.OutlineCount()):
                one = pcbnew.SHAPE_POLY_SET()
                one.AddOutline(fp.Outline(i))
                for h in range(fp.HoleCount(i)):
                    one.AddHole(fp.Hole(i, h))
                nv = sum(1 for t in b.GetTracks() if t.GetClass() == 'PCB_VIA' and t.GetNetname() == net and one.Contains(t.GetPosition()))
                npd = sum(1 for f in b.GetFootprints() for p in f.Pads() if p.GetNetname() == net and one.Contains(p.GetPosition()))
                isl.append({'zone': z.GetZoneName(), 'area': round(one.Area() / MM / MM, 1), 'vias': nv, 'pads_inside': npd})

        def chord(p, q, h=0.05):
            (px, py), (qx, qy) = p, q
            n = int(math.hypot(qx - px, qy - py) / h)
            return sum(h for i in range(n) if any(fp.Contains(_V(px + (qx - px) * (i + .5) / n, py + (qy - py) * (i + .5) / n)) for fp in polys))
        prof = []
        line, step, half = c['line'], c.get('step', 0.25), c.get('half', 12)
        for (ax, ay), (bx, by) in zip(line, line[1:]):
            Ls = math.hypot(bx - ax, by - ay)
            ux, uy = (bx - ax) / Ls, (by - ay) / Ls
            nx, ny = -uy, ux
            s = 0.0
            while s <= Ls:
                x, y = ax + ux * s, ay + uy * s
                prof.append((round(x, 2), round(y, 2), round(chord((x - nx * half, y - ny * half), (x + nx * half, y + ny * half)), 2)))
                s += step
        neck = min(prof, key=lambda p: p[2]) if prof else None
        I, t = c.get('I', 5.0), c.get('t', 0.035 if outer else 0.0175)
        res[net] = {'layer': c['layer'], 'islands': isl, 'neck': neck, 'dT_neck': round(dT(neck[2], I, t, k), 1) if neck and neck[2] > 0 else None,
                    'w_req_10C': round(wmin(I, 10, t, k), 2), 'median_w': sorted(p[2] for p in prof)[len(prof) // 2] if prof else None,
                    'profile': prof[::8]}
    json.dump(res, open(out, 'w'))
    return res


OPS = {'power_widen': op_power_widen, 'power_strips': op_power_strips, 'power_pour': op_power_pour, 'power_analyze': op_power_analyze}
