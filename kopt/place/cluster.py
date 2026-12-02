"""Clustering of small passives onto ICs (board env, pure python on prep.Part objects).

--cluster auto : a movable small part (<= max_pads pads) attaches to the movable IC it shares the most signal
                 nets with; if it shares only power nets, to the IC whose pad on that power net is nearest.
--cluster sheet: same, but only ICs on the same schematic sheet are candidates.
--cluster none : no clusters.
Edge parts never cluster. A part only joins an anchor on the same (target) side.

Members are packed rigidly around the anchor, in the anchor's frame: each member goes just outside the
anchor courtyard on the side nearest the anchor pad it connects to, at the free spot closest to that pad
(grid search), rotated so its connecting pad faces the anchor.
"""
import collections
import math

from ..geom import rot_pt


def _bb_overlap(a, b, gap=0.0):
    e = 1e-9
    return not (a[2] + gap <= b[0] + e or b[2] + gap <= a[0] + e or a[3] + gap <= b[1] + e or b[3] + gap <= a[1] + e)


def rot_bb(bb, deg):
    pts = [rot_pt(p, deg) for p in ((bb[0], bb[1]), (bb[2], bb[1]), (bb[2], bb[3]), (bb[0], bb[3]))]
    xs = [p[0] for p in pts]; ys = [p[1] for p in pts]
    return (min(xs), min(ys), max(xs), max(ys))


def make(parts, mode='auto', max_pads=3, power_nets=frozenset(), grid=0.25, gap=0.1):
    """parts: {ref: Part}. Returns {anchor_ref: [(ref, dx, dy, drot), ...]} (anchor excluded)."""
    if mode == 'none':
        return {}
    anchors = {r: p for r, p in parts.items() if p.movable and not p.edge and len(p.pads) > max_pads}
    net_pads = collections.defaultdict(list)          # net -> [(anchor_ref, dx, dy)]
    for r, p in anchors.items():
        for net, dx, dy in p.pads:
            if net:
                net_pads[net].append((r, dx, dy))
    assign = collections.defaultdict(list)           # anchor -> [(member, target pad rel anchor, member pad rel)]
    for r, p in parts.items():
        if not p.movable or p.edge or len(p.pads) > max_pads or not p.pads:
            continue
        cand = collections.Counter()
        tgt = {}
        for net, dx, dy in p.pads:
            if not net or net in power_nets:
                continue
            for ar, ax, ay in net_pads.get(net, ()):
                if anchors[ar].side != p.side or (mode == 'sheet' and anchors[ar].sheet != p.sheet):
                    continue
                cand[ar] += 1
                tgt.setdefault(ar, ((ax, ay), (dx, dy)))
        best = None
        if cand:
            top = max(cand.values())
            opts = [ar for ar, c in cand.items() if c == top]
            best = min(opts, key=lambda ar: math.hypot(anchors[ar].x - p.x, anchors[ar].y - p.y))
        else:
            dbest = None
            for net, dx, dy in p.pads:
                if net not in power_nets:
                    continue
                for ar, ax, ay in net_pads.get(net, ()):
                    A = anchors[ar]
                    if A.side != p.side or (mode == 'sheet' and A.sheet != p.sheet):
                        continue
                    d = math.hypot(A.x + ax - p.x, A.y + ay - p.y)
                    if dbest is None or d < dbest:
                        dbest, best = d, ar
                        tgt[ar] = ((ax, ay), (dx, dy))
        if best is not None:
            assign[best].append((r, tgt[best][0], tgt[best][1]))
    out = {}
    for ar, mem in assign.items():
        out[ar] = pack(anchors[ar], [(parts[r], t, mp) for r, t, mp in mem], grid, gap)
    return out


def pack(anchor, members, grid=0.25, gap=0.1, growth=1.0):
    """Place members compactly around the anchor courtyard bbox (anchor frame). Greedy, biggest first: the
    candidates are spots flush against any already placed rect (aligned with its corners or with the target),
    scored by  distance(member's connecting pad, anchor target pad) + growth * increase of the cluster's
    half-perimeter.  Returns [(ref, dx, dy, drot)]."""
    abb = anchor.bbox
    placed = [abb]
    cb = list(abb)
    res = []
    members = sorted(members, key=lambda m: -((m[0].bbox[2] - m[0].bbox[0]) * (m[0].bbox[3] - m[0].bbox[1])))
    for part, (tx, ty), (mx, my) in members:
        best = None
        for drot in (0, 90, 180, 270):
            mbb = rot_bb(part.bbox, drot)
            mp = rot_pt((mx, my), drot)
            w, h = mbb[2] - mbb[0], mbb[3] - mbb[1]
            cands = []
            for q in placed:
                # rect lower-left corners flush against q on each side
                xs = (q[0], q[2] - w, tx - mp[0] + mbb[0])
                ys = (q[1], q[3] - h, ty - mp[1] + mbb[1])
                for x0 in xs:
                    cands.append((x0, q[1] - gap - h)); cands.append((x0, q[3] + gap))
                for y0 in ys:
                    cands.append((q[0] - gap - w, y0)); cands.append((q[2] + gap, y0))
            for x0, y0 in cands:
                x0 = round(x0 / 1e-4) * 1e-4; y0 = round(y0 / 1e-4) * 1e-4
                cand = (x0, y0, x0 + w, y0 + h)
                if any(_bb_overlap(cand, q, gap - 1e-6) for q in placed):
                    continue
                cx, cy = x0 - mbb[0], y0 - mbb[1]           # member reference position
                d = math.hypot(cx + mp[0] - tx, cy + mp[1] - ty)
                nb = (min(cb[0], cand[0]), min(cb[1], cand[1]), max(cb[2], cand[2]), max(cb[3], cand[3]))
                grow = (nb[2] - nb[0] + nb[3] - nb[1]) - (cb[2] - cb[0] + cb[3] - cb[1])
                cost = d + growth * grow
                if best is None or cost < best[0] - 1e-9:
                    best = (cost, cx, cy, cand, drot)
        if best is None:
            continue
        cost, cx, cy, cand, drot = best
        placed.append(cand)
        cb = [min(cb[0], cand[0]), min(cb[1], cand[1]), max(cb[2], cand[2]), max(cb[3], cand[3])]
        res.append((part.ref, round(cx, 6), round(cy, 6), drot))
    return res


def _seq(n):
    yield 0
    for i in range(1, n):
        yield i
        yield -i
