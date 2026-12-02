"""Routing-space halos (board env, pure python on the model).

Per footprint side, halo = estimated escape demand x (track + clearance) of the nets leaving that side:
    pitch    = max over the side's nets of (track width + clearance)       (net classes, rules.Rules)
    capacity = floor(side length / pitch) tracks per layer
    rows     = ceil(n_side / (capacity * routing layers))
    halo     = spacing_scale * rows * pitch
n_side counts pads whose net also has pads on other footprints, assigned to the nearest courtyard side.
Small parts (<= max_pads pads) get no halo: they live in clusters next to their IC. A numeric --spacing MM
gives every part a uniform halo of MM (x spacing_scale).
"""
import math


def side_of(bb, x, y):
    x0, y0, x1, y1 = bb
    d = {'W': x - x0, 'E': x1 - x, 'N': y - y0, 'S': y1 - y}
    return min(d, key=d.get)


def part_halo(part, rules, net_refs, mode='auto', scale=1.0, layers=2, max_pads=3):
    """part: prep.Part. Returns {'N','S','E','W'} mm in the part's base frame (rel to its reference)."""
    if mode not in ('auto', None):
        h = float(mode) * scale
        return {s: h for s in 'NSEW'}
    if len(part.pads) <= max_pads:
        return {s: 0.0 for s in 'NSEW'}
    bb = part.bbox
    cnt = {s: 0 for s in 'NSEW'}
    pitch = {s: 0.0 for s in 'NSEW'}
    for net, dx, dy in part.pads:
        if not net or len(net_refs.get(net, ())) < 2:
            continue
        s = side_of(bb, dx, dy)
        cnt[s] += 1
        pitch[s] = max(pitch[s], rules.width(net) + rules.clearance(net))
    nl = max(1, layers // 2)
    out = {}
    for s in 'NSEW':
        if not cnt[s]:
            out[s] = 0.0
            continue
        L = (bb[2] - bb[0]) if s in 'NS' else (bb[3] - bb[1])
        cap = max(1, int(math.floor(L / pitch[s])))
        rows = int(math.ceil(cnt[s] / (cap * nl)))
        out[s] = round(scale * rows * pitch[s], 4)
    return out
