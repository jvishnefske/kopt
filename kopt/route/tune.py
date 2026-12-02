"""--tune: legal length tuning on the bus (board env; generalises tools/bus/tune.py).

Only vertical and +-45 deg segments, monotone along the bus axis: a vertical gap run is replaced by a train of
45 deg sawtooth teeth. A tooth of amplitude a spans 2a along the axis and adds 2a(sqrt2 - 1) = 0.828a.
Targets per length group (kopt.toml [length_groups]): the reference net's length (or the group max); shorter nets
grow towards it, never shrink. Diff-pair members are left alone (tuning one side breaks the coupling).
Amplitude default: 1.5 x (track + clearance) ([route] tune_amp overrides). Every tooth train is checked exactly
against fixed copper and all other bus copper before it is kept.
"""
import math

from ..config import rx, net_match
from ..obstacles import new_items
from .. import metrics as MET
from .bus_lattice import Frame

K = math.sqrt(2) - 1


def run(routes, ob, rules, cfg, lat, scorer, log=print):
    groups = cfg.get('length_groups') or {}
    if not groups:
        log('tune', note='no [length_groups] in config: nothing to tune')
        return None
    F = lat['frame']
    fr = Frame(F['axis'], F['sign'], F['step'], F['u0'], F['v0'])
    g0, g1 = fr.v_of(lat['rA']), fr.v_of(lat['rB'])
    amp = float((cfg.get('route') or {}).get('tune_amp') or 1.5 * (lat['w_gap'] + lat['clr']))
    pair_nets = {n for p in lat['pairs'] for n in p}
    routes = {n: {'segs': list(r['segs']), 'vias': list(r['vias'])} for n, r in routes.items()}
    # obstacles + every bus route (same-net copper never conflicts, so a net is checked against the others)
    import copy
    ob2 = copy.copy(ob)
    ob2.items = list(ob.items)
    for n, r in routes.items():
        ob2.items += new_items(n, r['segs'], r['vias'], ob.layers)
    ob2._build()
    model = scorer._model_with(routes)
    changed = 0
    for name, g in groups.items():
        r_ = rx(g['nets'])
        mem = [n for n in routes if net_match(r_, n)]
        if not mem:
            continue
        L = {n: MET.path_length(model, n, g.get('a'), g.get('b')) for n in mem}
        L = {n: v for n, v in L.items() if v is not None}
        if not L:
            continue
        ref = None
        if g.get('ref'):
            rr = rx(g['ref'])
            ref = next((n for n in L if net_match(rr, n)), None)
        target = L[ref] if ref else max(L.values())
        tol = float(g.get('tol_mm', 0.0))
        for n, ln in sorted(L.items(), key=lambda kv: kv[1]):
            if n in pair_nets or n == ref:
                continue
            need = target - ln - tol / 4
            if need <= 1e-3:
                continue
            new, got = tune_net(n, routes[n], need, amp, fr, g0, g1, ob2, lat)
            if new is not None:
                routes[n] = new
                ob2.items = [it for it in ob2.items if not (it.net == n and it.kind in ('new', 'hole') and it.ref in ('new', 'newvia'))]
                ob2.items += new_items(n, new['segs'], new['vias'], ob.layers)
                ob2._build()
                changed += 1
                log('tune', net=n.split('/')[-1], group=name, added=round(got, 3), wanted=round(need, 3))
    return routes if changed else None


def tune_net(n, r, need, amp, fr, g0, g1, ob2, lat):
    """Replace vertical gap runs of net n by sawtooth trains until `need` mm is added. Returns (route, added)."""
    from ..writer import merge_segments
    segs = merge_segments(r['segs'])        # whole straight runs, not per-lattice-step pieces
    added = 0.0
    out = []
    for (l, a, b, w) in segs:
        if added >= need - 1e-6:
            out.append((l, a, b, w)); continue
        ua, va = fr.local(*a); ub, vb = fr.local(*b)
        if va > vb:
            (ua, va), (ub, vb), a, b = (ub, vb), (ua, va), b, a
        ca, cb = max(va, g0), min(vb, g1)            # only the gap part of the run is tuned
        if abs(ua - ub) > 1e-9 or cb - ca < 2 * amp * 0.5:
            out.append((l, a, b, w)); continue
        span = cb - ca
        best = None
        for side in (1, -1):
            for A in (amp, amp * 0.75, amp * 0.5):
                kmax = int(span // (2 * A))
                k = min(kmax, int(math.ceil((need - added) / (2 * A * K))))
                A0 = A
                while k >= 1:
                    A = min(A0, (need - added) / (2 * K * k))      # exact length: shrink the teeth to fit
                    v0 = ca + (span - 2 * A * k) / 2
                    pts = [(ua, va)]
                    if v0 > va + 1e-9:
                        pts.append((ua, v0))
                    for t in range(k):
                        pts += [(ua + side * A, v0 + 2 * A * t + A), (ua, v0 + 2 * A * (t + 1))]
                    if pts[-1][1] < vb - 1e-9:
                        pts.append((ub, vb))
                    wp = [fr.world(u, v) for u, v in pts]
                    wp[0], wp[-1] = tuple(a), tuple(b)
                    trial = [(l, wp[i], wp[i + 1], w) for i in range(len(wp) - 1)]
                    if all(ob2.check_track(p, q, ww, n, ll)[0] for ll, p, q, ww in trial):
                        best = (trial, 2 * A * K * k)
                        break
                    k -= 1
                if best:
                    break
            if best:
                break
        if best:
            out += best[0]; added += best[1]
        else:
            out.append((l, a, b, w))
    if added <= 0:
        return None, 0.0
    return {'segs': out, 'vias': r['vias']}, added
