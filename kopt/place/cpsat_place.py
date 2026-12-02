"""CP-SAT placement model (SOLVER ENV ONLY: ortools + numpy; no pcbnew, no shapely).

All geometry arrives pre-digested on an integer grid (cells of job['grid'] mm, origin at the job's (0, 0)):

job = {
  'grid': g,
  'items': [{
      'id': str, 'side': 'F'|'B'|'both',
      'rots': [{'k': delta_deg, 'w': int, 'h': int, 'pins': [[dx, dy], ...],
                'edge': {'side': 'N'|'S'|'E'|'W', 'lo': int, 'hi': int}  # optional, see below
               }, ...],
      'hint': [X, Y, rot_index] | None, 'pos0': [X, Y] | None,       # current position (stability)
      'dom': [xlo, ylo, xhi, yhi] | None,                            # corner domain (LNS windows)
      'box': [x0, y0, x1, y1] | None,                                # whole rect inside this box (windows)
      'contain': True,                                               # keep inside the region margin
  }],
  'forbidden': {'F': [[x, y, w, h], ...], 'B': [...]},              # disjoint fixed rects per side
  'region': {'x0': float, 'y0': float, 'x1': float, 'y1': float,     # outline bbox in grid units
             'margin': float},                                       # copper-to-edge in grid units
  'nets': [{'w': weight, 'pins': [[item_index, pin_index] | ['c', x, y], ...]}],
  'shrink': None | {'target': [W, H] | None, 'aspect': float | None, 'aspect_tol': float,
                    'slack': 0.05, 'inside': [x0, y0, x1, y1] | None,  # frozen stuff the new bbox must contain
                    'fixed_edges': [{'side', 'face', 'lo', 'hi'}]},  # frozen edge parts pin an edge
  'stability': float, 'time_limit': s, 'tick': s, 'workers': n, 'seed': n,
  'mode': 'global' | 'windows', 'windows': [job-like dicts]          # windows: independent sub-models
}

Edge constraint (per allowed rotation, enforced when that rotation is chosen). With e = the edge coordinate and
(X, Y) the item corner (all grid units):  N: e - Y in [lo, hi];  S: Y - e in [lo, hi];
W: e - X in [lo, hi];  E: X - e in [lo, hi].  The board env folds the face offset and the mm tolerance into
the integer [lo, hi], so the constraint is exact on the grid.
"""
import math
import time

from ortools.sat.python import cp_model

from ..cpsat_util import Budget, solve_sliced


def _ceil(v):
    return int(math.ceil(v - 1e-9))


def _floor(v):
    return int(math.floor(v + 1e-9))


class Built:
    pass


def build(job, hpwl_cap=None, phase='hpwl'):
    """Build the model. phase 'hpwl' minimises HPWL (+stability); 'area' minimises W+H under hpwl <= cap."""
    m = cp_model.CpModel()
    R = job['region']
    items = job['items']
    sh = job.get('shrink')
    big = 10 ** 6
    # region edges: constants (float, folded into bounds) or variables when shrinking
    if sh:
        x0c, y0c, x1c, y1c = R['x0'], R['y0'], R['x1'], R['y1']
        ex0 = m.NewIntVar(_ceil(x0c), _floor(x1c), 'ex0'); ey0 = m.NewIntVar(_ceil(y0c), _floor(y1c), 'ey0')
        ex1 = m.NewIntVar(_ceil(x0c), _floor(x1c), 'ex1'); ey1 = m.NewIntVar(_ceil(y0c), _floor(y1c), 'ey1')
        m.Add(ex1 > ex0); m.Add(ey1 > ey0)
        E = {'W': ex0, 'N': ey0, 'E': ex1, 'S': ey1}
        if sh.get('target'):
            m.Add(ex1 - ex0 <= _floor(sh['target'][0])); m.Add(ey1 - ey0 <= _floor(sh['target'][1]))
        if sh.get('inside'):
            ix0, iy0, ix1, iy1 = sh['inside']
            m.Add(ex0 <= _floor(ix0)); m.Add(ey0 <= _floor(iy0)); m.Add(ex1 >= _ceil(ix1)); m.Add(ey1 >= _ceil(iy1))
        if sh.get('aspect'):
            a = sh['aspect']; tol = sh.get('aspect_tol', 0.05)
            # (1 - tol) * a * H <= W <= (1 + tol) * a * H, scaled by 1000
            A = int(round(a * 1000))
            m.Add(1000 * (ex1 - ex0) <= int(round(A * (1 + tol))) * (ey1 - ey0))
            m.Add(1000 * (ex1 - ex0) >= int(round(A * (1 - tol))) * (ey1 - ey0))
        for fe in sh.get('fixed_edges', []):
            e = E[fe['side']]
            # same sign conventions as items, face is a constant coordinate
            if fe['side'] in ('N', 'W'):
                m.Add(e >= _ceil(fe['face'] + fe['lo'])); m.Add(e <= _floor(fe['face'] + fe['hi']))
            else:
                m.Add(e >= _ceil(fe['face'] - fe['hi'])); m.Add(e <= _floor(fe['face'] - fe['lo']))
    else:
        E = {'W': R['x0'], 'N': R['y0'], 'E': R['x1'], 'S': R['y1']}
    mg = R.get('margin', 0.0)

    X, Y, B, pin_x, pin_y = [], [], [], [], []
    ivs = {'F': ([], []), 'B': ([], [])}
    stab = []
    for it in items:
        lo_x, lo_y, hi_x, hi_y = it.get('dom') or (-big, -big, big, big)
        if not sh:
            # tighten by the static region (edge items may overhang by their face tolerance)
            lo_x, lo_y = max(lo_x, _floor(R['x0']) - 200), max(lo_y, _floor(R['y0']) - 200)
            hi_x, hi_y = min(hi_x, _ceil(R['x1']) + 200), min(hi_y, _ceil(R['y1']) + 200)
        x = m.NewIntVar(int(lo_x), int(hi_x), 'x'); y = m.NewIntVar(int(lo_y), int(hi_y), 'y')
        rots = it['rots']
        bs = [m.NewBoolVar('r') for _ in rots]
        m.AddExactlyOne(bs)
        X.append(x); Y.append(y); B.append(bs)
        wexpr = sum(r['w'] * b for r, b in zip(rots, bs))
        hexpr = sum(r['h'] * b for r, b in zip(rots, bs))
        if it.get('box'):
            bx0, by0, bx1, by1 = it['box']
            m.Add(x >= _ceil(bx0)); m.Add(y >= _ceil(by0))
            m.Add(x + wexpr <= _floor(bx1)); m.Add(y + hexpr <= _floor(by1))
        has_edge = any(r.get('edge') for r in rots)
        if it.get('contain', True):
            # inside the region minus copper-to-edge (edge items: only along their edge)
            if has_edge:
                side = next(r['edge']['side'] for r in rots if r.get('edge'))
                axes = ('y',) if side in ('W', 'E') else ('x',)
            else:
                axes = ('x', 'y')
            for ax in axes:
                v, ext = (x, wexpr) if ax == 'x' else (y, hexpr)
                e0, e1 = (E['W'], E['E']) if ax == 'x' else (E['N'], E['S'])
                if sh:
                    m.Add(v >= e0 + _ceil(mg)); m.Add(v + ext <= e1 - _ceil(mg))
                else:
                    m.Add(v >= _ceil(e0 + mg)); m.Add(v + ext <= _floor(e1 - mg))
        for r, b in zip(rots, bs):
            ed = r.get('edge')
            if ed:
                e = E[ed['side']]
                lo, hi = ed['lo'], ed['hi']
                if ed['side'] == 'N':
                    if sh:
                        m.Add(e - y >= lo).OnlyEnforceIf(b); m.Add(e - y <= hi).OnlyEnforceIf(b)
                    else:
                        m.Add(y <= _floor(e - lo)).OnlyEnforceIf(b); m.Add(y >= _ceil(e - hi)).OnlyEnforceIf(b)
                elif ed['side'] == 'S':
                    if sh:
                        m.Add(y - e >= lo).OnlyEnforceIf(b); m.Add(y - e <= hi).OnlyEnforceIf(b)
                    else:
                        m.Add(y >= _ceil(e + lo)).OnlyEnforceIf(b); m.Add(y <= _floor(e + hi)).OnlyEnforceIf(b)
                elif ed['side'] == 'W':
                    if sh:
                        m.Add(e - x >= lo).OnlyEnforceIf(b); m.Add(e - x <= hi).OnlyEnforceIf(b)
                    else:
                        m.Add(x <= _floor(e - lo)).OnlyEnforceIf(b); m.Add(x >= _ceil(e - hi)).OnlyEnforceIf(b)
                else:
                    if sh:
                        m.Add(x - e >= lo).OnlyEnforceIf(b); m.Add(x - e <= hi).OnlyEnforceIf(b)
                    else:
                        m.Add(x >= _ceil(e + lo)).OnlyEnforceIf(b); m.Add(x <= _floor(e + hi)).OnlyEnforceIf(b)
            xi = m.NewOptionalFixedSizeIntervalVar(x, max(1, r['w']), b, 'ix')
            yi = m.NewOptionalFixedSizeIntervalVar(y, max(1, r['h']), b, 'iy')
            for s in (('F', 'B') if it['side'] == 'both' else (it['side'],)):
                ivs[s][0].append(xi); ivs[s][1].append(yi)
        # pin coordinates are affine in (x, y, rotation booleans)
        px, py = [], []
        npins = len(rots[0]['pins'])
        for p in range(npins):
            px.append(x + sum(r['pins'][p][0] * b for r, b in zip(rots, bs)))
            py.append(y + sum(r['pins'][p][1] * b for r, b in zip(rots, bs)))
        pin_x.append(px); pin_y.append(py)
        if job.get('stability') and it.get('pos0'):
            for v, v0 in ((x, it['pos0'][0]), (y, it['pos0'][1])):
                d = m.NewIntVar(0, 2 * big, 'd'); m.AddAbsEquality(d, v - int(v0)); stab.append(d)
            # rotation change costs like a small move
            k0 = it.get('hint', [None, None, 0])[2] if it.get('hint') else 0
            stab.append(4 * (1 - bs[k0]) if k0 is not None and k0 < len(bs) else 0)
    for s, rects in (job.get('forbidden') or {}).items():
        for (fx, fy, fw, fh) in rects:
            ivs[s][0].append(m.NewFixedSizeIntervalVar(int(fx), int(fw), 'fx'))
            ivs[s][1].append(m.NewFixedSizeIntervalVar(int(fy), int(fh), 'fy'))
    for s in ('F', 'B'):
        if len(ivs[s][0]) > 1:
            m.AddNoOverlap2D(ivs[s][0], ivs[s][1])

    # HPWL, linearised per net with min/max variables
    terms = []
    hp = []
    for net in job['nets']:
        xs, ys = [], []
        for p in net['pins']:
            if p[0] == 'c':
                xs.append(int(round(p[1]))); ys.append(int(round(p[2])))
            else:
                xs.append(pin_x[p[0]][p[1]]); ys.append(pin_y[p[0]][p[1]])
        if len(xs) < 2:
            continue
        w = int(round(net.get('w', 1) * 10))
        if w <= 0:
            continue
        for vals in (xs, ys):
            consts = [v for v in vals if isinstance(v, int)]
            lo = m.NewIntVar(-big, big, 'lo'); hi = m.NewIntVar(-big, big, 'hi')
            for v in vals:
                m.Add(lo <= v); m.Add(hi >= v)
            span = m.NewIntVar(0, 2 * big, 'sp'); m.Add(span == hi - lo)
            hp.append((w, span))
    hpwl = m.NewIntVar(0, 10 ** 12, 'hpwl')
    m.Add(hpwl == sum(w * s for w, s in hp)) if hp else m.Add(hpwl == 0)
    st_w = int(round(job.get('stability', 0) * 10))
    stab_e = sum(stab) if stab else 0
    if phase == 'area':
        if hpwl_cap is not None:
            m.Add(hpwl <= int(hpwl_cap))
        # exact lexicographic: (W + H) first, HPWL as tie-break (hpwl <= cap < weight)
        wt = int(hpwl_cap) + 1 if hpwl_cap is not None else 10 ** 6
        m.Minimize(wt * ((E['E'] - E['W']) + (E['S'] - E['N'])) + hpwl)
    else:
        m.Minimize(hpwl + st_w * stab_e)
    # hints
    for i, it in enumerate(items):
        h = it.get('hint')
        if h:
            m.AddHint(X[i], int(h[0])); m.AddHint(Y[i], int(h[1]))
            for k, b in enumerate(B[i]):
                m.AddHint(b, 1 if k == h[2] else 0)
    out = Built()
    out.m, out.X, out.Y, out.B, out.hpwl, out.E = m, X, Y, B, hpwl, E
    return out


def _extract(bm, sol, job):
    res = []
    for i, it in enumerate(job['items']):
        k = next(k for k, b in enumerate(bm.B[i]) if sol(b))
        res.append([sol(bm.X[i]), sol(bm.Y[i]), k])
    edges = None
    if job.get('shrink'):
        edges = {s: (sol(v) if not isinstance(v, (int, float)) else v) for s, v in bm.E.items()}
    return res, edges


def solve_one(job, em, budget, phase_name='global'):
    """Lexicographic HPWL (then area if shrinking) on one shared budget. Returns dict."""
    workers = min(int(job.get('workers', 6)), 6)
    seed = job.get('seed', 0)
    tick = job.get('tick', 60)
    stall = job.get('stall')
    t0 = time.time()
    bm = build(job, phase='hpwl')
    sh = job.get('shrink')
    sub = Budget(budget.left() * (0.5 if sh else 1.0))
    if em:
        em.emit('phase', phase=f'{phase_name}:hpwl', items=len(job['items']), nets=len(job['nets']),
                budget=round(sub.left(), 1))
    sol, st = solve_sliced(bm.m, sub, tick=tick, em=em, phase=f'{phase_name}:hpwl', workers=workers, seed=seed,
                           stall=stall)
    if sol is None:
        return {'status': st, 'placement': None}
    place, edges = _extract(bm, sol, job)
    hp = sol(bm.hpwl)
    out = {'status': st, 'placement': place, 'hpwl': hp, 'edges': edges, 'phase1_hpwl': hp}
    if sh and budget.left() > 1 and not (em and em.stop.is_set()):
        cap = int(math.floor(hp * (1 + sh.get('slack', 0.05))))
        job2 = dict(job)
        job2['items'] = [dict(it, hint=p) for it, p in zip(job['items'], place)]
        bm2 = build(job2, hpwl_cap=cap, phase='area')
        # hint the edges with phase 1's
        for s, v in bm2.E.items():
            bm2.m.AddHint(v, edges[s])
        if em:
            em.emit('phase', phase=f'{phase_name}:area', hpwl_cap=cap, budget=round(budget.left(), 1))
        sol2, st2 = solve_sliced(bm2.m, budget, tick=tick, em=em, phase=f'{phase_name}:area', workers=workers,
                                 seed=seed + 101, stall=stall)
        if sol2 is not None:
            place2, edges2 = _extract(bm2, sol2, job2)
            out.update(status=st2, placement=place2, hpwl=sol2(bm2.hpwl), edges=edges2)
    out['time'] = round(time.time() - t0, 2)
    return out


def job(job, em):
    budget = Budget(job.get('time_limit', 60))
    if job.get('mode') == 'windows':
        res = []
        for wi, w in enumerate(job['windows']):
            if em.stop.is_set() or budget.left() <= 0.1:
                res.append(None); continue
            wj = dict(w)
            for k in ('grid', 'tick', 'workers', 'seed', 'stability', 'stall'):
                wj.setdefault(k, job.get(k))
            per = Budget(min(budget.left(), w.get('time_limit', budget.left())))
            r = solve_one(wj, None, per, phase_name=f'win{wi}')
            em.emit('info', window=wi, status=r['status'], hpwl=r.get('hpwl'))
            res.append(r)
        return {'status': 'OK', 'payload': res}
    r = solve_one(job, em, budget)
    return {'status': r['status'], 'payload': r, 'hpwl': r.get('hpwl'), 'phase1_hpwl': r.get('phase1_hpwl')}
