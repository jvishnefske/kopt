"""Continuous geometry for a fixed bus topology (port of tools/bus/geom_prep.py + geomopt.py).

Board env (`bounds`, `run`): exact swept-box bounds per gap-band step against fixed copper (kopt.obstacles).
Solver env (`solve_lp`, GLOP): the lateral position of every gap-band node is continuous.

Step classes are preserved, so the LP never adds a corner: a vertical step stays vertical, a full 45 deg band
step stays full, only partial band moves (45 deg first, then vertical) vary, with their sign fixed:
  0 <= s*dx <= band                       length = band + (sqrt2 - 1)*|dx|  (linear with the sign fixed)
  lo_j <= x_j, x_j+1 <= hi_j              exact swept-box bounds (fixed copper)
  x_m - x_n >= need                       same-layer neighbours (order from the lattice), both rows of a step
  x_m - x_n >= need*sqrt2                 at the step start when both move 45 deg the same way
  tt <= s*(x_P - x_N) <= pair_max         coupled pairs
  |x - x_via| >= sqrt(R^2 - dv^2)         via keep-outs (order from the lattice)
Fields stay as routed (their nodes are rigid chains from the terminals). Lexicographic objective, one budget:
  1. minimise the max path length per length group      2. then minimise total lateral travel
"""
import math

SQ2 = math.sqrt(2)


# ---------------------------------------------------------------- board env
def bounds(lat, sol, ob, rules):
    """{net: {j: [lo, hi]}} in lattice units for every gap-band step, exact against fixed copper."""
    import shapely
    from .bus_lattice import Frame
    F = lat['frame']
    fr = Frame(F['axis'], F['sign'], F['step'], F['u0'], F['v0'])
    rows, LAY, bs = lat['rows'], lat['layers'], lat['band_steps']
    w = lat['w_gap']
    out = {}
    for n, p in sol.items():
        b = {}
        for q in range(p['j2'] - p['j1']):
            j = p['j1'] + q
            ra, rb = rows[j], rows[j + 1]
            if rb - ra <= 1:
                continue
            l = LAY[p['layer'][q]]
            ia, ib = p['x'][q], p['x'][q + 1]

            def clear(lo, hi):
                (x0, y0), (x1, y1) = fr.world(fr.u_of(lo), fr.v_of(ra)), fr.world(fr.u_of(hi), fr.v_of(rb))
                g = shapely.box(min(x0, x1), min(y0, y1), max(x0, x1), max(y0, y1))
                return not ob.copper_conflicts(g, w / 2, n, l, first=True) and ob.edge_ok(g, w / 2)
            lo, hi = min(ia, ib), max(ia, ib)
            if not clear(lo, hi):
                b[j] = ['fix', ia, ib]       # only the lattice path itself is known clear: freeze this step
                continue
            while lo - 1 >= 0 and lo > min(ia, ib) - lat['win'] and clear(lo - 1, hi):
                lo -= 1
            while hi + 1 < lat['NX'] and hi < max(ia, ib) + lat['win'] and clear(lo, hi + 1):
                hi += 1
            b[j] = [lo, hi]
        out[n] = b
    return out


def run(R, lat, state, ob, rules, cfg, work, tick=60):
    """Orchestrate: bounds (board env) -> GLOP (solver env) -> explicit-geometry solution {'nets': ...}."""
    import json, os
    from ..config import rx, net_match
    sol = state['nets']
    if not sol:
        return None
    bnd = bounds(lat, sol, ob, rules)
    groups = {}
    for name, g in (cfg.get('length_groups') or {}).items():
        r = rx(g['nets'])
        mem = [n for n in sol if net_match(r, n)]
        if mem:
            groups[name] = mem
    p = os.path.join(work, 'geom_in.json')
    with open(p, 'w') as f:
        json.dump({'nets': sol, 'bounds': bnd, 'groups': groups}, f)
    res = R.run_worker({'kind': 'bus', 'mode': 'geom', 'lat': os.path.join(work, 'lat.json'), 'geom_in': p,
                        'time_limit': min(R.slice(), 300.0)})
    if res.get('status') != 'OPTIMAL' or not res.get('solution'):
        R.log('geomopt', status=res.get('status'), error=res.get('error'))
        return None
    R.log('geomopt', status='OPTIMAL', group_max=res.get('group_max'), lateral_before=res.get('lateral_before'),
          lateral_after=res.get('lateral_after'))
    return {'nets': to_segs(lat, sol, res['solution'])}


def to_segs(lat, sol, xs):
    """Continuous node positions -> explicit world geometry {net: {'segs': [...], 'vias': [...]}}."""
    from .bus_lattice import Frame
    F = lat['frame']
    fr = Frame(F['axis'], F['sign'], F['step'], F['u0'], F['v0'])
    rows, LAY, rA, rB = lat['rows'], lat['layers'], lat['rA'], lat['rB']
    st = F['step']
    out = {}
    for n, p in sol.items():
        x = xs[n]
        segs = []
        for q in range(p['j2'] - p['j1']):
            j = p['j1'] + q
            ra, rb = rows[j], rows[j + 1]
            band = rb - ra > 1
            w = lat['w_gap'] if (band or not (rb <= rA or ra >= rB)) else lat['w_field']
            l = LAY[p['layer'][q]]
            ua, ub = fr.u0 + st * x[q], fr.u0 + st * x[q + 1]
            A, B = fr.world(ua, fr.v_of(ra)), fr.world(ub, fr.v_of(rb))
            if band and abs(ub - ua) > 1e-9:
                M = fr.world(ub, fr.v0 + st * ra + abs(ub - ua))
                if M != B:
                    segs += [[l, list(A), list(M), w], [l, list(M), list(B), w]]
                    continue
            segs.append([l, list(A), list(B), w])
        kept = {(round(a, 4), round(b, 4)) for a, b in lat.get('kept_vias', [])}
        vias = []
        for j in p['vias']:
            q = j - p['j1']
            xy = fr.world(fr.u0 + st * x[q], fr.v_of(rows[j]))
            if (round(xy[0], 4), round(xy[1], 4)) not in kept:
                vias.append(list(xy))
        out[n] = {'segs': segs, 'vias': vias}
    return out


# ---------------------------------------------------------------- solver env
def solve_lp(L, job, em):
    import json
    from ortools.linear_solver import pywraplp
    G = json.load(open(job['geom_in']))
    sol, bnd, groups = G['nets'], G['bounds'], G['groups']
    rows, rA, rB, bs = L['rows'], L['rA'], L['rB'], L['band_steps']
    st = L['frame']['step']
    tt = L['tables']['tt']
    need = (L['w_gap'] + L['clr']) / st
    w = max(L['w_gap'], L['w_field'])
    R_vt = max(L['via_d'] / 2 + w / 2 + L['clr'], L['via_drill'] / 2 + w / 2 + L.get('hole_clearance', 0.0)) / st
    s = pywraplp.Solver.CreateSolver('GLOP')
    X = {}
    for n, p in sol.items():
        x = p['x']
        for q, j in enumerate(range(p['j1'], p['j2'] + 1)):
            r = rows[j]
            if rA < r < rB:
                X[n, j] = s.NumVar(-1e4, 1e4, '')
            else:
                X[n, j] = float(x[q])
    def val(v):
        return v if isinstance(v, float) else None
    lat_terms, length = [], {}
    for n, p in sol.items():
        x = p['x']
        Ln = 0.0
        for q in range(p['j2'] - p['j1']):
            j = p['j1'] + q
            a, b = X[n, j], X[n, j + 1]
            d = x[q + 1] - x[q]
            band = rows[j + 1] - rows[j] > 1
            if not band:
                Ln += st * (SQ2 if d else 1.0)
                continue
            sg = (d > 0) - (d < 0)
            if d == 0:
                s.Add(b - a == 0) if not (isinstance(a, float) and isinstance(b, float)) else None
                Ln += st * bs
            elif abs(d) == bs:
                s.Add(b - a == sg * bs) if not (isinstance(a, float) and isinstance(b, float)) else None
                Ln += st * bs * SQ2
            else:
                if not (isinstance(a, float) and isinstance(b, float)):
                    s.Add(sg * (b - a) >= 0); s.Add(sg * (b - a) <= bs)
                Ln = Ln + st * bs + st * (SQ2 - 1) * sg * (b - a)
                lat_terms.append(sg * (b - a))
            bb = bnd.get(n, {}).get(str(j))
            if bb and bb[0] == 'fix':
                for v, x0 in ((a, bb[1]), (b, bb[2])):
                    if not isinstance(v, float):
                        s.Add(v == x0)
            elif bb:
                lo, hi = bb
                for v in (a, b):
                    if not isinstance(v, float):
                        s.Add(v >= lo); s.Add(v <= hi)
        length[n] = Ln
    # same-layer neighbours per band step, order from the lattice
    for j in range(len(rows) - 1):
        if not (rows[j + 1] - rows[j] > 1):
            continue
        by_l = {}
        for n, p in sol.items():
            if p['j1'] <= j < p['j2']:
                q = j - p['j1']
                by_l.setdefault(p['layer'][q], []).append((p['x'][q], p['x'][q + 1], n, q))
        for l, lst in by_l.items():
            lst.sort()
            for (xa, xb, n, q), (ya, yb, m_, q2) in zip(lst, lst[1:]):
                for jj in (j, j + 1):
                    A, B = X[n, jj], X[m_, jj]
                    if not (isinstance(A, float) and isinstance(B, float)):
                        s.Add(B - A >= need)
                dn = (xb > xa) - (xb < xa); dm = (yb > ya) - (yb < ya)
                if dn and dn == dm:
                    A, B = X[n, j], X[m_, j]
                    if not (isinstance(A, float) and isinstance(B, float)):
                        s.Add(B - A >= need * SQ2)
    # vias: fixed nodes; keep free nodes of other nets out of their keep-out
    for u, p in sol.items():
        for jv in p['vias']:
            xv = float(p['x'][jv - p['j1']])
            for n, p2 in sol.items():
                if n == u:
                    continue
                for jj in range(p2['j1'], p2['j2'] + 1):
                    if isinstance(X[n, jj], float):
                        continue
                    dv = abs(rows[jj] - rows[jv])
                    if dv >= R_vt:
                        continue
                    T = math.sqrt(R_vt ** 2 - dv ** 2)
                    xo = p2['x'][jj - p2['j1']]
                    s.Add(X[n, jj] - xv >= T) if xo >= xv else s.Add(xv - X[n, jj] >= T)
    # pairs
    for P, N in L['pairs']:
        if P not in sol or N not in sol:
            continue
        for jj in range(max(sol[P]['j1'], sol[N]['j1']), min(sol[P]['j2'], sol[N]['j2']) + 1):
            a, b = X[P, jj], X[N, jj]
            if isinstance(a, float) and isinstance(b, float):
                continue
            sg = 1 if sol[P]['x'][jj - sol[P]['j1']] >= sol[N]['x'][jj - sol[N]['j1']] else -1
            s.Add(sg * (a - b) >= tt); s.Add(sg * (a - b) <= L['pair_max_dx'])
    lat_before = sum(abs(p['x'][q + 1] - p['x'][q]) for p in sol.values() for q in range(len(p['x']) - 1)
                     if rows[p['j1'] + q + 1] - rows[p['j1'] + q] > 1 and abs(p['x'][q + 1] - p['x'][q]) not in (0, bs))
    # phase 1: max length per group
    T = {}
    for g, mem in groups.items():
        T[g] = s.NumVar(0, 1e6, '')
        for n in mem:
            if n in length:
                s.Add(T[g] >= length[n])
    if T:
        s.Minimize(sum(T.values()))
        if s.Solve() != pywraplp.Solver.OPTIMAL:
            return {'status': 'INFEASIBLE'}
        tv = {g: v.solution_value() for g, v in T.items()}
        for g, v in T.items():
            s.Add(v <= tv[g] + 1e-6)
        em.emit('info', phase='geom', group_max={g: round(v, 4) for g, v in tv.items()})
    else:
        tv = {}
    s.Minimize(sum(lat_terms) if lat_terms else 0)
    if s.Solve() != pywraplp.Solver.OPTIMAL:
        return {'status': 'INFEASIBLE'}
    xs = {n: [(X[n, j] if isinstance(X[n, j], float) else X[n, j].solution_value())
              for j in range(p['j1'], p['j2'] + 1)] for n, p in sol.items()}
    lat_after = sum(t.solution_value() if hasattr(t, 'solution_value') else 0 for t in [])
    return {'status': 'OPTIMAL', 'solution': xs, 'group_max': {g: round(v, 4) for g, v in tv.items()},
            'lateral_before': lat_before, 'lateral_after': round(sum(
                abs(xs[n][q + 1] - xs[n][q]) for n, p in sol.items() for q in range(len(xs[n]) - 1)
                if rows[p['j1'] + q + 1] - rows[p['j1'] + q] > 1 and abs(p['x'][q + 1] - p['x'][q]) not in (0, bs)), 3)}
