"""--diagnose: why is a bus net unrouted? (solver env for the analysis, board env for the wrapper)

Per blocked group:
  1. alone      : routable with no other bus net present? (no -> blocked by fixed copper / rules / via limit)
  2. core       : every accepted net is pinned behind an assumption literal; when infeasible,
                  SufficientAssumptionsForInfeasibility gives a set of accepted nets that together block it
                  (port of topo/lns_minvia.py)
  3. blocking   : deletion filter over the core (port of bus/blockset.py): nets not in the set are absent, nets
                  in the set are fixed copper; drop each net whose removal keeps it blocked -> minimal blocking set
  4. concession : routable with the configured concessions?
Plus channel occupancy per gap band and layer: nets routed vs free vertical channels / tt.
"""
import time


def budget_slice(b, cap=30.0):
    return max(1.0, min(cap, b.left()))


def _feasible(Lt, g, fix, budget, em, workers, opts=None):
    from .bus_solve import solve_set, Sub
    t = budget_slice(budget)
    sol, st, _ = solve_set(Lt, g, Sub(budget, t), em, tick=t, workers=workers, opts=opts, fix=fix, feas=True,
                           phase='diag')
    return sol is not None, st


def core(Lt, g, acc, budget, em):
    """Accepted nets in an infeasibility core (assumption literals), or None if feasible / unknown."""
    from ortools.sat.python import cp_model
    from .bus_solve import build
    others = [n for n in acc if n not in g]
    m, H = build(Lt, list(g) + others, {}, None, acc)
    lits = {}
    for n in others:
        a = m.NewBoolVar('')
        p = acc[n]
        j1, j2 = H['span'][n]
        for q, j in enumerate(range(j1, j2 + 1)):
            m.Add(H['X'][n, j] == p['x'][q]).OnlyEnforceIf(a)
        for q, j in enumerate(range(j1, j2)):
            m.Add(H['LB'][n, j][p['layer'][q]] == 1).OnlyEnforceIf(a)
        lits[a.Index()] = (n, a)
    m.AddAssumptions([a for n, a in lits.values()])
    s = cp_model.CpSolver()
    s.parameters.max_time_in_seconds = budget_slice(budget, 60.0)
    s.parameters.num_workers = 1           # assumption cores come from the single-thread core-based search
    st = s.Solve(m)
    em.emit('core', group=[n.split('/')[-1] for n in g], status=s.StatusName(st))
    if st == cp_model.INFEASIBLE:
        return [lits[i][0] for i in s.SufficientAssumptionsForInfeasibility() if i in lits], 'INFEASIBLE'
    return None, s.StatusName(st)


def blocking_set(Lt, g, acc, cand, budget, em, workers):
    S = list(cand)
    ok, _ = _feasible(Lt, g, {n: acc[n] for n in S}, budget, em, workers)
    if ok:
        return None
    for c in list(S):
        if budget.left() <= 1:
            break
        trial = [x for x in S if x != c]
        ok, st = _feasible(Lt, g, {n: acc[n] for n in trial}, budget, em, workers)
        if not ok and st == 'INFEASIBLE':
            S = trial
    return S


def occupancy(Lt, acc):
    L = Lt.L
    out = []
    for li in sorted(Lt.gapL):
        for k in range(L['nb']):
            free = sum(1 for i in range(Lt.NX) if f'{li},{k},{i},0' not in Lt.band)
            cap = free // max(1, Lt.tt)
            used = 0
            for n, p in acc.items():
                for q, j in enumerate(range(p['j1'], p['j2'])):
                    if Lt.is_band[j] and Lt.band_k[j] == k and p['layer'][q] == li:
                        used += 1
            out.append({'layer': Lt.LAY[li], 'band': k, 'used': used, 'capacity': cap,
                        'ratio': round(used / cap, 3) if cap else None})
    return out


def diagnose(Lt, job, em, budget):
    from .lns import groups_of
    acc = job['solution']
    blocked = job['blocked']
    workers = int(job.get('workers', 8))
    rep = {'groups': [], 'occupancy': occupancy(Lt, acc)}
    for g in groups_of(Lt, blocked):
        if budget.left() <= 1 or em.stop.is_set():
            break
        t0 = time.time()
        r = {'nets': g}
        ok, st = _feasible(Lt, g, {}, budget, em, workers)
        r['alone'] = ok
        if not ok and Lt.conc_rx is not None:
            r['alone_with_concessions'] = _feasible(Lt, g, {}, budget, em, workers, opts={'concede': g})[0]
        if ok:
            c, cst = core(Lt, g, acc, budget, em)
            r['core_status'] = cst
            if c is not None:
                r['core'] = c
                r['blocking_set'] = blocking_set(Lt, g, acc, c, budget, em, workers)
            if Lt.conc_rx is not None:
                r['with_concessions_others_fixed'] = _feasible(Lt, g, acc, budget, em, workers, opts={'concede': g})[0]
        r['sec'] = round(time.time() - t0, 1)
        em.emit('info', phase='diagnose', group=[n.split('/')[-1] for n in g], alone=r['alone'],
                core=len(r.get('core') or []), blocking=[n.split('/')[-1] for n in (r.get('blocking_set') or [])])
        rep['groups'].append(r)
    return {'status': 'DONE', 'payload': rep}


def run(R, lat_p, sol, blocked, a):
    """Board-env wrapper: run the diagnose job in the solver env and print a report."""
    res = R.run_worker({'kind': 'bus_diagnose', 'lat': lat_p, 'solution': sol, 'blocked': blocked,
                        'time_limit': max(30.0, min(max(R.remaining(), 60.0), 600.0)), 'workers': min(8, a.threads)})
    rep = res.get('payload') or {}
    if res.get('error'):
        rep['error'] = res['error']
    sh = lambda n: n.split('/')[-1]
    print('== diagnose')
    for r in rep.get('groups', []):
        line = f"  {','.join(sh(n) for n in r['nets']):24s} alone={'yes' if r['alone'] else 'NO'}"
        if 'alone_with_concessions' in r:
            line += f" alone+concessions={'yes' if r['alone_with_concessions'] else 'no'}"
        if r.get('core') is not None:
            line += f" core={len(r['core'])} blocking={','.join(sh(n) for n in r.get('blocking_set') or [])}"
        elif 'core_status' in r:
            line += f" core: {r['core_status']} (pinned nets do not provably block it within the limit)"
        if 'with_concessions_others_fixed' in r:
            line += f" +concessions(others fixed)={'yes' if r['with_concessions_others_fixed'] else 'no'}"
        print(line)
    occ = sorted([o for o in rep.get('occupancy', []) if o['ratio'] is not None], key=lambda o: -o['ratio'])[:8]
    if occ:
        print('  busiest gap channels: ' + '; '.join(f"{o['layer']} band {o['band']}: {o['used']}/{o['capacity']}" for o in occ))
    return rep
