"""Incremental construction + LNS for the bus lattice model (SOLVER env). Generalises incremental.py,
polish.py and addnets.py. Joint solves don't scale (50-net joint solves ran 1000-1500 s), so:

  1. solo   : every group (a diff pair is one group) alone -> hints; groups infeasible even alone are tried with
              the configured concessions
  2. build  : add one group at a time; accepted nets outside the group's neighbourhood are pinned, the rest
              stay free (hinted). Tight neighbourhood first, then 2x.
  3. repair : blocked groups again with path neighbourhoods growing 1x -> 2x -> 4x, each also with concessions
              (for the group and the free neighbours the concession regex matches)
  4. polish : sliding lateral windows with the full objective (others pinned, current solution as hint),
              accepted only when the windowed objective improves
All phases share one Budget; every CP-SAT call is time-sliced (<= tick) and streams heartbeats.
Each accepted state is streamed as an 'accepted' message so the orchestrator can realise, check and checkpoint.
"""
import time

from .bus_solve import solve_set, Sub
from ..config import net_match


def groups_of(Lt, nets):
    pair_of = {}
    for p, n in Lt.pairs:
        if p in nets and n in nets:
            pair_of[p] = (p, n); pair_of[n] = (p, n)
    seen, out = set(), []
    for n in nets:
        if n in seen:
            continue
        g = list(pair_of.get(n, (n,)))
        seen |= set(g)
        out.append(g)
    return out


def order_groups(Lt, groups, how='lateral', given=None):
    if given:
        rank = {n: k for k, n in enumerate(given)}
        return sorted(groups, key=lambda g: min(rank.get(n, 10 ** 6) for n in g))
    def key(g):
        t = Lt.term[g[0]]
        if how == 'lateral':
            return (min(t['i1'], t['i2']), t['r2'])
        if how == 'span':          # most lateral travel first (hardest)
            return (-abs(t['i1'] - t['i2']), t['i1'])
        return (t['i1'], t['r1'])
    return sorted(groups, key=key)


def route(Lt, job, em, budget):
    L = Lt.L
    nets = job.get('nets') or L['nets']
    tick = float(job.get('tick', 60)); workers = int(job.get('workers', 8)); seed = int(job.get('seed', 0))
    forbid = job.get('forbid')
    step_time = float(job.get('step_time', 60))
    polish = job.get('polish', True)
    concede_ok = job.get('concessions', True) and Lt.conc_rx is not None
    base_opts = dict(job.get('opts') or {})
    groups = order_groups(Lt, groups_of(Lt, nets), job.get('order') or L.get('order', 'lateral'), job.get('order_list'))
    stats = {'solo_blocked': [], 'conceded': [], 'blocked': []}

    def S(sec):
        return Sub(budget, sec)

    def emit_state(acc, phase, note=''):
        vias = sum(p['nvia'] for p in acc.values())
        em.emit('accepted', phase=phase, routed=len(acc), vias=vias, note=note, solution={'nets': acc})
        em.emit('info', phase=phase, routed=len(acc), of=len(nets), vias=vias, note=note)

    def stopped():
        return em.stop.is_set() or budget.left() <= 0.5

    # ---------------------------------------------------------------- 1. solo
    solo, alone_bad = {}, []
    for g in groups:
        if stopped():
            break
        sol, st, _ = solve_set(Lt, g, S(min(tick, 20)), em, tick=tick, workers=min(workers, 4), seed=seed,
                               opts=base_opts, feas=True, phase='solo')
        if sol is None and concede_ok and any(net_match(Lt.conc_rx, n) for n in g):
            sol, st, _ = solve_set(Lt, g, S(min(tick, 20)), em, tick=tick, workers=min(workers, 4), seed=seed,
                                   opts=dict(base_opts, concede=g), feas=True, phase='solo+c')
        if sol is None:
            alone_bad.append(g)
        else:
            solo.update(sol)
    stats['solo_blocked'] = [n for g in alone_bad for n in g]
    if (job.get('order') or L.get('order')) == 'solo':
        # easy first: groups whose solo route is cheapest (fewest vias, least lateral) go first
        groups = sorted(groups, key=lambda g: (g in alone_bad, sum(solo[n]['obj'] for n in g if n in solo) / len(g)))
    em.emit('info', phase='solo', feasible=len(solo), blocked_alone=len(stats['solo_blocked']))

    acc = dict(job.get('seed_solution') or {})
    acc = {n: p for n, p in acc.items() if n in nets}
    conceded = set(job.get('conceded') or [])

    def span_of(n):
        t = Lt.term[n]
        return min(t['i1'], t['i2']), max(t['i1'], t['i2'])

    def near_set(g, margin):
        # neighbourhood = accepted nets whose terminal span comes within `margin` lattice units of the group's
        gw = [span_of(n) for n in g]
        def near(n):
            lo, hi = span_of(n)
            return any(not (lo > b + margin or a > hi + margin) for a, b in gw)
        return [n for n in acc if n not in g and near(n)]

    def near_path(g, margin):
        # accepted nets whose path comes within `margin` lattice units of the group's solo path at some row
        out = []
        for n, p in acc.items():
            if n in g:
                continue
            for x in g:
                s_ = solo.get(x)
                if s_ is None:
                    continue
                lo, hi = max(p['j1'], s_['j1']), min(p['j2'], s_['j2'])
                if any(abs(p['x'][j - p['j1']] - s_['x'][j - s_['j1']]) <= margin for j in range(lo, hi + 1)):
                    out.append(n); break
        return out

    def attempt(g, margin, seconds, opts=None, feas=True, phase='build', by_path=False):
        # margin None: every accepted net pinned (fast; most groups fit). Else a neighbourhood stays free.
        if margin is None:
            near = []
        elif by_path:
            near = near_path(g, margin)
        else:
            near = near_set(g, margin)
        free = list(g) + near
        fix = {n: acc[n] for n in acc if n not in free}
        hint = dict(solo); hint.update(acc)
        o = dict(base_opts); o.update(opts or {})
        if conceded:
            o['concede'] = sorted(set(o.get('concede') or []) | (conceded & set(free)))
        sol, st, obj = solve_set(Lt, free, S(seconds), em, tick=tick, workers=workers, seed=seed, opts=o,
                                 fix=fix, hint=hint, feas=feas, phase=phase)
        return sol, st, free

    def poll_forbid():
        bad = Lt.merge_forbid(forbid)
        out = []
        for n in bad:
            if n in acc:
                for g in groups:
                    if n in g:
                        for x in g:
                            acc.pop(x, None)
                        out.append(g)
        return out

    # ---------------------------------------------------------------- 2. build
    blocked = []
    T = L['tables']
    tight = int(job.get('tight') or max([T['t45']] + list(T['vt'].values()) + list(T['vv'].values())) + 1)
    todo = [g for g in groups if not all(n in acc for n in g)]
    if acc:
        emit_state(acc, 'seed')
    for g in todo:
        if stopped():
            blocked.append(g); continue
        blocked += poll_forbid()
        t0 = time.time()
        ok = False
        # build stays cheap so every easy group gets in early; wide neighbourhoods are the repair phase's job
        for margin, tl, bp in ((None, min(step_time, 15), False), (tight, min(step_time, 30), True)):
            if g in alone_bad:
                break
            sol, st, free = attempt(g, margin, tl, by_path=bp)
            if sol is not None:
                acc.update(sol); ok = True
                break
            if stopped():
                break
        if not ok and not stopped() and concede_ok and any(net_match(Lt.conc_rx, n) for n in g):
            cg = [n for n in g if net_match(Lt.conc_rx, n)]
            for margin, tl, bp in ((None, min(step_time, 15), False),):
                sol, st, free = attempt(g, margin, tl, opts={'concede': cg}, by_path=bp, phase='build+c')
                if sol is not None:
                    acc.update(sol); ok = True
                    conceded.update(cg); stats['conceded'] += cg
                    break
        em.emit('info', phase='build', group=[n.split('/')[-1] for n in g], ok=ok, sec=round(time.time() - t0, 1),
                routed=len(acc))
        if ok:
            emit_state(acc, 'build', '+' + ','.join(n.split('/')[-1] for n in g))
        else:
            blocked.append(g)

    # ---------------------------------------------------------------- 3. repair (LNS, growing neighbourhoods)
    for mult in (1, 2, 4):
        still = []
        for g in blocked:
            if stopped():
                still.append(g); continue
            blocked_now = poll_forbid()
            still += blocked_now
            sol, st, free = attempt(g, 2 * tight * mult, step_time * mult, phase=f'repair{mult}x', by_path=True)
            if sol is None and concede_ok and any(net_match(Lt.conc_rx, n) for n in g):
                cg = [n for n in g if net_match(Lt.conc_rx, n)]
                sol, st, free = attempt(g, 2 * tight * mult, step_time * mult, by_path=True,
                                        opts={'concede': cg, 'concede_all': True}, phase=f'concede{mult}x')
                if sol is not None:
                    conceded.update(cg); stats['conceded'] += cg
            if sol is not None:
                acc.update(sol)
                emit_state(acc, f'repair{mult}x', '+' + ','.join(n.split('/')[-1] for n in g))
            else:
                still.append(g)
        blocked = still
        if not blocked:
            break
    stats['blocked'] = [n for g in blocked for n in g]

    # ---------------------------------------------------------------- 4. polish (sliding windows, full objective)
    if polish and acc:
        W = int(job.get('polish_window') or 4 * L['win'])
        centers = sorted(((Lt.term[n]['i1'] + Lt.term[n]['i2']) / 2, n) for n in acc)
        lo_c, hi_c = centers[0][0], centers[-1][0]
        sweep = 0
        while not stopped():
            sweep += 1
            improved_any = False
            c = lo_c
            while c <= hi_c + 1e-9 and not stopped():
                win = [n for x, n in centers if c - W / 2 <= x <= c + W / 2 and n in acc]
                c += W / 2
                if len(win) < 2:
                    continue
                before = sum(acc[n]['obj'] for n in win)
                fix = {n: acc[n] for n in acc if n not in win}
                o = dict(base_opts)
                if conceded:
                    o['concede'] = sorted(conceded & set(win))
                sol, st, obj = solve_set(Lt, win, S(min(tick, budget.left())), em, tick=tick, workers=workers,
                                         seed=seed + sweep, opts=o, fix=fix, hint=acc, feas=False,
                                         phase='polish', stall=max(5.0, tick / 3))
                if sol is None:
                    continue
                after = sum(p['obj'] for p in sol.values())
                if after < before:
                    acc.update(sol); improved_any = True
                    emit_state(acc, 'polish', f'window obj {before}->{after}')
            em.emit('info', phase='polish', sweep=sweep, improved=improved_any)
            if not improved_any:
                break
    return {'status': 'DONE', 'routed': len(acc), 'of': len(nets), 'solution': {'nets': acc},
            'blocked': stats['blocked'], 'solo_blocked': stats['solo_blocked'], 'conceded': sorted(conceded)}
