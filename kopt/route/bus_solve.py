"""Exact lattice bus router: CP-SAT model (SOLVER env: ortools + numpy only). Generalises tools/bus/solve_lat.py.

Rows: fine rows (one lattice step) in the two fan-out fields, coarse bands across the gap. One node per row per
net (monotone along the bus axis). Fine step: vertical or 45 deg (dX in -1..1); band step: 45 deg first then
vertical (|dX| <= band_steps). Layer per step from the field / gap layer sets. Fixed copper is respected by
construction (bus_lattice tables). Net-to-net rules are the computed lattice tables:
  same layer, every node              : |dX| >= tt
  same layer, both 45 deg same way    : |dX| >= t45 at the step start
  via vs any other track node k rows  : |dX| >= vt[k]
  via vs via k rows                   : |dX| >= vv[k]
Vias only on via rows (all field rows or config zones) where the table allows, and as VIPs at terminals.
Objective: nets over the via limit >> vias >> corners >> lateral movement.
"""
import collections
import json
import os
import time

from ortools.sat.python import cp_model

from ..cpsat_util import Budget, solve_sliced
from ..config import rx, net_match

OK = (cp_model.OPTIMAL, cp_model.FEASIBLE)


class Lattice:
    def __init__(self, L):
        self.L = L
        self.LAY = L['layers']; self.NL = len(self.LAY); self.NX = L['NX']
        self.rows = L['rows']; self.NJ = len(self.rows)
        self.rA, self.rB, self.bs = L['rA'], L['rB'], L['band_steps']
        self.is_band = [self.rows[j + 1] - self.rows[j] > 1 for j in range(self.NJ - 1)]
        self.band_k = [((self.rows[j] - self.rA) // self.bs) if self.is_band[j] else None for j in range(self.NJ - 1)]
        self.maxstep = [self.bs if b else 1 for b in self.is_band]
        self.jidx = {r: j for j, r in enumerate(self.rows)}
        self.seg = {k: set(v) for k, v in L['seg'].items()}
        self.band = {k: set(v) for k, v in L['band'].items()}
        self.via = {k: set(v) for k, v in L['via'].items()}
        self.via_rows = set(L['via_rows'])
        self.gapL = set(L['gap_layers'])
        self.band_layers = set(L.get('band_layers', L['gap_layers']))
        T = L['tables']
        self.tt, self.t45 = T['tt'], T['t45']
        self.TV = {int(k): v for k, v in T['vt'].items()}
        self.TVV = {int(k): v for k, v in T['vv'].items()}
        self.term = L['term']
        self.fixed_vip = {n: [tuple(p) for p in v] for n, v in L['fixed_vip'].items()}
        self.pairs = [tuple(p) for p in L['pairs']]
        cn = L.get('concessions') or {}
        self.conc_rx = rx(cn['nets']) if cn.get('nets') else None
        self.conc = cn
        self.forbid_mtime = None

    def span(self, n):
        t = self.term[n]
        return self.jidx[t['r1']], self.jidx[t['r2']]

    def window(self, n, extra=0):
        t = self.term[n]
        w = self.L['win'] + extra
        return min(t['i1'], t['i2']) - w, max(t['i1'], t['i2']) + w

    def merge_forbid(self, path):
        """Realisation failures fed back by the orchestrator: extra '*' conflicts. Returns nets to re-route."""
        if not path or not os.path.exists(path):
            return []
        mt = os.path.getmtime(path)
        if mt == self.forbid_mtime:
            return []
        self.forbid_mtime = mt
        bad = []
        for e in json.load(open(path)):
            tab = {'seg': self.seg, 'band': self.band, 'via': self.via}[e['table']]
            tab.setdefault(e['key'], set()).add('*')
            bad.append(e['net'])
        return bad


def ok(c, n):
    return c is None or c <= {n}


def build(Lt, nets, opts=None, fix=None, hint=None):
    """CP-SAT model for `nets` (free) + `fix` (pinned solutions, {net: sol}). Returns (model, handles)."""
    opts = opts or {}
    L = Lt.L
    NL, NX, LAY = Lt.NL, Lt.NX, Lt.LAY
    concede = set(opts.get('concede') or [])
    if Lt.conc_rx is not None and opts.get('concede_all'):
        concede |= {n for n in nets if net_match(Lt.conc_rx, n)}
    fix = fix or {}
    allnets = list(nets) + [n for n in fix if n not in nets]
    m = cp_model.CpModel()
    X, LB, LI, VB, DIR, DX, ENDDIR, CORNER = {}, {}, {}, {}, {}, {}, {}, {}
    span, dom, nvia = {}, {}, {}
    maxv_default = opts.get('max_vias') or L['max_vias']
    esc = L.get('escape')
    for n in allnets:
        t = Lt.term[n]
        i1, i2 = t['i1'], t['i2']
        j1, j2 = Lt.span(n)
        span[n] = (j1, j2)
        pinned = n in fix and n not in nets
        cn = n in concede
        gapL = set(Lt.gapL) | (set(Lt.conc.get('gap_layers') or []) if cn else set()) | set(opts.get('gap_layers_extra') or [])
        win = (Lt.conc.get('window') if cn and Lt.conc.get('window') else L['win']) + int(opts.get('win_extra', 0))
        if pinned:
            p = fix[n]
            for q, j in enumerate(range(j1, j2 + 1)):
                v = p['x'][q]
                dom[n, j] = (v, v); X[n, j] = m.NewConstant(v)
        else:
            cum = [0]
            for j in range(j1, j2):
                cum.append(cum[-1] + Lt.maxstep[j])
            tot = cum[-1]
            lo_w, hi_w = max(0, min(i1, i2) - win), min(NX - 1, max(i1, i2) + win)
            for q, j in enumerate(range(j1, j2 + 1)):
                lo = max(lo_w, i1 - cum[q], i2 - (tot - cum[q])); hi = min(hi_w, i1 + cum[q], i2 + (tot - cum[q]))
                if lo > hi:
                    raise ValueError(f'{n}: empty domain at node {j}')
                dom[n, j] = (lo, hi)
                X[n, j] = m.NewIntVar(lo, hi, '')
            m.Add(X[n, j1] == i1); m.Add(X[n, j2] == i2)
        for j in range(j1, j2):
            lb = [m.NewBoolVar('') for _ in range(NL)]; m.AddExactlyOne(lb)
            li = m.NewIntVar(0, NL - 1, ''); m.Add(li == sum(k * lb[k] for k in range(1, NL)))
            LB[n, j], LI[n, j] = lb, li
            if pinned:
                q = j - j1
                l = fix[n]['layer'][q]; l = LAY.index(l) if isinstance(l, str) else l
                m.Add(lb[l] == 1)
                d = fix[n]['x'][q + 1] - fix[n]['x'][q]
                if Lt.is_band[j]:
                    sg = (d > 0) - (d < 0)
                    DIR[n, j] = tuple(m.NewConstant(int(sg == k)) for k in (-1, 0, 1))
                    full = abs(d) == Lt.bs
                    ENDDIR[n, j] = tuple(m.NewConstant(int(full and sg == k)) for k in (-1, 0, 1)) if full else \
                        (m.NewConstant(0), m.NewConstant(1), m.NewConstant(0))
                else:
                    DIR[n, j] = tuple(m.NewConstant(int(d == k)) for k in (-1, 0, 1))
                DX[n, j] = m.NewConstant(d)
                continue
            lo, hi = dom[n, j]
            if Lt.is_band[j]:
                bs = Lt.bs
                # a layer without computed band tables is never allowed in the gap (missing table != free)
                allow = sorted(gapL & Lt.band_layers)
                for l in range(NL):
                    if l not in allow:
                        m.Add(lb[l] == 0)
                dx = m.NewIntVar(-bs, bs, ''); m.Add(dx == X[n, j + 1] - X[n, j])
                dneg, dzero, dpos = (m.NewBoolVar('') for _ in range(3)); m.AddExactlyOne([dneg, dzero, dpos])
                m.Add(dx <= -1).OnlyEnforceIf(dneg); m.Add(dx == 0).OnlyEnforceIf(dzero); m.Add(dx >= 1).OnlyEnforceIf(dpos)
                DIR[n, j] = (dneg, dzero, dpos); DX[n, j] = dx
                full = m.NewBoolVar('')
                m.AddLinearExpressionInDomain(dx, cp_model.Domain.FromValues([-bs, bs])).OnlyEnforceIf(full)
                m.Add(dx <= bs - 1).OnlyEnforceIf(full.Not()); m.Add(dx >= -(bs - 1)).OnlyEnforceIf(full.Not())
                eneg = m.NewBoolVar(''); epos = m.NewBoolVar('')
                m.AddBoolAnd([dneg, full]).OnlyEnforceIf(eneg); m.AddBoolOr([dneg.Not(), full.Not(), eneg])
                m.AddBoolAnd([dpos, full]).OnlyEnforceIf(epos); m.AddBoolOr([dpos.Not(), full.Not(), epos])
                ez = m.NewBoolVar(''); m.Add(eneg + ez + epos == 1)
                ENDDIR[n, j] = (eneg, ez, epos)
                cin = m.NewBoolVar(''); m.Add(cin >= dneg + dpos - full); CORNER[n, j] = cin
                k = Lt.band_k[j]
                bad = [(l, i, d) for l in allow for i in range(lo, hi + 1) for d in range(-bs, bs + 1)
                       if 0 <= i + d < NX and not ok(Lt.band.get(f'{l},{k},{i},{d}'), n)]
                if bad:
                    m.AddForbiddenAssignments([li, X[n, j], dx], bad)
            else:
                db = [m.NewBoolVar('') for _ in range(3)]; m.AddExactlyOne(db)
                m.Add(X[n, j + 1] - X[n, j] == db[2] - db[0])
                DIR[n, j] = tuple(db)
                dv = m.NewIntVar(-1, 1, ''); m.Add(dv == db[2] - db[0]); DX[n, j] = dv
                r = Lt.rows[j]
                bad = [(l, i, d) for l in range(NL) for i in range(lo, hi + 1) for d in (-1, 0, 1)
                       if 0 <= i + d < NX and not ok(Lt.seg.get(f'{l},{r},{i},{d}'), n)]
                if bad:
                    m.AddForbiddenAssignments([li, X[n, j], dv], bad)
        # vias
        vl = []
        pv = set(fix[n].get('vias', [])) if pinned else None
        for j in range(j1 + 1, j2):
            pa, pb = LB[n, j - 1], LB[n, j]
            r = Lt.rows[j]
            if (Lt.is_band[j - 1] and Lt.is_band[j]) or r not in Lt.via_rows:
                for l in range(NL):
                    m.Add(pa[l] == pb[l])
                continue
            v = m.NewBoolVar(''); VB[n, j] = v
            for l in range(NL):
                m.Add(v >= pa[l] - pb[l])
            if pinned:
                m.Add(v == int(j in pv))
            else:
                lo, hi = dom[n, j]
                good = [i for i in range(lo, hi + 1) if ok(Lt.via.get(f'{r},{i}'), n)]
                if not good:
                    m.Add(v == 0)
                elif len(good) < hi - lo + 1:
                    m.AddLinearExpressionInDomain(X[n, j], cp_model.Domain.FromValues(good)).OnlyEnforceIf(v)
            vl.append(v)
        vs = m.NewBoolVar('')
        m.Add(vs >= 1 - sum(LB[n, j1][l] for l in t['l1']))
        if not ok(Lt.via.get(f"{Lt.rows[j1]},{i1}"), n):
            m.Add(vs == 0)
        ve = m.NewBoolVar('')
        if (i2, Lt.rows[j2]) in set(Lt.fixed_vip.get(n, [])):
            m.Add(ve == 1)
        else:
            m.Add(ve >= 1 - sum(LB[n, j2 - 1][l] for l in t['l2']))
            if not ok(Lt.via.get(f"{Lt.rows[j2]},{i2}"), n):
                m.Add(ve == 0)
        if (i1, Lt.rows[j1]) in set(Lt.fixed_vip.get(n, [])):
            m.Add(vs == 1)
        VB[n, j1], VB[n, j2] = vs, ve
        vl += [vs, ve]
        if pinned:
            m.Add(vs == int(j1 in pv)); m.Add(ve == int(j2 in pv))
        # per-end length limit on one layer (escape rule), lengths in 0.01 mm
        relax = (cn and Lt.conc.get('relax_escape')) or opts.get('relax_escape')
        if esc and not relax and not pinned and esc.get('layer') in LAY:
            el = LAY.index(esc['layer'])
            st = L['frame']['step']
            Lv, Ld = int(round(st * 100)), int(-(-st * 41.43 // 1))
            mid = (Lt.rA + Lt.rB) / 2
            blk = L.get('blocks', {})
            tot = {1: [], 2: []}; out_ = {1: [], 2: []}
            for j in range(j1, j2):
                if Lt.is_band[j]:
                    continue
                lb0 = LB[n, j][el]
                dg = m.NewBoolVar(''); m.Add(dg >= lb0 + DIR[n, j][0] + DIR[n, j][2] - 1)
                e = 1 if Lt.rows[j] < mid else 2
                term_ = Lv * lb0 + Ld * dg
                tot[e].append(term_)
                ra, rb = Lt.rows[j], Lt.rows[j + 1]
                lim = t.get('esc_in1') if e == 1 else t.get('esc_in2')
                if lim is None or (e == 1 and ra >= lim) or (e == 2 and rb <= lim):
                    out_[e].append(term_)
            for e in (1, 2):
                if not tot[e]:
                    continue
                c = m.NewBoolVar('')
                m.Add(sum(tot[e]) <= int(round(esc['max_total'] * 100))).OnlyEnforceIf(c)
                m.Add(sum(out_[e]) <= int(round(esc['max_outside'] * 100))).OnlyEnforceIf(c.Not())
        # own vias: hole-to-hole applies within a net too (vias closer than drill + h2h along the bus axis)
        K = L.get('h2h_rows', 0)
        vj = sorted(j for j in range(j1, j2 + 1) if (n, j) in VB)
        for x_, ja in enumerate(vj):
            for jb in vj[x_ + 1:]:
                if Lt.rows[jb] - Lt.rows[ja] < K:
                    m.AddBoolOr([VB[n, ja].Not(), VB[n, jb].Not()])
        nv = m.NewIntVar(0, 2 * (j2 - j1) + 2, ''); m.Add(nv == sum(vl)); nvia[n] = nv
        if not pinned:
            mv = (Lt.conc.get('max_vias') if cn and Lt.conc.get('max_vias') else maxv_default)
            m.Add(nv <= int(mv))

    # ---------------------------------------------------------------- net-to-net
    TV, TVV, tt, t45 = Lt.TV, Lt.TVV, Lt.tt, Lt.t45
    reach = max([tt, t45, max(TV.values() or [0]), max(TVV.values() or [0])])
    lt_ = {}
    def LT(a_, b_, j):
        if (a_, b_, j) not in lt_:
            b = m.NewBoolVar('')
            m.Add(X[a_, j] <= X[b_, j]).OnlyEnforceIf(b); m.Add(X[a_, j] >= X[b_, j]).OnlyEnforceIf(b.Not())
            lt_[a_, b_, j] = b
        return lt_[a_, b_, j]
    free = set(nets)
    npr = 0
    for ai in range(len(allnets)):
        for bi in range(ai + 1, len(allnets)):
            n, q = allnets[ai], allnets[bi]
            if n not in free and q not in free:
                continue
            jl, jh = max(span[n][0], span[q][0]), min(span[n][1], span[q][1])
            for j in range(jl, jh + 1):
                (lo1, hi1), (lo2, hi2) = dom[n, j], dom[q, j]
                if lo1 > hi2 + reach or lo2 > hi1 + reach:
                    continue
                npr += 1
                lt = LT(n, q, j)
                if j < jh and not (lo1 > hi2 + t45 or lo2 > hi1 + t45):
                    same = m.NewBoolVar('')
                    prods = []
                    for l in range(NL):
                        p = m.NewBoolVar('')
                        m.AddBoolAnd([LB[n, j][l], LB[q, j][l]]).OnlyEnforceIf(p)
                        m.AddBoolOr([LB[n, j][l].Not(), LB[q, j][l].Not(), p])
                        prods.append(p)
                    m.AddBoolOr(prods).OnlyEnforceIf(same)
                    for p in prods:
                        m.AddImplication(p, same)
                    for jj in (j, j + 1):
                        m.Add(X[q, jj] - X[n, jj] >= tt).OnlyEnforceIf([same, lt])
                        m.Add(X[n, jj] - X[q, jj] >= tt).OnlyEnforceIf([same, lt.Not()])
                    for di in (0, 2):
                        m.Add(X[q, j] - X[n, j] >= t45).OnlyEnforceIf([same, lt, DIR[n, j][di], DIR[q, j][di]])
                        m.Add(X[n, j] - X[q, j] >= t45).OnlyEnforceIf([same, lt.Not(), DIR[n, j][di], DIR[q, j][di]])
                for (u, w, sg) in ((n, q, 1), (q, n, -1)):
                    v = VB.get((u, j))
                    if v is None:
                        continue
                    ul = lt if sg == 1 else lt.Not()
                    lou, hiu = dom[u, j]
                    for k, T in TV.items():
                        for jj in {j - k, j + k}:
                            if span[w][0] <= jj <= span[w][1] and 0 <= jj < Lt.NJ:
                                low, hiw = dom[w, jj]
                                if low > hiu + T or lou > hiw + T:
                                    continue
                                m.Add(X[w, jj] - X[u, j] >= T).OnlyEnforceIf([v, ul])
                                m.Add(X[u, j] - X[w, jj] >= T).OnlyEnforceIf([v, ul.Not()])
                    for k, T in TVV.items():
                        for jj in {j - k, j + k}:
                            v2 = VB.get((w, jj))
                            if v2 is None:
                                continue
                            m.Add(X[w, jj] - X[u, j] >= T).OnlyEnforceIf([v, v2, ul])
                            m.Add(X[u, j] - X[w, jj] >= T).OnlyEnforceIf([v, v2, ul.Not()])
    # differential pairs: same layer and tt..pair_max apart across the gap bands
    pmax = L['pair_max_dx']
    for P, N in Lt.pairs:
        if P not in span or N not in span or (P not in free and N not in free):
            continue
        jl, jh = max(span[P][0], span[N][0]), min(span[P][1], span[N][1])
        for j in range(jl, jh):
            if not (Lt.rA <= Lt.rows[j] and Lt.rows[j + 1] <= Lt.rB):
                continue
            for l in range(NL):
                m.Add(LB[P, j][l] == LB[N, j][l])
            for jj in (j, j + 1):
                d = m.NewIntVar(-pmax, pmax, ''); m.Add(d == X[P, jj] - X[N, jj])
                ad = m.NewIntVar(0, pmax, ''); m.AddAbsEquality(ad, d); m.Add(ad >= tt)

    # ---------------------------------------------------------------- objective
    terms = []
    NOBJ = {}
    for n in nets:
        b = m.NewBoolVar(''); m.Add(nvia[n] <= maxv_default).OnlyEnforceIf(b.Not())
        parts = [1000000 * b, 10000 * nvia[n]]
        j1, j2 = span[n]
        for j in range(j1, j2):
            ab = m.NewIntVar(0, Lt.bs, ''); m.AddAbsEquality(ab, DX[n, j]); parts.append(ab)
            if (n, j) in CORNER:
                parts.append(20 * CORNER[n, j])
            if j + 1 < j2:
                bd = m.NewBoolVar('')
                e = ENDDIR.get((n, j), DIR[n, j])
                for d in range(3):
                    m.Add(bd >= e[d] - DIR[n, j + 1][d])
                parts.append(20 * bd)
        o = m.NewIntVar(0, 10 ** 9, ''); m.Add(o == sum(parts)); NOBJ[n] = o
        terms.append(o)
    m.Minimize(sum(terms))
    if hint:
        for n, p in hint.items():
            if n not in free or n not in span or p is None:
                continue
            if (p['j1'], p['j2']) != span[n]:
                continue
            for q, j in enumerate(range(p['j1'], p['j2'] + 1)):
                if (n, j) in X:
                    m.AddHint(X[n, j], p['x'][q])
            for q, j in enumerate(range(p['j1'], p['j2'])):
                l = p['layer'][q]; l = LAY.index(l) if isinstance(l, str) else l
                for k in range(NL):
                    m.AddHint(LB[n, j][k], int(k == l))
    H = dict(X=X, LB=LB, VB=VB, nvia=nvia, span=span, nobj=NOBJ, npr=npr)
    return m, H


def extract(Lt, sol, H, nets):
    out = {}
    for n in nets:
        j1, j2 = H['span'][n]
        out[n] = dict(j1=j1, j2=j2, x=[sol(H['X'][n, j]) for j in range(j1, j2 + 1)],
                      layer=[[sol(b) for b in H['LB'][n, j]].index(1) for j in range(j1, j2)],
                      vias=[j for j in range(j1, j2 + 1) if (n, j) in H['VB'] and sol(H['VB'][n, j])],
                      nvia=sol(H['nvia'][n]), obj=sol(H['nobj'][n]))
    return out


def solve_set(Lt, nets, budget, em, tick=60, workers=8, seed=0, opts=None, fix=None, hint=None, feas=False,
              phase='solve', stall=None, params=None):
    """Solve one model. Returns (solution dict {net: path} | None, status name, objective)."""
    t0 = time.time()
    try:
        m, H = build(Lt, nets, opts, fix, hint)
    except ValueError as e:
        return None, 'MODEL_EMPTY', None
    sub = Budget(budget.left()) if not isinstance(budget, Budget) else budget
    # (no repair_hint: CP-SAT 9.15 aborts in MinimizeL1DistanceWithHint with >1 worker)
    sol, st = solve_sliced(m, sub, tick=tick, em=em, phase=phase, workers=workers, seed=seed, first_feasible=feas,
                           stall=stall, params=params)
    if sol is None:
        return None, st, None
    return extract(Lt, sol, H, nets), st, sol.obj


class Sub:
    """A sub-budget capped by a parent Budget."""

    def __init__(self, parent, seconds):
        self.deadline = min(parent.deadline, time.time() + seconds)

    def left(self):
        return max(0.0, self.deadline - time.time())


def job(job, em):
    """Solver-env entry for kind 'bus': modes solve | route (solo + incremental + LNS, streamed)."""
    L = json.load(open(job['lat']))
    Lt = Lattice(L)
    mode = job.get('mode', 'route')
    if mode == 'geom':
        from .geomopt import solve_lp
        return solve_lp(L, job, em)
    budget = Budget(job.get('time_limit', 600))
    workers = int(job.get('workers', 8))
    if mode == 'solve':
        nets = job.get('nets') or L['nets']
        sol, st, obj = solve_set(Lt, nets, budget, em, tick=job.get('tick', 60), workers=workers,
                                 seed=job.get('seed', 0), opts=job.get('opts'), fix=job.get('fix'),
                                 hint=job.get('hint'), feas=job.get('feas', False))
        return {'status': st, 'obj': obj, 'solution': sol}
    from .lns import route
    return route(Lt, job, em, budget)


def diagnose_job(job, em):
    from .diagnose import diagnose
    L = json.load(open(job['lat']))
    return diagnose(Lattice(L), job, em, Budget(job.get('time_limit', 300)))
