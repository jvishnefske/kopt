"""Solver env: the CP-SAT placement model (no pcbnew)."""
import pytest

from conftest import needs_solver

pytestmark = needs_solver


def _job(**kw):
    j = {'grid': 0.25,
         'items': [{'id': 'a', 'side': 'F', 'rots': [{'k': 0, 'w': 8, 'h': 4, 'pins': [[0, 2]]},
                                                     {'k': 90, 'w': 4, 'h': 8, 'pins': [[2, 0]]}], 'hint': None},
                   {'id': 'b', 'side': 'F', 'rots': [{'k': 0, 'w': 6, 'h': 6, 'pins': [[6, 3]]}], 'hint': None},
                   {'id': 'c', 'side': 'both', 'rots': [{'k': 0, 'w': 4, 'h': 4, 'pins': [[2, 2]]}], 'hint': None}],
         'forbidden': {'F': [[10, 10, 10, 10]], 'B': []},
         'region': {'x0': 0, 'y0': 0, 'x1': 40, 'y1': 40, 'margin': 1},
         'nets': [{'w': 1, 'pins': [[0, 0], [1, 0]]}, {'w': 1, 'pins': [[1, 0], [2, 0], ['c', 30, 30]]}],
         'shrink': None, 'stability': 0, 'time_limit': 10, 'tick': 5, 'workers': 2, 'seed': 0}
    j.update(kw)
    return j


def _rects(job, pl):
    out = []
    for it, (x, y, k) in zip(job['items'], pl):
        r = it['rots'][k]
        out.append((x, y, x + r['w'], y + r['h'], it['side']))
    return out


def _disjoint(a, b):
    return a[2] <= b[0] or b[2] <= a[0] or a[3] <= b[1] or b[3] <= a[1]


def test_global_no_overlap_inside_region():
    from kopt.place.cpsat_place import solve_one
    from kopt.cpsat_util import Budget
    j = _job()
    r = solve_one(j, None, Budget(10))
    assert r['placement']
    R = _rects(j, r['placement'])
    for i in range(len(R)):
        assert R[i][0] >= 1 and R[i][1] >= 1 and R[i][2] <= 39 and R[i][3] <= 39
        assert _disjoint(R[i], (10, 10, 20, 20))
        for k in range(i + 1, len(R)):
            assert _disjoint(R[i], R[k])


def test_edge_flush_and_shrink():
    from kopt.place.cpsat_place import solve_one
    from kopt.cpsat_util import Budget
    j = _job()
    # item c must sit with its corner y exactly 2 cells above the S edge (face lo=hi)
    j['items'][2]['rots'][0]['edge'] = {'side': 'S', 'lo': -6, 'hi': -6}
    j['shrink'] = {'target': None, 'aspect': None, 'slack': 0.05, 'inside': None, 'fixed_edges': []}
    j['forbidden'] = {'F': [], 'B': []}
    r = solve_one(j, None, Budget(15))
    e = r['edges']
    assert (e['E'] - e['W']) * (e['S'] - e['N']) < 40 * 40
    x, y, k = r['placement'][2]
    assert y - e['S'] == -6
    R = _rects(j, r['placement'])
    for i in range(len(R)):
        for k2 in range(i + 1, len(R)):
            assert _disjoint(R[i], R[k2])


def test_windows_mode_emits_per_window():
    from kopt.place.cpsat_place import job as run_job

    class Em:
        import threading
        stop = threading.Event()
        msgs = []

        def emit(self, t, **kw):
            self.msgs.append(t)

        def update(self, **kw):
            pass
    em = Em()
    w = _job(); w['items'][0]['box'] = [0, 0, 20, 10]
    res = run_job({'mode': 'windows', 'windows': [w, _job()], 'time_limit': 10, 'tick': 3, 'workers': 2}, em)
    assert len(res['payload']) == 2 and all(p['placement'] for p in res['payload'])
    x, y, k = res['payload'][0]['placement'][0]
    rr = w['items'][0]['rots'][k]
    assert x >= 0 and y >= 0 and x + rr['w'] <= 20 and y + rr['h'] <= 10
