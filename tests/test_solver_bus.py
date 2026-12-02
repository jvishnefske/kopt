"""Solver env: the bus CP-SAT model on a tiny hand-made lattice (no board, no pcbnew)."""
import threading

import pytest

from conftest import needs_solver

pytestmark = needs_solver


class Em:
    def __init__(self):
        self.stop = threading.Event(); self.state = {}; self.msgs = []
    def emit(self, typ, **kv):
        self.msgs.append((typ, kv))
    def update(self, **kv):
        self.state.update(kv)


def tiny(nets, blocked_seg=(), blocked_via=(), via_rows=None, nb=2, bs=5):
    """3 fine rows, nb bands of bs steps, 3 fine rows; 2 layers (0 = pad layer, 1 = inner, gap only on 1)."""
    from kopt.rules import lattice_tables
    rA = 3
    rB = rA + nb * bs
    rows = list(range(0, rA + 1)) + [rA + bs * k for k in range(1, nb + 1)] + list(range(rB + 1, rB + 4))
    t = lattice_tables(0.1, 0.1, 0.1, 0.1, 0.1, 0.4, 0.2, 0.25, 0.25)
    term = {n: {'i1': i1, 'r1': 0, 'i2': i2, 'r2': rows[-1], 'l1': [0], 'l2': [0]} for n, (i1, i2) in nets.items()}
    return {'layers': ['F.Cu', 'In1.Cu'], 'NX': 30, 'rows': rows, 'rA': rA, 'rB': rB, 'nb': nb, 'band_steps': bs,
            'gap_layers': [0, 1], 'seg': {k: ['*'] for k in blocked_seg}, 'band': {}, 'via': {k: ['*'] for k in blocked_via},
            'via_rows': via_rows if via_rows is not None else [r for r in rows if not (rA < r < rB)],
            'tables': {'tt': t['tt'], 't45': t['t45'], 'vt': {str(k): v for k, v in t['vt'].items()},
                       'vv': {str(k): v for k, v in t['vv'].items()}},
            'term': term, 'fixed_vip': {}, 'pairs': [], 'pair_max_dx': 3, 'nets': sorted(nets), 'max_vias': 2,
            'win': 10, 'escape': None, 'concessions': {}, 'frame': {'step': 0.1}, 'h2h_rows': 5}


def solve(L, nets=None, **kw):
    from kopt.route.bus_solve import Lattice, solve_set
    from kopt.cpsat_util import Budget
    Lt = Lattice(L)
    return solve_set(Lt, nets or L['nets'], Budget(20), Em(), tick=10, workers=2, **kw), Lt


def check_spacing(Lt, sol):
    """Every pair of nets on the same layer keeps |dX| >= tt at both rows of every shared step."""
    ns = list(sol)
    for a in range(len(ns)):
        for b in range(a + 1, len(ns)):
            p, q = sol[ns[a]], sol[ns[b]]
            for j in range(max(p['j1'], q['j1']), min(p['j2'], q['j2'])):
                if p['layer'][j - p['j1']] == q['layer'][j - q['j1']]:
                    for jj in (j, j + 1):
                        assert abs(p['x'][jj - p['j1']] - q['x'][jj - q['j1']]) >= Lt.tt


def test_two_nets_parallel_zero_vias():
    L = tiny({'A': (10, 10), 'B': (12, 13)})
    (sol, st, obj), Lt = solve(L)
    assert st == 'OPTIMAL'
    check_spacing(Lt, sol)
    assert sol['A']['nvia'] == 0 and all(l == 0 for l in sol['A']['layer'])


def test_too_close_terminals_force_other_layer():
    # terminals 1 apart (< tt=2) on the pad layer: B must leave the pad layer -> vias
    L = tiny({'A': (10, 10), 'B': (11, 11)})
    (sol, st, obj), Lt = solve(L)
    assert sol is None or st == 'INFEASIBLE' or sol['B']['nvia'] + sol['A']['nvia'] >= 2
    if sol:
        check_spacing(Lt, sol)


def test_fixed_copper_forbidden():
    # block the straight path of A on layer 0 at row 1: it must jog or change layer
    L = tiny({'A': (10, 10)}, blocked_seg=['0,1,10,0'])
    (sol, st, obj), Lt = solve(L)
    assert sol is not None
    p = sol['A']
    q = 1
    assert not (p['layer'][q] == 0 and p['x'][q] == 10 and p['x'][q + 1] == 10)


def test_lateral_move_in_band():
    L = tiny({'A': (5, 12)})
    (sol, st, obj), Lt = solve(L)
    assert st == 'OPTIMAL' and sol['A']['x'][-1] == 12
    for q in range(len(sol['A']['x']) - 1):
        assert abs(sol['A']['x'][q + 1] - sol['A']['x'][q]) <= Lt.maxstep[sol['A']['j1'] + q]


def test_pinned_neighbour_and_hint():
    L = tiny({'A': (10, 10), 'B': (12, 12)})
    (sol, st, _), Lt = solve(L, nets=['A'])
    (sol2, st2, _), _ = solve(L, nets=['B'], fix={'A': sol['A']})
    assert sol2 is not None
    check_spacing(Lt, {'A': sol['A'], 'B': sol2['B']})


def test_route_pipeline_streams_accepted():
    from kopt.route.bus_solve import Lattice
    from kopt.route.lns import route
    from kopt.cpsat_util import Budget
    L = tiny({'A': (8, 8), 'B': (12, 13), 'C': (16, 18)})
    em = Em()
    res = route(Lattice(L), {'tick': 5, 'workers': 2, 'step_time': 5, 'polish': True}, em, Budget(30))
    assert res['routed'] == 3 and not res['blocked']
    assert any(t == 'accepted' for t, _ in em.msgs)
    check_spacing(Lattice(L), res['solution']['nets'])


def test_diagnose_core_names_blocker():
    """C's only corridor is taken by A: the assumption core / blocking set must name A."""
    from kopt.route.bus_solve import Lattice, solve_set
    from kopt.route.diagnose import diagnose
    from kopt.cpsat_util import Budget
    # single layer everywhere, no vias: C (terminal 11) is squeezed by A (10) -> blocked by A only
    L = tiny({'A': (10, 10), 'C': (11, 11)}, via_rows=[], blocked_via=[f'{r},{i}' for r in range(20) for i in range(30)])
    L['layers'] = ['F.Cu']; L['gap_layers'] = [0]
    for t in L['term'].values():
        t['l1'] = [0]; t['l2'] = [0]
    Lt = Lattice(L)
    sa, st, _ = solve_set(Lt, ['A'], Budget(10), Em(), tick=5, workers=2)
    rep = diagnose(Lt, {'solution': sa, 'blocked': ['C'], 'workers': 2}, Em(), Budget(60))['payload']
    g = rep['groups'][0]
    assert g['alone'] is True and g['core'] == ['A'] and g['blocking_set'] == ['A']
    assert rep['occupancy']


def test_layer_without_band_table_is_blocked_in_gap():
    L = tiny({'A': (10, 10)})
    L['gap_layers'] = [0, 1]; L['band_layers'] = [1]          # layer 0 has no band tables
    (sol, st, obj), Lt = solve(L)
    p = sol['A']
    for q in range(p['j2'] - p['j1']):
        if Lt.is_band[p['j1'] + q]:
            assert p['layer'][q] == 1
