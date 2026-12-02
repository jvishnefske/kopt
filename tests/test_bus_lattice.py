"""Board env: bus lattice derivation (frame from end parts, tables from rules) on the synthetic two-BGA board."""
import os

import pytest

from conftest import needs_board

pytestmark = needs_board


@pytest.fixture(scope='module')
def busproj(tmp_path_factory):
    import busboard
    d = str(tmp_path_factory.mktemp('bus'))
    pro, pcb = busboard.make(d)
    return pro, pcb, d


def test_frame_rows_tables(busproj):
    from kopt import model as M, config
    from kopt.rules import Rules
    from kopt.route import bus_lattice as BL
    pro, pcb, d = busproj
    m = M.extract(pcb)
    cfg = config.load(None, d)
    r = Rules(m, cfg)
    lat, ob = BL.build(m, r, cfg, 'b', log=lambda s: None)
    F = lat['frame']
    assert F['axis'] == 'y' and F['sign'] == 1
    assert F['step'] == pytest.approx(0.1)                 # 0.8 mm ball pitch / 8 <= (0.1 + 0.1) / 2 (+10%)
    assert lat['tables']['tt'] == 2 and lat['tables']['t45'] == 3
    assert len(lat['nets']) == 11
    assert [sorted(p) for p in lat['pairs']] == [['BUS_CLK_N', 'BUS_CLK_P']]
    # every terminal sits exactly on a lattice node, rows include them
    for n, t in lat['term'].items():
        assert t['r1'] in lat['rows'] and t['r2'] in lat['rows'] and t['r1'] < t['r2']
        assert t['l1'] == [0] and t['l2'] == [0]           # BGA pads on F.Cu = layer index 0
    # field A ends 1.0 mm past A's last bus row; gap is a whole number of bands
    rows = lat['rows']
    assert lat['rB'] - lat['rA'] == lat['nb'] * lat['band_steps'] and lat['nb'] >= 10
    # a lattice segment through a foreign ball on F.Cu is blocked, one in a channel is free
    lay = lat['layers'].index('F.Cu')
    t = lat['term']['BUS_D4']
    nb_ball = lat['seg'].get(f'{lay},{t["r1"]},{t["i1"] + 8},0')     # through the neighbour ball (0.8 mm east)
    assert nb_ball and 'BUS_D4' not in nb_ball
    chan = lat['seg'].get(f'{lay},{t["r1"]},{t["i1"] + 4},0')        # mid-channel between the two balls
    assert chan is None
    # own-ball start is never blocked for its own net
    c = lat['seg'].get(f'{lay},{t["r1"]},{t["i1"]},0')
    assert c is None or set(c) <= {'BUS_D4'}


def test_routes_world_roundtrip(busproj):
    from kopt import model as M, config
    from kopt.rules import Rules
    from kopt.route import bus_lattice as BL
    pro, pcb, d = busproj
    m = M.extract(pcb); cfg = config.load(None, d)
    lat, ob = BL.build(m, Rules(m, cfg), cfg, 'b', log=lambda s: None)
    n = 'BUS_D5'; t = lat['term'][n]
    rows = lat['rows']
    j1, j2 = rows.index(t['r1']), rows.index(t['r2'])
    sol = {'nets': {n: {'j1': j1, 'j2': j2, 'x': [t['i1']] * (j2 - j1 + 1), 'layer': [0] * (j2 - j1), 'vias': []}}}
    r = BL.to_world_routes(lat, sol)[n]
    pad_a = next(p for f in m['footprints'] if f['ref'] == 'U1' for p in f['pads'] if p['net'] == n)
    pad_b = next(p for f in m['footprints'] if f['ref'] == 'U2' for p in f['pads'] if p['net'] == n)
    assert r['segs'][0][1] == pytest.approx((pad_a['x'], pad_a['y']), abs=1e-6)
    assert r['segs'][-1][2] == pytest.approx((pad_b['x'], pad_b['y']), abs=1e-6)


def test_concession_gap_layers_get_band_tables(busproj):
    """Regression: a concession gap layer must get band tables (a missing table entry is not 'free')."""
    from kopt import model as M, config
    from kopt.rules import Rules
    from kopt.route import bus_lattice as BL
    pro, pcb, d = busproj
    m = M.extract(pcb)
    cfg = config.load(None, d)
    cfg['bus']['b'] = dict(cfg['bus']['b'], gap_layers=['In1.Cu', 'In2.Cu'],
                           concessions={'nets': 'BUS_D2', 'gap_layers': ['F.Cu']})
    lat, ob = BL.build(m, Rules(m, cfg), cfg, 'b', log=lambda s: None)
    f = lat['layers'].index('F.Cu')
    assert f not in lat['gap_layers'] and f in lat['band_layers']
