"""Board env: synthetic project -> model -> rules -> obstacles -> writer -> verify."""
import os

import pytest

from conftest import needs_board
from pathlib import Path

pytestmark = needs_board


@pytest.fixture(scope='module')
def proj(tmp_path_factory):
    import synth
    d = tmp_path_factory.mktemp('syn')
    parts = [('R1', 'Resistor_SMD:R_0603_1608Metric', 10, 10, 0, 'F'),
             ('R2', 'Resistor_SMD:R_0603_1608Metric', 20, 10, 0, 'F'),
             ('U1', 'Package_SO:SOIC-8_3.9x4.9mm_P1.27mm', 15, 20, 0, 'F')]
    nets = {'SIG1': [('R1', 2), ('R2', 1)], 'FAST_A': [('R2', 2), ('U1', 1)], 'GND': [('R1', 1), ('U1', 4)]}
    classes = {'FAST': {'clearance': 0.15, 'track_width': 0.15, 'patterns': ['FAST_*']}}
    pro, pcb = synth.make_project(str(d), 'syn', (0, 0, 30, 30), parts, nets, classes,
                                  dru='(version 1)\n(rule "thru" (condition "A.Type == \'Via\' && A.Via_Type != \'Through\'") (constraint disallow via))\n')
    return pro, pcb, str(d)


def test_model_and_rules(proj):
    from kopt import model as M
    from kopt.rules import Rules
    pro, pcb, d = proj
    m = M.extract(pcb)
    assert {f['ref'] for f in m['footprints']} == {'R1', 'R2', 'U1'}
    assert m['nets']['FAST_A']['class'] == 'FAST'
    r = Rules(m)
    assert r.clearance('FAST_A', 'SIG1') == 0.2 and r.clearance('FAST_A', 'FAST_A') == 0.15
    assert r.via_types == ['through']
    assert m['outline_bbox'][2] - m['outline_bbox'][0] == pytest.approx(30.05, abs=0.06)


def test_obstacles_exact(proj):
    from kopt import model as M
    from kopt.rules import Rules
    from kopt.obstacles import Obstacles
    pro, pcb, d = proj
    m = M.extract(pcb)
    r = Rules(m)
    ob = Obstacles(m, r)
    pad = next(p for f in m['footprints'] if f['ref'] == 'R1' for p in f['pads'] if p['num'] == '2')
    # a SIG1 track starting on its own pad is fine; a GND track through it is not
    ok, bad = ob.check_track((pad['x'], pad['y']), (pad['x'] + 3, pad['y']), 0.2, 'SIG1', 'F.Cu')
    assert ok, bad
    ok, bad = ob.check_track((pad['x'], pad['y'] - 2), (pad['x'], pad['y'] + 2), 0.2, 'GND', 'F.Cu')
    assert not ok and any(b.net == 'SIG1' for b in bad)
    # exact clearance boundary: pad polygon edge + 0.2 clearance + 0.1 half width
    x_edge = max(p[0] for p in pad['poly'])
    ok, _ = ob.check_track((x_edge + 0.3 + 1e-4, pad['y'] - 1), (x_edge + 0.3 + 1e-4, pad['y'] + 1), 0.2, 'GND', 'F.Cu')
    assert ok
    ok, _ = ob.check_track((x_edge + 0.29, pad['y'] - 1), (x_edge + 0.29, pad['y'] + 1), 0.2, 'GND', 'F.Cu')
    assert not ok
    # board edge: copper-to-edge 0.3
    assert not ob.check_track((0.2, 5), (0.2, 6), 0.2, 'GND', 'F.Cu')[0]
    assert ob.check_track((0.45, 5), (0.45, 6), 0.2, 'GND', 'F.Cu')[0]


def test_writer_and_metrics_and_verify(proj, tmp_path):
    import pcbnew
    from kopt import project, writer, metrics, model as M
    from kopt import verify as V
    pro, pcb, d = proj
    ws = project.Workspace(pro, str(tmp_path / 'w'))
    pro_before = Path(os.path.join(d, 'syn.kicad_pro')).read_bytes()
    b = pcbnew.LoadBoard(ws.pcb)
    m = M.extract(ws.pcb, b)
    p1 = next(p for f in m['footprints'] if f['ref'] == 'R1' for p in f['pads'] if p['num'] == '2')
    p2 = next(p for f in m['footprints'] if f['ref'] == 'R2' for p in f['pads'] if p['num'] == '1')
    nt, nv = writer.add_routes(b, {'SIG1': {'segs': [('F.Cu', (p1['x'], p1['y']), (p2['x'], p2['y']), 0.2)], 'vias': []}})
    assert nt == 1
    ws.save_board(b)
    assert Path(os.path.join(d, 'syn.kicad_pro')).read_bytes() == pro_before      # input untouched
    b2 = pcbnew.LoadBoard(ws.pcb)
    m2 = M.extract(ws.pcb, b2)
    mm = metrics.compute(m2, b2, nets=['SIG1'])
    assert mm['unrouted'] == 0 and mm['length'] == pytest.approx(10 - 1.65, abs=0.01)
    assert metrics.path_length(m2, 'SIG1') == pytest.approx(mm['length'], abs=1e-6)
    rep = V.verify(ws, ws.pcb, {}, gates=['drc'], erc=False)
    assert 'drc' in rep['gates'] and rep['metrics']['unrouted'] == 2
