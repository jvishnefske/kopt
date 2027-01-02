"""Board env: kopt place end to end on synthetic boards + unit tests of prep/cluster/halo."""
import json

import pytest

from conftest import needs_board, needs_worker
from pathlib import Path

pytestmark = needs_board


def test_cells_to_rects_cover_exactly():
    from kopt.place.prep import cells_to_rects
    cells = {(i, j) for i in range(5) for j in range(3)} | {(7, 1), (8, 1), (7, 2)}
    rects = cells_to_rects(cells)
    got = set()
    for x, y, w, h in rects:
        for i in range(x, x + w):
            for j in range(y, y + h):
                assert (i, j) not in got
                got.add((i, j))
    assert got == cells


def test_cluster_pack_disjoint():
    from kopt.place.prep import Part
    from kopt.place.cluster import pack, rot_bb, _bb_overlap
    def part(ref, bb, pads):
        p = Part(); p.ref = ref; p.bbox = bb; p.pads = pads; p.x = p.y = 0; p.side = 'F'
        return p
    a = part('A', (-3, -3, 3, 3), [('n%d' % i, -2.0 + 0.8 * i, -2.8) for i in range(6)])
    mem = [(part(f'M{i}', (-1, -0.5, 1, 0.5), [('n%d' % i, -0.7, 0), ('x', 0.7, 0)]), (-2.0 + 0.8 * i, -2.8), (-0.7, 0)) for i in range(6)]
    res = pack(a, mem, 0.25, 0.1)
    assert len(res) == 6
    boxes = [(-3, -3, 3, 3)]
    for ref, dx, dy, drot in res:
        b = rot_bb((-1, -0.5, 1, 0.5), drot)
        bb = (dx + b[0], dy + b[1], dx + b[2], dy + b[3])
        assert not any(_bb_overlap(bb, q) for q in boxes)
        boxes.append(bb)
        assert bb[3] <= -3 + 1e-9          # all on the north side, where their anchor pads are


def _place(argv):
    from kopt import cli
    return cli.main(['place'] + argv)


@pytest.fixture(scope='module')
def board1(tmp_path_factory):
    import place_fixture
    d = tmp_path_factory.mktemp('pl1')
    return place_fixture.make(str(d))


@needs_worker
def test_place_synthetic_no_overlaps_and_heartbeat(board1, tmp_path):
    pro, pcb = board1
    w = tmp_path / 'w'
    rc = _place([pro, '--work', str(w), '--time-limit', '30', '--tick', '6', '--progress', '2', '--threads', '4',
                 '--dry-run', '--quiet'])
    assert rc == 0
    best = json.loads(Path(w / 'best.json').read_text())
    m = best['metrics']
    assert m['overlaps'] == 0 and m['copper'] == 0 and m['outside'] == 0
    lines = [json.loads(l) for l in Path(w / 'progress.jsonl').read_text().splitlines(keepends=True)]
    inp = next(l for l in lines if l.get('label') == 'input')
    assert m['hpwl'] < 0.5 * inp['hpwl']
    assert any(l['event'] == 'regression' for l in lines) is False
    # no silent period longer than --progress (+ heartbeat poll slack)
    ts = [l['t'] for l in lines]
    gaps = [b - a for a, b in zip(ts, ts[1:])]
    assert max(gaps) <= 2 + 1.0, max(gaps)
    # the written checkpoint re-scores to the same placement metrics
    from kopt import model as M, metrics
    mm = M.extract(str(w / 'best.kicad_pcb'))
    assert metrics.overlaps(mm)[0] == 0
    assert abs(metrics.hpwl(mm) - m['hpwl']) < 0.05


@needs_worker
def test_shrink_edges_frozen_side_drc(tmp_path):
    import place_fixture
    from kopt import model as M
    pro, pcb = place_fixture.make_rules(str(tmp_path / 'p'))
    m0 = M.extract(pcb)
    pos0 = {f['ref']: (f['x'], f['y'], f['rot']) for f in m0['footprints']}
    out = tmp_path / 'out'
    rep = tmp_path / 'rep.json'
    rc = _place([pro, '--work', str(tmp_path / 'w'), '--time-limit', '30', '--tick', '6', '--progress', '3',
                 '--threads', '4', '--shrink', '--write-outline', '--edge', 'J1:S', '--side', 'top-only',
                 '--out', str(out), '--verify', '--gate', 'drc,edges,side,overlaps', '--json-report', str(rep), '--quiet'])
    assert rc == 0
    r = json.loads(Path(rep).read_text())
    assert r['verify']['gates'] == {'drc': True, 'edges': True, 'side': True, 'overlaps': True}
    assert r['shrink']['to_wh'][0] * r['shrink']['to_wh'][1] < 0.5 * 50 * 40
    m1 = M.extract(str(out / 'pr.kicad_pcb'))
    pos1 = {f['ref']: (f['x'], f['y'], f['rot']) for f in m1['footprints']}
    for ref in ('U1', 'R3'):                       # frozen by routed copper
        assert pos1[ref] == pytest.approx(pos0[ref])
    assert next(f for f in m1['footprints'] if f['ref'] == 'R2')['side'] == 'F'
    # input project untouched
    assert M.extract(pcb)['outline_bbox'] == m0['outline_bbox']
