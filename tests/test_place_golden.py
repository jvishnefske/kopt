"""Golden placement test on a real project (only test data: KOPT_GOLDEN_PROJECT=.../board.kicad_pro).

`kopt place --shrink --dry-run` must report a feasible smaller outline without moving frozen (routed) parts,
with no overlaps, copper hits, edge or side failures, inside a bounded budget."""
import json
import os

import pytest

from conftest import needs_board, needs_worker
from pathlib import Path

GOLD = os.environ.get('KOPT_GOLDEN_PROJECT')
pytestmark = [needs_board, needs_worker, pytest.mark.skipif(not GOLD, reason='KOPT_GOLDEN_PROJECT not set')]
HERE = os.path.dirname(os.path.abspath(__file__))


def test_golden_shrink_dry_run(tmp_path):
    from kopt import cli, model as M
    rep = tmp_path / 'rep.json'
    budget = os.environ.get('KOPT_GOLDEN_PLACE_TIME', '300')
    rc = cli.main(['place', GOLD, '--work', str(tmp_path / 'w'), '--config', os.path.join(HERE, 'golden', 'place_edges.toml'),
                   '--side', os.environ.get('KOPT_GOLDEN_SIDE', 'top-only'),
                   '--bottom-allow', os.environ.get('KOPT_GOLDEN_BOTTOM_ALLOW', 'U1|U2'),
                   '--shrink', '--dry-run', '--time-limit', budget, '--tick', '60', '--progress', '30',
                   '--threads', '6', '--json-report', str(rep), '--quiet'])
    assert rc == 0
    r = json.loads(Path(rep).read_text())
    b = r['best']
    assert b['overlaps'] == 0 and b['copper'] == 0 and b['outside'] == 0 and b['edge_fail'] == 0 and b['side_fail'] == 0
    assert b['area'] < r['input']['area']
    assert r['regressions'] == 0 and r['published'] is None
    # frozen parts did not move in the checkpointed board
    from kopt.cli import frozen_by_copper
    m0 = M.extract(GOLD.replace('.kicad_pro', '.kicad_pcb'))
    m1 = M.extract(str(tmp_path / 'w' / 'best.kicad_pcb'))
    p1 = {f['ref']: f for f in m1['footprints']}
    frozen = frozen_by_copper(m0)
    assert frozen
    for f in m0['footprints']:
        if f['ref'] in frozen or f['locked']:
            g = p1[f['ref']]
            assert (g['x'], g['y'], g['rot'], g['side']) == (pytest.approx(f['x']), pytest.approx(f['y']),
                                                             pytest.approx(f['rot']), f['side'])
