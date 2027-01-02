"""Board env + solver worker: route the synthetic two-BGA bus end to end, DRC-clean by construction."""
import json
import os
import subprocess
import sys

import pytest

from conftest import needs_board, needs_worker
from pathlib import Path

pytestmark = [needs_board, needs_worker]

HERE = os.path.dirname(os.path.abspath(__file__))


def kopt(*args, cwd=None):
    env = dict(os.environ)
    return subprocess.run([sys.executable, '-m', 'kopt.cli'] + list(args), cwd=cwd, env=env, text=True,
                          stdout=subprocess.PIPE, stderr=subprocess.STDOUT)


def test_route_synthetic_bus(tmp_path):
    import busboard
    d = str(tmp_path / 'p')
    pro, pcb = busboard.make(d)
    w = str(tmp_path / 'w')
    r = kopt('route', pro, '--bus', 'b', '--rip', 'existing', '--work', w, '--time-limit', '120', '--tick', '15',
             '--progress', '5', '--threads', '4', '--tune', '--diagnose', '--json-report', str(tmp_path / 'rep.json'))
    assert r.returncode == 0, r.stdout[-3000:]
    rep = json.loads(Path(tmp_path / 'rep.json').read_text())
    best = rep['best']
    assert best['unrouted'] == 0 and best['routed'] == 11
    v = rep['verify']
    assert v['drc']['errors_counted'] == 0, v['drc']['histogram']
    assert v['metrics']['unrouted'] == 0
    assert v['metrics']['skew'] <= 0.1 + 1e-6          # tuned to the group tolerance
    # progress streamed: heartbeat/solver lines never more than --progress (+slack) apart while solving
    ts = [json.loads(l)['t'] for l in Path(os.path.join(w, 'progress.jsonl')).read_text().splitlines(keepends=True)]
    assert max(b - a for a, b in zip(ts, ts[1:])) <= 5 + 3
    # checkpoint never got worse after re-score
    assert not any(json.loads(l)['event'] == 'regression' for l in Path(os.path.join(w, 'progress.jsonl')).read_text().splitlines(keepends=True))
    # input untouched (no --out / --in-place)
    import pcbnew
    b = pcbnew.LoadBoard(pcb)
    assert len(list(b.GetTracks())) == 0


GOLDEN = os.environ.get('KOPT_GOLDEN_PROJECT')
GOLDEN_CFG = os.path.join(HERE, 'golden', 'sample.kopt.toml')


@pytest.mark.skipif(not GOLDEN, reason='set KOPT_GOLDEN_PROJECT to the golden .kicad_pro')
def test_golden_bus(tmp_path):
    """Rip the golden board's bus nets and re-route them: >= 41 nets within the budget, DRC 0 errors."""
    budget = os.environ.get('KOPT_GOLDEN_BUDGET', '1800')
    w = str(tmp_path / 'w')
    r = kopt('route', GOLDEN, '--bus', 'ddr', '--config', GOLDEN_CFG, '--rip', 'existing', '--work', w,
             '--time-limit', budget, '--tick', '60', '--progress', '30', '--threads', '8',
             '--json-report', str(tmp_path / 'rep.json'))
    assert r.returncode == 0, r.stdout[-3000:]
    rep = json.loads(Path(tmp_path / 'rep.json').read_text())
    assert rep['best']['routed'] >= int(os.environ.get('KOPT_GOLDEN_MIN_ROUTED', '41'))
    assert rep['verify']['drc']['errors_counted'] == 0
    ts = [json.loads(l)['t'] for l in Path(os.path.join(w, 'progress.jsonl')).read_text().splitlines(keepends=True)]
    assert max(b - a for a, b in zip(ts, ts[1:])) <= 60
