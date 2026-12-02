"""Runner: checkpoint guard rollback, monotone acceptance, no-worse, stall, heartbeat streaming from a worker."""
import json
import os
import time

import pytest

from kopt.runner import Runner
from conftest import needs_worker


def _mat(text):
    def f(path):
        open(path, 'w').write(text)
    return f


def test_monotone_and_guard_rollback(tmp_path):
    # rescore reads the number written into the "board"; inject a candidate whose re-score is worse
    def rescore(p):
        return {'unrouted': int(open(p).read().split()[0])}
    r = Runner(tmp_path, order='unrouted', time_limit=10, quiet=True, rescore=rescore)
    assert r.offer({'unrouted': 5}, materialize=_mat('5')) == 'improved'
    assert r.offer({'unrouted': 7}, materialize=_mat('7')) is None       # worse: rejected, not written
    assert open(tmp_path / 'best.kicad_pcb').read() == '5'
    # in-search key says 3 but the written artifact re-scores 9 -> regression, roll back to '5'
    assert r.offer({'unrouted': 3}, materialize=_mat('9')) == 'improved'
    assert open(tmp_path / 'best.kicad_pcb').read() == '5'
    assert r.regressions == 1
    rec = json.load(open(tmp_path / 'best.json'))
    assert rec['metrics']['unrouted'] == 5
    r.close()
    lines = [json.loads(l) for l in open(tmp_path / 'progress.jsonl')]
    assert any(l['event'] == 'regression' for l in lines)


def test_no_worse_and_tie(tmp_path):
    r = Runner(tmp_path, order='unrouted,vias', time_limit=10, quiet=True, no_worse='drc')
    assert r.offer({'unrouted': 2, 'vias': 5, 'drc': 0}) == 'improved'
    assert r.offer({'unrouted': 1, 'vias': 5, 'drc': 1}) is None          # key better but drc worse
    assert r.offer({'unrouted': 2, 'vias': 5, 'drc': 0}) == 'tie'
    r.close()


def test_stall_and_target(tmp_path):
    r = Runner(tmp_path, order='unrouted', time_limit=100, stall=0.3, quiet=True, target='unrouted=0')
    r.offer({'unrouted': 3})
    assert r.stop_reason() is None
    time.sleep(0.4)
    assert r.stop_reason() == 'stall'
    r.offer({'unrouted': 0})
    assert r.stop_reason() == 'target'
    r.close()


def test_resume(tmp_path):
    r = Runner(tmp_path, order='unrouted', time_limit=10, quiet=True)
    r.offer({'unrouted': 4}, state={'x': 1}); r.close()
    r2 = Runner(tmp_path, order='unrouted', time_limit=10, quiet=True)
    rec = r2.load_resume()
    assert rec['state'] == {'x': 1}
    assert r2.offer({'unrouted': 6}) is None
    r2.close()


def test_slice_never_exceeds_tick(tmp_path):
    r = Runner(tmp_path, time_limit=1000, tick=10, quiet=True)
    assert r.slice() == 10 and r.slice(3) == 3
    r.close()


@needs_worker
def test_worker_heartbeat_streams(tmp_path):
    """A silent 7 s 'solver' must still produce heartbeats <= progress apart, read from progress.jsonl."""
    r = Runner(tmp_path, time_limit=60, tick=10, progress=1.0, quiet=True)
    t0 = time.time()
    res = r.run_worker({'kind': 'sleep', 'seconds': 4, 'progress': 1.0})
    r.close()
    assert res['status'] == 'OK'
    ts = [json.loads(l)['t'] for l in open(tmp_path / 'progress.jsonl')]
    gaps = [b - a for a, b in zip(ts, ts[1:])]
    assert len(ts) >= 3 and max(gaps) <= 1.6, gaps


@needs_worker
def test_worker_toy_cpsat_slices(tmp_path):
    r = Runner(tmp_path, time_limit=60, tick=2, progress=1.0, quiet=True)
    msgs = []
    res = r.run_worker({'kind': 'toy', 'time_limit': 5, 'tick': 1.5, 'n': 300, 'workers': 2},
                       on_msg=lambda t, m: msgs.append(t))
    r.close()
    assert res['status'] in ('OPTIMAL', 'FEASIBLE') and res['obj'] is not None
    assert msgs.count('slice') >= 2           # chained slices, each <= tick
