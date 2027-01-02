"""Telemetry: every run leaves a trial record with params, instance features, env, learning curve, solver jobs,
final metrics, per-net outcomes; export flattens it for model training."""
import csv
import gzip
import json

from conftest import needs_board
from pathlib import Path

pytestmark = needs_board


def test_route_trial_record(tmp_path):
    from kopt.cli import main
    from test_route_general import _make
    from kopt import telemetry
    store = tmp_path / 'store'
    pro, _ = _make(tmp_path / 'p')
    rc = main(['route', pro, '--work', str(tmp_path / 'w'), '--time-limit', '60', '--quiet', '--via-cost', '7',
               '--telemetry', str(store)])
    assert rc == 0
    trials = telemetry.load_trials(str(store))
    assert len(trials) == 1
    t = trials[0]
    assert t['cmd'] == 'route' and t['status'] == 'ok' and t['schema'] == telemetry.SCHEMA
    # hyperparameters: all resolved, explicit ones marked
    assert t['params']['via_cost'] == 7.0 and 'via_cost' in t['params_explicit'] and 'pitch' in t['params']
    assert 'pitch' not in t['params_explicit']
    # instance features
    inst = t['instance']
    assert inst['footprints'] == 14 and inst['nets_multi'] >= 15 and inst['layers'] == 2 and 'routed_fraction' in inst
    # env
    assert t['env']['cpu_count'] and t['env'].get('pcbnew')
    # learning curve with cpu time, rank order, final result
    assert t['curve'] and all('cpu' in c for c in t['curve'] if c['event'] != 'rescore')
    assert t['rank_order'][0] == 'unrouted'
    res = t['result']
    assert res['stop_reason'] and res['best_key'] and res['final_metrics']['unrouted'] == 0
    assert res['nets_routed'] == res['nets_total'] >= 15
    assert t['resources']['wall'] > 0 and t['resources']['cpu_self'] > 0
    d = store / 'trials' / t['id']
    with gzip.open(d / 'nets.json.gz', 'rt') as fh:
        nets = json.load(fh)
    assert all(v['routed'] for v in nets.values()) and any(v['vias'] for v in nets.values())
    with gzip.open(d / 'progress.jsonl.gz', 'rt') as fh:
        progress_lines = sum(1 for _ in fh)
    assert progress_lines > 3
    # export
    out = tmp_path / 'trials.csv'
    assert main(['telemetry', 'export', '--store', str(store), '--out', str(out), '--curves', str(tmp_path / 'c.jsonl')]) == 0
    rows = list(csv.DictReader(Path(out).read_text().splitlines(keepends=True)))
    assert len(rows) == 1 and rows[0]['param.via_cost'] == '7.0' and rows[0]['inst.pads']
    assert rows[0]['final.unrouted'] == '0' and rows[0]['curve.t_first']


def test_failed_run_is_recorded(tmp_path):
    from kopt.cli import main
    from kopt import telemetry
    from test_route_general import _make
    store = tmp_path / 'store'
    pro, _ = _make(tmp_path / 'p')
    try:
        main(['route', pro, '--work', str(tmp_path / 'w'), '--bus', 'nonexistent', '--quiet', '--telemetry', str(store)])
    except (SystemExit, Exception):
        pass  # the failing run itself is the point: only its telemetry is checked below
    t = telemetry.load_trials(str(store))
    assert len(t) == 1 and t[0]['status'] in ('error', 'fail') and t[0].get('error')
