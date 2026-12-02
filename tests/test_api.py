"""API gateway (FastAPI TestClient): health, root confinement, inspect / verify, a background route job with
SSE progress and a downloadable board."""
import json
import os
import time

import pytest

from conftest import needs_board

pytestmark = needs_board


@pytest.fixture(scope='module')
def env(tmp_path_factory):
    from fastapi.testclient import TestClient
    from kopt.api import create_app
    from test_route_general import _make
    root = tmp_path_factory.mktemp('root')
    pro, pcb = _make(root / 'p')
    app = create_app([str(root)], str(tmp_path_factory.mktemp('jobs')), max_jobs=1)
    return TestClient(app), pro, pcb, root


def test_health(env):
    c, *_ = env
    r = c.get('/health')
    assert r.status_code == 200 and r.json()['kicad'].startswith('10')


def test_confinement(env, tmp_path):
    c, pro, pcb, root = env
    assert c.post('/inspect', json={'project': '/etc'}).status_code == 403
    assert c.post('/inspect', json={'project': str(root / 'p' / '..' / '..')}).status_code == 403
    assert c.post('/jobs', json={'cmd': 'route', 'project': pro, 'args': ['--out', '/tmp/x']}).status_code == 403
    assert c.post('/jobs', json={'cmd': 'route', 'project': pro, 'args': ['/etc/passwd']}).status_code == 422
    assert c.post('/jobs', json={'cmd': 'route', 'project': pro, 'args': ['--config', '/etc/hosts']}).status_code == 403
    assert c.post('/jobs', json={'cmd': 'rm', 'project': pro}).status_code == 422


def test_inspect_and_verify(env):
    c, pro, pcb, root = env
    r = c.post('/inspect', json={'project': pro})
    assert r.status_code == 200 and r.json()['counts']['footprints'] == 14
    r = c.post('/verify', json={'project': pro, 'gates': ['drc'], 'no_erc': True})
    assert r.status_code == 200
    v = r.json()
    assert 'drc' in v['gates'] and v['metrics']['unrouted'] > 0


def test_route_job_sse_and_board(env):
    c, pro, pcb, root = env
    r = c.post('/jobs', json={'cmd': 'route', 'project': pro, 'args': ['--time-limit', '20', '--progress', '1', '--tick', '5']})
    assert r.status_code == 202
    jid = r.json()['id']
    # one job max: a second is refused while the first runs
    r2 = c.post('/jobs', json={'cmd': 'route', 'project': pro, 'args': []})
    assert r2.status_code in (202, 429)
    if r2.status_code == 202:                     # the first finished already: don't leave a stray job running
        c.delete(f"/jobs/{r2.json()['id']}")
    events, end = [], None
    with c.stream('GET', f'/jobs/{jid}/progress') as s:
        ev = None
        for line in s.iter_lines():
            if line.startswith('event: end'):
                ev = 'end'
            elif line.startswith('data: '):
                if ev == 'end':
                    end = json.loads(line[6:]); break
                events.append(json.loads(line[6:]))
    assert end is not None and end['rc'] == 0
    assert any(e['event'] == 'improved' for e in events)
    st = c.get(f'/jobs/{jid}').json()
    assert st['status'] == 'done' and st['best']['metrics']['unrouted'] == 0 and st['board'] and st.get('trial')
    b = c.get(f'/jobs/{jid}/board')
    assert b.status_code == 200 and b.content.startswith(b'(kicad_pcb')
    assert any(j['id'] == jid for j in c.get('/jobs').json())
    g = c.get(f'/artifacts/{jid}/gerbers')
    assert g.status_code == 200 and g.content[:2] == b'PK'
    t = c.get('/telemetry/trials').json()
    assert any(x['id'] == st['trial'] for x in t)
    assert c.get('/telemetry/export?format=csv').text.startswith('id,')


def test_stop_job(env):
    c, pro, pcb, root = env
    t0 = time.time()
    while c.app.state.gw.running() and time.time() - t0 < 60:
        time.sleep(0.3)
    jid = c.post('/jobs', json={'cmd': 'route', 'project': pro, 'args': ['--time-limit', '60', '--iterations', '1000', '--pres-growth', '1.0']}).json()['id']
    t0 = time.time()
    while c.get(f'/jobs/{jid}').json()['status'] == 'running' and time.time() - t0 < 30:
        if os.path.exists(os.path.join(c.app.state.gw.jobs[jid]['work'], 'progress.jsonl')):
            break
        time.sleep(0.3)
    c.delete(f'/jobs/{jid}')
    while c.get(f'/jobs/{jid}').json()['status'] == 'running' and time.time() - t0 < 60:
        time.sleep(0.3)
    st = c.get(f'/jobs/{jid}').json()
    assert st['status'] in ('interrupted', 'done') and st['rc'] in (0, 130)
