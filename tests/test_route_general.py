"""General router: kernel exactness, synthetic 2-layer board to 0 unrouted / 0 DRC, progress cadence."""
import json
import os

import pytest

from kopt.geom import segseg
from conftest import needs_board
from pathlib import Path

N8 = [(0, 1), (0, -1), (1, 0), (-1, 0), (1, 1), (1, -1), (-1, 1), (-1, -1)]


def _kernel(R):
    import math
    n = int(math.ceil(R))
    return {(dy, dx) for dy in range(-n, n + 1) for dx in range(-n, n + 1) if dy * dy + dx * dx < R * R - 1e-9}


@pytest.mark.parametrize('w,c', [(0.2, 0.2), (0.1, 0.09), (0.15, 0.25)])
def test_kernel_legal_steps_keep_clearance(w, c):
    """Any two grid steps (orthogonal or 45 deg) of different nets whose cells are pairwise outside the
    track-track exclusion kernel are at least w + c apart centre-line to centre-line (exact segment distance)."""
    p = min(w, w) / 2 + c / 2                    # default pitch (track+clearance)/2
    R = (w + c) / p
    K = _kernel(R)
    n = int(R) + 3
    checked = 0
    for ay, ax in N8:
        A = [(0, 0), (ay, ax)]
        for by0 in range(-n, n + 1):
            for bx0 in range(-n, n + 1):
                for dy, dx in N8:
                    B = [(by0, bx0), (by0 + dy, bx0 + dx)]
                    if any((b[0] - a[0], b[1] - a[1]) in K for a in A for b in B):
                        continue
                    d = segseg((A[0][1] * p, A[0][0] * p), (A[1][1] * p, A[1][0] * p),
                               (B[0][1] * p, B[0][0] * p), (B[1][1] * p, B[1][0] * p))
                    assert d >= w + c - 1e-9, (A, B, d)
                    checked += 1
    assert checked > 100


def _make(d, n_cross=6):
    import synth
    R = 'Resistor_SMD:R_0603_1608Metric'
    S8 = 'Package_SO:SOIC-8_3.9x4.9mm_P1.27mm'
    parts = [(f'R{i + 1}', R, 6 + 4 * (i % 6), 6 if i < 6 else 24, 90, 'F') for i in range(12)]
    parts += [('U1', S8, 14, 15, 0, 'F'), ('U2', S8, 22, 15, 0, 'F')]
    nets = {}
    for i in range(n_cross):                      # top row -> bottom row reversed: all cross each other
        nets[f'X{i}'] = [(f'R{i + 1}', 2), (f'R{12 - i}', 1)]
    for i in range(4):
        nets[f'A{i}'] = [('U1', i + 1), ('U2', 8 - i)]
        nets[f'B{i}'] = [('U1', 8 - i), (f'R{i + 1}', 1)]
    nets['C0'] = [('U2', 1), ('R12', 2), ('R7', 2)]
    return synth.make_project(str(d), 'syn', (0, 0, 32, 30), parts, nets)


@needs_board
def test_synthetic_routes_clean(tmp_path):
    from kopt.cli import main
    from kopt import project, verify as V
    pro, pcb = _make(tmp_path / 'p')
    out = str(tmp_path / 'out.kicad_pcb')
    rep = str(tmp_path / 'rep.json')
    rc = main(['route', pro, '--work', str(tmp_path / 'w'), '--out', out, '--time-limit', '120', '--quiet',
               '--json-report', rep])
    assert rc == 0 and os.path.exists(out)
    r = json.loads(Path(rep).read_text())
    assert r['metrics']['unrouted'] == 0 and r['routed_legal'] == r['to_route'] == 15
    assert r['metrics']['vias'] > 0                       # the crossing nets need layer changes
    # independent DRC on the published board (fresh staged project copy)
    import shutil
    vd = tmp_path / 'v'; vd.mkdir()
    shutil.copy(pro, vd / 'syn.kicad_pro'); shutil.copy(out, vd / 'syn.kicad_pcb')
    ws = project.Workspace(str(vd / 'syn.kicad_pro'), str(tmp_path / 'wv'))
    vr = V.verify(ws, ws.pcb, {}, gates=['drc', 'unrouted'], erc=False, parity=False)
    assert vr['drc']['errors_counted'] == 0, vr['drc']['histogram']
    assert vr['metrics']['unrouted'] == 0
    assert all(vr['gates'].values())
    # input untouched
    import pcbnew
    assert len(list(pcbnew.LoadBoard(pcb).GetTracks())) == 0


@needs_board
def test_progress_cadence(tmp_path):
    from kopt.cli import main
    pro, pcb = _make(tmp_path / 'p')
    rc = main(['route', pro, '--work', str(tmp_path / 'w'), '--time-limit', '60', '--tick', '1', '--progress', '0.5',
               '--quiet', '--dry-run'])
    assert rc == 0
    recs = [json.loads(l) for l in Path(tmp_path / 'w' / 'progress.jsonl').read_text().splitlines(keepends=True)]
    iters = [r for r in recs if r['event'] == 'iter']
    assert iters and all('routed' in r and 'overused' in r and 'vias' in r and 'length' in r for r in iters)
    ts = [r['t'] for r in recs]
    gaps = [b - a for a, b in zip(ts, ts[1:])]
    # grid build + numba compile happen before the first line can be judged; afterwards <= progress + slack
    first = next(i for i, r in enumerate(recs) if r['event'] == 'nets')
    assert max(gaps[first:] or [0]) <= 0.5 + 0.6, gaps
    assert not os.path.exists(str(tmp_path / 'p' / 'out.kicad_pcb'))


@needs_board
@pytest.mark.skipif(not os.environ.get('KOPT_GOLDEN_PROJECT'), reason='KOPT_GOLDEN_PROJECT not set')
def test_golden_smoke(tmp_path):
    """Route a handful of unrouted non-zone nets on the golden project with a bounded budget (report only)."""
    from kopt.cli import main
    rep = str(tmp_path / 'rep.json')
    rc = main(['route', os.environ['KOPT_GOLDEN_PROJECT'], '--work', str(tmp_path / 'w'), '--time-limit', '240',
               '--nets', os.environ.get('KOPT_GOLDEN_NETS', '.*(SPI|I2C|UART).*'), '--quiet', '--dry-run',
               '--json-report', rep, '--verify'])
    assert rc == 0
    r = json.loads(Path(rep).read_text())
    print('golden smoke:', r['routed_legal'], '/', r['to_route'], 'verify', r.get('verify'))
