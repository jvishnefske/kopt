"""Rust engine end to end (skipped when the kopt-rs binary is not built): model export -> kopt-rs -> apply,
checked with KiCad connectivity + kopt verify (DRC)."""
import json

import pytest

from conftest import needs_board
from pathlib import Path

pytestmark = needs_board


def _bin():
    try:
        from kopt.rs_bridge import binary
        return binary()
    except SystemExit:
        return None


needs_rs = pytest.mark.skipif(_bin() is None, reason='kopt-rs not built (cd rust && cargo build --release)')


@needs_rs
def test_rust_route_synthetic_clean(tmp_path):
    from test_route_general import _make
    from kopt import rs_bridge, verify as V
    pro, _ = _make(tmp_path / 'p')
    ws = rs_bridge.run('route', pro, str(tmp_path / 'w'), ['--time-limit', '60', '--quiet'], out=str(tmp_path / 'out.kicad_pcb'))
    rep = V.verify(ws, str(tmp_path / 'out.kicad_pcb'), {}, gates=['drc', 'unrouted'], erc=False, parity=False)
    assert rep['gates'] == {'drc': True, 'unrouted': True}, rep['drc']['histogram']
    best = json.loads(Path(tmp_path / 'w' / 'rs' / 'best.json').read_text())
    assert best['metrics']['unrouted'] == 0


@needs_rs
def test_rust_explode_synthetic_fits_and_connects(tmp_path):
    import place_fixture
    from kopt import rs_bridge, verify as V
    pro, _ = place_fixture.make(str(tmp_path / 'p'), n_ic=2, per_ic=5, outline=(0, 0, 40, 30))
    ws = rs_bridge.run('explode', pro, str(tmp_path / 'w'), ['--time-limit', '120', '--stages', '8', '--quiet'],
                       out=str(tmp_path / 'out.kicad_pcb'))
    best = json.loads(Path(tmp_path / 'w' / 'rs' / 'best.json').read_text())
    assert best['metrics']['unrouted'] == 0 and best['metrics']['outside'] == 0
    rep = V.verify(ws, str(tmp_path / 'out.kicad_pcb'), {}, gates=['drc', 'unrouted', 'overlaps'], erc=False, parity=False)
    assert all(rep['gates'].values()), (rep['gates'], rep['drc']['histogram'])
