"""Step-6 crash (docs/design/DESIGN-AUTOROUTER.md section 13, E11): `pcbnew.LoadBoard('x.kicad_pcb.new')` returns None (KiCad
picks the reader by file extension), and `ZONE_FILLER(None)` then segfaults the process. The loader must refuse
such a path, and the zone fill / unrouted helpers must raise on a None board instead of crashing."""
import os
import shutil
import subprocess
import sys

import pytest

from conftest import needs_board

pytestmark = needs_board

HERE = os.path.dirname(os.path.abspath(__file__))


def _board(tmp_path):
    from test_route_general import _make
    pro, _ = _make(tmp_path / 'p')
    return os.path.splitext(str(pro))[0] + '.kicad_pcb'


def test_load_board_refuses_non_kicad_pcb_name(tmp_path):
    from kopt.project import load_board
    pcb = _board(tmp_path)
    bad = pcb + '.new'
    shutil.copy(pcb, bad)
    assert load_board(pcb) is not None
    with pytest.raises(ValueError):
        load_board(bad)


def test_unrouted_on_dot_new_board_raises_not_segfaults(tmp_path):
    pcb = _board(tmp_path)
    bad = pcb + '.new'
    shutil.copy(pcb, bad)
    script = os.path.join(os.path.dirname(HERE), 'scripts', 'kicad_unrouted.py')
    p = subprocess.run([sys.executable, script, bad, str(tmp_path / 'per.json')], capture_output=True, text=True)
    assert p.returncode not in (-11, 139), 'segfault on a .kicad_pcb.new board'
    assert p.returncode != 0 and 'kicad_pcb' in (p.stderr + p.stdout)
    from kopt import connectivity as C
    with pytest.raises(ValueError):
        C.unrouted(None, None, fill=True)
