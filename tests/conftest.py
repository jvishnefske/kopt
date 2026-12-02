import os
import sys
import shutil
import subprocess

import pytest

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.dirname(HERE))
sys.path.insert(0, HERE)


def has_pcbnew():
    try:
        import pcbnew  # noqa
        return True
    except Exception:
        return False


def has_ortools():
    try:
        import ortools  # noqa
        return True
    except Exception:
        return False


needs_board = pytest.mark.skipif(not has_pcbnew(), reason='board env (pcbnew) required')
needs_solver = pytest.mark.skipif(not has_ortools(), reason='solver env (ortools) required')
needs_worker = pytest.mark.skipif(not os.environ.get('KOPT_SOLVER_PY'), reason='KOPT_SOLVER_PY required')


@pytest.fixture(autouse=True, scope='session')
def _telemetry_store(tmp_path_factory):
    """Tests never write to the user's trial store."""
    os.environ['KOPT_TELEMETRY'] = str(tmp_path_factory.mktemp('telemetry'))
    yield
