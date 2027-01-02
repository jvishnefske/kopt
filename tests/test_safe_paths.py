"""kopt.safe_paths: command-line paths and programs stay in the allowed directories (no KiCad needed)."""
import os
import sys
import tempfile

import pytest

from kopt import safe_paths as S


@pytest.fixture
def sandbox(tmp_path, monkeypatch):
    """work/ is the only writable root; outside/ is not allowed"""
    work, outside = tmp_path / 'work', tmp_path / 'outside'
    work.mkdir(), outside.mkdir()
    (outside / 'secret.json').write_text('{}')
    monkeypatch.chdir(work)
    monkeypatch.setattr(tempfile, 'gettempdir', lambda: str(work))
    monkeypatch.delenv(S.ROOTS_ENV, raising=False)
    return tmp_path


def test_accepts_the_working_directory_and_resolves(sandbox):
    assert S.checked_path('a/../b.json') == str(sandbox / 'work' / 'b.json')
    assert S.checked_path('.') == str(sandbox / 'work')


def test_accepts_the_checkout_and_its_siblings(sandbox):
    assert S.checked_path(os.path.join(S.CHECKOUT, 'kopt', 'model.py')).endswith('model.py')
    assert S.checked_path(os.path.join(os.path.dirname(S.CHECKOUT), 'board', 'x.kicad_pcb')).endswith('x.kicad_pcb')


def test_refuses_outside_dotdot_and_symlink(sandbox):
    (sandbox / 'work' / 'link').symlink_to(sandbox / 'outside')
    for p in (sandbox / 'outside' / 'secret.json', '../outside/secret.json', 'link/secret.json', '/etc/passwd', '/'):
        with pytest.raises(SystemExit, match='outside the allowed'):
            S.checked_path(p)


def test_refuses_a_sibling_that_shares_the_root_as_a_prefix(sandbox):
    with pytest.raises(SystemExit, match='outside the allowed'):
        S.checked_path(sandbox / 'work-old' / 'x')


def test_environment_adds_roots(sandbox, monkeypatch):
    monkeypatch.setenv(S.ROOTS_ENV, os.pathsep.join(['', str(sandbox / 'outside')]))
    assert S.checked_path(sandbox / 'outside' / 'secret.json') == str(sandbox / 'outside' / 'secret.json')


def test_filesystem_root_is_never_an_allowed_root(sandbox, monkeypatch):
    monkeypatch.setenv(S.ROOTS_ENV, '/')
    with pytest.raises(SystemExit, match='outside the allowed'):
        S.checked_path('/etc/passwd')


def test_nix_develop_tmpdir_allows_its_parent(sandbox, monkeypatch):
    monkeypatch.setattr(tempfile, 'gettempdir', lambda: str(sandbox / 'outside' / 'nix-shell.Ab12'))
    assert S.checked_path(sandbox / 'outside' / 'x') == str(sandbox / 'outside' / 'x')


def test_program_from_path_or_root(sandbox, monkeypatch):
    exe = os.path.basename(sys.executable)
    monkeypatch.setenv('PATH', os.path.dirname(sys.executable))
    assert S.checked_program(exe) == os.path.abspath(sys.executable)
    own = sandbox / 'work' / 'kicad-cli'
    own.write_text('#!/bin/sh\n')
    own.chmod(0o755)
    assert S.checked_program(str(own)) == str(own)


def test_program_refusals(sandbox, monkeypatch):
    bad = sandbox / 'outside' / 'evil'
    bad.write_text('#!/bin/sh\n')
    bad.chmod(0o755)
    monkeypatch.setenv('PATH', str(sandbox / 'work'))
    with pytest.raises(SystemExit, match='outside the allowed'):
        S.checked_program(str(bad))
    for p in ('--version', 'no-such-program'):
        with pytest.raises(SystemExit, match='no such program'):
            S.checked_program(p)


def test_pipeline_stage_takes_tuning_options_only(sandbox, monkeypatch):
    monkeypatch.syspath_prepend(os.path.join(S.CHECKOUT, 'scripts'))
    from pipeline import stage_flags
    assert stage_flags(' --seed 0 --offset -1.5 --rip blockers ') == ['--seed', '0', '--offset', '-1.5', '--rip', 'blockers']
    inside = str(sandbox / 'work' / 'guide.json')
    assert stage_flags(f'--guide {inside}') == ['--guide', inside]
    for bad in ('--out x', '--work=x', '--seed 0 -x', '--guide /etc/passwd'):
        with pytest.raises(SystemExit):
            stage_flags(bad)


def test_seconds_become_plain_digits():
    assert S.checked_seconds(60.0) == '60.0'
    assert S.checked_seconds('1.5') == '1.5'


@pytest.mark.parametrize('bad', ['--out', '', 0, -1, 0.0001, float('nan'), float('inf')])
def test_seconds_refusals(bad):
    with pytest.raises(SystemExit, match='positive number of seconds'):
        S.checked_seconds(bad)
