"""API gateway job-arg validation (no KiCad needed): exact flag names only, gateway-controlled flags can't be
reached through argparse abbreviations, path and @file values are confined in both the `--flag value` and the
`--flag=value` form, and kopt.cli parsers refuse abbreviations."""
import argparse

import pytest

fastapi = pytest.importorskip('fastapi')
from fastapi import HTTPException  # noqa: E402

from kopt.api import Gateway  # noqa: E402


@pytest.fixture
def gw(tmp_path):
    root = tmp_path / 'root'
    root.mkdir()
    (root / 'nets.txt').write_text('GND\n')
    return Gateway([str(root)], str(tmp_path / 'jobs')), root


def status(gw, args):
    try:
        gw.check_args(args)
    except HTTPException as e:
        return e.status_code
    return 200


@pytest.mark.parametrize('args', [['--work', '/tmp/x'], ['--out=/tmp/x'], ['--json-report', '/tmp/r']])
def test_forbidden_exact(gw, args):
    assert status(gw[0], args) == 403


@pytest.mark.parametrize('args', [['--wor', '/tmp/x'], ['--ou=/tmp/x'], ['--json', '/tmp/r'], ['--in-pl'],
                                  ['--conf', '/etc/hosts'], ['--boa=/etc/passwd']])
def test_abbreviations_rejected(gw, args):
    assert status(gw[0], args) == 422


def test_path_and_atfile_confined(gw):
    g, root = gw
    assert status(g, ['--config', '/etc/hosts']) == 403
    assert status(g, ['--config=/etc/hosts']) == 403
    assert status(g, ['--nets', '@/etc/passwd']) == 403
    assert status(g, ['--nets=@/etc/passwd']) == 403
    ok = g.check_args(['--nets=@' + str(root / 'nets.txt'), '--seed', '3'])
    assert ok[0] == '--nets=@' + str(root / 'nets.txt') and ok[1:] == ['--seed', '3']


def test_cli_parsers_refuse_abbreviations():
    import kopt.cli as cli
    seen = []
    orig = argparse.ArgumentParser.__init__

    def spy(self, *a, **kw):
        seen.append(kw.get('allow_abbrev', True))
        orig(self, *a, **kw)

    argparse.ArgumentParser.__init__ = spy
    try:
        with pytest.raises(SystemExit):
            cli.main(['--help'])
    finally:
        argparse.ArgumentParser.__init__ = orig
    assert seen and not any(seen), 'every kopt.cli parser must set allow_abbrev=False'
