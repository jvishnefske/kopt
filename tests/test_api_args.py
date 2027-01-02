"""API gateway job-arg validation (no KiCad needed): exact flag names only, gateway-controlled flags can't be
reached through argparse abbreviations, path and @file values are confined in both the `--flag value` and the
`--flag=value` form, and kopt.cli parsers refuse abbreviations."""
import argparse
import os
import re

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


def test_confine_roots_and_siblings(gw, tmp_path):
    g, root = gw
    real = os.path.realpath(root)
    assert g.confine(str(root)) == real
    assert g.confine(str(root / 'nets.txt')) == os.path.join(real, 'nets.txt')
    sibling = tmp_path / 'root-old'
    sibling.mkdir()
    for bad in (str(sibling), str(sibling / 'x'), str(root / '..' / 'root-old'), '/etc/passwd'):
        with pytest.raises(HTTPException) as e:
            g.confine(bad)
        assert e.value.status_code == 403, bad


def test_bottom_allow_is_a_list_of_references():
    from kopt.api import bottom_allow_rx
    assert bottom_allow_rx(None) is None
    assert bottom_allow_rx('') is None
    rx = re.compile(bottom_allow_rx('U1|J_PWR1|TP2.1'))
    assert all(rx.fullmatch(r) for r in ('U1', 'J_PWR1', 'TP2.1'))
    assert not any(rx.fullmatch(r) for r in ('U10', 'TP231', 'J', 'U1|J_PWR1'))
    # neither a pattern of the client's own nor an @file reaches the server's regex engine or file system
    for bad in ('U.*', '(a+)+$', '@/etc/passwd', 'U1||U2', 'U1 ', '-x'):
        with pytest.raises(HTTPException) as e:
            bottom_allow_rx(bad)
        assert e.value.status_code == 422, bad
