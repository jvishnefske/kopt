"""The Python route / place / run commands announce their deprecation in favour of the Rust `kopt`."""
from kopt import cli


def test_route_place_run_are_deprecated():
    assert set(cli.DEPRECATED) == {'route', 'place', 'run'}
    for cmd, note in cli.DEPRECATED.items():
        assert 'DEPRECATED' in note and 'Rust `kopt`' in note and cmd in note
