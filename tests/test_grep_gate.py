"""CI grep gate: no designator-like literals, no board coordinates-as-constants, no absolute /nix/store paths in
kopt/. Board specifics belong in kopt.toml / CLI flags / test data."""
import os
import re
from pathlib import Path

ROOT = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), 'kopt')
# quoted designators like 'U1', "J10", 'R178', 'C12' (2+ letters allowed: 'FB1', 'MH3')
DESIGNATOR = re.compile(r"""['"](?:U|J|R|C|L|D|Q|Y|FB|MH|TP|SW|P|K|F|T|X)\d{1,4}['"]""")
NIX = re.compile(r'/nix/store/')
NETNAME = re.compile(r"""['"](?:DRAM_|DDR_|GND['"]|\+3V3|VCC)""")


def _files():
    for d, _, fs in os.walk(ROOT):
        for f in fs:
            if f.endswith('.py'):
                yield os.path.join(d, f)


def test_no_board_literals():
    bad = []
    for p in _files():
        for i, line in enumerate(Path(p).read_text(encoding='utf-8').splitlines(keepends=True), 1):
            s = line.split('#', 1)[0]
            for rx, why in ((DESIGNATOR, 'designator'), (NIX, 'nix store path'), (NETNAME, 'net name')):
                if rx.search(s):
                    bad.append(f'{os.path.relpath(p, ROOT)}:{i}: {why}: {line.strip()[:100]}')
    assert not bad, '\n'.join(bad)


SCRIPTS = os.path.join(os.path.dirname(ROOT), 'scripts')
HOME = re.compile(r'/hom[e]/')
REX_PCB = re.compile(r'rex\.kicad_pcb')


def test_scripts_no_board_paths():
    """scripts/*.py: no absolute home paths and no board file named after one project (use the live board's stem)."""
    bad = []
    for f in sorted(os.listdir(SCRIPTS)):
        if not f.endswith('.py'):
            continue
        p = os.path.join(SCRIPTS, f)
        for i, line in enumerate(Path(p).read_text(encoding='utf-8').splitlines(keepends=True), 1):
            for rx, why in ((HOME, 'home path'), (REX_PCB, 'rex.kicad_pcb'), (NIX, 'nix store path')):
                if rx.search(line):
                    bad.append(f'scripts/{f}:{i}: {why}: {line.strip()[:100]}')
    assert not bad, '\n'.join(bad)


# ---------------------------------------------------------------- machine paths and private data, whole tree
# Every tracked source / doc tree. The patterns are written so that they do not match themselves.
REPO = os.path.dirname(ROOT)
SCAN = ['rust', 'plugins', 'scripts', 'bin', 'docs', 'kopt', 'tests', 'rules', 'examples', 'corpus', 'corpus-gen',
        '.github', 'README.md', 'CHANGELOG.md', 'flake.nix', 'pytest.ini']
SKIP_DIRS = {'target', '__pycache__', '.pytest_cache', 'cache', 'dist', 'node_modules'}
TEXT = {'.rs', '.py', '.sh', '.md', '.toml', '.json', '.yml', '.yaml', '.nix', '.txt', '.csv', '.ini', ''}
MACHINE = [
    (re.compile(r'/hom[e]/'), 'home path'),
    (re.compile(r'(?:~|\$HOME)/sr[c]/'), 'home-relative checkout path'),
    (re.compile(r'/nix/stor[e]/([a-z0-9]{32})'), 'nix store hash'),
    (re.compile(r'jvishnefsk[e]@|[A-Za-z0-9._%+-]+@gmai[l]\.com'), 'email address'),
]


def _tree_files():
    for top in SCAN:
        p = os.path.join(REPO, top)
        if os.path.isfile(p):
            yield p
            continue
        for d, ds, fs in os.walk(p):
            ds[:] = [x for x in ds if x not in SKIP_DIRS]
            for f in fs:
                if os.path.splitext(f)[1] in TEXT:
                    yield os.path.join(d, f)


def test_tree_has_no_machine_paths_or_emails():
    bad = []
    for p in _tree_files():
        try:
            lines = Path(p).read_text(encoding='utf-8').splitlines(keepends=True)
        except UnicodeDecodeError:
            continue
        for i, line in enumerate(lines, 1):
            for rx, why in MACHINE:
                for m in rx.finditer(line):
                    # placeholder store paths in tests ("/nix/store/aaaa...-kicad") are not machine paths
                    if m.groups() and len(set(m.group(1))) == 1:
                        continue
                    bad.append(f'{os.path.relpath(p, REPO)}:{i}: {why}: {line.strip()[:120]}')
    assert not bad, '\n'.join(bad)


def test_machine_patterns_catch_examples():
    home = '/' + 'home/someone/x'
    store = '/nix/' + 'store/' + 'x49jvy69a7xpyan4s6pxyy67dnr9c86c-python3'
    mail = 'someone' + '@' + 'gmai' + 'l.com'
    for s in (home, store, mail, '~' + '/src/kopt'):
        assert any(rx.search(s) for rx, _ in MACHINE), s
    assert not MACHINE[2][0].search('/nix/' + 'store/' + 'a' * 31)
