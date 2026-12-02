"""Project-side configuration (kopt.toml). Everything board-specific lives here or on the CLI, never in code.

DEPRECATED: the schema of kopt.toml is defined by the Rust `kopt` (rust/src/config.rs; `kopt config --schema`,
`kopt config check FILE`). This reader stays only for the Python-only keys of the legacy package (edge_footprints,
edges, side, bus, length_groups, placement). Semantics follow the Rust schema: patterns are full-match (net_match),
a pattern may be a list (OR-ed), and `@file` paths are relative to the config file's directory.
"""
import os
import re
import tomllib

DEFAULTS = {
    'rules': {
        # KiCad 10 with a project file: net-class clearance/width win over custom DRC clearance rules
        # ("netclass"); "max" takes the max of both (stricter), useful for other KiCad versions.
        'dru_clearance': 'netclass',
        'region': [],          # [{name, nets (regex), footprints (regex) | rect [x0,y0,x1,y1], width, clearance, layers}]
    },
    'edge_footprints': {},     # lib-id regex -> {mate: "+x"|"-x"|"+y"|"-y"|deg, face: mm from origin, tol: [lo, hi]}
    'side': {},                # {rule: "top-only"|"any", bottom_allow: regex}
    'bus': {},                 # name -> bus group spec (see kopt.route.bus_lattice)
    'length_groups': {},       # name -> {nets: regex, ref: net regex|None, tol_mm: float, a: ref, b: ref}
    'placement': {},
    'route': {},
    'rank': {},
}


def _merge(a, b):
    out = dict(a)
    for k, v in b.items():
        if isinstance(v, dict) and isinstance(out.get(k), dict):
            out[k] = _merge(out[k], v)
        else:
            out[k] = v
    return out


def load(path=None, project_dir=None):
    """Load kopt.toml: explicit path, else <project_dir>/kopt.toml, else defaults only."""
    cfg = {}
    p = path or (os.path.join(project_dir, 'kopt.toml') if project_dir else None)
    if p and os.path.exists(p):
        with open(p, 'rb') as f:
            cfg = tomllib.load(f)
        cfg['_path'] = os.path.abspath(p)
        _resolve_files(cfg, os.path.dirname(os.path.abspath(p)))
    elif path:
        raise SystemExit(f'config not found: {path}')
    return _merge(DEFAULTS, cfg)


def _resolve_files(node, base):
    """`@rel/path` patterns -> `@<config dir>/rel/path` (the Rust semantics)."""
    if isinstance(node, dict):
        for k, v in node.items():
            if isinstance(v, str) and v.startswith('@') and not os.path.isabs(v[1:]):
                node[k] = '@' + os.path.join(base, v[1:])
            else:
                _resolve_files(v, base)
    elif isinstance(node, list):
        for v in node:
            _resolve_files(v, base)


def rx(pattern):
    """Compile a user regex; '@file' loads one regex/name per line (OR-ed)."""
    if pattern is None:
        return None
    if isinstance(pattern, (list, tuple)):
        return re.compile('|'.join(f'(?:{p})' for p in pattern))
    if pattern.startswith('@'):
        with open(pattern[1:]) as f:
            pats = [l.strip() for l in f if l.strip() and not l.startswith('#')]
        return re.compile('|'.join(f'(?:{p})' for p in pats))
    return re.compile(pattern)


def short_net(name):
    """Hierarchical net name -> last path component ('/sheet/NET' -> 'NET')."""
    return name.split('/')[-1]


def net_match(r, name):
    """Match a regex against the full net name or its short form (fullmatch on either)."""
    return bool(r.fullmatch(name) or r.fullmatch(short_net(name)))
