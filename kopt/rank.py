"""Lexicographic metric ranking. Pure python.

Default order (lesson: the metric choice decides what you get, so rank explicitly and report everything):
    unrouted -> drc -> vias -> skew -> bends -> length -> area
A leading '-' maximises a metric (e.g. '-parallel').
"""
import math

DEFAULT = 'unrouted,drc,vias,skew,bends,length,area'
ALL_METRICS = ['unrouted', 'unrouted_nets', 'drc', 'drc_errors', 'parity', 'vias', 'skew', 'skew_violations', 'bends',
               'length', 'hpwl', 'area', 'overlaps', 'parallel', 'violations', 'edge_fail', 'side_fail', 'moved']


def parse(spec=None):
    spec = spec or DEFAULT
    out = []
    for t in spec.split(','):
        t = t.strip()
        if not t:
            continue
        out.append((t[1:], -1) if t.startswith('-') else (t, 1))
    return out


def _val(m, name):
    v = m.get(name, 0)
    if v is None:
        return math.inf
    return float(v)


def key(metrics, order=None):
    order = parse(order) if isinstance(order, (str, type(None))) else order
    return tuple(round(s * _val(metrics, n), 9) for n, s in order)


def cmp(a, b, order=None):
    """-1 if metrics a rank better than b, 0 tie, 1 worse."""
    ka, kb = key(a, order), key(b, order)
    return (ka > kb) - (ka < kb)


def better(a, b, order=None):
    return cmp(a, b, order) < 0


def worse_on(new, old, names):
    """Metrics in `names` (lower is better unless prefixed '-') where new is worse than old."""
    bad = []
    for n, s in parse(','.join(names) if isinstance(names, (list, tuple)) else names):
        if s * _val(new, n) > s * _val(old, n) + 1e-9:
            bad.append(n)
    return bad


def parse_target(spec):
    """'unrouted=0,drc=0' -> {name: max allowed}"""
    out = {}
    for t in (spec or '').split(','):
        if '=' in t:
            k, v = t.split('=', 1)
            out[k.strip()] = float(v)
    return out


def target_met(metrics, target):
    return bool(target) and all(_val(metrics, k) <= v + 1e-9 for k, v in target.items())


def table(rows, order=None):
    """rows: [(label, metrics)] -> text table with every metric seen, best first + verdict line."""
    order_l = parse(order)
    names = [n for n, _ in order_l]
    for _, m in rows:
        for k in m:
            if k not in names and isinstance(m[k], (int, float)) and not isinstance(m[k], bool):
                names.append(k)
    ranked = sorted(rows, key=lambda r: key(r[1], order_l))
    w = max([len(l) for l, _ in rows] + [5])
    hdr = f"{'':{w}} " + ' '.join(f'{n:>10}' for n in names)
    lines = [hdr]
    for l, m in ranked:
        cells = []
        for n in names:
            v = m.get(n)
            cells.append(f'{"-":>10}' if v is None else (f'{v:>10.3f}' if isinstance(v, float) and not float(v).is_integer() else f'{int(v) if isinstance(v, (int, float)) else v:>10}'))
        lines.append(f'{l:{w}} ' + ' '.join(cells))
    if len(ranked) >= 2:
        a, b = ranked[0], ranked[1]
        c = cmp(a[1], b[1], order_l)
        if c == 0:
            lines.append(f'verdict: tie between {a[0]} and {b[0]} on ({",".join(n for n, _ in order_l)})')
        else:
            ka, kb = key(a[1], order_l), key(b[1], order_l)
            i = next(i for i in range(len(ka)) if ka[i] != kb[i])
            lines.append(f'verdict: {a[0]} wins on {order_l[i][0]} ({a[1].get(order_l[i][0])} vs {b[1].get(order_l[i][0])})')
    return '\n'.join(lines)
