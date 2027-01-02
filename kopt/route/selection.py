"""Which nets a route run takes, and which of their existing copper it may rip. Kept out of kopt.route.cmd so
that kopt.route.general, which kopt.route.cmd imports, does not import kopt.route.cmd back."""


def select_nets(model, a, cfg=None):
    """Nets chosen by --nets/--netclass/--skip-nets. Nets owning a copper zone are skipped unless
    --include-zone-nets (zone fill connects them). Only nets with >= 2 pads."""
    from ..config import rx, net_match
    pads = {}
    for f in model['footprints']:
        for p in f['pads']:
            if p['net']:
                pads[p['net']] = pads.get(p['net'], 0) + 1
    zn = {z['net'] for z in model['zones'] if z['net']}
    r = rx(a.nets) if getattr(a, 'nets', None) else None
    sk = rx(a.skip_nets) if getattr(a, 'skip_nets', None) else None
    cls = set(a.netclass or []) if getattr(a, 'netclass', None) else None
    out = []
    for n, info in model['nets'].items():
        if pads.get(n, 0) < 2:
            continue
        if r is not None and not net_match(r, n):
            continue
        if cls is not None and info['class'] not in cls:
            continue
        if sk is not None and net_match(sk, n):
            continue
        if n in zn and not getattr(a, 'include_zone_nets', False):
            continue
        out.append(n)
    return sorted(out)


def rip_predicate(a, nets):
    """rip(kind, item) for Obstacles: True removes existing copper of a selected net per --rip."""
    nets = set(nets)
    mode = getattr(a, 'rip', 'none') or 'none'
    if mode == 'none':
        return lambda kind, it: False
    if mode == 'existing':
        return lambda kind, it: it['net'] in nets and not it.get('locked')
    if mode.startswith('area:'):
        x0, y0, x1, y1 = map(float, mode[5:].split(','))
        def inside(p):
            return x0 <= p[0] <= x1 and y0 <= p[1] <= y1
        def f(kind, it):
            if it['net'] not in nets or it.get('locked'):
                return False
            if kind == 'via':
                return inside((it['x'], it['y']))
            return inside(it['a']) and inside(it['b'])
        return f
    raise SystemExit(f'--rip: unknown mode {mode}')
