"""kopt route: net selection + dispatch to the general router (default) or the bus lattice router (--bus)."""
import re


def add_args(p):
    g = p.add_argument_group('net selection')
    g.add_argument('--nets', help='regex on net names (full or short name)')
    g.add_argument('--netclass', action='append', help='route nets of this class (repeatable)')
    g.add_argument('--skip-nets', help='regex of nets never routed')
    g.add_argument('--rip', default='none', help='existing copper of selected nets: existing (rip all) | none | area:x0,y0,x1,y1')
    g.add_argument('--layers', help='allowed layers, comma (canonical names, e.g. F.Cu,B.Cu)')
    g.add_argument('--include-zone-nets', action='store_true', help='also route nets that own a copper zone')
    r = p.add_argument_group('general router')
    r.add_argument('--pitch', type=float, help='grid pitch mm (default: smallest (track+clearance)/2 of the selection)')
    r.add_argument('--via-cost', type=float, default=10.0, help='via cost in grid steps')
    r.add_argument('--layer-dirs', help='per-layer preferred direction, e.g. F.Cu=h,B.Cu=v (h|v|any)')
    r.add_argument('--iterations', type=int, default=60, help='max PathFinder iterations')
    r.add_argument('--pres-fac', type=float, default=0.5); r.add_argument('--pres-growth', type=float, default=1.6)
    r.add_argument('--hist-fac', type=float, default=1.0)
    r.add_argument('--bend-cost', type=float, default=0.3, help='extra cost per direction change (grid steps)')
    r.add_argument('--verify', action='store_true', help='run DRC on the best result (staged copy) and report it')
    b = p.add_argument_group('bus router')
    b.add_argument('--bus', help='bus group name from [bus.NAME] in kopt.toml')
    b.add_argument('--tune', action='store_true', help='add meanders for length groups after the geometry stage')
    b.add_argument('--strategy', default='incremental+lns', help='incremental | joint | incremental+lns')
    b.add_argument('--window', type=float, help='LNS window width mm')
    c = p.add_argument_group('concessions')
    c.add_argument('--max-vias', type=int, help='max vias per net')
    c.add_argument('--allow-layer', action='append', help='extra layer allowed (repeatable)')
    c.add_argument('--relax-escape', action='store_true')
    p.add_argument('--diagnose', action='store_true', help='report blocking sets / assumption cores per unrouted net')


def run(a):
    from ..cli import Ctx
    if a.bus:
        from . import bus_cmd
        return bus_cmd.run(a, Ctx(a, 'route'))
    from . import general
    return general.run(a, Ctx(a, 'route'))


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
