"""kopt route: net selection + dispatch to the general router (default) or the bus lattice router (--bus)."""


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
    from ..ctx import Ctx
    if a.bus:
        from . import bus_cmd
        return bus_cmd.run(a, Ctx(a, 'route'))
    from . import general
    return general.run(a, Ctx(a, 'route'))
