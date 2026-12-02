"""Pure-python core: geometry, rule resolution (KiCad 10 precedence), lattice spacing tables, rank."""
import math

from kopt import geom, rank
from kopt.rules import Rules, parse_dru, via_restrictions, lattice_tables


def test_segseg_and_merge():
    assert geom.segseg((0, 0), (1, 0), (0, 1), (1, 1)) == 1.0
    assert geom.segseg((0, 0), (2, 2), (0, 2), (2, 0)) == 0.0
    assert abs(geom.pseg((1, 1), (0, 0), (2, 0)) - 1) < 1e-12
    assert geom.merge_collinear([(0, 0), (1, 0), (2, 0), (2, 1), (2, 2)]) == [(0, 0), (2, 0), (2, 2)]
    # a reversal is not merged
    assert geom.merge_collinear([(0, 0), (2, 0), (1, 0)]) == [(0, 0), (2, 0), (1, 0)]
    assert geom.bends([(0, 0), (1, 0), (2, 1), (2, 3)]) == 2
    assert geom.snap(0.1 + 0.2) == 0.3


def test_path45_and_offset():
    p = geom.path45((0, 0), (3, 1))
    assert p == [(0, 0), (1.0, 1.0), (3, 1)]
    o = geom.offset_polyline([(0, 0), (1, 0), (2, 1)], 0.1)
    assert abs(o[0][1] - 0.1) < 1e-12


def model(classes=None, nets=None, dru=''):
    return {'rules': {'copper_edge': 0.3, 'hole_clearance': 0.2, 'hole_to_hole': 0.1, 'min_clearance': 0.0,
                      'min_track': 0.05, 'min_via_d': 0.35, 'min_drill': 0.15},
            'netclasses': classes or {'Default': {'clearance': 0.085, 'track': 0.254, 'via_d': 0.889, 'via_drill': 0.635},
                                      'FAST': {'clearance': 0.09, 'track': 0.1, 'via_d': 0.4, 'via_drill': 0.2}},
            'nets': nets or {'A': {'class': 'FAST'}, 'B': {'class': 'Default'}, 'C': {'class': 'FAST'}},
            'dru': parse_dru(dru), 'footprints': []}


DRU = """(version 1)
# comment
(rule "through only"
  (condition "A.Type == 'Via' && A.Via_Type != 'Through'")
  (constraint disallow via))
(rule "wide"
  (condition "A.NetClass == 'FAST'")
  (constraint clearance (min 0.3mm)))
"""


def test_rules_netclass_precedence_kicad10():
    r = Rules(model(dru=DRU))
    # KiCad 10: net class clearance wins over the custom clearance rule
    assert r.clearance('A', 'C') == 0.09
    assert r.clearance('A', 'B') == 0.09          # max of both classes
    assert r.width('A') == 0.1 and r.via('A') == (0.4, 0.2)
    assert r.via_types == ['through']
    assert r.summary()['custom_clearance_rules'][0]['effective'] is False
    r2 = Rules(model(dru=DRU), {'rules': {'dru_clearance': 'max'}})
    assert r2.clearance('A', 'C') == 0.3


def test_board_minimums_apply():
    m = model(classes={'Default': {'clearance': 0.05, 'track': 0.03, 'via_d': 0.2, 'via_drill': 0.1}}, nets={'A': {'class': 'Default'}})
    m['rules']['min_clearance'] = 0.1
    r = Rules(m)
    assert r.clearance('A', 'A') == 0.1 and r.width('A') == 0.05 and r.via('A') == (0.35, 0.15)


def test_via_restrictions_variants():
    assert via_restrictions(parse_dru('(version 1)(rule x (constraint disallow micro_via))')) == ['blind', 'buried', 'through']
    assert via_restrictions(parse_dru("(version 1)(rule x (condition \"A.Via_Type == 'Micro'\") (constraint disallow via))")) == ['blind', 'buried', 'through']


def test_region_width():
    r = Rules(model(), {'rules': {'region': [{'name': 'f', 'rect': [0, 0, 10, 10], 'nets': 'A', 'width': 0.076}]}})
    assert r.width_at('A', 5, 5) == 0.076 and r.width_at('A', 11, 5) == 0.1 and r.width_at('C', 5, 5) == 0.1


def test_lattice_tables_reproduce_bus_rules():
    """The hand-derived tools/bus tables (0.1 lattice, 0.1 track, 0.09 clr, 0.35/0.15 via, hole clr 0.2,
    h2h 0.1) must come out of the rule computation."""
    t = lattice_tables(0.1, 0.1, 0.1, 0.1, 0.09, 0.35, 0.15, 0.2, 0.1)
    assert t['tt'] == 2
    assert t['t45'] == 3
    assert [t['vt'][k] for k in range(4)] == [4, 4, 3, 2] and 4 not in t['vt']
    assert [t['vv'][k] for k in range(5)] == [5, 5, 5, 4, 3] and 5 not in t['vv']


def test_lattice_tables_scale_with_rules():
    t = lattice_tables(0.1, 0.1, 0.2, 0.2, 0.2, 0.6, 0.3, 0.25, 0.25)
    assert t['tt'] == 4 and t['t45'] == 6
    assert t['vt'][0] >= math.ceil((0.3 + 0.1 + 0.2) / 0.1 - 1e-9)


def test_rank_order_and_verdict():
    a = {'unrouted': 0, 'drc': 2, 'vias': 10}
    b = {'unrouted': 0, 'drc': 1, 'vias': 50}
    assert rank.better(b, a)
    assert rank.cmp(a, a) == 0
    assert rank.better(a, b, 'vias,drc')
    assert rank.key({'parallel': 0.5}, '-parallel') == (-0.5,)
    assert rank.worse_on({'drc': 3}, {'drc': 1}, ['drc']) == ['drc']
    assert rank.target_met({'unrouted': 0, 'drc': 0}, rank.parse_target('unrouted=0,drc=0'))
    t = rank.table([('A', a), ('B', b)])
    assert 'verdict: B wins on drc' in t
