"""KiCad-free checks of kopt.route.selection.select_nets and kopt.ctx.frozen_by_copper on small hand-built models."""
from types import SimpleNamespace

from kopt.ctx import frozen_by_copper
from kopt.route.selection import select_nets


def pad(net, x, y, layers=('F.Cu',)):
    return {'net': net, 'x': x, 'y': y, 'w': 1.0, 'h': 1.0, 'layers': list(layers)}


def model():
    return {
        'footprints': [
            {'ref': 'U1', 'pads': [pad('D0', 0, 0), pad('GND', 2, 0), pad('CLK', 4, 0), pad('', 6, 0)]},
            {'ref': 'U2', 'pads': [pad('D0', 0, 10), pad('GND', 2, 10), pad('VCC', 4, 10, ('B.Cu',))]},
            {'ref': 'C1', 'pads': [pad('VCC', 20, 20), pad('CLK', 22, 20)]},
        ],
        'tracks': [{'net': 'D0', 'a': [0, 0], 'b': [0, 5], 'layer': 'F.Cu'},
                   {'net': 'CLK', 'a': [22, 20], 'b': [22, 25], 'layer': 'B.Cu'}],
        'vias': [{'net': 'VCC', 'x': 4, 'y': 10}],
        'zones': [{'net': 'GND'}, {'net': ''}],
        'nets': {'D0': {'class': 'Default'}, 'GND': {'class': 'Power'}, 'CLK': {'class': 'Default'},
                 'VCC': {'class': 'Power'}, 'NC': {'class': 'Default'}},
    }


def opts(**kw):
    base = {'nets': None, 'skip_nets': None, 'netclass': None, 'include_zone_nets': False}
    base.update(kw)
    return SimpleNamespace(**base)


def test_select_nets_needs_two_pads_and_skips_zone_nets():
    assert select_nets(model(), opts()) == ['CLK', 'D0', 'VCC']


def test_select_nets_include_zone_nets():
    assert select_nets(model(), opts(include_zone_nets=True)) == ['CLK', 'D0', 'GND', 'VCC']


def test_select_nets_pattern_class_and_skip():
    assert select_nets(model(), opts(nets='D.*|CLK')) == ['CLK', 'D0']
    assert select_nets(model(), opts(netclass=['Power'], include_zone_nets=True)) == ['GND', 'VCC']
    assert select_nets(model(), opts(skip_nets='CLK')) == ['D0', 'VCC']


def test_frozen_by_copper_same_layer_track_or_via():
    # U1: D0 track end on its F.Cu pad; U2: VCC via on its B.Cu pad; C1: the CLK track is on B.Cu, the pad on F.Cu
    assert frozen_by_copper(model()) == {'U1', 'U2'}


def test_frozen_by_copper_nothing_routed():
    m = model()
    m['tracks'] = []
    m['vias'] = []
    assert frozen_by_copper(m) == set()
