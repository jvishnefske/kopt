"""Synthetic two-BGA bus board for the bus router tests."""
import synth
from pathlib import Path

BGA = 'Package_BGA:BGA-121_9.0x9.0mm_Layout11x11_P0.8mm_Ball0.4mm_Pad0.35mm_NSMD'
CFG = '''
[bus.b]
netclass = "BUS"
ends = ["U1", "U2"]
layers = ["F.Cu", "In1.Cu", "In2.Cu"]
gap_layers = ["F.Cu", "In1.Cu", "In2.Cu"]
field_margin = [1.0, 1.0]
max_vias = 2
window = 3.0

[length_groups.data]
nets = "BUS_D[0-9]+"
tol_mm = 0.1
a = "U1"
b = "U2"
'''


def make(d, gap=20.0):
    parts = [('U1', BGA, 20, 12, 0, 'F'), ('U2', BGA, 20, 12 + gap, 0, 'F')]
    nets = {}
    for c in range(2, 11):
        nets[f'BUS_D{c}'] = [('U1', f'L{c}'), ('U2', f'A{c}')]
    nets['BUS_CLK_P'] = [('U1', 'K6'), ('U2', 'B6')]
    nets['BUS_CLK_N'] = [('U1', 'K7'), ('U2', 'B7')]
    classes = {'BUS': {'clearance': 0.1, 'track_width': 0.1, 'via_diameter': 0.4, 'via_drill': 0.2,
                       'diff_pair_width': 0.1, 'diff_pair_gap': 0.15, 'patterns': ['BUS_*']}}
    pro, pcb = synth.make_project(d, 'bus', (5, 2, 35, 22 + gap), parts, nets, classes, layers=4)
    Path(d + '/kopt.toml').write_text(CFG)
    return pro, pcb
