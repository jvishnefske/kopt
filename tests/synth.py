"""Synthetic test boards built with pcbnew + stock footprints (board env). No board-specific data in kopt/;
tests build their own boards here.

make_project(dir, name, outline, parts, nets, classes, layers) writes <dir>/<name>.kicad_pro + .kicad_pcb.
  parts : [(ref, 'Lib:Footprint', x, y, rot, side)]
  nets  : {net: [(ref, pad), ...]}
  classes: {name: {clearance, track_width, via_diameter, via_drill, diff_pair_gap, diff_pair_width, patterns:[..]}}
"""
import json
import os

import pcbnew
from pathlib import Path

FP_DIR = os.environ.get('KICAD10_FOOTPRINT_DIR', '')
MM = pcbnew.FromMM

DEFAULT_CLASS = {'name': 'Default', 'clearance': 0.2, 'track_width': 0.2, 'via_diameter': 0.6, 'via_drill': 0.3,
                 'diff_pair_gap': 0.2, 'diff_pair_width': 0.2, 'diff_pair_via_gap': 0.25, 'microvia_diameter': 0.3,
                 'microvia_drill': 0.1, 'wire_width': 6, 'bus_width': 12, 'line_style': 0,
                 'pcb_color': 'rgba(0, 0, 0, 0.000)', 'schematic_color': 'rgba(0, 0, 0, 0.000)', 'priority': 2147483647,
                 'tuning_profile': ''}

RULES = {'allow_blind_buried_vias': False, 'allow_microvias': False, 'max_error': 0.005, 'min_clearance': 0.0,
         'min_connection': 0.0, 'min_copper_edge_clearance': 0.3, 'min_hole_clearance': 0.25, 'min_hole_to_hole': 0.25,
         'min_microvia_diameter': 0.2, 'min_microvia_drill': 0.1, 'min_silk_clearance': 0.0, 'min_through_hole_diameter': 0.2,
         'min_track_width': 0.1, 'min_via_annular_width': 0.1, 'min_via_diameter': 0.4, 'solder_mask_to_copper_clearance': 0.0,
         'use_height_for_length_calcs': True}


def write_pro(path, name, classes=None, rules=None):
    cls = [dict(DEFAULT_CLASS)]
    pats = []
    for cname, c in (classes or {}).items():
        if cname == 'Default':
            cls[0].update({k: v for k, v in c.items() if k != 'patterns'})
            continue
        d = dict(DEFAULT_CLASS); d.update({k: v for k, v in c.items() if k != 'patterns'}); d['name'] = cname
        d['priority'] = len(cls)
        cls.append(d)
        for p in c.get('patterns', []):
            pats.append({'netclass': cname, 'pattern': p})
    r = dict(RULES); r.update(rules or {})
    pro = {'board': {'design_settings': {'rules': r, 'defaults': {}, 'track_widths': [], 'via_dimensions': []}},
           'net_settings': {'classes': cls, 'meta': {'version': 4}, 'netclass_patterns': pats, 'net_colors': None,
                            'netclass_assignments': None},
           'meta': {'filename': name + '.kicad_pro', 'version': 3}}
    with open(path, 'w') as f:
        json.dump(pro, f, indent=2)


def load_fp(libid):
    lib, name = libid.split(':')
    f = pcbnew.FootprintLoad(os.path.join(FP_DIR, lib + '.pretty'), name)
    if f is None:
        raise KeyError(libid)
    f.SetFPID(pcbnew.LIB_ID(lib, name))
    return f


def make_project(d, name='syn', outline=(0, 0, 40, 30), parts=(), nets=None, classes=None, layers=2, rules=None,
                 dru=None, tracks=(), vias=()):
    os.makedirs(d, exist_ok=True)
    pro = os.path.join(d, name + '.kicad_pro')
    pcb = os.path.join(d, name + '.kicad_pcb')
    write_pro(pro, name, classes, rules)
    if dru:
        Path(os.path.join(d, name + '.kicad_dru')).write_text(dru)
    b = pcbnew.NewBoard(pcb)
    b.SetCopperLayerCount(layers)
    x0, y0, x1, y1 = outline
    s = pcbnew.PCB_SHAPE(b); s.SetShape(pcbnew.SHAPE_T_RECT)
    s.SetStart(pcbnew.VECTOR2I(MM(x0), MM(y0))); s.SetEnd(pcbnew.VECTOR2I(MM(x1), MM(y1)))
    s.SetLayer(pcbnew.Edge_Cuts); s.SetWidth(MM(0.05)); b.Add(s)
    fps = {}
    for ref, libid, x, y, rot, side in parts:
        f = load_fp(libid)
        f.SetReference(ref)
        b.Add(f)
        f.SetPosition(pcbnew.VECTOR2I(MM(x), MM(y)))
        f.SetOrientationDegrees(rot)
        if side == 'B':
            f.Flip(f.GetPosition(), pcbnew.FLIP_DIRECTION_TOP_BOTTOM)
        fps[ref] = f
    netobj = {}
    for n, pins in (nets or {}).items():
        ni = pcbnew.NETINFO_ITEM(b, n)
        b.Add(ni)
        netobj[n] = ni
        for ref, pad in pins:
            for p in fps[ref].Pads():
                if p.GetNumber() == str(pad):
                    p.SetNet(ni)
    ids = {b.GetStandardLayerName(l): l for l in b.GetEnabledLayers().CuStack()}
    for n, l, a, bb, w in tracks:
        t = pcbnew.PCB_TRACK(b); t.SetStart(pcbnew.VECTOR2I(MM(a[0]), MM(a[1]))); t.SetEnd(pcbnew.VECTOR2I(MM(bb[0]), MM(bb[1])))
        t.SetWidth(MM(w)); t.SetLayer(ids[l]); t.SetNet(netobj[n]); b.Add(t)
    for n, xy, dia, drill in vias:
        v = pcbnew.PCB_VIA(b); v.SetPosition(pcbnew.VECTOR2I(MM(xy[0]), MM(xy[1]))); v.SetWidth(MM(dia)); v.SetDrill(MM(drill))
        v.SetNet(netobj[n]); b.Add(v)
    pcbnew.SaveBoard(pcb, b, True)
    write_pro(pro, name, classes, rules)       # SaveBoard may touch the project file; keep ours
    return pro, pcb


def grid_parts(n, libid='Resistor_SMD:R_0603_1608Metric', x0=5, y0=5, dx=4, dy=3, cols=8, prefix='R'):
    return [(f'{prefix}{i + 1}', libid, x0 + dx * (i % cols), y0 + dy * (i // cols), 0, 'F') for i in range(n)]
