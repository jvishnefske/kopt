#!/usr/bin/env python3
"""Materialise a BoardModel JSON (e.g. a corpus-gen synthetic model) as a KiCad 10 project, so the KiCad truth
scorer can refill / DRC it and the model can be re-extracted. Board env (bin/kpy-rs).

  model_to_board.py MODEL.json OUT_DIR [--name NAME] [--no-fill] [--extract OUT.json] [--compare]

Writes OUT_DIR/NAME.kicad_pcb, NAME.kicad_pro (net classes + the model's design rules; one exact pattern per
net), NAME.kicad_dru (the model's dru_text, when any). Pads are built from the model's own geometry (position,
size, rotation, shape, layers, drill, type), not from a footprint library. Zones are refilled by KiCad unless
--no-fill. --extract re-extracts the written board with kopt.model.extract; --compare prints the differences
between the input model and the re-extracted one (exit 1 on structural differences).
"""
import argparse
import json
import math
import os
import sys

HERE = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, HERE)

import pcbnew  # noqa: E402
from kopt.safe_paths import checked_path  # noqa: E402


def MM(v):
    """mm -> nm, rounded (pcbnew.FromMM truncates: 16.4 mm became 16399999 nm)"""
    return int(round(v * 1e6))


PRO_CLASS = {'clearance': 0.2, 'track_width': 0.2, 'via_diameter': 0.6, 'via_drill': 0.3, 'diff_pair_gap': 0.2,
             'diff_pair_width': 0.2, 'diff_pair_via_gap': 0.25, 'microvia_diameter': 0.3, 'microvia_drill': 0.1,
             'wire_width': 6, 'bus_width': 12, 'line_style': 0, 'pcb_color': 'rgba(0, 0, 0, 0.000)',
             'schematic_color': 'rgba(0, 0, 0, 0.000)', 'tuning_profile': ''}


def V(p):
    return pcbnew.VECTOR2I(MM(p[0]), MM(p[1]))


def write_pro(path, name, m):
    classes = []
    for i, (cn, c) in enumerate(sorted(m['netclasses'].items(), key=lambda kv: (kv[0] != 'Default', kv[0]))):
        d = dict(PRO_CLASS)
        d['name'] = cn
        d['priority'] = 2147483647 if cn == 'Default' else i
        for k, kk in (('clearance', 'clearance'), ('track', 'track_width'), ('via_d', 'via_diameter'),
                      ('via_drill', 'via_drill'), ('dp_width', 'diff_pair_width'), ('dp_gap', 'diff_pair_gap'),
                      ('uvia_d', 'microvia_diameter'), ('uvia_drill', 'microvia_drill')):
            if c.get(k) is not None:
                d[kk] = c[k]
        classes.append(d)
    pats = [{'netclass': info.get('class', 'Default'), 'pattern': net} for net, info in sorted(m['nets'].items())
            if info.get('class', 'Default') != 'Default']
    r = m['rules']
    rules = {'allow_blind_buried_vias': False, 'allow_microvias': False, 'max_error': 0.005,
             'min_clearance': r.get('min_clearance', 0.0), 'min_connection': 0.0,
             'min_copper_edge_clearance': r.get('copper_edge', 0.3), 'min_hole_clearance': r.get('hole_clearance', 0.25),
             'min_hole_to_hole': r.get('hole_to_hole', 0.25), 'min_microvia_diameter': 0.2, 'min_microvia_drill': 0.1,
             'min_silk_clearance': r.get('silk_clearance', 0.0), 'min_through_hole_diameter': r.get('min_drill', 0.3),
             'min_track_width': r.get('min_track', 0.1), 'min_via_annular_width': r.get('min_annular', 0.1),
             'min_via_diameter': r.get('min_via_d', 0.4), 'solder_mask_to_copper_clearance': 0.0,
             'use_height_for_length_calcs': True}
    pro = {'board': {'design_settings': {'rules': rules, 'defaults': {}, 'track_widths': [], 'via_dimensions': []}},
           'net_settings': {'classes': classes, 'meta': {'version': 4}, 'netclass_patterns': pats, 'net_colors': None,
                            'netclass_assignments': None},
           'meta': {'filename': name + '.kicad_pro', 'version': 3}}
    with open(path, 'w') as f:
        json.dump(pro, f, indent=2)


def lset(names, ids, extra=()):
    s = pcbnew.LSET()
    for n in names:
        if n in ids:
            s.AddLayer(ids[n])
    for l in extra:
        s.AddLayer(l)
    return s


def materialise(m, out_dir, name, fill=True):
    os.makedirs(out_dir, exist_ok=True)
    pcb = os.path.join(out_dir, name + '.kicad_pcb')
    pro = os.path.join(out_dir, name + '.kicad_pro')
    write_pro(pro, name, m)
    dru = m.get('dru_text') or ''
    if dru:
        open(os.path.join(out_dir, name + '.kicad_dru'), 'w').write(dru)
    b = pcbnew.NewBoard(pcb)
    b.SetCopperLayerCount(len(m['layers']))
    ds = b.GetDesignSettings()
    r = m['rules']
    ds.m_CopperEdgeClearance = MM(r.get('copper_edge', 0.3))
    ds.m_HoleClearance = MM(r.get('hole_clearance', 0.25))
    ds.m_HoleToHoleMin = MM(r.get('hole_to_hole', 0.25))
    ds.m_MinClearance = MM(r.get('min_clearance', 0.0))
    ds.m_TrackMinWidth = MM(r.get('min_track', 0.1))
    ds.m_ViasMinSize = MM(r.get('min_via_d', 0.4))
    ds.m_MinThroughDrill = MM(r.get('min_drill', 0.3))
    ds.m_ViasMinAnnularWidth = MM(r.get('min_annular', 0.1))
    ds.SetBoardThickness(MM(m.get('thickness', 1.6)))
    ids = {b.GetStandardLayerName(l): l for l in b.GetEnabledLayers().CuStack()}
    # outline
    for poly in m.get('outline', []):
        pts = poly['outer']
        for i in range(len(pts)):
            s = pcbnew.PCB_SHAPE(b)
            s.SetShape(pcbnew.SHAPE_T_SEGMENT)
            s.SetStart(V(pts[i]))
            s.SetEnd(V(pts[(i + 1) % len(pts)]))
            s.SetLayer(pcbnew.Edge_Cuts)
            s.SetWidth(MM(0.05))
            b.Add(s)
    nets = {}
    for n in sorted(m['nets'], key=lambda k: m['nets'][k].get('code', 0)):
        ni = pcbnew.NETINFO_ITEM(b, n)
        b.Add(ni)
        nets[n] = ni
    shape_of = {0: pcbnew.PAD_SHAPE_CIRCLE, 1: pcbnew.PAD_SHAPE_RECT, 2: pcbnew.PAD_SHAPE_OVAL, 4: pcbnew.PAD_SHAPE_ROUNDRECT}
    attr_of = {'smd': pcbnew.PAD_ATTRIB_SMD, 'pth': pcbnew.PAD_ATTRIB_PTH, 'npth': pcbnew.PAD_ATTRIB_NPTH, 'conn': pcbnew.PAD_ATTRIB_CONN}
    for f in m['footprints']:
        fp = pcbnew.FOOTPRINT(b)
        lib, _, fname = f.get('lib_id', 'corpus:FP').partition(':')
        fp.SetFPID(pcbnew.LIB_ID(lib, fname or lib))
        fp.SetReference(f['ref'])
        fp.SetValue(f.get('value', ''))
        fp.SetPosition(V((f['x'], f['y'])))
        fp.SetOrientationDegrees(f.get('rot', 0.0))
        back = f.get('side', 'F') == 'B'
        attrs = f.get('attrs', {})
        fp.SetAttributes(pcbnew.FP_THROUGH_HOLE if attrs.get('tht') else pcbnew.FP_SMD)
        b.Add(fp)
        fp.Reference().SetVisible(False)
        fp.Value().SetVisible(False)
        if back:
            fp.SetLayer(pcbnew.B_Cu)
        if f.get('locked'):
            fp.SetLocked(True)
        for p in f['pads']:
            pad = pcbnew.PAD(fp)
            pad.SetNumber(p['num'])
            kind = p.get('type', 'smd')
            pad.SetAttribute(attr_of.get(kind, pcbnew.PAD_ATTRIB_SMD))
            sh = shape_of.get(p.get('shape', 1), pcbnew.PAD_SHAPE_RECT)
            pad.SetShape(pcbnew.F_Cu, sh)
            pad.SetSize(pcbnew.F_Cu, pcbnew.VECTOR2I(MM(p['w']), MM(p['h'])))
            if sh == pcbnew.PAD_SHAPE_ROUNDRECT:
                pad.SetRoundRectRadiusRatio(pcbnew.F_Cu, p.get('rratio', 0.25) or 0.25)
            if kind in ('pth', 'npth'):
                pad.SetDrillSize(pcbnew.VECTOR2I(MM(p['drill']), MM(p.get('drill_y') or p['drill'])))
                pad.SetLayerSet(pcbnew.PAD.UnplatedHoleMask() if kind == 'npth' else pcbnew.PAD.PTHMask())
            else:
                side = p['layers'][0] if p.get('layers') else ('B.Cu' if back else 'F.Cu')
                if side == 'B.Cu':
                    pad.SetLayerSet(lset(['B.Cu'], ids, (pcbnew.B_Mask, pcbnew.B_Paste)))
                else:
                    pad.SetLayerSet(lset(['F.Cu'], ids, (pcbnew.F_Mask, pcbnew.F_Paste)))
            fp.Add(pad)
            pad.SetPosition(V((p['x'], p['y'])))
            pad.SetOrientationDegrees(p.get('rot', 0.0))
            if p.get('net') and p['net'] in nets:
                pad.SetNet(nets[p['net']])
        # courtyard
        cy = f.get('courtyard') or []
        layer = pcbnew.B_CrtYd if back else pcbnew.F_CrtYd
        for poly in cy:
            pts = poly['outer']
            for i in range(len(pts)):
                s = pcbnew.PCB_SHAPE(fp)
                s.SetShape(pcbnew.SHAPE_T_SEGMENT)
                s.SetStart(V(pts[i]))
                s.SetEnd(V(pts[(i + 1) % len(pts)]))
                s.SetLayer(layer)
                s.SetWidth(MM(0.05))
                fp.Add(s)
    for t in m.get('tracks', []):
        if t['net'] not in nets or t['layer'] not in ids:
            continue
        if t.get('mid'):
            tr = pcbnew.PCB_ARC(b)
            tr.SetStart(V(t['a']))
            tr.SetMid(V(t['mid']))
            tr.SetEnd(V(t['b']))
        else:
            tr = pcbnew.PCB_TRACK(b)
            tr.SetStart(V(t['a']))
            tr.SetEnd(V(t['b']))
        tr.SetWidth(MM(t['w']))
        tr.SetLayer(ids[t['layer']])
        tr.SetNet(nets[t['net']])
        tr.SetLocked(bool(t.get('locked')))
        b.Add(tr)
    for v in m.get('vias', []):
        if v['net'] not in nets:
            continue
        via = pcbnew.PCB_VIA(b)
        via.SetPosition(V((v['x'], v['y'])))
        via.SetWidth(MM(v['d']))
        via.SetDrill(MM(v['drill']))
        if v.get('type') == 'blind':
            via.SetViaType(pcbnew.VIATYPE_BLIND)
            via.SetLayerPair(ids[v['top']], ids[v['bot']])
        elif v.get('type') == 'micro':
            via.SetViaType(pcbnew.VIATYPE_MICROVIA)
            via.SetLayerPair(ids[v['top']], ids[v['bot']])
        via.SetNet(nets[v['net']])
        via.SetLocked(bool(v.get('locked')))
        b.Add(via)
    for z in m.get('zones', []):
        zone = pcbnew.ZONE(b)
        zone.SetLayerSet(lset(z.get('layers', []), ids))
        if z['net'] in nets:
            zone.SetNet(nets[z['net']])
        for poly in z.get('outline', []):
            for i, p in enumerate(poly['outer']):
                zone.AppendCorner(V(p), -1)
        zone.SetAssignedPriority(int(z.get('priority', 0)))
        zone.SetZoneName(z.get('name', ''))
        if z.get('clearance'):
            zone.SetLocalClearance(MM(z['clearance']))
        if z.get('thermal_gap') is not None:
            zone.SetThermalReliefGap(MM(z['thermal_gap']))
        if z.get('thermal_width') is not None:
            zone.SetThermalReliefSpokeWidth(MM(z['thermal_width']))
        if z.get('pad_connection') is not None:
            zone.SetPadConnection(int(z['pad_connection']))
        b.Add(zone)
    for ra in m.get('rule_areas', []):
        zone = pcbnew.ZONE(b)
        zone.SetIsRuleArea(True)
        zone.SetLayerSet(lset(ra.get('layers', []), ids))
        for poly in ra.get('outline', []):
            for p in poly['outer']:
                zone.AppendCorner(V(p), -1)
        zone.SetZoneName(ra.get('name', ''))
        zone.SetDoNotAllowTracks(bool(ra.get('no_tracks')))
        zone.SetDoNotAllowVias(bool(ra.get('no_vias')))
        zone.SetDoNotAllowPads(bool(ra.get('no_pads')))
        zone.SetDoNotAllowZoneFills(bool(ra.get('no_zones')))
        zone.SetDoNotAllowFootprints(bool(ra.get('no_footprints')))
        b.Add(zone)
    if fill:
        pcbnew.ZONE_FILLER(b).Fill(b.Zones())
    pcbnew.SaveBoard(pcb, b, True)
    write_pro(pro, name, m)        # SaveBoard may touch the project file; keep ours
    for junk in ('.kicad_prl',):
        p = os.path.join(out_dir, name + junk)
        if os.path.exists(p):
            os.remove(p)
    return pcb


def _area(poly):
    a = 0.0
    for i in range(len(poly)):
        x0, y0 = poly[i]
        x1, y1 = poly[(i + 1) % len(poly)]
        a += x0 * y1 - x1 * y0
    return abs(a) / 2


def fill_area(z):
    return sum(_area(p['outer']) - sum(_area(h) for h in p.get('holes', [])) for ps in z.get('fills', {}).values() for p in ps)


def compare(a, b, tol=2e-6):
    """structural differences between two models (a = input, b = re-extracted)"""
    diffs = []
    def d(kind, msg):
        diffs.append((kind, msg))
    for k in ('layers',):
        la = [(x['name'], x.get('id'), x.get('index')) for x in a[k]]
        lb = [(x['name'], x.get('id'), x.get('index')) for x in b[k]]
        if la != lb:
            d('layers', f'{la} != {lb}')
    za = [x.get('z') for x in a['layers']]
    zb = [x.get('z') for x in b['layers']]
    if any(abs((p or 0) - (q or 0)) > 1e-3 for p, q in zip(za, zb)):
        d('layer_z', f'{za} != {zb}')
    for k, v in a['rules'].items():
        if abs(b['rules'].get(k, -1) - v) > 1e-6:
            d('rules', f'{k}: {v} -> {b["rules"].get(k)}')
    for cn, c in a['netclasses'].items():
        cb = b['netclasses'].get(cn)
        if cb is None:
            d('netclasses', f'{cn} missing')
            continue
        for k, v in c.items():
            if v is not None and (cb.get(k) is None or abs(cb[k] - v) > 1e-6):
                d('netclasses', f'{cn}.{k}: {v} -> {cb.get(k)}')
    if set(a['nets']) != set(b['nets']):
        d('nets', f'only in input {sorted(set(a["nets"]) - set(b["nets"]))[:5]}, only in board {sorted(set(b["nets"]) - set(a["nets"]))[:5]}')
    for n, i in a['nets'].items():
        if n in b['nets'] and b['nets'][n]['class'] != i['class']:
            d('net_class', f'{n}: {i["class"]} -> {b["nets"][n]["class"]}')
    if [x for x in a['outline_bbox']] != b['outline_bbox']:
        if max(abs(p - q) for p, q in zip(a['outline_bbox'], b['outline_bbox'])) > 1e-6:
            d('outline_bbox', f'{a["outline_bbox"]} -> {b["outline_bbox"]}')
    fa = {f['ref']: f for f in a['footprints']}
    fb = {f['ref']: f for f in b['footprints']}
    if set(fa) != set(fb):
        d('footprints', f'refs differ: {sorted(set(fa) ^ set(fb))[:5]}')
    npad = 0
    poly_dev = 0.0
    for r, f in fa.items():
        g = fb.get(r)
        if not g:
            continue
        for k in ('x', 'y', 'rot', 'side', 'locked'):
            if (abs(f[k] - g[k]) > tol) if isinstance(f[k], float) else f[k] != g[k]:
                d('footprint', f'{r}.{k}: {f[k]} -> {g[k]}')
        for k in ('bbox',):
            if max(abs(p - q) for p, q in zip(f[k], g[k])) > 1e-3:
                d('fp_bbox', f'{r}.{k}: {f[k]} -> {g[k]}')
        pa = sorted(f['pads'], key=lambda p: (p['num'], p['x'], p['y']))
        pb = sorted(g['pads'], key=lambda p: (p['num'], p['x'], p['y']))
        if len(pa) != len(pb):
            d('pads', f'{r}: {len(pa)} -> {len(pb)} pads')
            continue
        for p, q in zip(pa, pb):
            npad += 1
            for k in ('x', 'y', 'w', 'h', 'drill'):
                if abs(p[k] - q[k]) > tol:
                    d('pad_geom', f'{r}.{p["num"]}.{k}: {p[k]} -> {q[k]}')
            if abs(((p['rot'] - q['rot'] + 180) % 360) - 180) > 1e-6:
                d('pad_rot', f'{r}.{p["num"]}: {p["rot"]} -> {q["rot"]}')
            for k in ('net', 'layers', 'type', 'shape'):
                if p.get(k) != q.get(k):
                    d('pad_' + k, f'{r}.{p["num"]}: {p.get(k)} -> {q.get(k)}')
            if p.get('poly') and q.get('poly'):
                aa, ab = _area(p['poly']), _area(q['poly'])
                poly_dev = max(poly_dev, abs(aa - ab) / max(ab, 1e-9))
    if poly_dev > 0.02:
        d('pad_poly', f'max relative pad polygon area difference {poly_dev:.4f}')
    def key_t(t):
        return (t['net'], t['layer'], tuple(sorted([tuple(t['a']), tuple(t['b'])])), t['w'])
    ta = sorted(key_t(t) for t in a['tracks'])
    tb = sorted(key_t(t) for t in b['tracks'])
    if ta != tb:
        d('tracks', f'{len(ta)} -> {len(tb)}, {len(set(ta) - set(tb))} not found in the board')
    va = sorted((v['net'], v['x'], v['y'], v['d'], v['drill']) for v in a['vias'])
    vb = sorted((v['net'], v['x'], v['y'], v['d'], v['drill']) for v in b['vias'])
    if va != vb:
        d('vias', f'{len(va)} -> {len(vb)}')
    za_ = {(z['net'], z['name']): z for z in a['zones']}
    zb_ = {(z['net'], z['name']): z for z in b['zones']}
    if set(za_) != set(zb_):
        d('zones', f'{sorted(za_)} -> {sorted(zb_)}')
    fills = {}
    for k, z in za_.items():
        if k in zb_:
            fa_, fb_ = fill_area(z), fill_area(zb_[k])
            fills[f'{k[1]}'] = {'model_mm2': round(fa_, 3), 'kicad_mm2': round(fb_, 3), 'model_polys': sum(len(v) for v in z['fills'].values()),
                                'kicad_polys': sum(len(v) for v in zb_[k]['fills'].values()),
                                'model_holes': sum(len(p['holes']) for v in z['fills'].values() for p in v),
                                'kicad_holes': sum(len(p['holes']) for v in zb_[k]['fills'].values() for p in v)}
            for kk in ('clearance', 'thermal_gap', 'thermal_width', 'pad_connection', 'priority', 'layers'):
                if z.get(kk) != zb_[k].get(kk) and not (isinstance(z.get(kk), float) and zb_[k].get(kk) is not None and abs(z[kk] - zb_[k][kk]) < 1e-6):
                    d('zone_' + kk, f'{k[1]}: {z.get(kk)} -> {zb_[k].get(kk)}')
    ra = len(a.get('rule_areas', []))
    rb = len(b.get('rule_areas', []))
    if ra != rb:
        d('rule_areas', f'{ra} -> {rb}')
    return diffs, {'pads_compared': npad, 'fills': fills, 'max_pad_poly_area_rel_diff': round(poly_dev, 5)}


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('model')
    ap.add_argument('out_dir')
    ap.add_argument('--name')
    ap.add_argument('--no-fill', action='store_true')
    ap.add_argument('--extract')
    ap.add_argument('--compare', action='store_true')
    a = ap.parse_args()
    m = json.load(open(checked_path(a.model)))
    name = a.name or os.path.basename(a.model).split('.')[0]
    if os.path.basename(name) != name:
        raise SystemExit(f'--name {name}: a plain file name, not a path')
    pcb = materialise(m, checked_path(a.out_dir), name, fill=not a.no_fill)
    print('wrote', pcb)
    if a.extract or a.compare:
        from kopt import model as M
        e = M.extract(pcb)
        if a.extract:
            M.save(e, checked_path(a.extract))
        if a.compare:
            diffs, info = compare(m, e)
            kinds = {}
            for k, msg in diffs:
                kinds.setdefault(k, []).append(msg)
            print(json.dumps({'differences': {k: {'n': len(v), 'first': v[:3]} for k, v in kinds.items()}, **info}, indent=1))
            return 1 if diffs else 0
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
