"""Board -> BoardModel (plain JSON-able dict). Board env only (pcbnew).

Everything downstream (rules, obstacles, metrics, solvers) works on this dict, so the solver env never needs
pcbnew. Coordinates are mm snapped to the 1 nm board grid.
"""
import json
import os
import re
import sys

import pcbnew

from . import sexpr
from .geom import snap
from .rules import parse_dru
from pathlib import Path

MM = pcbnew.ToMM


def _p(v):
    return [snap(MM(v.x)), snap(MM(v.y))]


def _poly_set(ps):
    """SHAPE_POLY_SET -> [{'outer': [[x,y]..], 'holes': [[[x,y]..]..]}]"""
    out = []
    for i in range(ps.OutlineCount()):
        o = ps.Outline(i)
        outer = [_p(o.CPoint(k)) for k in range(o.PointCount())]
        holes = []
        for h in range(ps.HoleCount(i)):
            hh = ps.Hole(i, h)
            holes.append([_p(hh.CPoint(k)) for k in range(hh.PointCount())])
        out.append({'outer': outer, 'holes': holes})
    return out


def copper_layers(b):
    """[(layer_id, canonical name, user name)] top -> bottom."""
    ids = list(b.GetEnabledLayers().CuStack())
    return [(int(l), pcbnew.LayerName(l) if hasattr(pcbnew, 'LayerName') else b.GetStandardLayerName(l),
             b.GetLayerName(l)) for l in ids]


def parse_stackup(pcb_text):
    """Copper z (mm from the top surface) per canonical layer name from the (stackup ...) block, plus thickness.
    Falls back to an even split of the board thickness when there is no stackup."""
    blk = sexpr.extract_block(pcb_text, 'stackup')
    if not blk:
        return None
    tree = sexpr.parse(blk)[0]
    z = 0.0
    out = {}
    for layer in sexpr.find_all(tree, 'layer'):
        name = layer[1]
        t = sexpr.find(layer, 'thickness')
        th = float(t[1]) if t else 0.0
        if name.endswith('.Cu'):
            out[name] = {'z': round(z, 6), 'thickness': th}
        z += th
    return {'copper': out, 'thickness': round(z, 6)}


def _canon(b, lid):
    return b.GetStandardLayerName(lid)


def extract(board_path, board=None):
    b = board or pcbnew.LoadBoard(board_path)
    text = Path(board_path).read_text(encoding='utf-8')
    ds = b.GetDesignSettings()
    cu = copper_layers(b)
    cu_ids = [l for l, _, _ in cu]
    cname = {l: _canon(b, l) for l in cu_ids}
    st = parse_stackup(text)
    layers = []
    ltypes = layer_types(text)
    for i, (l, cn, un) in enumerate(cu):
        cn = cname[l]
        z = st['copper'].get(cn, {}).get('z') if st else None
        layers.append({'id': l, 'name': cn, 'user': un, 'index': i, 'z': z, 'type': ltypes.get(cn)})
    if st is None or any(L['z'] is None for L in layers):
        th = MM(ds.GetBoardThickness())
        for i, L in enumerate(layers):
            L['z'] = round(th * i / max(1, len(layers) - 1), 6)
        st = {'copper': {}, 'thickness': th}

    ns = ds.m_NetSettings
    classes = {}
    def nc_dict(c):
        g = lambda has, get: MM(get()) if has() else None
        return {'clearance': g(c.HasClearance, c.GetClearance), 'track': g(c.HasTrackWidth, c.GetTrackWidth),
                'via_d': g(c.HasViaDiameter, c.GetViaDiameter), 'via_drill': g(c.HasViaDrill, c.GetViaDrill),
                'uvia_d': g(c.HasuViaDiameter, c.GetuViaDiameter), 'uvia_drill': g(c.HasuViaDrill, c.GetuViaDrill),
                'dp_width': g(c.HasDiffPairWidth, c.GetDiffPairWidth), 'dp_gap': g(c.HasDiffPairGap, c.GetDiffPairGap)}
    classes['Default'] = nc_dict(ns.GetDefaultNetclass())
    for k, v in ns.GetNetclasses().items():
        classes[str(k)] = nc_dict(v)

    nets = {}
    for name, n in b.GetNetsByName().items():
        name = str(name)
        if not name:
            continue
        nets[name] = {'code': n.GetNetCode(), 'class': n.GetNetClassName() or 'Default'}

    dru_path = os.path.splitext(board_path)[0] + '.kicad_dru'
    dru_text = Path(dru_path).read_text() if os.path.exists(dru_path) else ''

    rules = {'copper_edge': MM(ds.m_CopperEdgeClearance), 'hole_clearance': MM(ds.m_HoleClearance),
             'hole_to_hole': MM(ds.m_HoleToHoleMin), 'min_clearance': MM(ds.m_MinClearance),
             'min_track': MM(ds.m_TrackMinWidth), 'min_via_d': MM(ds.m_ViasMinSize),
             'min_drill': MM(ds.m_MinThroughDrill), 'min_annular': MM(ds.m_ViasMinAnnularWidth),
             'silk_clearance': MM(ds.m_SilkClearance)}

    ps = pcbnew.SHAPE_POLY_SET()
    ok = b.GetBoardPolygonOutlines(ps, True)
    outline = _poly_set(ps) if ok else []
    bb = b.GetBoardEdgesBoundingBox()
    obbox = [snap(MM(bb.GetLeft())), snap(MM(bb.GetTop())), snap(MM(bb.GetRight())), snap(MM(bb.GetBottom()))]

    feat = {'teardrop_zones': 0, 'net_tie_footprints': 0, 'multi_shape_pads': 0, 'custom_pads': 0, 'padstack_modes': 0,
            'blind_vias': 0, 'micro_vias': 0, 'copper_graphics': 0, 'arcs': 0}
    copper = []
    fps = []
    for f in b.GetFootprints():
        flipped = f.IsFlipped()
        tie = _net_tie_nets(f)
        if tie is not None:
            feat['net_tie_footprints'] += 1
        for g in f.GraphicalItems():
            copper += _copper_items(g, cu_ids, cname, f.GetReference(), tie)
        for p in f.Pads():
            try:
                if p.GetShape(p.GetLayerSet().CuStack()[0] if p.GetLayerSet().CuStack() else pcbnew.F_Cu) == pcbnew.PAD_SHAPE_CUSTOM:
                    feat['custom_pads'] += 1
            except Exception:
                pass  # a pad this pcbnew cannot report a shape for is not counted
            try:
                if p.Padstack().Mode() != pcbnew.PADSTACK.MODE_NORMAL:
                    feat['padstack_modes'] += 1
            except Exception:
                pass  # this pcbnew has no padstack modes: nothing to count
        cy = f.GetCourtyard(pcbnew.B_CrtYd if flipped else pcbnew.F_CrtYd)
        court = _poly_set(cy) if cy.OutlineCount() else []
        fb = f.GetBoundingBox(False)
        fbb = [snap(MM(fb.GetLeft())), snap(MM(fb.GetTop())), snap(MM(fb.GetRight())), snap(MM(fb.GetBottom()))]
        if court:
            xs = [p[0] for c in court for p in c['outer']]; ys = [p[1] for c in court for p in c['outer']]
            cbb = [min(xs), min(ys), max(xs), max(ys)]
        else:
            cbb = fbb
        pads = []
        for p in f.Pads():
            lset = [l for l in cu_ids if p.IsOnLayer(l)]
            poly = None
            if lset:
                try:
                    pp = p.GetEffectivePolygon(lset[0], pcbnew.ERROR_OUTSIDE)
                    poly = [_p(pp.Outline(0).CPoint(k)) for k in range(pp.Outline(0).PointCount())] if pp.OutlineCount() else None
                except Exception:
                    poly = None
            polys, odd = _pad_polys(p, lset, cname)
            if odd:
                feat['multi_shape_pads'] += 1
            attr = p.GetAttribute()
            pads.append({
                'num': p.GetNumber(), 'net': p.GetNetname(), 'x': snap(MM(p.GetPosition().x)), 'y': snap(MM(p.GetPosition().y)),
                'w': MM(p.GetSize(lset[0]).x) if lset else MM(p.GetSize(pcbnew.F_Cu).x),
                'h': MM(p.GetSize(lset[0]).y) if lset else MM(p.GetSize(pcbnew.F_Cu).y),
                'shape': int(p.GetShape(lset[0])) if lset else int(p.GetShape(pcbnew.F_Cu)),
                'rot': p.GetOrientationDegrees(), 'layers': [cname[l] for l in lset],
                'drill': MM(p.GetDrillSize().x), 'drill_y': MM(p.GetDrillSize().y),
                'type': {pcbnew.PAD_ATTRIB_PTH: 'pth', pcbnew.PAD_ATTRIB_NPTH: 'npth',
                         pcbnew.PAD_ATTRIB_SMD: 'smd', pcbnew.PAD_ATTRIB_CONN: 'conn'}.get(attr, 'smd'),
                'poly': poly, 'pinfunction': p.GetPinFunction(), 'pintype': p.GetPinType(),
                # thermal relief towards zones (DESIGN-AUTOROUTER section 15, step 5): spoke angle relative to the pad
                # (90 = "+", 45 = "x") and the pad's own zone connection (-1 inherit, 0 none, 1 thermal, 2 solid, 3 THT thermal)
                'spoke_angle': _spoke_angle(p), 'zone_conn': _zone_conn(p)})
            if polys:
                pads[-1]['polys'] = polys
            lc = _local_clearance(p, f)
            if lc:
                pads[-1]['clearance'] = lc
        zones = []
        for z in f.Zones():
            if z.GetIsRuleArea():
                zones.append(_rule_area(b, z, cname))
        fields = {fl.GetName(): fl.GetText() for fl in f.GetFields()}
        fps.append({
            'ref': f.GetReference(), 'value': f.GetValue(), 'lib_id': f.GetFPIDAsString(),
            'x': snap(MM(f.GetPosition().x)), 'y': snap(MM(f.GetPosition().y)), 'rot': f.GetOrientationDegrees(),
            'side': 'B' if flipped else 'F', 'locked': bool(f.IsLocked()),
            'attrs': {'smd': bool(f.GetAttributes() & pcbnew.FP_SMD), 'tht': bool(f.GetAttributes() & pcbnew.FP_THROUGH_HOLE),
                      'board_only': bool(f.IsBoardOnly()), 'exclude_pos': bool(f.IsExcludedFromPosFiles()),
                      'exclude_bom': bool(f.IsExcludedFromBOM()), 'dnp': bool(f.IsDNP())},
            'sheet': f.GetSheetname(), 'sheetfile': f.GetSheetfile(), 'path': f.GetPath().AsString(),
            'fields': fields, 'courtyard': court, 'bbox': cbb, 'fp_bbox': fbb, 'pads': pads, 'rule_areas': zones})

    tracks, vias = [], []
    for t in b.GetTracks():
        cls = t.GetClass()
        if cls == 'PCB_VIA':
            vt = t.GetViaType()
            kind = {pcbnew.VIATYPE_THROUGH: 'through', pcbnew.VIATYPE_MICROVIA: 'micro'}.get(vt, 'blind')
            if kind != 'through':
                feat['micro_vias' if kind == 'micro' else 'blind_vias'] += 1
            vias.append({'net': t.GetNetname(), 'x': snap(MM(t.GetPosition().x)), 'y': snap(MM(t.GetPosition().y)),
                         'd': _via_d(t, cu_ids), 'drill': MM(t.GetDrill()), 'type': kind,
                         'top': cname.get(t.TopLayer(), 'F.Cu'), 'bot': cname.get(t.BottomLayer(), 'B.Cu'),
                         'locked': bool(t.IsLocked()), 'uuid': t.m_Uuid.AsString()})
        else:
            if t.GetLayer() not in cname:
                continue
            d = {'net': t.GetNetname(), 'layer': cname[t.GetLayer()], 'a': _p(t.GetStart()), 'b': _p(t.GetEnd()),
                 'w': MM(t.GetWidth()), 'locked': bool(t.IsLocked()), 'uuid': t.m_Uuid.AsString()}
            if cls == 'PCB_ARC':
                d['mid'] = _p(t.GetMid())
                feat['arcs'] += 1
            tracks.append(d)

    # Fill in memory (never saved) so the model carries the copper pours: the router can keep clear of them
    # (`--zone-fills obstacle`) and `audit-copper` counts them as connectivity (docs/design/DESIGN-AUTOROUTER.md sections 9, 13).
    pcbnew.ZONE_FILLER(b).Fill(b.Zones())
    zones, rule_areas = [], []
    for z in b.Zones():
        if z.GetIsRuleArea():
            rule_areas.append(_rule_area(b, z, cname))
            continue
        zl = [cname[l] for l in cu_ids if z.IsOnLayer(l)]
        fills = {}
        for l in cu_ids:
            if z.IsOnLayer(l):
                fills[cname[l]] = _poly_set(z.GetFilledPolysList(l))
        # one clearance per zone for the router: the largest local override over its copper layers (0/None = netclass)
        lcs = [z.GetLocalClearance(l) for l in cu_ids if z.IsOnLayer(l)]
        lcs = [MM(v) for v in lcs if isinstance(v, int) and v > 0]
        lc = max(lcs) if lcs else None
        td = _is_teardrop(z)
        feat['teardrop_zones'] += td
        zones.append({'net': z.GetNetname(), 'layers': zl, 'priority': z.GetAssignedPriority(),
                      'name': z.GetZoneName(), 'outline': _poly_set(z.Outline()), 'filled': bool(z.IsFilled()),
                      'fills': fills, 'clearance': lc,
                      'thermal_gap': MM(z.GetThermalReliefGap()), 'thermal_width': MM(z.GetThermalReliefSpokeWidth()),
                      'pad_connection': int(z.GetPadConnection())})
        if td:
            zones[-1]['teardrop'] = True
        # fill settings for the Rust approximate refill (zoo/ir/refill.rs); absent in older models
        try:
            zones[-1]['min_thickness'] = MM(z.GetMinThickness())
            zones[-1]['island_mode'] = int(z.GetIslandRemovalMode())
            zones[-1]['island_area'] = z.GetMinIslandArea() / 1e12
            if int(z.GetFillMode()) == 1:
                zones[-1]['hatch'] = True
        except Exception:  # noqa: BLE001
            pass
    for f in fps:
        rule_areas += f['rule_areas']
    for g in b.GetDrawings():
        copper += _copper_items(g, cu_ids, cname, '', None)
    feat['copper_graphics'] = len(copper)
    edge_items = _margin_items(b)
    if edge_items:
        feat['margin_polys'] = len(edge_items)
    edge_shapes = _edge_shapes(b)

    return {
        'kopt_model': 2, 'board': os.path.abspath(board_path), 'kicad': pcbnew.Version(),
        'layers': layers, 'thickness': st['thickness'], 'rules': rules, 'netclasses': classes, 'nets': nets,
        'dru': parse_dru(dru_text), 'dru_text': dru_text, 'outline': outline, 'outline_bbox': obbox,
        'footprints': fps, 'tracks': tracks, 'vias': vias, 'zones': zones, 'rule_areas': rule_areas,
        'copper': copper, 'features': feat,
        **({'edge_items': edge_items} if edge_items else {}),
        # the Edge.Cuts graphics as drawn (the Rust perimeter detector chains them itself: `placement/perimeter.rs`)
        **({'edge_shapes': edge_shapes} if edge_shapes else {}),
        # copper foil thickness per canonical layer from the stackup (length model: via barrel between mid-planes)
        **({'copper_thickness': {n: c['thickness'] for n, c in st['copper'].items()}} if st['copper'] else {}),
    }


_LT = re.compile(r'\(\s*\d+\s+"([^"]+\.Cu)"\s+(signal|power|mixed|jumper)\b')


def layer_types(pcb_text):
    """KiCad layer type (signal / power / mixed / jumper) per canonical copper layer name, from the (layers ...)
    block of the board file. KiCad's default for every layer is `signal`."""
    blk = sexpr.extract_block(pcb_text, 'layers') or ''
    return {m.group(1): m.group(2) for m in _LT.finditer(blk)}


def _outlines(ps):
    return [[_p(ps.Outline(i).CPoint(k)) for k in range(ps.Outline(i).PointCount())] for i in range(ps.OutlineCount())]


def _pad_polys(p, lset, cname):
    """Per-layer copper outlines of a pad when one polygon does not describe it: several outlines on a layer
    (custom pads with separate primitives) or different shapes per layer (padstack modes). Returns (polys or None,
    odd). Each outline is the ERROR_OUTSIDE polygon (never smaller than the copper); holes in it are ignored, which
    only makes the obstacle larger."""
    per = {}
    for l in lset:
        try:
            per[cname[l]] = _outlines(p.GetEffectivePolygon(l, pcbnew.ERROR_OUTSIDE))
        except Exception:
            return None, False
    if not per:
        return None, False
    vals = list(per.values())
    odd = any(len(v) > 1 for v in vals) or any(v != vals[0] for v in vals[1:])
    return (per if odd else None), odd


def _via_d(t, cu_ids):
    ws = []
    for l in cu_ids:
        try:
            ws.append(MM(t.GetWidth(l)))
        except Exception:
            pass  # no width on this layer: the track has none there
    return max(ws) if ws else MM(t.GetWidth(pcbnew.F_Cu))


def _is_teardrop(z):
    try:
        return bool(z.IsTeardropArea())
    except Exception:
        return False


def _net_tie_nets(f):
    """nets joined by a net-tie footprint (None: not a net tie)"""
    try:
        if not f.IsNetTie():
            return None
    except Exception:
        return None
    return sorted({p.GetNetname() for p in f.Pads() if p.GetNetname()})


def _copper_items(g, cu_ids, cname, ref, tie):
    """copper graphics (shapes, texts) as polygons per copper layer: obstacles the model had no other record of"""
    out = []
    for l in cu_ids:
        if not g.IsOnLayer(l):
            continue
        ps = pcbnew.SHAPE_POLY_SET()
        try:
            g.TransformShapeToPolygon(ps, l, 0, pcbnew.FromMM(0.005), pcbnew.ERROR_OUTSIDE)
        except Exception:
            continue
        ps.Fracture() if hasattr(ps, 'Fracture') else None
        for o in _outlines(ps):
            if len(o) >= 3:
                net = g.GetNetname() if hasattr(g, 'GetNetname') else ''
                d = {'net': net or '', 'layer': cname[l], 'poly': o, 'ref': ref}
                if tie:
                    d['net_tie'] = tie
                out.append(d)
    return out


def _margin_items(b):
    """Margin-layer graphics as board edges (`edge_items`): KiCad's DRC tests `copper_edge_clearance` against every
    PCB_SHAPE on Edge.Cuts **or Margin**, board-level and footprint graphics alike, and for Margin it keeps the stroke
    width and the fill (measured with kicad-cli 10: a track 0.65 mm from a 0.254 mm Margin line's centre with edge
    clearance 0.5 is a violation; copper inside a filled Margin rectangle is one, inside an unfilled one is not;
    texts on Margin are not edges). So each shape's effective copper-like area (stroke + fill, ERROR_OUTSIDE) goes
    in, all shapes merged into one polygon set: copper must stay `copper_edge` away from it and out of it."""
    ps = pcbnew.SHAPE_POLY_SET()
    err = pcbnew.FromMM(0.005)
    items = list(b.GetDrawings())
    for f in b.GetFootprints():
        items += list(f.GraphicalItems())
    n = 0
    for g in items:
        if not isinstance(g, pcbnew.PCB_SHAPE) or g.GetLayer() != pcbnew.Margin:
            continue
        one = pcbnew.SHAPE_POLY_SET()
        try:
            g.TransformShapeToPolygon(one, pcbnew.Margin, 0, err, pcbnew.ERROR_OUTSIDE)
        except Exception:  # noqa: BLE001
            continue
        if one.OutlineCount():
            ps.Append(one)
            n += 1
    if not n:
        return []
    ps.Simplify()
    return [o for o in _poly_set(ps) if len(o['outer']) >= 3]


def _edge_shapes(b):
    """Edge.Cuts graphics as drawn (`edge_shapes`), board-level and footprint shapes alike: a list of
    {'type': line | arc | circle | rect | poly | bezier, 'pts': [[x, y], ..], 'r': radius (circle), 'ref': footprint}.
    line: start, end; arc: start, mid, end; circle: centre; rect / poly: the corners (closed); bezier: start, two
    control points, end. `outline` above is KiCad's own chaining of the same shapes (empty when KiCad cannot close
    it); the perimeter detector works from these primitives so that it can bridge small gaps and name open ends."""
    items = [(g, '') for g in b.GetDrawings()]
    for f in b.GetFootprints():
        items += [(g, f.GetReference()) for g in f.GraphicalItems()]
    out = []
    for g, ref in items:
        if not isinstance(g, pcbnew.PCB_SHAPE) or g.GetLayer() != pcbnew.Edge_Cuts:
            continue
        try:
            sh = g.GetShape()
            if sh == pcbnew.SHAPE_T_SEGMENT:
                ds = [{'type': 'line', 'pts': [_p(g.GetStart()), _p(g.GetEnd())]}]
            elif sh == pcbnew.SHAPE_T_RECT:
                ds = [{'type': 'rect', 'pts': [_p(c) for c in g.GetRectCorners()]}]
            elif sh == pcbnew.SHAPE_T_ARC:
                ds = [{'type': 'arc', 'pts': [_p(g.GetStart()), _p(g.GetArcMid()), _p(g.GetEnd())]}]
            elif sh == pcbnew.SHAPE_T_CIRCLE:
                ds = [{'type': 'circle', 'pts': [_p(g.GetCenter())], 'r': snap(MM(g.GetRadius()))}]
            elif sh == pcbnew.SHAPE_T_POLY:
                ps = g.GetPolyShape()
                ds = []
                for i in range(ps.OutlineCount()):
                    o = ps.Outline(i)
                    ds.append({'type': 'poly', 'pts': [_p(o.CPoint(k)) for k in range(o.PointCount())]})
            elif sh == pcbnew.SHAPE_T_BEZIER:
                ds = [{'type': 'bezier', 'pts': [_p(g.GetStart()), _p(g.GetBezierC1()), _p(g.GetBezierC2()), _p(g.GetEnd())]}]
            else:
                continue
        except Exception:  # noqa: BLE001
            continue
        for d in ds:
            if ref:
                d['ref'] = ref
            out.append(d)
    return out


def _opt_mm(v):
    try:
        if v is None:
            return None
        if hasattr(v, 'has_value'):
            return MM(v.value()) if v.has_value() else None
        v = int(v)
        return MM(v) if v > 0 else None
    except Exception:
        return None


def _local_clearance(p, f):
    """the pad's own clearance override (or its footprint's), mm; None when the net class applies"""
    vals = []
    for get in (lambda: p.GetLocalClearance(), lambda: f.GetLocalClearance()):
        try:
            vals.append(_opt_mm(get()))
        except Exception:
            pass  # no local clearance set: the rule's clearance applies
    vals = [v for v in vals if v]
    return max(vals) if vals else None


def _spoke_angle(p):
    try:
        return float(p.GetThermalSpokeAngle().AsDegrees())
    except Exception:
        return None


def _zone_conn(p):
    try:
        return int(p.GetLocalZoneConnection())
    except Exception:
        return None


def _rule_area(b, z, cname):
    lset = [cname[l] for l in cname if z.IsOnLayer(l)]
    return {'name': z.GetZoneName(), 'layers': lset, 'outline': _poly_set(z.Outline()),
            'no_tracks': bool(z.GetDoNotAllowTracks()), 'no_vias': bool(z.GetDoNotAllowVias()),
            'no_pads': bool(z.GetDoNotAllowPads()), 'no_zones': bool(z.GetDoNotAllowZoneFills()),
            'no_footprints': bool(z.GetDoNotAllowFootprints())}


def save(model, path):
    tmp = path + '.tmp'
    with open(tmp, 'w') as f:
        json.dump(model, f)
    os.replace(tmp, path)


if __name__ == '__main__':
    from kopt.safe_paths import checked_path
    m = extract(checked_path(sys.argv[1]))
    save(m, checked_path(sys.argv[2]))
    print(len(m['footprints']), 'footprints', len(m['tracks']), 'tracks', len(m['vias']), 'vias')
