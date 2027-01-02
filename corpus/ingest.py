#!/usr/bin/env python3
"""Per-board KiCad work for the corpus (board env: run with bin/kpy-rs). One board per process, so a pcbnew crash
costs one board, not the run. Called by corpus/fetch.py.

  ingest.py convert SRC.kicad_pcb OUTDIR NAME        load + save with KiCad 10 (project + rules files carried
                                                      over and migrated) -> OUTDIR/NAME.kicad_pcb, OUTDIR/convert.json
  ingest.py state CONV.kicad_pcb OUTDIR STATE [--seed S]
                                                      STATE: reference (original routing) | ripped (all unlocked
                                                      tracks/vias removed) | half (a seeded 50 % of the routed nets
                                                      ripped) | as-is; zones refilled, saved as OUTDIR/NAME.kicad_pcb,
                                                      model extracted to OUTDIR/NAME.model.json, stats to state.json
"""
import hashlib
import json
import os
import re
import shutil
import sys
import time

HERE = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, HERE)

import pcbnew  # noqa: E402

from kopt import connectivity, model as M, writer  # noqa: E402
from kopt.project import load_board  # noqa: E402
from pathlib import Path

MM = pcbnew.ToMM


def _sidecars(src_pcb):
    stem = os.path.splitext(src_pcb)[0]
    return {ext: stem + ext for ext in ('.kicad_pro', '.kicad_dru') if os.path.exists(stem + ext)}


def _save(b, path):
    """SaveBoard without letting pcbnew rewrite the project file next to it."""
    pro = os.path.splitext(path)[0] + '.kicad_pro'
    keep = Path(pro).read_bytes() if os.path.exists(pro) else None
    tmp = path + '.tmp.kicad_pcb'
    pcbnew.SaveBoard(tmp, b, True)
    os.replace(tmp, path)
    base = tmp[:-len('.kicad_pcb')]
    for ext in ('.kicad_pro', '.kicad_prl'):
        if os.path.exists(base + ext):
            os.remove(base + ext)
    if keep is not None:
        Path(pro).write_bytes(keep)


def convert(src, outdir, name):
    os.makedirs(outdir, exist_ok=True)
    dst = os.path.join(outdir, name + '.kicad_pcb')
    with open(src, encoding='utf-8', errors='replace') as f:
        head = f.read(4000)
    m = re.search(r'\(kicad_pcb\s*\(version\s+(\d+)\)\s*(?:\(generator\s+"?([^)"]+)"?\))?', head)
    src_version = m.group(1) if m else None
    shutil.copy(src, dst)
    side = _sidecars(src)
    for ext, p in side.items():
        shutil.copy(p, os.path.join(outdir, name + ext))
    t0 = time.time()
    try:
        b = load_board(dst)
    except ValueError:
        # pcbnew gives no reason; KiCad's own parser message comes from kicad-cli on a scratch copy
        from kopt.project import kicad_cli
        tmp = dst + '.probe.kicad_pcb'
        shutil.copy(src, tmp)
        r = __import__('subprocess').run([kicad_cli(), 'pcb', 'upgrade', tmp], capture_output=True, text=True)
        os.remove(tmp)
        msg = ' '.join(l for l in (r.stdout + r.stderr).splitlines() if 'Debug:' not in l).replace(tmp, '<board>')
        raise SystemExit(f'KiCad 10 cannot load this board (source format version {src_version}): {msg.strip()[:300]}')
    # aSkipSettings=False: the project (net classes, design rules; migrated from a KiCad 5 board's setup when
    # there was no .kicad_pro) is written next to the board in KiCad 10 format
    ok = pcbnew.SaveBoard(dst, b, False)
    for junk in ('.kicad_prl',):
        p = os.path.join(outdir, name + junk)
        if os.path.exists(p):
            os.remove(p)
    rep = {'name': name, 'source': os.path.basename(src), 'source_format_version': src_version,
           'had_project': '.kicad_pro' in side, 'had_dru': '.kicad_dru' in side, 'saved': bool(ok),
           'kicad': pcbnew.Version(), 'seconds': round(time.time() - t0, 1),
           'project_written': os.path.exists(os.path.join(outdir, name + '.kicad_pro'))}
    Path(os.path.join(outdir, 'convert.json')).write_text(json.dumps(rep, indent=1))
    print(json.dumps(rep))


def _drop_teardrops(b, nets):
    """teardrops are zones that belong to the tracks they widen: ripping the tracks rips them too"""
    rm = []
    for z in b.Zones():
        try:
            td = z.IsTeardropArea()
        except Exception:
            td = False
        if td and (nets is None or z.GetNetname() in nets):
            rm.append(z)
    for z in rm:
        b.Delete(z)
    return len(rm)


def _pick(net, seed):
    return hashlib.sha256(f'{seed}:{net}'.encode()).digest()[0] < 128


def board_features(b):
    """things a router / loader has to cope with, counted on the pcbnew board"""
    f = {'arcs': 0, 'blind_vias': 0, 'micro_vias': 0, 'custom_pads': 0, 'chamfered_pads': 0, 'trapezoid_pads': 0,
         'odd_angle_pads': 0, 'teardrop_zones': 0, 'net_tie_footprints': 0, 'rule_areas': 0, 'footprint_rule_areas': 0,
         'locked_tracks': 0, 'locked_footprints': 0, 'bottom_footprints': 0, 'tht_pads': 0, 'npth_pads': 0,
         'hatched_zones': 0, 'non_axis_zones': 0, 'outline_holes': 0, 'outline_polys': 0, 'padstack_modes': 0}
    for t in b.GetTracks():
        c = t.GetClass()
        if c == 'PCB_ARC':
            f['arcs'] += 1
        if c == 'PCB_VIA':
            vt = t.GetViaType()
            if vt == pcbnew.VIATYPE_MICROVIA:
                f['micro_vias'] += 1
            elif vt != pcbnew.VIATYPE_THROUGH:
                f['blind_vias'] += 1
        if t.IsLocked():
            f['locked_tracks'] += 1
    for fp in b.GetFootprints():
        if fp.IsLocked():
            f['locked_footprints'] += 1
        if fp.IsFlipped():
            f['bottom_footprints'] += 1
        try:
            if fp.IsNetTie():
                f['net_tie_footprints'] += 1
        except Exception:
            pass  # this pcbnew has no net ties: nothing to count
        f['footprint_rule_areas'] += sum(1 for z in fp.Zones() if z.GetIsRuleArea())
        for p in fp.Pads():
            try:
                sh = p.GetShape(pcbnew.F_Cu)
            except TypeError:
                sh = p.GetShape()
            if sh == pcbnew.PAD_SHAPE_CUSTOM:
                f['custom_pads'] += 1
            elif sh == pcbnew.PAD_SHAPE_CHAMFERED_RECT:
                f['chamfered_pads'] += 1
            elif sh == pcbnew.PAD_SHAPE_TRAPEZOID:
                f['trapezoid_pads'] += 1
            if abs(p.GetOrientationDegrees() / 90.0 - round(p.GetOrientationDegrees() / 90.0)) > 1e-6:
                f['odd_angle_pads'] += 1
            a = p.GetAttribute()
            f['tht_pads'] += a == pcbnew.PAD_ATTRIB_PTH
            f['npth_pads'] += a == pcbnew.PAD_ATTRIB_NPTH
            try:
                if p.Padstack().Mode() != pcbnew.PADSTACK.MODE_NORMAL:
                    f['padstack_modes'] += 1
            except Exception:
                pass  # this pcbnew has no padstack modes: nothing to count
    for z in b.Zones():
        if z.GetIsRuleArea():
            f['rule_areas'] += 1
            continue
        try:
            if z.IsTeardropArea():
                f['teardrop_zones'] += 1
        except Exception:
            pass  # this pcbnew has no teardrop zones: nothing to count
        try:
            if z.GetFillMode() == pcbnew.ZONE_FILL_MODE_HATCH_PATTERN:
                f['hatched_zones'] += 1
        except Exception:
            pass  # this pcbnew has no hatched fill: nothing to count
        o = z.Outline()
        if o.OutlineCount():
            pts = [o.Outline(0).CPoint(k) for k in range(o.Outline(0).PointCount())]
            for i in range(len(pts)):
                a, c = pts[i], pts[(i + 1) % len(pts)]
                if a.x != c.x and a.y != c.y and abs(abs(a.x - c.x) - abs(a.y - c.y)) > 10:
                    f['non_axis_zones'] += 1
                    break
    ps = pcbnew.SHAPE_POLY_SET()
    if b.GetBoardPolygonOutlines(ps, True):
        f['outline_polys'] = ps.OutlineCount()
        f['outline_holes'] = sum(ps.HoleCount(i) for i in range(ps.OutlineCount()))
    return f


def routing_metrics(b):
    n_t = n_v = 0
    length = 0.0
    for t in b.GetTracks():
        if t.GetClass() == 'PCB_VIA':
            n_v += 1
        else:
            n_t += 1
            length += MM(t.GetLength())
    return {'tracks': n_t, 'vias': n_v, 'length_mm': round(length, 3)}


def state(conv, outdir, st, seed=0):
    os.makedirs(outdir, exist_ok=True)
    name = os.path.splitext(os.path.basename(conv))[0]
    dst = os.path.join(outdir, name + '.kicad_pcb')
    for ext, p in _sidecars(conv).items():
        shutil.copy(p, os.path.join(outdir, name + ext))
    for extra in ('kopt.toml',):
        p = os.path.join(os.path.dirname(conv), extra)
        if os.path.exists(p):
            shutil.copy(p, os.path.join(outdir, extra))
    shutil.copy(conv, dst)
    t0 = time.time()
    b = load_board(dst)
    ripped_nets = []
    teardrops = 0
    if st == 'ripped':
        writer.rip(b, nets=None)
        teardrops = _drop_teardrops(b, None)
    elif st == 'half':
        routed = sorted({t.GetNetname() for t in b.GetTracks() if t.GetNetname()})
        ripped_nets = [n for n in routed if _pick(n, seed)]
        writer.rip(b, nets=set(ripped_nets))
        teardrops = _drop_teardrops(b, set(ripped_nets))
    elif st not in ('reference', 'as-is'):
        raise SystemExit(f'unknown state {st}')
    pcbnew.ZONE_FILLER(b).Fill(b.Zones())
    _save(b, dst)
    # extract from the saved state (the same code path a hidden board goes through)
    b = load_board(dst)
    m = M.extract(dst, board=b)
    mpath = os.path.join(outdir, name + '.model.json')
    M.save(m, mpath)
    total, per = connectivity.unrouted(b, None, fill=False)
    pads = [p for f in b.GetFootprints() for p in f.Pads() if p.GetAttribute() != pcbnew.PAD_ATTRIB_NPTH]
    cnt = {}
    for p in pads:
        n = p.GetNetname()
        if n:
            cnt[n] = cnt.get(n, 0) + 1
    zone_nets = {z.GetNetname() for z in b.Zones() if not z.GetIsRuleArea() and z.GetNetname()}
    rep = {'name': name, 'state': st, 'seed': seed if st == 'half' else None,
           'layers': b.GetCopperLayerCount(), 'footprints': len(list(b.GetFootprints())), 'pads': len(pads),
           'nets': sum(1 for c in cnt.values() if c >= 2), 'zone_nets': len(zone_nets),
           'connections': sum(c - 1 for c in cnt.values() if c >= 2),
           'kicad_unrouted': total, 'kicad_unrouted_nets': len(per),
           'kicad_unrouted_non_zone': sum(v for k, v in per.items() if k not in zone_nets),
           'ripped_nets': len(ripped_nets), 'teardrops_removed': teardrops, 'routing': routing_metrics(b), 'features': board_features(b),
           'zones': sum(1 for z in b.Zones() if not z.GetIsRuleArea()),
           'model_bytes': os.path.getsize(mpath), 'seconds': round(time.time() - t0, 1)}
    Path(os.path.join(outdir, 'state.json')).write_text(json.dumps(rep, indent=1))
    Path(os.path.join(outdir, 'unrouted.json')).write_text(json.dumps(per))
    print(json.dumps({k: v for k, v in rep.items() if k != 'features'}))


def reextract(sd):
    """re-extract the model of an existing state directory (the saved, refilled board) with the current extractor;
    state.json gets the model's `features` as `model_features`"""
    pcbs = sorted(p for p in os.listdir(sd) if p.endswith('.kicad_pcb'))
    if not pcbs:
        raise SystemExit(f'no board in {sd}')
    t0 = time.time()
    dst = os.path.join(sd, pcbs[0])
    name = os.path.splitext(pcbs[0])[0]
    b = load_board(dst)
    m = M.extract(dst, board=b)
    mpath = os.path.join(sd, name + '.model.json')
    M.save(m, mpath)
    sp = os.path.join(sd, 'state.json')
    rep = json.loads(Path(sp).read_text()) if os.path.exists(sp) else {'name': name}
    rep['model_features'] = m.get('features', {})
    rep['layer_types'] = {L['name']: L.get('type') for L in m['layers']}
    rep['model_bytes'] = os.path.getsize(mpath)
    rep['extract_seconds'] = round(time.time() - t0, 1)
    tmp = sp + '.tmp'
    Path(tmp).write_text(json.dumps(rep, indent=1))
    os.replace(tmp, sp)
    print(json.dumps({'name': name, 'dir': sd, 'features': rep['model_features'], 'seconds': rep['extract_seconds']}))


def main():
    a = sys.argv[1:]
    if not a:
        raise SystemExit(__doc__)
    if a[0] == 'convert':
        convert(a[1], a[2], a[3])
    elif a[0] == 'extract':
        reextract(a[1])
    elif a[0] == 'state':
        seed = int(a[a.index('--seed') + 1]) if '--seed' in a else 0
        state(a[1], a[2], a[3], seed)
    else:
        raise SystemExit(__doc__)


if __name__ == '__main__':
    main()
