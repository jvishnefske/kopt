"""kopt verify (board env): fill, DRC (JSON, schematic parity), ERC, netlist-vs-board diff (F8 dry run incl.
metadata), side / edge / keepout checks, metrics. Exit non-zero when a --gate fails (verify_board.sh never
failed on DRC).

All checks run on a staged full project copy: the input is never touched.
"""
import collections
import fnmatch
import json
import os
import sys
import xml.etree.ElementTree as ET

from . import project as P
from .config import rx
from pathlib import Path

GATES = ('drc', 'parity', 'erc', 'netlist', 'filters', 'edges', 'side', 'keepout', 'unrouted', 'overlaps')


def run_drc(pcb, out_json, parity=True):
    args = ['pcb', 'drc', '--format', 'json', '--severity-all', '-o', out_json]
    if parity:
        args.append('--schematic-parity')
    r = P.run_cli(args + [pcb])
    if not os.path.exists(out_json):
        raise RuntimeError(f'DRC failed: {r.stderr[-500:]}')
    d = json.loads(Path(out_json).read_text())
    hist = collections.Counter()
    sev = collections.Counter()
    for v in d.get('violations', []):
        hist[(v['type'], v['severity'])] += 1
        sev[v['severity']] += 1
    return {
        'histogram': {f'{t}/{s}': n for (t, s), n in sorted(hist.items())},
        'errors': sev.get('error', 0), 'warnings': sev.get('warning', 0),
        'unconnected_items': len(d.get('unconnected_items', [])),
        'parity': len(d.get('schematic_parity', [])),
        'parity_items': [p.get('description', '') + ' ' + ' '.join(i.get('description', '') for i in p.get('items', []))
                         for p in d.get('schematic_parity', [])][:200],
        'violations': d.get('violations', []),
    }


def run_erc(sch, out_json):
    r = P.run_cli(['sch', 'erc', '--format', 'json', '--severity-all', '-o', out_json, sch])
    if not os.path.exists(out_json):
        return {'error': r.stderr[-500:]}
    d = json.loads(Path(out_json).read_text())
    hist = collections.Counter()
    sev = collections.Counter()
    for sh in d.get('sheets', []):
        for v in sh.get('violations', []):
            hist[(v['type'], v['severity'])] += 1
            sev[v['severity']] += 1
    return {'histogram': {f'{t}/{s}': n for (t, s), n in sorted(hist.items())}, 'errors': sev.get('error', 0),
            'warnings': sev.get('warning', 0)}


def export_netlist(sch, out_xml):
    r = P.run_cli(['sch', 'export', 'netlist', '--format', 'kicadxml', '-o', out_xml, sch])
    if not os.path.exists(out_xml):
        raise RuntimeError(f'netlist export failed: {r.stderr[-500:]}')
    return out_xml


SKIP_FIELDS = {'Footprint', 'Reference', 'Value'}


def netlist_diff(model, xml_path):
    """F8 dry run: what 'Update PCB from Schematic' would change. Links by symbol path (F8 default), compares
    ref, value, footprint, fields, dnp / exclude-from-bom / exclude-from-pos-files, footprint filters and pad nets.
    Returns [(kind, ref, message)]."""
    t = ET.parse(xml_path)
    filters = {}
    for lp in t.iter('libpart'):
        fps = [f.text for f in lp.iter('fp') if f.text]
        filters[(lp.get('lib'), lp.get('part'))] = fps
    comps = {}
    for c in t.iter('comp'):
        sp = c.find('sheetpath')
        props = {p.get('name'): p.get('value') for p in c.findall('property')}
        if 'exclude_from_board' in props:
            continue
        path = sp.get('tstamps') + c.findtext('tstamps').split()[0]
        fields = {f.get('name'): (f.text or '') for f in c.iter('field')}
        ls = c.find('libsource')
        flt = filters.get((ls.get('lib'), ls.get('part')), []) if ls is not None else []
        if not flt and props.get('ki_fp_filters'):
            flt = props['ki_fp_filters'].split()
        comps[path] = dict(ref=c.get('ref'), value=c.findtext('value'), fp=c.findtext('footprint') or '',
                           dnp='dnp' in props, bom='exclude_from_bom' not in props,
                           pos='exclude_from_pos_files' not in props, filters=flt,
                           fields={k: v for k, v in fields.items() if k not in SKIP_FIELDS},
                           units=len(list(c.iter('unit'))))
    padnet = {}
    for n in t.iter('net'):
        for d in n.iter('node'):
            padnet[(d.get('ref'), d.get('pin'))] = n.get('name')

    def esc(s):
        return s.replace('/', '{slash}') if s.startswith(('unconnected-(', 'Net-(')) else s

    issues = []
    seen = set()
    for fp in model['footprints']:
        ref = fp['ref']
        c = comps.get(fp['path'])
        if c is None:
            if fp['attrs'].get('board_only'):
                continue
            issues.append(('extra', ref, f'no symbol with path {fp["path"]}: F8 deletes it (or relinks by ref)'))
            continue
        seen.add(fp['path'])
        if c['ref'] != ref:
            issues.append(('ref', ref, f'sch ref {c["ref"]}'))
        if c['value'] != fp['value']:
            issues.append(('value', ref, f'pcb {fp["value"]!r} sch {c["value"]!r}'))
        if c['fp'] != fp['lib_id']:
            issues.append(('footprint', ref, f'pcb {fp["lib_id"]} sch {c["fp"]!r}'))
        if c['dnp'] != fp['attrs']['dnp']:
            issues.append(('dnp', ref, f'pcb {fp["attrs"]["dnp"]} sch {c["dnp"]}'))
        if c['bom'] == fp['attrs']['exclude_bom']:
            issues.append(('bom', ref, f'pcb exclude {fp["attrs"]["exclude_bom"]} sch include {c["bom"]}'))
        if c['pos'] == fp['attrs']['exclude_pos']:
            issues.append(('pos_files', ref, f'pcb exclude {fp["attrs"]["exclude_pos"]} sch include {c["pos"]}'))
        if c['filters']:
            name = fp['lib_id'].split(':')[-1]
            if not any(fnmatch.fnmatchcase(name, f) or fnmatch.fnmatchcase(fp['lib_id'], f) for f in c['filters']):
                issues.append(('fp_filter', ref, f'{name} matches none of {c["filters"]}'))
        for k, v in c['fields'].items():
            if fp['fields'].get(k) != v:
                issues.append(('field', ref, f'{k}: pcb {fp["fields"].get(k)!r} sch {v!r}'))
        for p in fp['pads']:
            if not p['num']:
                continue
            want = padnet.get((c['ref'], p['num']))
            have = p['net']
            if want is None:
                if have:
                    issues.append(('net', ref, f'pad {p["num"]}: pcb {have!r} sch <no pin>'))
                continue
            if esc(want) != have:
                issues.append(('net', ref, f'pad {p["num"]}: pcb {have!r} sch {want!r}'))
    for path, c in comps.items():
        if path not in seen:
            issues.append(('missing', c['ref'], f'{c["value"]} {c["fp"]} not on board: F8 adds it'))
    return issues


def side_check(model, cfg, side_rule=None, bottom_allow=None):
    sc = cfg.get('side', {})
    rule = side_rule or sc.get('rule', 'any')
    allow = rx(bottom_allow or sc.get('bottom_allow'))
    if rule != 'top-only':
        return []
    return [f['ref'] for f in model['footprints']
            if f['side'] == 'B' and not (allow and allow.fullmatch(f['ref'])) and not f['attrs']['board_only']]


def keepout_check(model):
    """Footprints / pads / tracks / vias inside rule areas that forbid them (shapely)."""
    import shapely
    bad = []
    for ra in model['rule_areas']:
        g = shapely.union_all([shapely.Polygon(o['outer'], o['holes']) for o in ra['outline']])
        if ra.get('no_footprints'):
            for f in model['footprints']:
                if f['rule_areas'] and ra in f['rule_areas']:
                    continue
                for c in f['courtyard']:
                    if shapely.Polygon(c['outer']).intersection(g).area > 1e-6:
                        bad.append(('footprint', f['ref'], ra['name']))
        if ra.get('no_tracks'):
            for t in model['tracks']:
                if t['layer'] in ra['layers'] and shapely.LineString([t['a'], t['b']]).buffer(t['w'] / 2).intersects(g):
                    bad.append(('track', t['net'], ra['name']))
        if ra.get('no_vias'):
            for v in model['vias']:
                if shapely.Point(v['x'], v['y']).buffer(v['d'] / 2).intersects(g):
                    bad.append(('via', v['net'], ra['name']))
    return bad


def verify(ws, pcb=None, cfg=None, gates=None, nets=None, erc=True, parity=True, edge_args=None, side_rule=None,
           bottom_allow=None, drc_ignore=None, out=None, label='verify'):
    """Full verification of a candidate board (default: the work copy). Returns report dict (with 'gates')."""
    import pcbnew
    from . import model as M, metrics, edges
    cfg = cfg or {}
    src = pcb or ws.pcb
    staged = ws.stage(src, label)
    d = os.path.dirname(staged)
    b = P.fill_zones(staged)                      # refill before DRC (fills depend on routing)
    ws.restore_pro(d)
    mdl = M.extract(staged, b)
    rep = {'board': src, 'staged': staged}
    drc = run_drc(staged, os.path.join(d, 'drc.json'), parity=parity)
    ign = set(drc_ignore or [])
    drc_err = sum(1 for v in drc['violations'] if v['severity'] == 'error' and v['type'] not in ign)
    rep['drc'] = {k: v for k, v in drc.items() if k != 'violations'}
    rep['drc']['errors_counted'] = drc_err
    sch = os.path.join(d, ws.stem + '.kicad_sch')
    have_sch = os.path.exists(sch)
    if erc and have_sch:
        rep['erc'] = run_erc(sch, os.path.join(d, 'erc.json'))
    if have_sch:
        xml = export_netlist(sch, os.path.join(d, 'netlist.xml'))
        diff = netlist_diff(mdl, xml)
        f8 = [x for x in diff if x[0] != 'fp_filter']
        rep['netlist'] = {'issues': len(f8), 'by_kind': dict(collections.Counter(k for k, _, _ in diff)),
                          'filter_warnings': len(diff) - len(f8), 'items': [list(x) for x in diff[:300]]}
    ed = edges.survey(b, cfg, edges.parse_edge_args(edge_args))
    rep['edges'] = {r: {k: v for k, v in x.items() if k in ('fp', 'faces', 'edge', 'over', 'ok', 'source')} for r, x in ed.items()}
    rep['side'] = side_check(mdl, cfg, side_rule, bottom_allow)
    rep['keepout'] = keepout_check(mdl)
    m = metrics.compute(mdl, b, cfg, nets=nets)
    m['drc'] = drc_err
    m['parity'] = drc['parity']
    m['netlist'] = rep.get('netlist', {}).get('issues', 0)
    m['edge_fail'] = sum(1 for x in ed.values() if not x['ok'])
    m['side_fail'] = len(rep['side'])
    rep['metrics'] = metrics.public(m)
    rep['details'] = {k: m[k] for k in m if k.startswith('_') and k != '_unrouted_per_net'}
    rep['unrouted_per_net'] = m.get('_unrouted_per_net', {})
    g = {}
    for name in (gates or []):
        if name == 'drc':
            g[name] = drc_err == 0
        elif name == 'parity':
            g[name] = drc['parity'] == 0
        elif name == 'erc':
            g[name] = rep.get('erc', {}).get('errors', 0) == 0
        elif name == 'netlist':
            g[name] = rep.get('netlist', {}).get('issues', 0) == 0
        elif name == 'filters':
            g[name] = rep.get('netlist', {}).get('filter_warnings', 0) == 0
        elif name == 'edges':
            g[name] = m['edge_fail'] == 0
        elif name == 'side':
            g[name] = not rep['side']
        elif name == 'keepout':
            g[name] = not rep['keepout']
        elif name == 'unrouted':
            g[name] = m.get('unrouted', 0) == 0
        elif name == 'overlaps':
            g[name] = m.get('overlaps', 0) == 0
        else:
            raise SystemExit(f'unknown gate {name}; known: {",".join(GATES)}')
    rep['gates'] = g
    if out:
        with open(out, 'w') as f:
            json.dump(rep, f, indent=1, default=str)
    return rep


def print_report(rep, file=sys.stdout):
    p = lambda *a: print(*a, file=file)
    p('== DRC (errors counted: %d, warnings: %d, schematic parity: %d, DRC-listed unconnected: %d)' % (
        rep['drc']['errors_counted'], rep['drc']['warnings'], rep['drc']['parity'], rep['drc']['unconnected_items']))
    for k, v in rep['drc']['histogram'].items():
        p(f'  {v:6d}  {k}')
    if 'erc' in rep:
        p('== ERC errors %s warnings %s' % (rep['erc'].get('errors'), rep['erc'].get('warnings')))
        for k, v in rep['erc'].get('histogram', {}).items():
            p(f'  {v:6d}  {k}')
    if 'netlist' in rep:
        p('== netlist vs board (F8 dry run): %d F8 changes, %d footprint-filter warnings %s' % (
        rep['netlist']['issues'], rep['netlist']['filter_warnings'], rep['netlist']['by_kind']))
        for k, r, msg in rep['netlist']['items'][:40]:
            p(f'  {k:10s} {r:8s} {msg}')
    p('== edges')
    for r, x in sorted(rep['edges'].items()):
        p(f'  {r:6s} {x["fp"][:32]:32s} faces {x["faces"]} edge {x["edge"]} front {x["over"]:+.2f} {"ok" if x["ok"] else "FAIL"} ({x["source"]})')
    p('== side rule violations: %s' % (', '.join(rep['side']) or 'none'))
    p('== keepout violations: %d' % len(rep['keepout']))
    p('== metrics')
    for k, v in rep['metrics'].items():
        p(f'  {k:16s} {v}')
    if rep['gates']:
        p('== gates: ' + ' '.join(f'{k}={"PASS" if v else "FAIL"}' for k, v in rep['gates'].items()))
