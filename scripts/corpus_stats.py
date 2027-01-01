#!/usr/bin/env python3
"""Corpus table from corpus/cache/index.json (real + rex boards) and the synthetic meta files.

  corpus_stats.py [--cache corpus/cache] [--all] [--split train|validation|heldout] [--kind real|synth|rex] [--md]

Columns: board, split, kind, layers, nets, pads, connections to route in each start state (KiCad unrouted for
real boards: ripped / half / reference or as-is; corpus-gen checker count for synthetic boards: start state, and
`0*` = a certified zero-unrouted reference exists), human (reference) vias and track length; `types` (KiCad layer types informative: some layer power / mixed) and
`feat` (model features of the reference state: T teardrops, N net ties, P pads with several outlines / per-layer
shapes, S padstack modes, B blind/buried vias, U micro vias, G copper graphics, A arcs; `.` none).
Held-out rows are hidden unless --all (implementer agents must not see them); their count is still printed.
"""
import argparse
import json
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(HERE))

from kopt.safe_paths import checked_path  # noqa: E402


FEAT = [('teardrop_zones', 'T'), ('net_tie_footprints', 'N'), ('multi_shape_pads', 'P'), ('padstack_modes', 'S'),
        ('blind_vias', 'B'), ('micro_vias', 'U'), ('copper_graphics', 'G'), ('arcs', 'A')]


def feat_flags(st):
    """model features (kopt/model.py `features`, re-extracted states): one letter per feature present"""
    f = st.get('model_features')
    if f is None:
        return None
    return ''.join(c for k, c in FEAT if f.get(k)) or '.'


def type_flag(st):
    """layer types: 'typed' when some copper layer is power / mixed (informative), 'sig' when all are signal"""
    t = st.get('layer_types')
    if not t:
        return None
    return 'typed' if any(v in ('power', 'mixed') for v in t.values()) else 'sig'


def rows(cache):
    idx = json.loads((cache / 'index.json').read_text()) if (cache / 'index.json').exists() else {}
    out = []
    for name, r in sorted(idx.items()):
        if name.startswith(('_', 'synth:')):
            continue
        sts = r.get('states') or {}
        ref = sts.get('reference') or sts.get('as-is') or {}
        kind = 'rex' if r.get('source') == 'local' else 'real'
        if 'layers' not in ref:
            out.append({'board': name, 'split': r.get('split'), 'kind': kind, 'status': r.get('status')})
            continue
        def u(s):
            v = sts.get(s, {})
            return v.get('kicad_unrouted') if isinstance(v, dict) else None
        out.append({'board': name, 'split': r.get('split'), 'kind': kind, 'status': r.get('status'),
                    'layers': ref['layers'], 'nets': ref['nets'], 'pads': ref['pads'], 'conns': ref['connections'],
                    'ripped': u('ripped'), 'half': u('half'), 'ref': u('reference') if kind == 'real' else u('as-is'),
                    'vias': ref['routing']['vias'], 'length_mm': ref['routing']['length_mm'],
                    'model_mb': round(ref.get('model_bytes', 0) / 1e6, 1), 'feat': feat_flags(ref), 'types': type_flag(ref)})
    for meta in sorted(cache.glob('*/synth/*/*.meta.json')):
        m = json.loads(meta.read_text())
        st = m['stats']
        ref = m.get('reference') or {}
        split = meta.parts[-4]
        out.append({'board': m['name'], 'split': split, 'kind': 'synth', 'status': 'ok', 'layers': st['layers'],
                    'nets': st['nets'], 'pads': st['pads'], 'conns': st['connections'], 'ripped': st['start_unrouted'],
                    'half': None, 'ref': '0*' if m['feasible'] == 'known' else None,
                    'vias': ref.get('vias'), 'length_mm': ref.get('length_mm'), 'model_mb': round(meta.with_name(m['files']['start']).stat().st_size / 1e6, 2)})
    return out


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--cache', default=str(HERE / 'corpus' / 'cache'))
    ap.add_argument('--all', action='store_true')
    ap.add_argument('--split')
    ap.add_argument('--kind')
    ap.add_argument('--md', action='store_true')
    a = ap.parse_args()
    rs = rows(Path(checked_path(a.cache)))
    hidden = [r for r in rs if r['split'] == 'heldout']
    if not a.all:
        rs = [r for r in rs if r['split'] != 'heldout']
    if a.split:
        rs = [r for r in rs if r['split'] == a.split]
    if a.kind:
        rs = [r for r in rs if r['kind'] == a.kind]
    cols = ['board', 'split', 'kind', 'layers', 'nets', 'pads', 'conns', 'ripped', 'half', 'ref', 'vias', 'length_mm', 'model_mb', 'types', 'feat']
    f = lambda v: '-' if v is None else str(v)
    if a.md:
        print('| ' + ' | '.join(cols) + ' |')
        print('|' + '---|' * len(cols))
        for r in rs:
            print('| ' + ' | '.join(f(r.get(c)) for c in cols) + ' |' + ('' if r.get('status') == 'ok' else f' {r.get("status")}'))
    else:
        w = {c: max(len(c), *(len(f(r.get(c))) for r in rs)) if rs else len(c) for c in cols}
        print('  '.join(c.ljust(w[c]) for c in cols))
        for r in rs:
            line = '  '.join(f(r.get(c)).ljust(w[c]) for c in cols)
            if r.get('status') != 'ok':
                line += f'  [{r.get("status")}]'
            print(line)
    by = {}
    for r in (rs if a.all else rs + hidden):
        by.setdefault((r['split'], r['kind']), 0)
        by[(r['split'], r['kind'])] += 1
    fr = [r for r in rs if r.get('feat')]
    if fr:
        print('\nfeatures (shown rows):', ', '.join(f'{k} {sum(1 for r in fr if c in r["feat"])}' for k, c in FEAT),
              f'| layer types informative {sum(1 for r in fr if r.get("types") == "typed")} of {len(fr)}')
    print('\ncounts:', ', '.join(f'{s}/{k}: {n}' for (s, k), n in sorted(by.items())))
    if not a.all and hidden:
        print(f'({len(hidden)} held-out rows hidden; --all shows them)')


if __name__ == '__main__':
    main()
