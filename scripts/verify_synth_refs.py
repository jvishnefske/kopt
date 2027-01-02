#!/usr/bin/env python3
"""Cross-check corpus-gen's certified references with KiCad: materialise every `*.ref.json` under DIR
(scripts/model_to_board.py), run `kicad-cli pcb drc --refill-zones --severity-all`, and count copper errors
(everything except silk / library / courtyard-graphics warnings) and unconnected items. Board env (bin/kpy-rs).

  verify_synth_refs.py DIR --out verify.json [--work WORKDIR]
"""
import argparse
import collections
import json
import sys
import tempfile
from pathlib import Path

HERE = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(HERE))
sys.path.insert(0, str(HERE / 'scripts'))

import handoff  # noqa: E402
import model_to_board  # noqa: E402
from kopt.safe_paths import checked_path  # noqa: E402

IGNORE = {'lib_footprint_issues', 'lib_footprint_mismatch', 'silk_over_copper', 'silk_overlap', 'silk_edge_clearance',
          'text_height', 'text_thickness', 'missing_courtyard'}


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('dir')
    ap.add_argument('--out', required=True)
    ap.add_argument('--work')
    a = ap.parse_args()
    from kopt.project import kicad_cli
    cli = kicad_cli()
    out = Path(checked_path(a.out))
    work = Path(checked_path(a.work or tempfile.mkdtemp(prefix='verify-synth-')))
    res = []
    for ref in sorted(Path(checked_path(a.dir)).rglob('*.ref.json')):
        name = ref.name[:-len('.ref.json')]
        m = json.loads(ref.read_text())
        pcb = Path(model_to_board.materialise(m, str(work / name), 'syn'))
        d, sigs, sev = handoff.drc(cli, pcb)
        types = collections.Counter(v['type'] for v in d['violations'] if v['type'] not in IGNORE)
        rec = {'board': name, 'copper_violations': sum(types.values()), 'by_type': dict(types),
               'unconnected': len(d.get('unconnected_items', []))}
        res.append(rec)
        print(json.dumps(rec), flush=True)
        out.write_text(json.dumps(res, indent=1))
    bad = [r for r in res if r['copper_violations'] or r['unconnected']]
    print(f'{len(res)} references, {len(bad)} with KiCad copper violations or unconnected items')


if __name__ == '__main__':
    main()
