#!/usr/bin/env python3
"""Compare two kicad-cli DRC JSON reports by violation signature (severity, type, sorted item descriptions), as
scripts/handoff.py does, e.g. the live board against the final board of a two-stage hand-off (placement, then routing).

  drc_diff.py BEFORE.drc.json AFTER.drc.json      -> prints counts and the new signatures; exit 1 if any is new
"""
import collections
import json
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

from kopt.safe_paths import checked_path  # noqa: E402


def sigs(path):
    d = json.loads(Path(path).read_text())
    c = collections.Counter()
    sev = collections.Counter()
    for v in d['violations']:
        sev[v['severity']] += 1
        c[(v['severity'], v['type'], tuple(sorted(i['description'] for i in v['items'])))] += 1
    return c, sev, len(d.get('unconnected_items', []))


def main():
    a, sa, ua = sigs(checked_path(sys.argv[1]))
    b, sb, ub = sigs(checked_path(sys.argv[2]))
    new = b - a
    gone = a - b
    print(json.dumps({'before': dict(sa), 'after': dict(sb), 'unconnected_before': ua, 'unconnected_after': ub,
                      'new': sum(new.values()), 'gone': sum(gone.values())}))
    for k, n in new.items():
        print('NEW', n, k)
    return 1 if new else 0


if __name__ == '__main__':
    raise SystemExit(main())
