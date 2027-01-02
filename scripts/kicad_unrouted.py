import sys, json
from pathlib import Path
sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
from kopt import connectivity as C
from kopt.project import load_board
from kopt.safe_paths import checked_path
try:
    b = load_board(checked_path(sys.argv[1]))   # a .kicad_pcb.new path loads as None and the zone fill segfaults (section 13, E11)
except ValueError as e:
    raise SystemExit(f'kicad_unrouted: {e}')
total, per = C.unrouted(b, None, fill=True)
Path(checked_path(sys.argv[2])).write_text(json.dumps(per))
print(sys.argv[1].split('/')[-1], 'kicad unrouted total', total, 'nets', len(per))
