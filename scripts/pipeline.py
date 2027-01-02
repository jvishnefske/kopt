#!/usr/bin/env python3
"""Chain `kopt-rs place` and `kopt-rs route` stages on copies of a board and score every stage with KiCad's own
unrouted count (DESIGN-AUTOROUTER section 15: "place -> route -> KiCad score; keep only if the KiCad count drops").

  pipeline.py --board LIVE.kicad_pcb --bin kopt-rs --config kopt.toml --out-dir DIR \
              --stage "route: --seed 0 --time-limit 600 --rip blockers ..." \
              --stage "place: --assign --maze-cap 5 ..." [--stage ...] [--keep-if-drops]

Per stage i (DIR/<i>_<kind>/): the current board is copied with the project's .kicad_pro / .kicad_dru, its model is
exported, the tool runs (`--model`, `--config` and the output paths are added here), the edits are applied to the copy,
zones are refilled and KiCad's unrouted count is taken (`kopt.connectivity.unrouted`). With --keep-if-drops a stage
whose count is not lower than the current one is dropped (the next stage starts from the board before it). A stage
written "place+: ..." or "route+: ..." is judged together with the stages after it, up to and including the next one
without "+": e.g. a fan-out that rips nets and the route run that puts them back are kept or dropped as one.
DIR/pipeline.json lists every stage with its count and verdict; DIR/final/<live board name> is the last accepted board.
The input board is only read. Run with the board-env python (bin/kpy-rs) so pcbnew and kopt import.
"""
import argparse
import json
import shlex
import shutil
import string
import subprocess
import sys
import time
from pathlib import Path

HERE = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(HERE))

from kopt.safe_paths import checked_path, checked_program  # noqa: E402

# options of a tool run that this script sets itself: a stage may not redirect them
OWN_FLAGS = ('--model', '--config', '--out', '--report', '--work')
# how an option (`--name`), a value or a negative number starts
FLAG_STARTS = ('--', './', *string.ascii_letters, *string.digits, *(f'-{d}' for d in string.digits))


def kicad_unrouted(pcb):
    p = subprocess.run([sys.executable, str(HERE / 'scripts' / 'kicad_unrouted.py'), str(pcb), str(pcb.parent / 'per.json')],
                       capture_output=True, text=True)
    if p.returncode != 0:
        raise SystemExit(f'kicad_unrouted failed ({p.returncode}): {p.stderr[-400:]}')
    return int(p.stdout.split('total')[1].split()[0])


def copy_project(board, dst_dir, proj_from):
    dst_dir.mkdir(parents=True, exist_ok=True)
    for ext in ('.kicad_pro', '.kicad_dru'):
        src = Path(proj_from).with_suffix(ext)
        if src.exists():
            shutil.copy(src, dst_dir / (Path(proj_from).stem + ext))
    out = dst_dir / Path(proj_from).with_suffix('.kicad_pcb').name
    shutil.copy(board, out)
    return out


def stage_flags(text):
    """the option list of a `--stage`: tuning options and their values only"""
    out = []
    for tok in shlex.split(text):
        if tok.startswith('/'):
            out.append(checked_path(tok))
            continue
        if not tok.startswith(FLAG_STARTS):
            raise SystemExit(f'--stage: {tok!r} is neither an option nor a plain value')
        if tok.split('=')[0] in OWN_FLAGS:
            raise SystemExit(f'--stage: {tok} is set by the pipeline itself')
        out.append(tok)
    return out


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--board', required=True)
    ap.add_argument('--bin', required=True)
    ap.add_argument('--config', required=True)
    ap.add_argument('--out-dir', required=True)
    ap.add_argument('--stage', action='append', default=[], help='"place: FLAGS" or "route: FLAGS"')
    ap.add_argument('--keep-if-drops', action='store_true')
    a = ap.parse_args()
    from kopt import rs_bridge, project
    out = Path(checked_path(a.out_dir))
    out.mkdir(parents=True, exist_ok=True)
    live = Path(checked_path(a.board))
    engine, config = checked_program(a.bin), checked_path(a.config)
    stages = [(kind, stage_flags(flags)) for kind, _, flags in (st.partition(':') for st in a.stage)]
    cur = copy_project(live, out / '0_start', live)
    count = kicad_unrouted(cur)
    log = [{'stage': 0, 'kind': 'start', 'kicad_unrouted': count, 'board': str(cur)}]
    print(f'start: kicad unrouted {count}', flush=True)
    # (board, count) the open group started from; None outside a group
    group = None
    for i, (kind, flags) in enumerate(stages, 1):
        kind = kind.strip()
        tentative = kind.endswith('+')
        kind = kind.rstrip('+')
        if group is None and tentative:
            group = (cur, count)
        if kind not in ('place', 'route'):
            raise SystemExit(f'--stage: unknown kind {kind!r} (place|route)')
        d = out / f'{i}_{kind}'
        src = copy_project(cur, d / 'in', live)
        model = d / 'model.json'
        rs_bridge.export_model(str(src), str(model))
        edits = d / 'edits.json'
        cmd = [engine, kind, '--model', str(model), '--config', config]
        if kind == 'place':
            cmd += ['--out', str(edits), '--report', str(d / 'report.json')]
        else:
            cmd += ['--work', str(d / 'work'), '--out', str(edits), '--quiet', '--no-telemetry']
        cmd += flags
        t0 = time.time()
        p = subprocess.run(cmd, capture_output=True, text=True)
        wall = round(time.time() - t0, 1)
        if p.returncode != 0 or not edits.exists():
            raise SystemExit(f'stage {i} ({kind}) failed: {(p.stderr or p.stdout)[-600:]}')
        res = copy_project(src, d / 'out', live)
        applied = rs_bridge.apply_edits(str(src), str(edits), str(res))
        project.fill_zones(str(res))
        c1 = kicad_unrouted(res)
        ref = group[1] if group is not None else count
        keep = tentative or (c1 < ref) or not a.keep_if_drops
        rec = {'stage': i, 'kind': kind + ('+' if tentative else ''), 'flags': shlex.join(flags), 'wall_s': wall, 'applied': applied, 'kicad_before': count,
               'kicad_unrouted': c1, 'kept': keep, 'tentative': tentative, 'judged_against': ref, 'board': str(res)}
        if kind == 'route':
            rec['router_metrics'] = json.loads(edits.read_text()).get('metrics')
        else:
            rep = json.loads((d / 'report.json').read_text())
            rec['place'] = {k: rep.get(k) for k in ('stats', 'zone_unrouted_before', 'zone_unrouted_after', 'edits', 'ripped_nets', 'moved_footprints')}
        log.append(rec)
        print(f"stage {i} {kind}{'+' if tentative else ''}: kicad {count} -> {c1} {'tentative' if tentative else ('kept' if keep else 'DROPPED')} ({wall} s)", flush=True)
        if keep:
            cur, count = res, c1
        elif group is not None:
            # the whole group is dropped: back to the board it started from
            cur, count = group
            for r in log:
                if r.get('group_open'):
                    r['kept'] = False
        if tentative:
            rec['group_open'] = True
        else:
            for r in log:
                r.pop('group_open', None)
            group = None
        (out / 'pipeline.json').write_text(json.dumps({'board': str(live), 'final_kicad_unrouted': count, 'stages': log}, indent=1))
    fin = copy_project(cur, out / 'final', live)
    (out / 'pipeline.json').write_text(json.dumps({'board': str(live), 'final_kicad_unrouted': count, 'final_board': str(fin), 'stages': log}, indent=1))
    print(f'final: kicad unrouted {count} -> {fin}')
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
