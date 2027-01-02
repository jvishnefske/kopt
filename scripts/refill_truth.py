#!/usr/bin/env python3
"""Validation of the Rust approximate zone refill (rust/src/zoo/ir/refill.rs) against KiCad. Writes only under --out.

  bin/kpy-rs scripts/refill_truth.py --records R.jsonl --out DIR --boards REGEX --algos a,b,c [--par 4]
                                     [--corpus $KOPT_CORPUS or <repo>/corpus/cache] [--kopt-rs PATH]

Per (board, algorithm) of the records (seed 0; real boards only):
1. `zoo run --fills stale` (the scorer the records were made with): the output hash must equal the record's;
2. write-back + pcbnew apply on a copy of the state board (as scripts/zoo_truth.py), KiCad refill, KiCad unrouted
   per net, and the model of the refilled board (`kicad.model.json`: KiCad's fills of the output copper);
3. fast scores per net of the output: `stale` (today), `delta`, `full` (zone settings min_thickness / islands taken
   from the KiCad model when the input model lacks them), and `stale` on the KiCad model (exact fills: the
   connectivity model's own error); `zoo refill --truth` area comparison (per zone / layer symmetric difference).
Plus per board the untouched input (algo `input`): the same comparisons on the state board itself.
Output: DIR/refill_truth.json (rows) and a table on stdout.
"""
import argparse
import json
import re
import os
import shutil
import subprocess
import sys
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

HERE = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(HERE))
sys.path.insert(0, str(HERE / 'scripts'))

from kopt.safe_paths import checked_path, checked_program  # noqa: E402


def sh(cmd, **kw):
    r = subprocess.run([str(c) for c in cmd], capture_output=True, text=True, **kw)
    if r.returncode != 0:
        raise RuntimeError(f'{cmd[:3]}: exit {r.returncode}: {r.stderr[-1500:]}')
    return r.stdout


def kicad_job(pcb, out_model, out_json):
    """(board env) refill the board in place, KiCad unrouted per net, extract the model with KiCad's fills"""
    from kopt import connectivity, project
    from kopt.rs_bridge import export_model
    project.fill_zones(str(pcb))
    b = project.load_board(str(pcb))
    total, per = connectivity.unrouted(b, None, fill=False)
    export_model(str(pcb), str(out_model))
    Path(out_json).write_text(json.dumps({'unrouted': total, 'per_net': per}))


def apply_job(meta_pcb, raw, out_json_model, d, name):
    """(board env) write-back edits onto a copy of the state board"""
    import zoo_truth
    from kopt import rs_bridge
    edp = d / 'edits.json'
    pcb = zoo_truth.stage_board(meta_pcb, d / 'board', name)
    ed = json.loads(Path(edp).read_text())
    zoo_truth.remove_teardrops(pcb, ed.get('rip_teardrops', []))
    rs_bridge.apply_edits(str(pcb), str(edp), str(pcb))
    return pcb


def patch_settings(src_model, settings_model, dst):
    """copy the zone fill settings of settings_model onto src_model's zones (by net, layers, priority, name)"""
    m = json.loads(Path(src_model).read_text())
    s = json.loads(Path(settings_model).read_text())
    keys = ('min_thickness', 'island_mode', 'island_area', 'hatch')
    by = {}
    for z in s['zones']:
        by.setdefault((z['net'], tuple(z.get('layers', [])), z.get('priority', 0), z.get('name', '')), []).append(z)
    used = {}
    for z in m['zones']:
        k = (z['net'], tuple(z.get('layers', [])), z.get('priority', 0), z.get('name', ''))
        i = used.get(k, 0)
        used[k] = i + 1
        c = by.get(k, [])
        if i < len(c):
            for kk in keys:
                if kk in c[i]:
                    z[kk] = c[i][kk]
    Path(dst).write_text(json.dumps(m))


def fast(kopt, model, fills, extra=()):
    v = json.loads(sh([kopt, 'zoo', 'score', '--model', model, '--nets', '--fills', fills, *extra]))
    return {'unrouted': v['unrouted'], 'zone': v['zone_unrouted'], 'signal': v['signal_unrouted'], 'per_net': v['per_net'], 'ms': v['ms']}


def areas(kopt, model, truth, mode):
    v = json.loads(sh([kopt, 'zoo', 'refill', '--model', model, '--truth', truth, '--mode', mode]))
    z = [r for r in v['zones'] if r['truth_area'] > 0 or r['area'] > 0]
    ta = sum(r['truth_area'] for r in z)
    xa = sum(r['xor'] for r in z)
    return {'ms': round(v['ms'], 1), 'truth_area': round(ta, 2), 'xor_area': round(xa, 3), 'xor_pct': round(100 * xa / ta, 3) if ta else 0.0,
            'zones': [{k: (round(r[k], 3) if isinstance(r[k], float) else r[k]) for k in ('net', 'layer', 'priority', 'truth_area', 'xor_pct', 'truth_pieces', 'pieces')} for r in z]}


def job(a, bid, algo, rec, meta):
    d = Path(a.out) / re.sub(r'[^A-Za-z0-9_.-]', '_', bid) / algo
    d.mkdir(parents=True, exist_ok=True)
    row = {'board': bid, 'algo': algo}
    py = str(HERE / 'bin' / 'kpy-rs')
    me = str(Path(__file__).resolve())
    try:
        if algo == 'input':
            om = Path(meta['path'])
            pcb = Path(shutil.copy(meta['kicad_pcb'], d / (meta['name'] + '.kicad_pcb')))
            for ext in ('.kicad_pro', '.kicad_dru'):
                s = Path(meta['kicad_pcb']).with_suffix(ext)
                if s.exists():
                    shutil.copy(s, pcb.with_suffix(ext))
        else:
            om = d / 'out.json'
            if not (om.exists() and (d / 'run.json').exists()):
                rep = json.loads(sh([a.kopt_rs, 'zoo', 'run', '--algo', algo, '--model', meta['path'], '--seed', 0, '--budget', rec['budget'], '--wall', 180,
                                     '--fills', 'stale', '--out', om]))
                Path(d / 'run.json').write_text(json.dumps(rep))
            rep = json.loads(Path(d / 'run.json').read_text())
            row['rerun_hash_ok'] = rep['board_out'] == rec['board_out']
            row['record_fast'] = rec['score']['unrouted']
            sh([a.kopt_rs, 'zoo', 'writeback', '--raw', meta['path'], '--model', om, '--out', d / 'edits.json'])
            pcb = Path(sh([py, me, '--apply-job', meta['kicad_pcb'], meta['path'], d, meta['name']]).strip().splitlines()[-1])
        km, kj = d / 'kicad.model.json', d / 'kicad.json'
        if not (km.exists() and kj.exists()):
            sh([py, me, '--kicad-job', pcb, km, kj])
        k = json.loads(Path(kj).read_text())
        row['kicad'] = {'unrouted': k['unrouted'], 'per_net': k['per_net']}
        pm = d / 'out.p.json'
        patch_settings(om, km, pm)
        row['stale'] = fast(a.kopt_rs, om, 'stale')
        row['delta'] = fast(a.kopt_rs, pm, 'delta')
        row['full'] = fast(a.kopt_rs, pm, 'full')
        row['delta_cut'] = fast(a.kopt_rs, pm, 'delta-cut')
        row['exact'] = fast(a.kopt_rs, km, 'stale')
        row['exact_shape'] = fast(a.kopt_rs, km, 'stale', ['--shape-joins'])
        row['area_full'] = areas(a.kopt_rs, pm, km, 'full')
        row['area_delta'] = areas(a.kopt_rs, pm, km, 'delta')
        row['area_stale'] = {'xor_pct': None}
        for p in (d / 'board',):
            shutil.rmtree(p, ignore_errors=True)
    except Exception as e:  # noqa: BLE001
        row['error'] = str(e)[-1500:]
    return row


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--kicad-job', nargs=3)
    ap.add_argument('--apply-job', nargs=4)
    ap.add_argument('--records')
    ap.add_argument('--out')
    ap.add_argument('--boards', default='.')
    ap.add_argument('--algos', default='pathfinder-v1,incumbent-v2,escape-then-pathfinder')
    ap.add_argument('--par', type=int, default=4)
    ap.add_argument('--corpus', default=os.environ.get('KOPT_CORPUS', str(HERE / 'corpus' / 'cache')))
    ap.add_argument('--kopt-rs', default=str(HERE / 'rust' / 'target' / 'release' / 'kopt-rs'))
    a = ap.parse_args()
    if a.kicad_job:
        kicad_job(*map(checked_path, a.kicad_job))
        return
    if a.apply_job:
        p, raw, d, name = a.apply_job
        if os.path.basename(name) != name:
            raise SystemExit(f'--apply-job: {name} is not a plain file name')
        print(apply_job(checked_path(p), raw, None, Path(checked_path(d)), name))
        return
    a.out, a.corpus = checked_path(a.out), checked_path(a.corpus)
    a.kopt_rs = checked_program(a.kopt_rs)
    recs = [json.loads(l) for l in Path(checked_path(a.records)).read_text().splitlines(keepends=True) if l.strip()]
    algos = a.algos.split(',')
    jobs = {}
    for r in recs:
        m = r.get('meta')
        if not m or r['seed'] != 0 or m.get('kind') != 'real' or not re.search(a.boards, r['board']):
            continue
        for k in ('path', 'kicad_pcb'):
            m[k] = re.sub(r'^.*/corpus/cache', lambda _: a.corpus, m[k])
        if r['algo'] in algos:
            jobs[(r['board'], r['algo'])] = (r, m)
        jobs.setdefault((r['board'], 'input'), (r, m))
    Path(a.out).mkdir(parents=True, exist_ok=True)
    rows = []
    with ThreadPoolExecutor(a.par) as ex:
        futs = [ex.submit(job, a, b, al, r, m) for (b, al), (r, m) in sorted(jobs.items())]
        for f in futs:
            row = f.result()
            rows.append(row)
            Path(Path(a.out) / 'refill_truth.json').write_text(json.dumps(rows, indent=1))
            g = lambda k: row.get(k, {}).get('unrouted', '-')  # noqa: E731
            print(f"{row['board']:36s} {row['algo']:24s} kicad {g('kicad')!s:>5} stale {g('stale')!s:>5} delta {g('delta')!s:>5} full {g('full')!s:>5} exact {g('exact')!s:>5} exs {g('exact_shape')!s:>5}"
                  f"  xor% full {row.get('area_full', {}).get('xor_pct', '-')} delta {row.get('area_delta', {}).get('xor_pct', '-')}  {row.get('error', '')[:200]}", flush=True)


if __name__ == '__main__':
    main()
