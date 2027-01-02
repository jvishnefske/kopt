#!/usr/bin/env python3
"""KiCad truth scoring of arena results (board env: bin/kpy-rs). Writes only under --out.

  zoo_truth.py --records R.jsonl --out DIR [--top K | --algos a,b,c] [--boards REGEX] [--seed S] [--kopt-rs PATH]

For every board in the records (corpus battles: each record carries its board's paths) and the K best algorithms
on it (by the fast rank key, seed S; or exactly --algos):
1. the run is repeated (`kopt-rs zoo run`, same algorithm / wrapper / seed / budget / wall cap); its board hash
   must equal the record's (`rerun_hash_ok`: the arena's determinism, checked again). Wrapped entries: the record's
   `wrap` (`std`, `std2` or the template; records without it are `std`, the only wrapper before 2026-11-26) is
   passed as `zoo run --wrap`; such an entry is named by `label`: `X+w` (std), `X+w2` (std2), `X+w[template]`;
2. real / rex boards: `kopt-rs zoo writeback` diffs the output against the raw model of the state's .kicad_pcb
   (by content, not uuid) and the edits are applied with pcbnew (`kopt.rs_bridge.apply_edits`, plus removal of
   the teardrops that went with ripped tracks) on a copy of the state board; synthetic boards: the start model is
   materialised (`scripts/model_to_board.py --extract`) and the edits go onto that board the same way;
3. `scripts/truth_score.py` logic: refill, KiCad unrouted, DRC with the signature diff against the start board.

Output: DIR/truth.json (one row per board x algorithm: fast counts from the record, KiCad counts, DRC diff,
agreement) and a table on stdout. `agree` = fast unrouted == KiCad unrouted. The legality numbers are
`kicad.drc_net_by_type` (out - base per type, > 0 only), their sum `drc_net_new` and `drc_capped` (types at KiCad's
199-per-type report cap on either side: their net is a lower bound); `drc_new` / `drc_gone` (signature diff) are
detail only, as capped or refill-renamed types churn there. `--keep-drc` keeps the DRC reports.
"""
import argparse
import collections
import json
import re
import shutil
import subprocess
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(HERE))
sys.path.insert(0, str(HERE / 'scripts'))

from kopt.safe_paths import checked_path, checked_program, checked_seconds  # noqa: E402


def key(r):
    s = r['score']
    return (s['unrouted'], s['via_violations'], s['illegal'], s['vias'], s['skew'], s['bends'], s['length'])


def label(r):
    """the entry's name with its wrapper (`zoo run --algo` accepts X+w / X+w2): std2 and std records of one router
    have the same `algo` (X+w) and differ only in `wrap`"""
    w = r.get('wrap')
    if not w or w == 'std':
        return r['algo']
    base = r['algo'][:-2] if r['algo'].endswith('+w') else r['algo']
    return base + '+w2' if w == 'std2' else f"{r['algo']}[{w}]"


def sh(cmd, **kw):
    r = subprocess.run([str(c) for c in cmd], capture_output=True, text=True, **kw)
    if r.returncode != 0:
        raise RuntimeError(f'{cmd[0]} {cmd[1:3]}: exit {r.returncode}: {r.stderr[-800:]}')
    return r.stdout


def remove_teardrops(pcb, tds):
    """delete the teardrop zones (net + outline bbox, mm) that went with ripped tracks"""
    import pcbnew
    from kopt.project import load_board
    from kopt.rs_bridge import _save
    if not tds:
        return 0
    b = load_board(str(pcb))
    want = {(t['net'], tuple(round(v * 1e6) for v in t['bbox'])) for t in tds}
    rm = []
    for z in b.Zones():
        try:
            if not z.IsTeardropArea():
                continue
        except Exception:
            continue
        bb = z.Outline().BBox()
        k = (z.GetNetname(), (bb.GetLeft(), bb.GetTop(), bb.GetRight(), bb.GetBottom()))
        if k in want:
            rm.append(z)
    for z in rm:
        b.Delete(z)
    _save(b, str(pcb))
    return len(rm)


def stage_board(src_pcb, d, name):
    d.mkdir(parents=True, exist_ok=True)
    src = Path(src_pcb)
    dst = d / (name + '.kicad_pcb')
    shutil.copy(src, dst)
    for ext in ('.kicad_pro', '.kicad_dru'):
        s = src.with_suffix(ext)
        if s.exists():
            shutil.copy(s, dst.with_suffix(ext))
    return dst


DRC_CAP = 199  # kicad-cli DRC reports at most this many violations of one type


def drc_types(sigs):
    """{type: count} from drc_diff.sigs' signature counter"""
    c = collections.Counter()
    for k, n in sigs.items():
        c[k[1]] += n
    return c


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--records', required=True)
    ap.add_argument('--out', required=True)
    ap.add_argument('--top', type=int, default=3)
    ap.add_argument('--algos')
    ap.add_argument('--boards')
    ap.add_argument('--seed', type=int, default=0)
    ap.add_argument('--kopt-rs', default=str(HERE / 'rust' / 'target' / 'release' / 'kopt-rs'))
    ap.add_argument('--writeback-kopt-rs', help='binary for `zoo writeback` (default: --kopt-rs; e.g. a newer write-back '
                    'with the frozen binary for the re-run)')
    ap.add_argument('--keep', action='store_true', help='keep the refilled copies and DRC reports')
    ap.add_argument('--keep-drc', action='store_true', help='keep only the DRC reports: <board>/base.drc.json and '
                    '<board>/<entry>/drc.json (per-item checks by position without a second KiCad pass)')
    ap.add_argument('--wall', type=float, default=180, help='wall cap of the re-run (s; the arena standard 180). A loaded machine may '
                    'need more: the cap is a safety deadline, budget-limited runs are deterministic without it')
    a = ap.parse_args()
    from kopt.project import kicad_cli
    from kopt import rs_bridge
    import truth_score
    import drc_diff
    cli = kicad_cli()
    out = Path(checked_path(a.out))
    wall_limit = checked_seconds(a.wall)
    engine = checked_program(a.kopt_rs)
    writeback_engine = checked_program(a.writeback_kopt_rs) if a.writeback_kopt_rs else engine
    out.mkdir(parents=True, exist_ok=True)
    recs = [json.loads(l) for l in Path(checked_path(a.records)).read_text().splitlines(keepends=True) if l.strip()]
    recs = [r for r in recs if r.get('meta') and r['seed'] == a.seed]
    by = {}
    for r in recs:
        by.setdefault(r['board'], {})[label(r)] = r
    rows = []
    for bid in sorted(by):
        if a.boards and not re.search(a.boards, bid):
            continue
        rs = by[bid]
        if a.algos:
            pick = [rs[x] for x in a.algos.split(',') if x in rs]
        else:
            pick = sorted(rs.values(), key=lambda r: (key(r), label(r)))[:a.top]
        meta = pick[0]['meta'] if pick else None
        if not meta:
            continue
        safe = re.sub(r'[^A-Za-z0-9_.-]', '_', bid)
        bd = out / safe
        bd.mkdir(exist_ok=True)
        # the start board: KiCad truth of the input (also the DRC base)
        try:
            if meta.get('kicad_pcb'):
                base_pcb = stage_board(meta['kicad_pcb'], bd / 'base', meta['name'])
                raw = meta['path']
            else:
                # synthetic: materialise the start model once; its re-extraction is the raw model the edits go on
                # (the Rust model does not carry every key model_to_board reads, e.g. pad shapes: never materialise
                # an output model directly)
                raw = bd / 'base.model.json'
                sh([sys.executable, HERE / 'scripts' / 'model_to_board.py', meta['path'], bd / 'base', '--name', meta['name'], '--extract', raw])
                base_pcb = bd / 'base' / (meta['name'] + '.kicad_pcb')
            base, base_drc = truth_score.score(base_pcb, bd / 'base_score', cli)
            base_sigs, _, _ = drc_diff.sigs(str(base_drc))
            base_types = drc_types(base_sigs)
            if a.keep_drc:
                shutil.copy(base_drc, bd / 'base.drc.json')
        except Exception as e:  # noqa: BLE001
            rows.append({'board': bid, 'algo': '-', 'error': f'base: {e}'})
            print(f'{bid}: base failed: {e}', flush=True)
            continue
        for r in pick:
            row = {'board': bid, 'algo': label(r), 'wrap': r.get('wrap'), 'kind': meta['kind'], 'state': meta.get('state'),
                   'fast': {k: r['score'][k] for k in ('unrouted', 'signal_unrouted', 'zone_unrouted', 'vias', 'via_violations')} | {'illegal': r['score'].get('illegal', 0)},
                   'fast_input': {k: r['input_score'][k] for k in ('unrouted', 'signal_unrouted', 'zone_unrouted')},
                   'kicad_input': {'unrouted': base['unrouted_total'], 'unrouted_nets': base['unrouted_nets']}}
            ad = bd / re.sub(r'[^A-Za-z0-9_.+-]', '_', label(r))[:120]
            if ad.exists():
                shutil.rmtree(ad)
            ad.mkdir()
            try:
                om = ad / 'out.model.json'
                cmd = [engine, 'zoo', 'run', '--algo', r['algo'], '--model', meta['path'], '--seed', r['seed'], '--budget', r['budget'], '--out', om]
                if r['algo'].endswith('+w'):
                    cmd += ['--wrap', r.get('wrap') or 'std']
                wall = next((e for e in r['events'] if e.get('event') == 'wall_cap'), None)
                if r.get('budget_spec') is not None:
                    cmd += ['--wall', wall_limit]
                rep = json.loads(sh(cmd))
                row['rerun_hash_ok'] = rep['board_out'] == r['board_out']
                row['wall_cap'] = wall is not None
                edp = ad / 'edits.json'
                wb = json.loads(sh([writeback_engine, 'zoo', 'writeback', '--raw', raw, '--model', om, '--out', edp]))
                row['writeback'] = wb
                pcb = stage_board(meta.get('kicad_pcb') or base_pcb, ad / 'board', meta['name'])
                ed = json.loads(Path(edp).read_text())
                row['teardrops_removed'] = remove_teardrops(pcb, ed.get('rip_teardrops', []))
                row['applied'] = rs_bridge.apply_edits(str(pcb), str(edp), str(pcb))
                res, drc_b = truth_score.score(pcb, ad / 'score', cli)
                sb, _, _ = drc_diff.sigs(str(drc_b))
                new, gone = sb - base_sigs, base_sigs - sb
                row['kicad'] = {'unrouted': res['unrouted_total'], 'unrouted_nets': res['unrouted_nets'], 'vias': res['vias'], 'tracks': res['tracks'],
                                'length_mm': res['length_mm'], 'drc_errors': res['drc']['errors'], 'drc_new': sum(new.values()), 'drc_gone': sum(gone.values()),
                                'drc_new_types': sorted({k[1] for k in new})}
                # H2: KiCad reports at most DRC_CAP violations of one type and signatures churn on refill, so the
                # signature diff over-counts; the net per type (out - base, > 0 only) is the legality number, a
                # lower bound for the types in drc_capped (at the cap on either side)
                out_types = drc_types(sb)
                net = {t: out_types[t] - base_types.get(t, 0) for t in out_types if out_types[t] > base_types.get(t, 0)}
                row['kicad'] |= {'drc_net_by_type': dict(sorted(net.items())), 'drc_net_new': sum(net.values()),
                                 'drc_capped': sorted(t for t in set(out_types) | set(base_types)
                                                      if max(out_types.get(t, 0), base_types.get(t, 0)) >= DRC_CAP)}
                if a.keep_drc:
                    shutil.copy(drc_b, ad / 'drc.json')
                fast_per = r['score'].get('per_net', {})
                kic_per = res['unrouted_per_net']
                row['per_net_disagree'] = {n: [fast_per.get(n, 0), kic_per.get(n, 0)] for n in sorted(set(fast_per) | set(kic_per)) if fast_per.get(n, 0) != kic_per.get(n, 0)}
                row['agree'] = row['fast']['unrouted'] == row['kicad']['unrouted']
                if not a.keep:
                    for p in (ad / 'score', ad / 'board'):
                        shutil.rmtree(p, ignore_errors=True)
            except Exception as e:  # noqa: BLE001
                row['error'] = str(e)[-1000:]
            rows.append(row)
            k = row.get('kicad', {})
            print(f"{bid:44s} {label(r):16s} fast {row['fast']['unrouted']:5d}  kicad {k.get('unrouted', '-')!s:>5}  drc_new {k.get('drc_new', '-')!s:>4}  net {k.get('drc_net_new', '-')!s:>4}"
                  f"  rerun {row.get('rerun_hash_ok')}  {row.get('error', '')[:80]}", flush=True)
            Path(out / 'truth.json').write_text(json.dumps(rows, indent=1))
        if not a.keep:
            shutil.rmtree(bd / 'base_score', ignore_errors=True)
    ok = [r for r in rows if 'kicad' in r]
    summary = {'rows': len(rows), 'scored': len(ok), 'agree': sum(r['agree'] for r in ok),
               'mean_abs_gap': round(sum(abs(r['fast']['unrouted'] - r['kicad']['unrouted']) for r in ok) / max(1, len(ok)), 3),
               'rerun_hash_ok': sum(1 for r in ok if r.get('rerun_hash_ok'))}
    Path(out / 'truth.json').write_text(json.dumps({'summary': summary, 'rows': rows}, indent=1))
    print(json.dumps(summary))


if __name__ == '__main__':
    main()
