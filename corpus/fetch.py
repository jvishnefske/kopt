#!/usr/bin/env python3
"""Rebuild corpus/cache/ from corpus/manifest.toml + corpus/splits.toml (run with bin/kpy-rs: pcbnew + kopt).

  bin/kpy-rs corpus/fetch.py [--steps fetch,convert,states,rex,synth,probe,manifest] [--only REGEX] [--jobs N]

Steps (default: all, in this order):
  fetch     anonymous shallow sparse git checkout of each public board at its pinned commit (cache/src/<repo>/);
            git runs with GIT_CONFIG_GLOBAL=/dev/null (no credential helpers, no identity) and a generic user agent
  convert   copy board + .kicad_pro/.kicad_dru, load + save with the nix KiCad 10 (cache/conv/<name>/)
  states    reference / ripped / half (seed 0) per real board, zones refilled, models extracted
            (cache/<split>/real/<name>/<state>/)
  rex       the private rex states as-is (cache/train/rex/<name>/as-is/), from $KOPT_REX_DIR or the default dir
  synth     corpus-gen suite (cargo build --release in corpus-gen/), distributed by splits.toml
            (cache/<split>/synth/<group>/)
  extract   re-extract the model of every existing real / rex state with the current kopt/model.py (no rip, no
            save: the state boards stay as they are); state.json gets `model_features` and `layer_types`
  probe     Rust loader probe (`corpus-gen load`) on every model
  manifest  write the per-board stats and status back into manifest.toml (the `stats = {...}` / `status` lines)

Everything that fails is recorded with its reason in cache/index.json (and `status` in the manifest), never
dropped silently. Held-out material lands only under cache/heldout/.
"""
import argparse
import concurrent.futures as cf
import json
import os
import re
import shutil
import subprocess
import sys
import time
import tomllib
from pathlib import Path

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent
CACHE = HERE / 'cache'
STATES = ['reference', 'ripped', 'half']
GIT_ENV = dict(os.environ, GIT_CONFIG_GLOBAL='/dev/null', GIT_CONFIG_NOSYSTEM='1', GIT_TERMINAL_PROMPT='0')
GIT = ['git', '-c', 'http.userAgent=git/2.43.0', '-c', 'credential.helper=', '-c', 'user.name=corpus', '-c', 'user.email=corpus@localhost']


def load():
    man = tomllib.loads((HERE / 'manifest.toml').read_text())
    spl = tomllib.loads((HERE / 'splits.toml').read_text())
    return man, spl


def split_of(spl, kind, fam):
    for s in ('train', 'validation', 'heldout'):
        if fam in spl[kind][s]:
            return s
    return None


def check_splits(man, spl):
    fams = {b['split_family'] for b in man['board']}
    listed = [f for s in ('train', 'validation', 'heldout') for f in spl['real'][s]]
    dup = {f for f in listed if listed.count(f) > 1}
    missing = fams - set(listed)
    extra = set(listed) - fams
    if dup or missing or extra:
        raise SystemExit(f'splits.toml [real]: duplicated {sorted(dup)}, missing {sorted(missing)}, unknown {sorted(extra)}')
    sl = [g for s in ('train', 'validation', 'heldout') for g in spl['synthetic'][s]]
    if len(sl) != len(set(sl)):
        raise SystemExit('splits.toml [synthetic]: a group is listed twice')


def repo_dir(url):
    return CACHE / 'src' / url.split('://', 1)[1].replace('/', '__')


def run(cmd, timeout=None, **kw):
    return subprocess.run(cmd, capture_output=True, text=True, timeout=timeout, **kw)


def fetch_repo(url, commit, paths):
    d = repo_dir(url)
    d.mkdir(parents=True, exist_ok=True)
    if not (d / '.git').exists():
        run(GIT + ['init', '-q'], cwd=d, env=GIT_ENV)
        run(GIT + ['remote', 'add', 'origin', url], cwd=d, env=GIT_ENV)
    pats = []
    for p in paths:
        stem = p[:-len('.kicad_pcb')]
        pats += [p, stem + '.kicad_pro', stem + '.kicad_dru']
    pats += ['/LICENSE*', '/LICENCE*', '/COPYING*', '/README*']
    pats += [os.path.dirname(p) + '/LICENSE*' for p in paths if os.path.dirname(p)]
    run(GIT + ['sparse-checkout', 'set', '--no-cone'] + sorted(set(pats)), cwd=d, env=GIT_ENV)
    r = run(GIT + ['fetch', '-q', '--depth', '1', '--filter=blob:none', 'origin', commit], cwd=d, env=GIT_ENV, timeout=1800)
    if r.returncode != 0:
        return f'git fetch failed: {r.stderr.strip()[-300:]}'
    r = run(GIT + ['checkout', '-q', '--force', 'FETCH_HEAD'], cwd=d, env=GIT_ENV, timeout=1800)
    if r.returncode != 0:
        return f'git checkout failed: {r.stderr.strip()[-300:]}'
    head = run(GIT + ['rev-parse', 'HEAD'], cwd=d, env=GIT_ENV).stdout.strip()
    if head != commit:
        return f'checked out {head}, manifest pins {commit}'
    for p in paths:
        if not (d / p).exists():
            return f'{p} not in the repository at {commit}'
    return None


def kpy():
    return [sys.executable]


def ingest(args, timeout):
    t = time.time()
    try:
        r = run(kpy() + [str(HERE / 'ingest.py')] + args, timeout=timeout, cwd=str(ROOT))
    except subprocess.TimeoutExpired:
        return None, f'timeout after {timeout:.0f} s (pcbnew hung or too slow; the zone filler hung on this board in a manual run)'
    if r.returncode != 0:
        tail = [l for l in r.stderr.splitlines() if 'Debug:' not in l][-6:]
        return None, f'exit {r.returncode}: ' + ' | '.join(tail)[-500:]
    line = [l for l in r.stdout.splitlines() if l.startswith('{')]
    return (json.loads(line[-1]) if line else {}), None


def board_dirs(b, split):
    if b['source'] == 'local':
        return CACHE / split / 'rex' / b['name']
    return CACHE / split / 'real' / b['name']


def do_board(b, split, steps, idx):
    rec = idx.setdefault(b['name'], {})
    rec.update({'split': split, 'split_family': b['split_family'], 'source': b['source']})
    name = b['name']
    if b['source'] == 'git':
        src = repo_dir(b['url']) / b['path']
        if 'convert' in steps:
            if not src.exists():
                rec['status'] = 'failed: source missing (run the fetch step)'
                return rec
            conv = CACHE / 'conv' / name
            if conv.exists():
                shutil.rmtree(conv)
            res, err = ingest(['convert', str(src), str(conv), name], 3600)
            rec['convert'] = res or {'error': err}
            if err:
                rec['status'] = f'failed: convert: {err}'
                return rec
        if 'states' in steps:
            conv = CACHE / 'conv' / name / (name + '.kicad_pcb')
            if not conv.exists():
                rec['status'] = 'failed: not converted'
                return rec
            out = board_dirs(b, split)
            rec['states'] = {}
            for st in STATES:
                sd = out / st
                if sd.exists():
                    shutil.rmtree(sd)
                # generous for big boards, short enough that a hung zone fill (seen on orangecrab) fails the board
                limit = 300 + 60 * conv.stat().st_size / 1e6
                res, err = ingest(['state', str(conv), str(sd), st, '--seed', '0'], limit)
                rec['states'][st] = res or {'error': err}
                if err:
                    rec['status'] = f'failed: state {st}: {err}'
                    return rec
                st_json = json.loads((sd / 'state.json').read_text())
                rec['states'][st] = st_json
            rec['status'] = 'ok'
    elif b['source'] == 'local' and 'rex' in steps:
        d = Path(os.path.expanduser(os.environ.get(b.get('dir_env', ''), b['dir_default'])))
        src = d / b['path']
        if not src.exists():
            rec['status'] = f'failed: {src} not found'
            return rec
        out = board_dirs(b, split) / 'as-is'
        if out.exists():
            shutil.rmtree(out)
        stage = CACHE / 'conv' / name
        if stage.exists():
            shutil.rmtree(stage)
        stage.mkdir(parents=True)
        # read-only use of the live project: copy, never write there
        shutil.copy(src, stage / 'rex.kicad_pcb')
        for f in b.get('project_files', []):
            if (d / f).exists():
                shutil.copy(d / f, stage / f)
        res, err = ingest(['state', str(stage / 'rex.kicad_pcb'), str(out), 'as-is'], 3600)
        rec['states'] = {'as-is': res or {'error': err}}
        if err:
            rec['status'] = f'failed: rex: {err}'
            return rec
        rec['states']['as-is'] = json.loads((out / 'state.json').read_text())
        rec['status'] = 'ok'
    return rec


def do_extract(b, split, idx):
    rec = idx.setdefault(b['name'], {})
    out = board_dirs(b, split)
    if not out.exists():
        return rec
    errs = []
    for sd in sorted(p for p in out.iterdir() if p.is_dir()):
        limit = 300 + 60 * sum(f.stat().st_size for f in sd.glob('*.kicad_pcb')) / 1e6
        res, err = ingest(['extract', str(sd)], limit)
        if err:
            errs.append(f'{sd.name}: {err}')
            continue
        st = rec.setdefault('states', {}).setdefault(sd.name, {})
        st.update(json.loads((sd / 'state.json').read_text()))
    rec['extract'] = 'ok' if not errs else 'failed: ' + '; '.join(errs)
    rec['status'] = rec.get('status', 'ok')
    return rec


def do_synth(spl, idx):
    cg = ROOT / 'corpus-gen'
    r = run(['cargo', 'build', '--release', '--quiet'], cwd=cg)
    if r.returncode != 0:
        raise SystemExit('corpus-gen build failed:\n' + r.stderr[-2000:])
    tmp = CACHE / 'synth-all'
    if tmp.exists():
        shutil.rmtree(tmp)
    r = run([str(cg / 'target' / 'release' / 'corpus-gen'), 'suite', '--out', str(tmp)])
    if r.returncode != 0:
        raise SystemExit('corpus-gen suite failed:\n' + r.stderr[-2000:])
    suite = json.loads((tmp / 'suite.json').read_text())
    for k in [k for k in idx if k.startswith('synth:')]:
        del idx[k]
    for s in ('train', 'validation', 'heldout'):
        d = CACHE / s / 'synth'
        if d.exists():
            shutil.rmtree(d)
    groups = sorted({b['group'] for b in suite['boards']})
    for g in groups:
        s = split_of(spl, 'synthetic', g) or 'unassigned'
        dst = CACHE / s / 'synth' / g
        dst.parent.mkdir(parents=True, exist_ok=True)
        shutil.move(str(tmp / g), str(dst))
    for b in suite['boards']:
        s = split_of(spl, 'synthetic', b['group']) or 'unassigned'
        idx['synth:' + b['name']] = {'split': s, 'group': b['group'], 'family': b['family'], 'variant': b['variant'],
                                     'feasible': b['feasible'], 'stats': b['stats'], 'reference': b['reference'],
                                     'dir': str((CACHE / s / 'synth' / b['group']).relative_to(CACHE)), 'status': 'ok'}
    shutil.rmtree(tmp)


def do_probe(idx):
    exe = ROOT / 'corpus-gen' / 'target' / 'release' / 'corpus-gen'
    idx['_probe'] = {}
    for m in sorted(CACHE.glob('*/*/**/*.json')):
        if not (m.name.endswith('.model.json') or (m.parent.parent.name == 'synth' and not m.name.endswith('.meta.json'))):
            continue
        rel = str(m.relative_to(CACHE))
        r = run([str(exe), 'load', str(m)], timeout=600)
        ok = r.returncode == 0
        idx.setdefault('_probe', {})[rel] = json.loads(r.stdout) if ok else {'ok': False, 'error': r.stderr.strip()[-400:]}


def write_manifest(man, idx):
    """put stats/status lines into manifest.toml (after each [[board]]'s tags line)"""
    text = (HERE / 'manifest.toml').read_text()
    lines = [l for l in text.splitlines() if not l.startswith(('stats = ', 'status = '))]
    out, cur = [], None
    for l in lines:
        m = re.match(r'name = "(.+)"', l)
        if m:
            cur = m.group(1)
        out.append(l)
        if l.startswith('tags = ') and cur in idx:
            rec = idx[cur]
            out.append(f'status = {json.dumps(rec.get("status", "not built"))}')
            sts = rec.get('states') or {}
            ref = sts.get('reference') or sts.get('as-is')
            if isinstance(ref, dict) and 'layers' in ref:
                rip = sts.get('ripped', {})
                half = sts.get('half', {})
                feat = ref.get('features', {})
                notable = {k: v for k, v in feat.items() if v and k in ('arcs', 'blind_vias', 'micro_vias', 'custom_pads', 'chamfered_pads', 'trapezoid_pads', 'odd_angle_pads', 'teardrop_zones', 'net_tie_footprints', 'rule_areas', 'footprint_rule_areas', 'hatched_zones', 'non_axis_zones', 'outline_holes', 'padstack_modes', 'locked_tracks')}
                st = {'layers': ref['layers'], 'footprints': ref['footprints'], 'pads': ref['pads'], 'nets': ref['nets'],
                      'zone_nets': ref['zone_nets'], 'connections': ref['connections'],
                      'human_vias': ref['routing']['vias'], 'human_length_mm': ref['routing']['length_mm'],
                      'human_unrouted': ref['kicad_unrouted'], 'ripped_unrouted': rip.get('kicad_unrouted'),
                      'half_unrouted': half.get('kicad_unrouted')}
                st = {k: v for k, v in st.items() if v is not None}
                body = ', '.join(f'{k} = {json.dumps(v)}' for k, v in st.items())
                if notable:
                    body += ', features = { ' + ', '.join(f'{k} = {v}' for k, v in notable.items()) + ' }'
                out.append('stats = { ' + body + ' }')
    (HERE / 'manifest.toml').write_text('\n'.join(out) + '\n')
    tomllib.loads((HERE / 'manifest.toml').read_text())


HELDOUT_README = """# HELD-OUT SPLIT - do not point implementer agents here

Boards and models in this directory are the held-out part of the router-zoo corpus (corpus/splits.toml). They are
for the arena only and are used once per generation to measure the train -> held-out gap. Implementer agents must
not be given these paths, file names or statistics, and must not read, list or tune on anything below this
directory. If you are an implementer agent and you are reading this, stop and use corpus/cache/train/ instead.
"""


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--steps', default='fetch,convert,states,rex,synth,probe,manifest', help='also: extract (not in the default)')
    ap.add_argument('--only', default=None, help='regex on board names (real/rex steps)')
    ap.add_argument('--jobs', type=int, default=3)
    a = ap.parse_args()
    steps = set(a.steps.split(','))
    man, spl = load()
    check_splits(man, spl)
    CACHE.mkdir(exist_ok=True)
    (CACHE / 'heldout').mkdir(exist_ok=True)
    (CACHE / 'heldout' / 'README.md').write_text(HELDOUT_README)
    ip = CACHE / 'index.json'
    idx = json.loads(ip.read_text()) if ip.exists() else {}
    boards = [b for b in man['board'] if not a.only or re.search(a.only, b['name'])]
    # a family moved to another split in splits.toml: move its cached states along
    for b in man['board']:
        s = split_of(spl, 'real', b['split_family'])
        want = board_dirs(b, s)
        for other in ('train', 'validation', 'heldout'):
            have = board_dirs(b, other)
            if other != s and have.exists():
                want.parent.mkdir(parents=True, exist_ok=True)
                if want.exists():
                    shutil.rmtree(want)
                shutil.move(str(have), str(want))
                print(f'moved {b["name"]}: {other} -> {s}')
        if b['name'] in idx:
            idx[b['name']]['split'] = s
    if 'fetch' in steps:
        by_repo = {}
        for b in boards:
            if b['source'] == 'git':
                by_repo.setdefault((b['url'], b['commit']), []).append(b)
        for (url, commit), bs in sorted(by_repo.items()):
            t = time.time()
            err = fetch_repo(url, commit, [b['path'] for b in bs])
            print(f'fetch {url} @ {commit[:10]}: {err or "ok"} ({time.time() - t:.0f} s)', flush=True)
            for b in bs:
                idx.setdefault(b['name'], {})['fetch'] = err or 'ok'
                if err:
                    idx[b['name']]['status'] = f'failed: fetch: {err}'
    work = [b for b in boards if not str(idx.get(b['name'], {}).get('status', '')).startswith('failed: fetch')]
    if steps & {'convert', 'states', 'rex'}:
        with cf.ThreadPoolExecutor(max_workers=a.jobs) as ex:
            futs = {}
            for b in work:
                if b['source'] == 'local' and 'rex' not in steps:
                    continue
                if b['source'] == 'git' and not steps & {'convert', 'states'}:
                    continue
                s = split_of(spl, 'real', b['split_family'])
                futs[ex.submit(do_board, b, s, steps, idx)] = b['name']
            for f in cf.as_completed(futs):
                n = futs[f]
                try:
                    rec = f.result()
                except Exception as e:  # noqa: BLE001
                    rec = idx.setdefault(n, {})
                    rec['status'] = f'failed: {type(e).__name__}: {e}'
                print(f'{n}: {rec.get("status")}', flush=True)
                ip.write_text(json.dumps(idx, indent=1, sort_keys=True))
    if 'extract' in steps:
        with cf.ThreadPoolExecutor(max_workers=a.jobs) as ex:
            futs = {ex.submit(do_extract, b, split_of(spl, 'real', b['split_family']), idx): b['name'] for b in work
                    if not str(idx.get(b['name'], {}).get('status', '')).startswith('failed')}
            for f in cf.as_completed(futs):
                n = futs[f]
                try:
                    rec = f.result()
                except Exception as e:  # noqa: BLE001
                    rec = idx.setdefault(n, {})
                    rec['extract'] = f'failed: {type(e).__name__}: {e}'
                print(f'{n}: extract {rec.get("extract")}', flush=True)
                ip.write_text(json.dumps(idx, indent=1, sort_keys=True))
    if 'synth' in steps:
        do_synth(spl, idx)
        print('synthetic suite distributed', flush=True)
    if 'probe' in steps:
        do_probe(idx)
        bad = {k: v for k, v in idx['_probe'].items() if not v.get('ok')}
        print(f'loader probe: {len(idx["_probe"])} models, {len(bad)} rejected', flush=True)
        for k, v in bad.items():
            print('  REJECTED', k, v.get('error'))
    ip.write_text(json.dumps(idx, indent=1, sort_keys=True))
    if 'manifest' in steps:
        write_manifest(man, idx)
    failed = {k: v.get('status') for k, v in idx.items() if not k.startswith('_') and str(v.get('status', '')).startswith('failed')}
    print(json.dumps({'boards': len([k for k in idx if not k.startswith(('_', 'synth:'))]), 'failed': failed}, indent=1))


if __name__ == '__main__':
    main()
