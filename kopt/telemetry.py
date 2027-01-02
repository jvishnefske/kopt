"""Trial telemetry for training a hyperparameter / algorithm-configuration model later (board env).

Every kopt command run is one *trial*. Records are local only (never sent anywhere) and append-only:

    $KOPT_TELEMETRY (default $XDG_DATA_HOME/kopt/telemetry, i.e. ~/.local/share/kopt/telemetry)
      trials.jsonl                 one summary line per finished trial (flock-appended)
      trials/<id>/trial.json       full record (schema below)
      trials/<id>/progress.jsonl.gz  every runner event (iterations, heartbeats, solver solutions/slices)
      trials/<id>/nets.json.gz     per-net outcome on the result board (routed, unrouted, vias, length, layers)
      trials/<id>/moves.json.gz    per-footprint displacement input -> result (placement)

trial.json (schema 1):
  id, parent (pipeline parent trial), group (pipeline step/variant/seed), cmd, argv, status, exit_code, error
  params      every resolved CLI argument (defaults included); params_explicit: the ones set on the command line
  config      kopt.toml contents + sha256
  instance    board features (size, layers, parts, pads, nets, fan-out, BGA / fine-pitch counts, rule minimums,
              routed fraction at start, HPWL density) + input board sha256
  env         kopt version + git commit/dirty, python, KiCad, ortools, numba, cpu model/count, memory, threads
  curve       [{t, cpu, key, metrics, event}] on every improvement / tie / checkpoint re-score (learning curve)
  jobs        solver worker jobs: kind, budget, wall, status, obj, bound, #solutions, #slices
  result      stop reason, best key + rank order, best metrics, regressions, published path, report scalars
  resources   wall s, cpu s (self + children), peak RSS (self, children)

Disable with --no-telemetry or KOPT_TELEMETRY=off.
"""
import datetime
import fcntl
import gzip
import hashlib
import json
import os
import platform
import resource
import socket
import subprocess
import sys
import time
import uuid
from pathlib import Path

SCHEMA = 1
CURRENT = None          # the trial of this process (set by cli.main)


def store_dir():
    v = os.environ.get('KOPT_TELEMETRY')
    if v and v.lower() in ('off', '0', 'no', 'false'):
        return None
    if v:
        return os.path.abspath(v)
    base = os.environ.get('XDG_DATA_HOME') or os.path.join(os.path.expanduser('~'), '.local', 'share')
    return os.path.join(base, 'kopt', 'telemetry')


def sha256_file(p, limit=None):
    h = hashlib.sha256()
    try:
        with open(p, 'rb') as f:
            for b in iter(lambda: f.read(1 << 20), b''):
                h.update(b)
    except OSError:
        return None
    return h.hexdigest()


def cpu_times():
    s = resource.getrusage(resource.RUSAGE_SELF)
    c = resource.getrusage(resource.RUSAGE_CHILDREN)
    return {'self': round(s.ru_utime + s.ru_stime, 3), 'children': round(c.ru_utime + c.ru_stime, 3),
            'rss_self_mb': round(s.ru_maxrss / 1024, 1), 'rss_children_mb': round(c.ru_maxrss / 1024, 1)}


def _scalar(v):
    return isinstance(v, (int, float, str, bool)) or v is None


def _jsonable(v, depth=0):
    if _scalar(v):
        return v
    if depth > 4:
        return str(v)
    if isinstance(v, dict):
        return {str(k): _jsonable(x, depth + 1) for k, x in v.items()}
    if isinstance(v, (list, tuple, set)):
        return [_jsonable(x, depth + 1) for x in v]
    return str(v)


def numeric(m):
    """Numeric public metrics only (what models train on)."""
    return {k: v for k, v in (m or {}).items() if not k.startswith('_') and isinstance(v, (int, float))
            and not isinstance(v, bool)}


# ---------------------------------------------------------------- environment / versions
def _git(home):
    try:
        rev = subprocess.run(['git', '-C', home, 'rev-parse', 'HEAD'], capture_output=True, text=True, timeout=5).stdout.strip()
        dirty = bool(subprocess.run(['git', '-C', home, 'status', '--porcelain', '--', 'kopt'], capture_output=True,
                                    text=True, timeout=5).stdout.strip())
        return rev or None, dirty
    except Exception:
        return None, None


def _solver_versions(cache_dir):
    py = os.environ.get('KOPT_SOLVER_PY')
    if not py:
        return {}
    cp = os.path.join(cache_dir, 'solver_versions.json') if cache_dir else None
    try:
        if cp and os.path.exists(cp):
            c = json.loads(Path(cp).read_text())
            if c.get('py') == py:
                return c['v']
        probe = ('import ortools, numpy, json; print(json.dumps({"ortools": ortools.__version__, '
                 '"numpy_solver": numpy.__version__}))')
        out = subprocess.run([py, '-c', probe], capture_output=True, text=True, timeout=30)
        v = json.loads(out.stdout.strip().splitlines()[-1])
        if cp:
            Path(cp).write_text(json.dumps({'py': py, 'v': v}))
        return v
    except Exception:
        return {}


def environment(threads=None, cache_dir=None):
    from . import __version__
    home = os.environ.get('KOPT_HOME') or os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
    rev, dirty = _git(home)
    env = {'kopt': __version__, 'git': rev, 'git_dirty': dirty, 'python': platform.python_version(),
           'platform': platform.platform(), 'cpu_count': os.cpu_count(), 'threads': threads,
           'host': hashlib.sha256(socket.gethostname().encode()).hexdigest()[:12]}
    try:
        for line in Path('/proc/cpuinfo').read_text().splitlines(keepends=True):
            if line.startswith('model name'):
                env['cpu_model'] = line.split(':', 1)[1].strip(); break
        for line in Path('/proc/meminfo').read_text().splitlines(keepends=True):
            if line.startswith('MemTotal'):
                env['mem_gb'] = round(int(line.split()[1]) / 1e6, 1); break
        env['loadavg'] = os.getloadavg()
    except Exception:
        pass  # telemetry is best effort: a host without /proc leaves these fields out
    for mod in ('pcbnew', 'numba', 'shapely', 'numpy', 'scipy'):
        m = sys.modules.get(mod)
        if m is not None:
            env[mod] = m.Version() if mod == 'pcbnew' else getattr(m, '__version__', None)
    env.update(_solver_versions(cache_dir))
    return env


# ---------------------------------------------------------------- instance features
def instance_features(model, board=None):
    """Board features that make trials comparable across projects (inputs to a configuration model)."""
    import math
    f = {}
    x0, y0, x1, y1 = model['outline_bbox']
    W, H = x1 - x0, y1 - y0
    f.update(width=round(W, 3), height=round(H, 3), area=round(W * H, 2), outlines=len(model['outline']),
             outline_vertices=sum(len(o['outer']) for o in model['outline']), layers=len(model['layers']),
             thickness=model.get('thickness'))
    fps = model['footprints']
    npads = [len(fp['pads']) for fp in fps]
    f.update(footprints=len(fps), pads=sum(npads), max_pads=max(npads or [0]),
             smd=sum(1 for fp in fps if fp['attrs']['smd']), tht=sum(1 for fp in fps if fp['attrs']['tht']),
             bottom=sum(1 for fp in fps if fp['side'] == 'B'), locked=sum(1 for fp in fps if fp['locked']))
    f['pad_density_cm2'] = round(f['pads'] / max(1e-9, W * H / 100), 3)
    # pitch per footprint (min centre distance between its pads), area arrays and fine pitch
    big = fine = 0
    pitches = []
    for fp in fps:
        ps = [(p['x'], p['y']) for p in fp['pads'] if p['layers']]
        if len(ps) < 2:
            continue
        ps.sort()
        best = math.inf
        for i in range(len(ps)):
            for j in range(i + 1, min(len(ps), i + 12)):
                best = min(best, math.hypot(ps[i][0] - ps[j][0], ps[i][1] - ps[j][1]))
        if best < math.inf:
            pitches.append(best)
            fine += best <= 0.5 + 1e-6
        xs = {round(p[0], 2) for p in ps}; ys = {round(p[1], 2) for p in ps}
        if len(ps) >= 36 and len(xs) >= 6 and len(ys) >= 6:
            big += 1
    f.update(area_array_parts=big, fine_pitch_parts=fine, min_pitch=round(min(pitches), 4) if pitches else None)
    # nets
    pins = {}
    for fp in fps:
        for p in fp['pads']:
            if p['net']:
                pins[p['net']] = pins.get(p['net'], 0) + 1
    multi = [n for n, k in pins.items() if k >= 2]
    zn = {z['net'] for z in model['zones'] if z['net']}
    fan = sorted(pins[n] for n in multi)
    f.update(nets=len(model['nets']), nets_multi=len(multi), zone_nets=len(zn & set(multi)),
             two_pin_nets=sum(1 for k in fan if k == 2), max_fanout=fan[-1] if fan else 0,
             mean_fanout=round(sum(fan) / len(fan), 3) if fan else 0, connections=sum(k - 1 for k in fan),
             netclasses=len(model['netclasses']))
    from .rules import Rules
    from .metrics import hpwl
    from .route.diffpairs import detect
    r = Rules(model)
    f.update(min_clearance=min(r.clearance(n) for n in model['nets']) if model['nets'] else None,
             min_track=min(r.width(n) for n in model['nets']) if model['nets'] else None,
             min_via=min(r.via(n)[0] for n in model['nets']) if model['nets'] else None,
             via_types=','.join(r.via_types), copper_edge=r.copper_edge, hole_clearance=r.hole_clearance,
             diff_pairs=len(detect(list(model['nets']))), rule_areas=len(model['rule_areas']),
             zones=len(model['zones']), tracks=len(model['tracks']), vias=len(model['vias']))
    h = hpwl(model)
    f.update(hpwl=h, hpwl_density=round(h / max(1e-9, W * H), 4))
    if board is not None:
        try:
            from .connectivity import pad_components
            comps = pad_components(board, fill=False)
            done = sum(1 for v in comps.values() if len(v) == 1)
            f.update(nets_connected=done, unrouted=sum(len(v) - 1 for v in comps.values()),
                     routed_fraction=round(done / max(1, len(comps)), 4))
        except Exception as e:
            f['connectivity_error'] = repr(e)
    return f


# ---------------------------------------------------------------- per-net / per-footprint outcomes
def net_outcomes(model, board=None):
    import collections
    from .geom import dist
    out = {}
    pins = collections.Counter(p['net'] for fp in model['footprints'] for p in fp['pads'] if p['net'])
    zn = {z['net'] for z in model['zones'] if z['net']}
    per = {}
    if board is not None:
        from .connectivity import pad_components
        per = {n: len(c) - 1 for n, c in pad_components(board, fill=True).items()}
    L = collections.defaultdict(float); V = collections.Counter(); LY = collections.defaultdict(set)
    S = collections.Counter()
    for t in model['tracks']:
        L[t['net']] += dist(t['a'], t['b']); LY[t['net']].add(t['layer']); S[t['net']] += 1
    for v in model['vias']:
        V[v['net']] += 1
    for n, k in pins.items():
        if k < 2:
            continue
        out[n] = {'class': model['nets'].get(n, {}).get('class'), 'pins': k, 'zone': n in zn,
                  'unrouted': per.get(n, 0), 'routed': per.get(n, 0) == 0, 'length': round(L[n], 4),
                  'segments': S[n], 'vias': V[n], 'layers': sorted(LY[n])}
    return out


def footprint_moves(m0, m1):
    a = {f['ref']: f for f in m0['footprints']}
    out = {}
    for f in m1['footprints']:
        g = a.get(f['ref'])
        if g is None:
            continue
        dx, dy = round(f['x'] - g['x'], 6), round(f['y'] - g['y'], 6)
        dr = round((f['rot'] - g['rot']) % 360, 3)
        if dx or dy or dr or f['side'] != g['side']:
            out[f['ref']] = {'dx': dx, 'dy': dy, 'drot': dr, 'flip': f['side'] != g['side'], 'pads': len(f['pads'])}
    return out


# ---------------------------------------------------------------- the trial
class Trial:
    def __init__(self, cmd, args, argv, explicit, root=None):
        self.root = root if root is not None else store_dir()
        self.id = datetime.datetime.now().strftime('%Y%m%dT%H%M%S') + '-' + uuid.uuid4().hex[:8]
        self.t0 = time.time()
        self.cpu0 = cpu_times()
        self.rec = {
            'schema': SCHEMA, 'id': self.id, 'started': datetime.datetime.now().isoformat(timespec='seconds'),
            'parent': os.environ.get('KOPT_PARENT_TRIAL'),
            'group': {k: os.environ.get(e) for k, e in (('step', 'KOPT_PIPELINE_STEP'), ('variant', 'KOPT_VARIANT'),
                                                        ('run', 'KOPT_PIPELINE_RUN')) if os.environ.get(e)},
            'cmd': cmd, 'argv': list(argv),
            'params': {k: _jsonable(v) for k, v in sorted(vars(args).items()) if k not in ('func',)},
            'params_explicit': sorted(explicit), 'curve': [], 'jobs': [], 'events': {},
        }
        self.work = None
        self.input_model = None
        self.runner = None
        self.report = None
        self.published = None

    # -- context
    def set_context(self, ctx):
        """Called by cli.Ctx once the workspace and config exist: config, instance features, env."""
        self.work = ctx.work
        cfg = {k: v for k, v in ctx.cfg.items() if not k.startswith('_')}
        blob = json.dumps(cfg, sort_keys=True, default=str)
        self.rec['config'] = {'path': ctx.cfg.get('_path'), 'sha256': hashlib.sha256(blob.encode()).hexdigest(),
                              'values': _jsonable(cfg)}
        self.rec['project'] = {'src_dir': ctx.ws.src_dir, 'stem': ctx.ws.stem, 'work': ctx.work,
                               'board_sha256': sha256_file(ctx.ws.src_pcb)}
        try:
            import pcbnew
            from . import model as M
            b = pcbnew.LoadBoard(ctx.ws.pcb)
            self.input_model = M.extract(ctx.ws.pcb, b)
            self.rec['instance'] = instance_features(self.input_model, b)
        except Exception as e:
            self.rec['instance'] = {'error': repr(e)}
        self.rec['env'] = environment(getattr(ctx.a, 'threads', None), self.root)

    def attach(self, runner):
        self.runner = runner
        self.rec['rank_order'] = [f'{"-" if s < 0 else ""}{n}' for n, s in runner.order]

    # -- streaming hooks (called by Runner)
    def on_event(self, event):
        e = self.rec['events']
        e[event] = e.get(event, 0) + 1

    def on_offer(self, verdict, key, metrics, label, t):
        c = cpu_times()
        self.rec['curve'].append({'t': round(t, 3), 'cpu': round(c['self'] + c['children'] - self.cpu0['self']
                                                                 - self.cpu0['children'], 3),
                                  'event': verdict, 'key': list(key), 'label': label, 'metrics': numeric(metrics)})

    def on_rescore(self, key, metrics, t):
        self.rec['curve'].append({'t': round(t, 3), 'event': 'rescore', 'key': list(key), 'metrics': numeric(metrics)})

    def on_job(self, job, result, wall, counts):
        keep = {k: v for k, v in job.items() if _scalar(v) and k not in ('result_path',)}
        res = {k: v for k, v in (result or {}).items() if _scalar(v) and k not in ('trace', 'payload_path')}
        self.rec['jobs'].append({'job': keep, 'result': res, 'wall': round(wall, 3), 'messages': counts})

    def set_report(self, report, published):
        self.report = report
        self.published = published

    # -- finish
    def finish(self, exit_code=0, error=None, interrupted=False):
        if self.root is None:
            return None
        rec = self.rec
        rec['ended'] = datetime.datetime.now().isoformat(timespec='seconds')
        rec['exit_code'] = exit_code
        rec['status'] = 'interrupted' if interrupted else ('error' if error else ('ok' if exit_code == 0 else 'fail'))
        if error:
            rec['error'] = error[-4000:]
        c = cpu_times()
        rec['resources'] = {'wall': round(time.time() - self.t0, 3),
                            'cpu_self': round(c['self'] - self.cpu0['self'], 3),
                            'cpu_children': round(c['children'] - self.cpu0['children'], 3),
                            'rss_self_mb': c['rss_self_mb'], 'rss_children_mb': c['rss_children_mb']}
        result = {}
        r = self.runner
        if r is not None:
            result.update(stop_reason=getattr(r, 'final_reason', None) or r.stop_reason() or 'done',
                          regressions=r.regressions, time_limit=r.time_limit if r.time_limit != float('inf') else None,
                          tick=r.tick, best_t=round(r.best_t - r.t0, 3))
            if r.best is not None:
                result.update(best_key=list(r.best['key']), best_metrics=numeric(r.best['metrics']),
                              best_label=r.best.get('label'))
        if self.report is not None:
            result['report'] = {k: _jsonable(v) for k, v in self.report.items()
                                if _scalar(v) or (isinstance(v, dict) and len(json.dumps(v, default=str)) < 20000)}
        result['published'] = self.published
        rec['result'] = result
        tdir = os.path.join(self.root, 'trials', self.id)
        os.makedirs(tdir, exist_ok=True)
        # outcomes on the result board
        out_pcb = self._result_board()
        if out_pcb:
            rec['result']['board_sha256'] = sha256_file(out_pcb)
            try:
                import pcbnew
                from . import model as M, metrics as MT
                b = pcbnew.LoadBoard(out_pcb)
                m1 = M.extract(out_pcb, b)
                nets = net_outcomes(m1, b)
                full = MT.compute(m1, b, self.rec.get('config', {}).get('values'))
                rec['result']['final_metrics'] = numeric(full)
                rec['result']['nets_routed'] = sum(1 for v in nets.values() if v['routed'])
                rec['result']['nets_total'] = len(nets)
                _gz(os.path.join(tdir, 'nets.json.gz'), nets)
                if self.input_model is not None:
                    mv = footprint_moves(self.input_model, m1)
                    rec['result']['footprints_moved'] = len(mv)
                    _gz(os.path.join(tdir, 'moves.json.gz'), mv)
            except Exception as e:
                rec['result']['outcome_error'] = repr(e)
        if self.work:
            pj = os.path.join(self.work, 'progress.jsonl')
            if os.path.exists(pj):
                with open(pj, 'rb') as fi, gzip.open(os.path.join(tdir, 'progress.jsonl.gz'), 'wb') as fo:
                    fo.write(fi.read())
        with open(os.path.join(tdir, 'trial.json.tmp'), 'w') as f:
            json.dump(rec, f, indent=1, default=str)
        os.replace(os.path.join(tdir, 'trial.json.tmp'), os.path.join(tdir, 'trial.json'))
        if self.work and os.path.isdir(self.work):
            with open(os.path.join(self.work, 'trial.json'), 'w') as f:
                json.dump({'id': self.id, 'store': tdir}, f)
        summary = {'id': self.id, 'parent': rec['parent'], 'group': rec['group'], 'cmd': rec['cmd'],
                   'status': rec['status'], 'started': rec['started'], 'wall': rec['resources']['wall'],
                   'board_sha256': rec.get('project', {}).get('board_sha256'),
                   'best_key': result.get('best_key'), 'stop_reason': result.get('stop_reason')}
        with open(os.path.join(self.root, 'trials.jsonl'), 'a') as f:
            fcntl.flock(f, fcntl.LOCK_EX)
            f.write(json.dumps(summary, default=str) + '\n')
            fcntl.flock(f, fcntl.LOCK_UN)
        return tdir

    def _result_board(self):
        cands = []
        if self.published and str(self.published).endswith('.kicad_pcb'):
            cands.append(self.published)
        if self.work:
            cands.append(os.path.join(self.work, 'best.kicad_pcb'))
        for c in cands:
            if c and os.path.exists(c):
                return c
        return None


def _gz(path, obj):
    with gzip.open(path, 'wt') as f:
        json.dump(obj, f, default=str)


# ---------------------------------------------------------------- reading / export for model training
def load_trials(root=None):
    root = root or store_dir()
    d = os.path.join(root, 'trials')
    out = []
    if not os.path.isdir(d):
        return out
    for t in sorted(os.listdir(d)):
        p = os.path.join(d, t, 'trial.json')
        if os.path.exists(p):
            try:
                out.append(json.loads(Path(p).read_text()))
            except json.JSONDecodeError:
                pass  # a record still being written is left out of the list
    return out


def curve_summary(rec):
    """Learning-curve features: time/cpu to first solution and to best, key at budget fractions, #improvements."""
    cur = [c for c in rec.get('curve', []) if c['event'] in ('improved', 'tie')]
    s = {'improvements': sum(1 for c in cur if c['event'] == 'improved')}
    if not cur:
        return s
    s['t_first'] = cur[0]['t']; s['t_best'] = cur[-1]['t']; s['cpu_best'] = cur[-1].get('cpu')
    wall = rec.get('resources', {}).get('wall') or cur[-1]['t']
    for frac in (0.1, 0.25, 0.5):
        pts = [c for c in cur if c['t'] <= frac * wall]
        if pts:
            for i, v in enumerate(pts[-1]['key']):
                s[f'key{i}_at{int(frac * 100)}'] = v
    return s


def flatten(rec):
    row = {'id': rec['id'], 'parent': rec.get('parent'), 'cmd': rec['cmd'], 'status': rec.get('status'),
           'started': rec.get('started'), 'config_sha256': rec.get('config', {}).get('sha256'),
           'board_sha256': rec.get('project', {}).get('board_sha256')}
    for k, v in (rec.get('group') or {}).items():
        row[f'group.{k}'] = v
    for k, v in rec.get('params', {}).items():
        if _scalar(v):
            row[f'param.{k}'] = v
    row['params_explicit'] = ','.join(rec.get('params_explicit', []))
    for k, v in (rec.get('instance') or {}).items():
        if _scalar(v):
            row[f'inst.{k}'] = v
    for k, v in (rec.get('env') or {}).items():
        if _scalar(v):
            row[f'env.{k}'] = v
    for k, v in (rec.get('resources') or {}).items():
        row[f'res.{k}'] = v
    res = rec.get('result') or {}
    for k in ('stop_reason', 'regressions', 'nets_routed', 'nets_total', 'footprints_moved', 'best_t'):
        if k in res:
            row[f'result.{k}'] = res[k]
    for i, v in enumerate(res.get('best_key') or []):
        row[f'result.key{i}'] = v
    for k, v in (res.get('best_metrics') or {}).items():
        row[f'best.{k}'] = v
    for k, v in (res.get('final_metrics') or {}).items():
        row[f'final.{k}'] = v
    rep = res.get('report') or {}
    for k, v in (rep.get('metrics') or {}).items():
        if _scalar(v):
            row[f'report.{k}'] = v
    for k, v in (rep.get('gates') or {}).items():
        row[f'gate.{k}'] = v
    if isinstance(rep.get('drc'), dict):
        for k in ('errors', 'warnings', 'parity', 'errors_counted'):
            if k in rep['drc']:
                row[f'drc.{k}'] = rep['drc'][k]
    for k, v in curve_summary(rec).items():
        row[f'curve.{k}'] = v
    row['jobs'] = len(rec.get('jobs', []))
    row['job_wall'] = round(sum(j.get('wall', 0) for j in rec.get('jobs', [])), 3)
    return row


def _write_rows(out, rows, cols, fmt):
    """The exported trials, as CSV with the columns `cols` or as JSON lines."""
    if fmt == 'csv':
        import csv
        w = csv.DictWriter(out, fieldnames=cols)
        w.writeheader()
        for r in rows:
            w.writerow(r)
    else:
        for r in rows:
            out.write(json.dumps(r, default=str) + '\n')


def cmd_telemetry(a):
    root = a.store or store_dir()
    trials = load_trials(root)
    if a.action == 'path':
        print(root); return 0
    if a.action == 'list':
        for t in trials[-a.last:]:
            res = t.get('result') or {}
            print(f"{t['id']}  {t['cmd']:7s} {t.get('status', '?'):11s} wall={t.get('resources', {}).get('wall', 0):8.1f}s "
                  f"stop={res.get('stop_reason')} key={res.get('best_key')} nets={res.get('nets_routed')}/{res.get('nets_total')}")
        return 0
    if a.action == 'export':
        rows = [flatten(t) for t in trials]
        if a.cmd_filter:
            rows = [r for r in rows if r['cmd'] == a.cmd_filter]
        cols = sorted({k for r in rows for k in r}, key=lambda k: (k.split('.')[0] != 'id', k))
        if a.out:
            with open(a.out, 'w', newline='') as out:
                _write_rows(out, rows, cols, a.format)
        else:
            _write_rows(sys.stdout, rows, cols, a.format)
        if a.curves:
            with open(a.curves, 'w') as f:
                for t in trials:
                    for c in t.get('curve', []):
                        f.write(json.dumps(dict(id=t['id'], cmd=t['cmd'], **c), default=str) + '\n')
        if a.out:
            print(f'{len(rows)} trials -> {a.out}', file=sys.stderr)
        return 0
    raise SystemExit(f'unknown action {a.action}')
