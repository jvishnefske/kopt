"""kopt route --bus NAME (board env orchestrator).

  lattice (exact tables, board env) -> solver worker (solo/build/repair/polish, streamed) -> for every streamed
  state: realise to segments + vias, exact shapely check (kopt.obstacles) before acceptance, failures fed back to
  the worker as forbidden lattice entries -> Runner.offer (monotone, atomic checkpoint, re-score guard)
  -> optional GLOP geometry + tune -> publish -> verify.
"""
import collections
import json
import os
import sys

import pcbnew

from .. import metrics as MET
from .. import model as M
from .. import writer
from ..obstacles import check_new_copper
from . import bus_lattice as BL
from pathlib import Path


def _short(n):
    return n.split('/')[-1]


def ripped_base(ws, lat, base_path):
    """The work board with bus copper ripped (kept layers + their VIPs + kept nets stay)."""
    b = pcbnew.LoadBoard(ws.pcb)
    nets = set(lat['nets'])
    keepL = set(lat.get('keep_layers') or [])
    kv = {(round(x, 4), round(y, 4)) for x, y in lat.get('kept_vias', [])}
    ids = writer.layer_ids(b)
    keep_ids = {ids[l] for l in keepL if l in ids}

    def keep(t):
        if t.GetClass() == 'PCB_VIA':
            p = t.GetPosition()
            return (round(pcbnew.ToMM(p.x), 4), round(pcbnew.ToMM(p.y), 4)) in kv
        return t.GetLayer() in keep_ids
    n = writer.rip(b, nets, keep=keep)
    pcbnew.SaveBoard(base_path, b, True)
    return n


class Scorer:
    """Bus metrics, computed identically in-search (from realised routes) and on a written board (guard)."""

    def __init__(self, base_model, base_board, lat, cfg):
        self.lat, self.cfg = lat, cfg
        self.nets = list(lat['nets']) + list(lat.get('kept_nets') or [])
        from ..connectivity import unrouted
        _, per = unrouted(base_board, set(self.nets))
        self.u0 = {n: per.get(n, 0) for n in self.nets}
        ns = set(self.nets)
        self.base = {'layers': base_model['layers'], 'nets': {n: base_model['nets'][n] for n in ns},
                     'footprints': [{'ref': f['ref'], 'pads': [p for p in f['pads'] if p['net'] in ns]}
                                    for f in base_model['footprints'] if any(p['net'] in ns for p in f['pads'])],
                     'tracks': [t for t in base_model['tracks'] if t['net'] in ns],
                     'vias': [v for v in base_model['vias'] if v['net'] in ns]}
        self.cfg_lg = {'length_groups': cfg.get('length_groups', {})}

    def _model_with(self, routes):
        from ..writer import merge_segments
        m = dict(self.base)
        tr = list(self.base['tracks']); vi = list(self.base['vias'])
        for n, r in routes.items():
            for l, a, b, w in merge_segments(r['segs']):
                tr.append({'net': n, 'layer': l, 'a': list(a), 'b': list(b), 'w': w})
            for xy, d, drill, ls in r['vias']:
                vi.append({'net': n, 'x': xy[0], 'y': xy[1], 'd': d, 'drill': drill, 'type': 'through',
                           'top': self.base['layers'][0]['name'], 'bot': self.base['layers'][-1]['name']})
        m['tracks'] = tr; m['vias'] = vi
        return m

    def predicted(self, routes):
        m = self._model_with(routes)
        out = {'unrouted': sum(self.u0[n] - (1 if n in routes and self.u0[n] > 0 else 0) for n in self.nets),
               'routed': len(routes) + len(self.lat.get('kept_nets') or []), 'drc': 0}
        out.update(MET.track_stats(m, self.nets))
        s, sv, rep = MET.skew(m, self.cfg_lg)
        out['skew'] = s; out['skew_violations'] = sv
        out['parallel'] = parallelism(routes, self.lat)
        return out

    def board(self, pcb):
        b = pcbnew.LoadBoard(pcb)
        mdl = M.extract(pcb, b)
        from ..connectivity import unrouted
        tot, per = unrouted(b, set(self.nets))
        out = {'unrouted': tot, 'drc': 0}
        out.update(MET.track_stats(mdl, self.nets))
        s, sv, rep = MET.skew(mdl, self.cfg_lg)
        out['skew'] = s; out['skew_violations'] = sv
        return out


def parallelism(routes, lat):
    """Fraction of gap length running next to a same-layer neighbour at the bus pitch (port of bus/metrics.py)."""
    F = lat['frame']
    fr = BL.Frame(F['axis'], F['sign'], F['step'], F['u0'], F['v0'])
    g0, g1 = fr.v_of(lat['rA']), fr.v_of(lat['rB'])
    pitch = lat['tables']['tt'] * F['step']
    loc = {n: [(l, fr.local(*a), fr.local(*b)) for l, a, b, w in r['segs']] for n, r in routes.items()}
    def u_at(segs, v):
        for l, (ua, va), (ub, vb) in segs:
            lo, hi = min(va, vb), max(va, vb)
            if lo - 1e-9 <= v <= hi + 1e-9 and hi - lo > 1e-9:
                t = (v - va) / (vb - va)
                return l, ua + t * (ub - ua), (ub - ua) / (vb - va)
        return None, None, None
    par = tot = 0
    v = g0 + 0.025
    while v < g1:
        rows = collections.defaultdict(list)
        for n, segs in loc.items():
            l, u, sl = u_at(segs, v)
            if l:
                rows[l].append((u, sl))
        for l, lst in rows.items():
            lst.sort()
            for i, (u, sl) in enumerate(lst):
                tot += 1
                for j in (i - 1, i + 1):
                    if 0 <= j < len(lst):
                        u2, sl2 = lst[j]
                        want = pitch * (2 ** 0.5 if abs(sl) > 0.5 and abs(sl2) > 0.5 else 1.0)
                        if abs(abs(u2 - u) - want) < 0.012 and abs(sl - sl2) < 1e-3:
                            par += 1; break
        v += 0.05
    return round(par / tot, 3) if tot else 0.0


def check_routes(ob, routes, rules):
    """Exact check. Returns (clean routes, {net: [(table, key)] offending fixed-copper lattice entries}, new-new bad)."""
    bad = check_new_copper(ob, {n: {'segs': r['segs'], 'vias': r['vias']} for n, r in routes.items()}, rules)
    feedback = {}
    for n in bad:
        r = routes[n]
        ks = []
        for (l, a, b, w), key in zip(r['segs'], r.get('keys', [None] * len(r['segs']))):
            ok, _ = ob.check_track(tuple(a), tuple(b), w, n, l)
            if not ok and key:
                ks.append(key)
        for (xy, d, drill, ls), key in zip(r['vias'], r.get('vkeys', [None] * len(r['vias']))):
            ok, _ = ob.check_via(tuple(xy), d, drill, n, ls or ob.layers)
            if not ok and key:
                ks.append(key)
        feedback[n] = ks
    clean = {n: r for n, r in routes.items() if n not in bad}
    return clean, feedback, bad


def run(a, ctx):
    from ..runner import Runner
    from ..rules import Rules
    cfg = ctx.cfg
    work = ctx.work
    R = ctx.runner()
    R.phase = 'lattice'
    model = M.extract(ctx.ws.pcb)
    rules = Rules(model, cfg)
    spec = BL.spec(cfg, a.bus)
    over = {}
    if a.max_vias is not None:
        over['max_vias'] = a.max_vias
    if a.window is not None:
        over['window'] = a.window
    if a.relax_escape:
        over['escape'] = None
    keep_nets = []
    if (a.rip or 'none') == 'none':
        # already-connected bus nets stay as they are (fixed copper); only the rest is routed
        nets, term = BL.select(model, spec)
        b0 = pcbnew.LoadBoard(ctx.ws.pcb)
        from ..connectivity import pad_components
        comps = pad_components(b0, set(nets))
        A, B = spec['ends']
        for n in nets:
            for c in comps.get(n, []):
                refs = {x.split('.')[0] for x in c}
                if A in refs and B in refs:
                    keep_nets.append(n); break
    lat, ob = BL.build(model, rules, cfg, a.bus, extra_gap_layers=a.allow_layer or (), overrides=over,
                       keep_nets=keep_nets, log=lambda s: R.log('lattice', msg=s))
    if a.nets:
        from ..config import rx, net_match
        r_ = rx(a.nets)
        lat['nets'] = [n for n in lat['nets'] if net_match(r_, n)]
    lat_p = os.path.join(work, 'lat.json')
    BL.save(lat, lat_p)
    base = os.path.join(work, 'base.kicad_pcb')
    nrip = ripped_base(ctx.ws, lat, base)
    base_board = pcbnew.LoadBoard(base)
    base_model = M.extract(base, base_board)
    sc = Scorer(base_model, base_board, lat, cfg)
    R.rescore = sc.board
    R.log('lattice', nets=len(lat['nets']), kept_nets=len(keep_nets), ripped=nrip, NX=lat['NX'], rows=len(lat['rows']),
          tables=lat['tables'])
    forbid_p = os.path.join(work, 'forbid.json')
    forbid = json.loads(Path(forbid_p).read_text()) if (a.resume and os.path.exists(forbid_p)) else []
    Path(forbid_p).write_text(json.dumps(forbid))
    seed_sol = None
    if a.resume:
        rec = R.load_resume()
        if rec and rec.get('state'):
            seed_sol = rec['state'].get('nets')
    state = {'best_routes': None, 'rejected': collections.Counter()}

    def materializer(routes):
        def f(path):
            b = pcbnew.LoadBoard(base)
            writer.add_routes(b, {n: {'segs': r['segs'], 'vias': r['vias']} for n, r in routes.items()})
            pcbnew.SaveBoard(path, b, True)
        return f

    import threading
    cv = threading.Condition()
    pend = {'msg': None, 'done': False, 'busy': False}

    def on_msg(typ, msg):
        # never block the worker's stdout: keep only the newest streamed state, process it in a thread
        if typ != 'accepted':
            return
        with cv:
            pend['msg'] = msg
            cv.notify()

    def processor():
        while True:
            with cv:
                while pend['msg'] is None and not pend['done']:
                    cv.wait()
                if pend['msg'] is None and pend['done']:
                    return
                msg, pend['msg'] = pend['msg'], None
                pend['busy'] = True
            try:
                process(msg)
            except Exception as e:
                R.log('realize', error=repr(e))
            finally:
                with cv:
                    pend['busy'] = False
                    cv.notify_all()

    def process(msg):
        sol = msg['solution']
        routes = BL.to_world_routes(lat, sol)
        clean, fb, bad = check_routes(ob, routes, rules)
        if bad:
            for n, ks in fb.items():
                for t, k in ks:
                    forbid.append({'net': n, 'table': t, 'key': k})
                state['rejected'][n] += 1
            Path(forbid_p + '.tmp').write_text(json.dumps(forbid)); os.replace(forbid_p + '.tmp', forbid_p)
            R.log('realize', error='exact check failed; fed back as forbidden lattice entries',
                  nets=[_short(n) for n in bad], fixed_keys=sum(len(v) for v in fb.values()),
                  why=[(_short(n), str(v[:2])) for n, v in list(bad.items())[:3]])
        met = sc.predicted(clean)
        cs = {n: p for n, p in sol['nets'].items() if n in clean}
        v = R.offer(met, state={'nets': cs}, materialize=materializer(clean), label=msg.get('phase', ''))
        if v:
            state['best_routes'] = clean

    R.phase = 'route'
    reserve = min(120.0, 0.1 * a.time_limit)
    job = {'kind': 'bus', 'mode': 'route', 'lat': lat_p, 'time_limit': max(10.0, R.remaining() - reserve),
           'tick': a.tick, 'workers': min(8, a.threads), 'seed': a.seed, 'forbid': forbid_p,
           'step_time': min(a.tick, float(cfg.get('bus', {}).get(a.bus, {}).get('step_time', 60))),
           'seed_solution': seed_sol, 'order': spec.get('order'), 'order_list': spec.get('order_list'),
           'polish': a.strategy != 'incremental'}
    if a.strategy == 'joint':
        job.update(mode='solve', feas=False)
    th = threading.Thread(target=processor, daemon=True)
    th.start()
    res = R.run_worker(job, on_msg=on_msg)
    if a.strategy == 'joint' and res.get('solution'):
        on_msg('accepted', {'solution': {'nets': res['solution']}, 'phase': 'joint'})
    elif res.get('solution'):
        on_msg('accepted', {'solution': res['solution'], 'phase': 'final'})
    with cv:
        pend['done'] = True
        cv.notify_all()
    th.join()
    R.log('route', status=res.get('status'), routed=res.get('routed'), blocked=[_short(n) for n in res.get('blocked', [])],
          conceded=[_short(n) for n in res.get('conceded', [])], error=res.get('error'))
    if res.get('trace'):
        print(res['trace'], file=sys.stderr)

    # ---------------------------------------------------------------- geometry LP + tune (optional stages)
    best_pcb = os.path.join(work, 'best.kicad_pcb')
    if state['best_routes'] is not None and R.best and not R.interrupted:
        try:
            from . import geomopt
            R.phase = 'geomopt'
            gsol = geomopt.run(R, lat, R.best['state'], ob, rules, cfg, work, tick=a.tick)
            if gsol is not None:
                routes = BL.to_world_routes(lat, gsol)
                lattice_routes = BL.to_world_routes(lat, R.best['state'])
                for _ in range(3):           # nets failing the exact check go back to their lattice geometry
                    clean, fb, bad = check_routes(ob, routes, rules)
                    if not bad:
                        break
                    R.log('geomopt', reverted=[_short(n) for n in bad])
                    for n in bad:
                        routes[n] = lattice_routes[n]
                if not bad:
                    met = sc.predicted(clean)
                    if R.offer(met, state=R.best['state'] | {'geom': True}, materialize=materializer(clean), label='geomopt'):
                        state['best_routes'] = clean
                else:
                    R.log('geomopt', rejected=[_short(n) for n in bad])
        except Exception as e:
            R.log('geomopt', error=repr(e))
        if a.tune and state['best_routes'] is not None:
            from . import tune
            R.phase = 'tune'
            tuned = tune.run(state['best_routes'], ob, rules, cfg, lat, sc, log=R.log)
            if tuned is not None:
                clean, fb, bad = check_routes(ob, tuned, rules)
                if not bad:
                    R.offer(sc.predicted(clean), state=R.best['state'] | {'tuned': True},
                            materialize=materializer(clean), label='tune')
    R.flush_checkpoint()

    report = {'bus': a.bus, 'nets': len(lat['nets']) + len(keep_nets), 'worker': {k: v for k, v in res.items() if k != 'solution'},
              'best': R.best['metrics'] if R.best else None}
    # ---------------------------------------------------------------- diagnose blocked nets
    if a.diagnose and res.get('blocked') and R.best:
        R.phase = 'diagnose'
        from . import diagnose
        report['diagnose'] = diagnose.run(R, lat_p, R.best['state']['nets'], res['blocked'], a)
    # ---------------------------------------------------------------- verify + publish
    if os.path.exists(best_pcb):
        R.phase = 'verify'
        from .. import verify as V
        rep = V.verify(ctx.ws, best_pcb, cfg, erc=False, nets=sc.nets, label='verify-bus')
        report['verify'] = {'drc': rep['drc'], 'metrics': rep['metrics']}
        R.log('verify', drc_errors=rep['drc']['errors_counted'], parity=rep['drc']['parity'],
              unrouted=rep['metrics'].get('unrouted'), vias=rep['metrics'].get('vias'), bends=rep['metrics'].get('bends'),
              skew=rep['metrics'].get('skew'))
    R.close()
    dst = ctx.finish(best_pcb if os.path.exists(best_pcb) else None, report)
    report['published'] = dst
    with open(os.path.join(work, 'report.json'), 'w') as f:
        json.dump(report, f, indent=1, default=str)
    b = report.get('best') or {}
    print(f"bus {a.bus}: routed {b.get('routed')} / {report['nets']}  unrouted {b.get('unrouted')}  vias {b.get('vias')}  "
          f"bends {b.get('bends')}  skew {b.get('skew')}  parallel {b.get('parallel')}  "
          f"DRC errors {report.get('verify', {}).get('drc', {}).get('errors_counted')}  -> {dst or best_pcb}")
    return 0
