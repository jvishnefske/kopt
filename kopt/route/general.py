"""General router: negotiated congestion (PathFinder) on a half-pitch 3D grid, exact realisation check, anytime
checkpoint of the best legal partial routing (board env).

Pipeline per iteration
  1. (re)route every net that is unrouted, in conflict, or failed the exact check (A* from the net's
     connected tree to its remaining components; existing same-net copper already counts as connected)
  2. conflicts: kernel overlap with other nets' cells/vias -> history cost on those cells, present factor grows
  3. legal partial = routed nets without conflicts; realised (merged 0/45/90 segments + through vias) and
     checked exactly with shapely against fixed copper and each other (kopt.obstacles); violators are ripped,
     the offending cells are forbidden for that net (fixed copper) or get extra history (net-net), re-queued
  4. Runner.offer(metrics of the legal partial) -> checkpoint best.kicad_pcb when the rank key improves
Stops on convergence (everything routed, no conflicts, exact-clean), --iterations, or the runner's stop rules.
"""
import collections
import json
import math
import os
import time

import numpy as np
import shapely

from .. import metrics as MET
from ..geom import merge_collinear, snap
from ..obstacles import Obstacles, check_new_copper
from . import pathfinder as PF
from .selection import select_nets, rip_predicate
from .grid import Grid, BLOCK


def _union_find(n):
    parent = list(range(n))
    def find(i):
        while parent[i] != i:
            parent[i] = parent[parent[i]]; i = parent[i]
        return i
    def union(a, b):
        a, b = find(a), find(b)
        if a != b:
            parent[a] = b
    return find, union


def net_components(items):
    """Group a net's copper items (pads, kept tracks/vias) into electrically connected components; only
    components containing a pad are terminals (stray copper islands are not)."""
    items = [it for it in items if it.kind != 'hole']
    find, union = _union_find(len(items))
    key = {}
    for i, it in enumerate(items):
        # a pad's per-layer items share one base geometry (pads with equal numbers stay distinct, as in KiCad);
        # a via's per-layer items share its uuid tag
        if it.kind == 'pad':
            k = ('pad', id(it.base))
        elif it.kind == 'hole':
            continue
        else:
            k = (it.kind, it.ref, it.tag)
        if it.tag is not None:
            if k in key:
                union(i, key[k])
            else:
                key[k] = i
    for i in range(len(items)):
        for j in range(i + 1, len(items)):
            a, b = items[i], items[j]
            if a.kind == 'hole' or b.kind == 'hole':
                continue
            if a.layer != b.layer and '*' not in (a.layer, b.layer):
                continue
            if shapely.distance(a.base, b.base) - a.r - b.r <= 1e-6:
                union(i, j)
    comps = collections.defaultdict(list)
    for i, it in enumerate(items):
        comps[find(i)].append(it)
    return [c for c in comps.values() if any(it.kind == 'pad' for it in c)]


class Router:
    def __init__(self, model, rules, nets, layers, a, runner=None, log=None):
        self.m, self.rules, self.a = model, rules, a
        self.runner = runner
        self.log = log or (lambda *x, **k: None)
        self.rip = rip_predicate(a, nets)
        self.obs = Obstacles(model, rules, rip=self.rip)
        t0 = time.time()
        self.g = Grid(model, rules, self.obs, nets, layers, pitch=getattr(a, 'pitch', None))
        g = self.g
        self.log('grid', nx=g.nx, ny=g.ny, layers=g.L, pitch=g.p, classes=[repr(c) for c in g.classes],
                 build_s=round(time.time() - t0, 2))
        if 'through' not in rules.via_types:
            for vm in g.vmask:
                vm[:] = BLOCK
        self.kT, self.kVT, self.kVV = g.kernels()
        from .grid import kernel
        dr = max(c.via_drill for c in g.classes)
        self.kHH = kernel((dr + rules.hole_to_hole) / g.p)
        self.hh_back = int(math.ceil((dr + rules.hole_to_hole) / g.p)) * 2 + 2
        self.ownVtmp = np.zeros((g.ny, g.nx), np.int32)
        L, ny, nx = g.L, g.ny, g.nx
        self.occT = np.zeros((L, ny, nx), np.int32)
        self.occV = np.zeros((ny, nx), np.int32)
        self.pressT = np.zeros((L, ny, nx), np.int32)
        self.pressV = np.zeros((ny, nx), np.int32)
        self.ownT = np.zeros((L, ny, nx), np.int32)
        self.ownV = np.zeros((ny, nx), np.int32)
        self.hist = np.zeros((L, ny, nx), np.float32)
        self.dist = np.full(L * ny * nx, np.inf)
        self.prev = np.full(L * ny * nx, -1, np.int64)
        self.vis = np.empty(1 << 16, np.int64)
        self.tgt = np.zeros(L * ny * nx, np.uint8)
        self.dirs = np.zeros(L, np.int64)
        for t in (getattr(a, 'layer_dirs', None) or '').split(','):
            if '=' in t:
                ln, d = t.split('=')
                if ln in g.layers:
                    self.dirs[g.layers.index(ln)] = {'h': 1, 'v': 2}.get(d.strip().lower(), 0)
        self.dirpen = 0.5
        self.bendpen = float(getattr(a, 'bend_cost', 0.3) or 0.0)
        self.via_cost = float(getattr(a, 'via_cost', 10.0))
        self.pres = float(getattr(a, 'pres_fac', 0.5))
        self.growth = float(getattr(a, 'pres_growth', 1.6))
        self.hist_fac = float(getattr(a, 'hist_fac', 1.0))
        # per-net terminals
        by_net = collections.defaultdict(list)
        for it in self.obs.items:
            if it.net in g.ni:
                by_net[it.net].append(it)
        self.comps, self.stub, self.ncomp0 = {}, {}, {}
        self.forbid = collections.defaultdict(set)      # net -> flat cells
        self.forbid_v = collections.defaultdict(set)    # net -> y*nx+x
        for n in nets:
            comps = net_components(by_net[n])
            cells = []
            stub = {}
            k = g.cls_of[n]
            for comp in comps:
                cs = set()
                for it in comp:
                    if it.kind == 'hole':
                        continue
                    if it.layer not in g.layers:
                        continue
                    li = g.layers.index(it.layer)
                    got = [f for f in g.copper_cells(it, li) if self._usable_k(k, f, n)]
                    if not got and it.kind == 'pad':
                        got = self._nearest(it, li, k, n)
                        c = it.base.centroid
                        for f in got:
                            stub[f] = (snap(c.x), snap(c.y))
                    cs.update(got)
                if cs:
                    cells.append(np.array(sorted(cs), np.int64))
            self.comps[n] = cells
            self.stub[n] = stub
            self.ncomp0[n] = max(0, len(comps) - 1)
        self.nets = [n for n in nets if self.ncomp0[n] > 0]
        self.paths = {n: [] for n in self.nets}
        self.cells = {n: np.empty(0, np.int64) for n in self.nets}
        self.vias = {n: np.empty(0, np.int64) for n in self.nets}
        self.routed = {n: False for n in self.nets}
        self.unreachable = {n: [] for n in nets if self.ncomp0[n] > 0 and len(self.comps[n]) < self.ncomp0[n] + 1}
        for n in self.unreachable:
            self.log('warn', msg='net has components without usable terminal cells', net=n)

    def _usable_k(self, k, f, n):
        l, y, x = self.g.unflat(f)
        m = self.g.mask[k][l, y, x]
        return m == -1 or m == self.g.ni[n]

    def _nearest(self, it, li, k, n, maxd=None):
        g = self.g
        c = it.base.centroid
        y, x = g.cell_of(c.x, c.y)
        best = []
        R = int(math.ceil((maxd or (it.r + 2 * g.p + max(it.base.bounds[2] - it.base.bounds[0], it.base.bounds[3] - it.base.bounds[1]))) / g.p))
        for dy in range(-R, R + 1):
            for dx in range(-R, R + 1):
                yy, xx = y + dy, x + dx
                if 0 <= yy < g.ny and 0 <= xx < g.nx:
                    f = g.flat(li, yy, xx)
                    if self._usable_k(k, f, n):
                        best.append((math.hypot(g.xs[xx] - c.x, g.ys[yy] - c.y), f))
        best.sort()
        return [f for _, f in best[:1]]

    # ---------------------------------------------------------------- routing one net
    def route_net(self, n):
        g = self.g
        k = g.cls_of[n]
        ni = g.ni[n]
        mask, vmask = g.mask[k], g.vmask[k]
        saved = []
        for f in self.forbid[n]:
            l, y, x = g.unflat(f)
            saved.append(('t', l, y, x, mask[l, y, x])); mask[l, y, x] = BLOCK
        for f in self.forbid_v[n]:
            y, x = f // g.nx, f % g.nx
            saved.append(('v', 0, y, x, vmask[y, x])); vmask[y, x] = BLOCK
        own = []
        try:
            comps = sorted(self.comps[n], key=len)          # smallest first: an enclosed terminal fails fast
            if len(comps) < 2:
                return False
            tree = set(comps[0].tolist())
            remaining = list(comps[1:])
            paths = []
            plane = g.ny * g.nx
            while remaining:
                tg = np.concatenate(remaining)
                self.tgt[tg] = 1
                src = np.array(sorted(tree), np.int64)
                path, touched = self._search(mask, vmask, ni, src, tg, full=False)
                if len(path) == 0 and touched:
                    path, _ = self._search(mask, vmask, ni, src, tg, full=True)
                self.tgt[tg] = 0
                if len(path) == 0:
                    return False
                end = int(path[-1])
                j = next(i for i, c in enumerate(remaining) if end in set(c.tolist()))
                tree.update(path.tolist()); tree.update(remaining[j].tolist())
                remaining.pop(j)
                paths.append(path)
                for a_, b_ in zip(path[:-1], path[1:]):
                    if a_ // plane != b_ // plane:
                        f2 = int(a_) % plane
                        self.ownVtmp[f2 // g.nx, f2 % g.nx] += 1; own.append(f2)
            self.paths[n] = paths
            # occupancy excludes cells inside the net's own copper (pads / kept tracks): clearance there is the
            # fixed-copper rule, already exact in the masks; counting them would make fine-pitch pins conflict
            term = np.concatenate(self.comps[n])
            self.cells[n] = np.setdiff1d(np.unique(np.concatenate(paths)), term)
            self.vias[n] = np.array(sorted({int(f) for f in own}), np.int64)
            return True
        finally:
            for f2 in own:
                self.ownVtmp[f2 // g.nx, f2 % g.nx] = 0
            for kind, l, y, x, v in saved:
                if kind == 't':
                    mask[l, y, x] = v
                else:
                    vmask[y, x] = v

    def _search(self, mask, vmask, ni, src, tg, full):
        g = self.g
        ls, ys, xs = np.unravel_index(np.concatenate([src, tg]), (g.L, g.ny, g.nx))
        ty, tx = np.unravel_index(tg % (g.ny * g.nx), (g.ny, g.nx))
        if full:
            win = np.array([0, g.ny - 1, 0, g.nx - 1], np.int64)
        else:
            my = max(10, int(0.25 * (ys.max() - ys.min()))); mx = max(10, int(0.25 * (xs.max() - xs.min())))
            win = np.array([max(0, ys.min() - my), min(g.ny - 1, ys.max() + my),
                            max(0, xs.min() - mx), min(g.nx - 1, xs.max() + mx)], np.int64)
        tb = np.array([ty.min(), ty.max(), tx.min(), tx.max()], np.int64)
        return PF.search(mask, vmask, ni, src, self.tgt, win, tb, self.pressT, self.pressV, self.hist, self.pres, self.via_cost, self.dirs, self.dirpen, self.dist, self.prev, self.vis,
                         self.bendpen, self.ownVtmp, self.kHH, self.hh_back)

    def commit(self, n, sign):
        PF.add_net(self.cells[n], self.vias[n], self.occT, self.occV, sign)
        PF.add_press(self.cells[n], self.vias[n], self.pressT, self.pressV, self.kT, self.kVT, self.kVV, sign)

    def unroute(self, n):
        if self.routed[n]:
            self.commit(n, -1)
        self.routed[n] = False
        self.paths[n] = []
        self.cells[n] = np.empty(0, np.int64); self.vias[n] = np.empty(0, np.int64)

    # ---------------------------------------------------------------- realisation
    def realise(self, n):
        g = self.g
        w = self.rules.width(n)
        d, dr = self.rules.via(n)
        segs, vias = [], []
        vseen = set()
        stub = self.stub[n]
        for p in self.paths[n]:
            runs = []
            cur_l, cur = None, []
            for f in p:
                l, y, x = g.unflat(int(f))
                pt = g.xy(y, x)
                if cur_l is None:
                    cur_l, cur = l, [pt]
                elif l != cur_l:
                    runs.append((cur_l, cur))
                    if (y, x) not in vseen:
                        vseen.add((y, x)); vias.append((pt, d, dr, None))
                    cur_l, cur = l, [pt]
                else:
                    cur.append(pt)
            runs.append((cur_l, cur))
            f0, f1 = int(p[0]), int(p[-1])
            if f0 in stub:
                runs[0][1].insert(0, stub[f0])
            if f1 in stub:
                runs[-1][1].append(stub[f1])
            for l, pts in runs:
                if len(pts) < 2:
                    continue
                pts = merge_collinear(pts)
                for a_, b_ in zip(pts, pts[1:]):
                    segs.append((g.layers[l], a_, b_, w))
        return {'segs': segs, 'vias': vias}

    def legal(self, nets):
        """Exact check of the realised nets; returns (clean routes, {net: reasons})."""
        routes = {n: self.realise(n) for n in nets}
        allbad = {}
        for _ in range(4):
            bad = check_new_copper(self.obs, routes, self.rules)
            if not bad:
                break
            for n, why in bad.items():
                allbad.setdefault(n, []).extend(why)
                routes.pop(n, None)
        return routes, allbad

    def feedback(self, bad):
        """Turn exact-check failures into forbidden cells (fixed copper) or extra history (net-net)."""
        g = self.g
        for n, why in bad.items():
            for w in why:
                if w[0] == 'fixed':
                    _, ln, a_, b_, _ = w
                    li = g.layers.index(ln)
                    L = math.hypot(b_[0] - a_[0], b_[1] - a_[1])
                    steps = max(1, int(L / (g.p / 2)))
                    for s in range(steps + 1):
                        t = s / steps
                        y, x = g.cell_of(a_[0] + t * (b_[0] - a_[0]), a_[1] + t * (b_[1] - a_[1]))
                        if 0 <= y < g.ny and 0 <= x < g.nx:
                            self.forbid[n].add(g.flat(li, y, x))
                elif w[0] == 'fixed-via':
                    y, x = g.cell_of(*w[1])
                    self.forbid_v[n].add(y * g.nx + x)
            c = self.cells.get(n)
            if c is not None and len(c):
                ls, ys, xs = np.unravel_index(c, self.hist.shape)
                self.hist[ls, ys, xs] += 3 * self.hist_fac

    # ---------------------------------------------------------------- metrics
    def metrics(self, routes, sel):
        kept_t = [t for t in self.m['tracks'] if t['net'] in sel and not self.rip('track', t)]
        kept_v = [v for v in self.m['vias'] if v['net'] in sel and not self.rip('via', v)]
        nt = list(kept_t)
        nv = list(kept_v)
        for n, r in routes.items():
            for l, a_, b_, w in r['segs']:
                nt.append({'net': n, 'layer': l, 'a': list(a_), 'b': list(b_), 'w': w})
            for xy, d, dr, ls in r['vias']:
                nv.append({'net': n, 'x': xy[0], 'y': xy[1], 'd': d, 'drill': dr})
        st = MET.track_stats({'tracks': nt, 'vias': nv}, sel)
        unr = sum(self.ncomp0[n] for n in self.nets if n not in routes)
        return {'unrouted': unr, 'unrouted_nets': sum(1 for n in self.nets if n not in routes), 'drc': 0,
                'vias': st['vias'], 'length': st['length'], 'bends': st['bends']}


def render_png(router, routes, path_prefix):
    from PIL import Image, ImageDraw
    g = router.g
    S = max(1, int(1200 / max(g.nx, g.ny)))
    cols = [(220, 60, 60), (60, 90, 220), (40, 160, 60), (200, 140, 20), (150, 60, 180), (30, 160, 160)]
    out = []
    for li, ln in enumerate(g.layers):
        m = g.mask[0][li]
        img = np.full((g.ny, g.nx, 3), 255, np.uint8)
        img[m == BLOCK] = (170, 170, 170)
        img[m >= 0] = (230, 210, 150)
        im = Image.fromarray(img).resize((g.nx * S, g.ny * S), Image.NEAREST)
        dr = ImageDraw.Draw(im)
        tr = lambda p: ((p[0] - g.x0) / g.p * S, (p[1] - g.y0) / g.p * S)
        for k, (n, r) in enumerate(sorted(routes.items())):
            c = cols[k % len(cols)]
            for l, a_, b_, w in r['segs']:
                if l == ln:
                    dr.line([tr(a_), tr(b_)], fill=c, width=max(1, int(w / g.p * S)))
            for xy, d, drl, ls in r['vias']:
                x, y = tr(xy); rr = d / 2 / g.p * S
                dr.ellipse([x - rr, y - rr, x + rr, y + rr], outline=(0, 0, 0))
        p = f'{path_prefix}_{ln.replace(".", "_")}.png'
        im.save(p); out.append(p)
    return out


def run(a, ctx):
    import pcbnew
    from .. import model as M, writer
    mdl = ctx.model()
    rules = ctx.rules(mdl)
    sel = select_nets(mdl, a, ctx.cfg)
    if not sel:
        raise SystemExit('kopt route: no nets selected')
    layers = [x for x in (a.layers or '').split(',') if x] or [L['name'] for L in mdl['layers']]
    layers += [l for l in (a.allow_layer or []) if l not in layers]
    selset = set(sel)
    pcb_in = ctx.ws.pcb

    def materialize_fn(routes):
        def mat(path):
            b = pcbnew.LoadBoard(pcb_in)
            if a.rip == 'existing':
                writer.rip(b, nets=selset)
            elif a.rip and a.rip.startswith('area:'):
                writer.rip(b, nets=selset, area=tuple(map(float, a.rip[5:].split(','))))
            writer.add_routes(b, routes)
            ctx.ws.save_board(b, path)
        return mat

    def rescore(path):
        b = pcbnew.LoadBoard(path)
        m2 = M.extract(path, b)
        mm = MET.compute(m2, b, ctx.cfg, nets=sel)
        return {k: mm[k] for k in ('unrouted', 'unrouted_nets', 'vias', 'length', 'bends')} | {'drc': 0}

    run_ = ctx.runner(rescore=rescore)
    run_.phase = 'route'
    R = Router(mdl, rules, sel, layers, a, runner=run_, log=run_.log)
    if a.max_vias is not None:
        run_.log('info', note='--max-vias is a bus-router concession; the general router uses --via-cost')
    run_.log('nets', selected=len(sel), to_route=len(R.nets), already_connected=len(sel) - len(R.nets))
    hp = {}
    for f in mdl['footprints']:
        for p in f['pads']:
            if p['net'] in R.routed:
                hp.setdefault(p['net'], []).append((p['x'], p['y']))
    order = sorted(R.nets, key=lambda n: (max(x for x, _ in hp[n]) - min(x for x, _ in hp[n]) + max(y for _, y in hp[n]) - min(y for _, y in hp[n])))
    todo = list(order)
    best_routes = {}
    reason = None
    pngdir = os.path.join(ctx.work, 'png')
    hist_conf = []
    for it in range(int(a.iterations)):
        reason = run_.stop_reason()
        if reason:
            break
        t0 = time.time()
        last = t0
        failed = []
        for k, n in enumerate(todo):
            if run_.should_stop():
                break
            R.unroute(n)
            ok = R.route_net(n)
            if ok:
                R.commit(n, +1)
                R.routed[n] = True
            else:
                failed.append(n)
            if time.time() - last > run_.progress_s / 2:
                run_.log('routing', it=it, done=k + 1, of=len(todo)); last = time.time()
        # conflicts
        conf_nets, over = set(), 0
        for n in R.nets:
            if not R.routed[n]:
                continue
            cc, vc = PF.net_conflicts(R.cells[n], R.vias[n], R.occT, R.occV, R.ownT, R.ownV, R.kT, R.kVT, R.kVV)
            if cc.any() or vc.any():
                conf_nets.add(n)
                hot = R.cells[n][cc > 0]
                over += len(hot)
                ls, ys, xs = np.unravel_index(hot, R.hist.shape)
                R.hist[ls, ys, xs] += R.hist_fac
                for f in R.vias[n][vc > 0]:
                    R.hist[:, f // R.g.nx, f % R.g.nx] += R.hist_fac
        cand = [n for n in R.nets if R.routed[n] and n not in conf_nets]
        routes, bad = R.legal(cand)
        R.feedback(bad)
        mt = R.metrics(routes, selset)
        nvia_new = sum(len(r['vias']) for r in routes.values())
        run_.log('iter', it=it, routed=sum(R.routed.values()), legal=len(routes), of=len(R.nets), overused=over,
                 conflict_nets=len(conf_nets), exact_bad=len(bad), unreachable=len(failed), vias=nvia_new,
                 length=mt['length'], pres=round(R.pres, 3), s=round(time.time() - t0, 2))
        v = run_.offer(mt, state={'legal': sorted(routes), 'iteration': it}, materialize=materialize_fn(dict(routes)),
                       label=f'iter{it}')
        if v == 'improved':
            best_routes = dict(routes)
            if a.png:
                os.makedirs(pngdir, exist_ok=True)
                render_png(R, routes, os.path.join(pngdir, f'iter{it:03d}'))
        todo = [n for n in order if not R.routed[n] or n in conf_nets or n in bad]
        if not todo:
            reason = 'converged'
            break
        if set(todo) <= set(failed) and not conf_nets and not bad:
            reason = 'blocked'          # only nets with no path at all are left
            break
        # stagnation: classic PathFinder rips up everything so non-conflicting nets also make room
        hist_conf.append(len(conf_nets))
        if len(hist_conf) >= 4 and min(hist_conf[-3:]) >= hist_conf[-4] and conf_nets:
            todo = [n for n in order if n in conf_nets or n in bad or not R.routed[n]] + \
                   [n for n in order if R.routed[n] and n not in conf_nets and n not in bad]
            run_.log('ripall', it=it, nets=len(todo))
            hist_conf.clear()
        R.pres = min(R.pres * R.growth, 1e6)
    run_.log('stop', reason=reason or 'iterations')
    run_.close()
    best_pcb = os.path.join(ctx.work, 'best.kicad_pcb')
    report = {'reason': reason or 'iterations', 'selected': len(sel), 'routed_legal': len(best_routes),
              'to_route': len(R.nets), 'metrics': run_.best['metrics'] if run_.best else None,
              'unrouted_nets': sorted(n for n in R.nets if n not in best_routes),
              'grid': {'nx': R.g.nx, 'ny': R.g.ny, 'layers': R.g.L, 'pitch': R.g.p},
              'regressions': run_.regressions}
    if getattr(a, 'verify', False) and os.path.exists(best_pcb):
        from .. import verify as V
        rep = V.verify(ctx.ws, best_pcb, ctx.cfg, gates=['drc'], erc=False, parity=False, nets=sel, label='route-verify')
        report['verify'] = {'drc_errors': rep['drc']['errors_counted'], 'histogram': rep['drc']['histogram'],
                            'unrouted_selected': rep['metrics'].get('unrouted')}
    dst = ctx.finish(best_pcb if os.path.exists(best_pcb) else None, report)
    report['published'] = dst
    if not a.quiet:
        print(json.dumps(report, indent=1, default=str))
    return 0
