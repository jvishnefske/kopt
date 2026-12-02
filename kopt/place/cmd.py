"""kopt place (board env): placement for routability, shrink, edge/side rules.

Pipeline (one shared budget, anytime, every accepted state checkpointed through the Runner):
  0. baseline = the input board (the checkpoint can never get worse than the input)
  1. global stage  (solver env worker): clusters + single parts on a grid, NoOverlap2D on halo-inflated
     courtyard rects per side, rotations, outline / keepouts / frozen parts, edge flush, side rule;
     objective weighted HPWL (+ stability); --shrink adds the lexicographic area phase
  2. exact check (real courtyards), legaliser for residual conflicts
  3. local stage: LNS windows of k small parts re-solved in CP-SAT (batched, disjoint), then greedy
     shift/swap moves; each candidate exact-checked and offered to the Runner
"""
import collections
import json
import os
import random
import shutil


def add_args(p):
    g = p.add_argument_group('movable set')
    g.add_argument('--freeze', action='append', help='routed (default) | none | REGEX | @file | sheet:NAME (repeatable)')
    g.add_argument('--free', help='regex of refs that move even if frozen by the rules above (not locked)')
    g.add_argument('--freeze-area', action='append', help='x0,y0,x1,y1 or a rule-area name (repeatable)')
    g = p.add_argument_group('placement')
    g.add_argument('--cluster', default='auto', choices=['auto', 'none', 'sheet'])
    g.add_argument('--cluster-max-pads', type=int, default=3)
    g.add_argument('--grid', type=float, default=0.25, help='placement grid mm')
    g.add_argument('--rot', default='0,90,180,270', help='allowed absolute orientations, or "keep"')
    g.add_argument('--side', choices=['any', 'top-only'], help='side rule (default from kopt.toml [side])')
    g.add_argument('--bottom-allow', help='regex of refs allowed on the bottom with --side top-only')
    g.add_argument('--spacing', default='auto', help='halo: auto (escape demand) | MM | 0')
    g.add_argument('--spacing-scale', type=float, default=1.0)
    g.add_argument('--stability', type=float, default=0.0, help='weight of displacement from the current position')
    g.add_argument('--max-net-pads', type=int, default=40, help='nets with more pads are not in the HPWL objective')
    g.add_argument('--zone-net-weight', type=float, default=0.0, help='HPWL weight of nets that own a zone')
    g.add_argument('--edge', action='append', help='REF:N|S|E|W|auto edge connector (repeatable)')
    g.add_argument('--edge-margin', type=float, help='courtyard-to-outline margin mm (default: copper-to-edge)')
    g.add_argument('--global-frac', type=float, default=0.6, help='share of the budget for the global stage')
    g.add_argument('--no-global', action='store_true'); g.add_argument('--no-lns', action='store_true')
    g.add_argument('--no-greedy', action='store_true')
    g.add_argument('--lns-k', type=int, default=8, help='parts per LNS window')
    g.add_argument('--lns-batch', type=int, default=6, help='disjoint windows per worker call')
    g.add_argument('--lns-window-time', type=float, default=5.0)
    g.add_argument('--lns-all', action='store_true', help='LNS also moves ICs (default: small parts only)')
    s = p.add_argument_group('shrink')
    s.add_argument('--shrink', action='store_true', help='minimise the outline bbox after HPWL (lexicographic)')
    s.add_argument('--outline', default='auto', help='target WxH mm for phase 1, or auto (= current outline)')
    s.add_argument('--aspect', type=float, help='W/H ratio of the new outline (+-5%%)')
    s.add_argument('--wl-slack', default='5%', help='HPWL tolerance of the area phase')
    s.add_argument('--write-outline', action='store_true', help='write the shrunk rectangle as Edge.Cuts')
    v = p.add_argument_group('verify')
    v.add_argument('--verify', action='store_true', help='full kopt verify of the result')
    v.add_argument('--gate', default='', help='gates for --verify (exit 2 on failure)')


def _norm(d):
    return ((d + 180.0) % 360.0) - 180.0


class Placer:
    def __init__(self, a, ctx):
        import pcbnew
        from .. import model as M
        from ..rules import Rules
        from ..cli import frozen_by_copper
        from . import prep, halo, cluster
        from .edges import edge_rows
        self.a, self.ctx, self.ws, self.cfg = a, ctx, ctx.ws, ctx.cfg
        self.board = pcbnew.LoadBoard(self.ws.pcb)
        self.model0 = M.extract(self.ws.pcb, self.board)
        self.rules = Rules(self.model0, self.cfg)
        self.g = a.grid
        self.side_rule = a.side or self.cfg.get('side', {}).get('rule', 'any')
        self.bottom_allow = a.bottom_allow or self.cfg.get('side', {}).get('bottom_allow')
        a.side, a.bottom_allow = self.side_rule, self.bottom_allow
        self.routed = frozen_by_copper(self.model0)
        self.erows = edge_rows(self.board, self.cfg, a.edge)
        self.parts = prep.build_parts(self.model0, self.board, a, self.cfg, self.routed, self.erows)
        self.movable = {r for r, p in self.parts.items() if p.movable}
        self.edge_refs = {r for r, p in self.parts.items() if p.edge}
        self.margin = a.edge_margin if a.edge_margin is not None else self.rules.copper_edge
        net_refs = {}
        net_pads = collections.Counter()
        for r, p in self.parts.items():
            for n, _, _ in p.pads:
                if n:
                    net_refs.setdefault(n, set()).add(r)
                    net_pads[n] += 1
        nl = len(self.model0['layers'])
        for r in self.movable:
            self.parts[r].halo = halo.part_halo(self.parts[r], self.rules, net_refs, a.spacing, a.spacing_scale, nl,
                                                a.cluster_max_pads)
        zone_nets = {z['net'] for z in self.model0['zones'] if z['net']}
        self.power = frozenset(zone_nets | {n for n, c in net_pads.items() if c > a.max_net_pads})
        self.clusters = cluster.make(self.parts, a.cluster, a.cluster_max_pads, self.power, self.g)
        self.rot_abs = 'keep' if a.rot == 'keep' else [float(x) for x in a.rot.split(',') if x.strip()]
        self.frame = prep.frame_for(self.model0, self.g)
        self.copper = prep.copper_geoms(self.model0, self.rules.max_clearance())
        self.state0 = prep.initial_state(self.parts)
        self.rect = None              # shrunk outline (mm) of the candidate being checkpointed
        self.report = {'stages': []}

    # ---------------------------------------------------------------- scoring / materialise
    def checker(self, rect=None):
        from .legalize import Checker
        return Checker(self.model0, self.parts, self.margin, rect, self.copper)

    def metrics(self, state, rect=None):
        from .score import moved_model, score, edge_fail_state
        m = moved_model(self.model0, self.parts, state, rect)
        return score(m, self.model0, self.movable, self.edge_refs, self.margin, self.side_rule, self.bottom_allow,
                     len(edge_fail_state(m, self.parts, state)), self.copper)

    def materialize(self, state, rect):
        def f(path):
            import pcbnew
            from .. import writer
            b = pcbnew.LoadBoard(self.ws.pcb)
            for r, p in self.parts.items():
                x, y, d = state[r]
                if (x, y, d) == (p.x, p.y, 0) and not p.flip:
                    continue
                writer.move_footprint(b, r, x, y, _norm(p.rot + d), 'F' if p.flip else None)
            if rect and self.a.write_outline:
                writer.set_rect_outline(b, *rect)
            self.ws.save_board(b, path)
        return f

    def rescore(self, path):
        import pcbnew
        from .. import model as M, edges
        from .score import score
        from .score import edge_fail_model
        b = pcbnew.LoadBoard(path)
        m = M.extract(path, b)
        if self.rect and not self.a.write_outline:
            # report-only shrink: judge area and edge flushness against the reported outline
            x0, y0, x1, y1 = self.rect
            m['outline'] = [{'outer': [[x0, y0], [x1, y0], [x1, y1], [x0, y1]], 'holes': []}]
            m['outline_bbox'] = [x0 - 0.025, y0 - 0.025, x1 + 0.025, y1 + 0.025]
            ef = len(edge_fail_model(m, self.parts))
        else:
            rows = edges.survey(b, self.cfg, edges.parse_edge_args(self.a.edge))
            ef = sum(1 for x in rows.values() if not x['ok'])
        return score(m, self.model0, self.movable, self.edge_refs, self.margin, self.side_rule, self.bottom_allow, ef,
                     self.copper)

    def offer(self, state, rect, label):
        old = self.rect
        self.rect = rect
        m = self.metrics(state, rect)
        v = self.runner.offer(m, state={'state': {r: list(v) for r, v in state.items()}, 'rect': rect},
                              materialize=self.materialize(dict(state), rect), label=label)
        if v is None:
            self.rect = old
        return v, m

    def best_state(self):
        st = self.runner.best['state']
        return {r: tuple(v) for r, v in st['state'].items()}, st.get('rect')

    # ---------------------------------------------------------------- stages
    def global_stage(self):
        from . import prep, shrink
        a, g, fr = self.a, self.g, self.frame
        items = prep.make_items(self.parts, self.clusters, self.movable, self.rot_abs, g)
        if not items:
            return None
        nets, pin_list = prep.objective_nets(self.model0, self.parts, items, fr, self.state0, a.max_net_pads,
                                             a.zone_net_weight)
        fixed = [r for r in self.parts if r not in self.movable]
        fg = prep.forbidden_geoms(self.model0, self.parts, self.state0, fr, self.margin, fixed, copper=self.copper)
        forb = {s: prep.rasterize(fg[s], fr['O'], g, fr['nx'], fr['ny']) for s in fg}
        bb = self.model0['outline_bbox']
        O = fr['O']
        region = {'x0': (bb[0] - O[0]) / g, 'y0': (bb[1] - O[1]) / g, 'x1': (bb[2] - O[0]) / g,
                  'y1': (bb[3] - O[1]) / g, 'margin': self.margin / g}
        sh = shrink.spec(self.parts, self.state0, fr, self.margin, a.outline, a.aspect, a.wl_slack) if a.shrink else None
        jitems = []
        for i, it in enumerate(items):
            rots = prep.item_rots_json(it, self.parts, pin_list[i], fr, bool(sh))
            hint = prep.part_corner(it, self.parts, self.state0, fr)
            jitems.append({'id': it.id, 'side': it.side, 'rots': rots, 'hint': hint, 'pos0': hint[:2]})
        frac = a.global_frac if not (a.no_lns and a.no_greedy) else 0.95
        budget = max(5.0, self.runner.remaining() * frac)
        job = {'kind': 'place', 'mode': 'global', 'grid': g, 'items': jitems, 'forbidden': forb, 'region': region,
               'nets': [{'w': n['w'], 'pins': n['pins']} for n in nets], 'shrink': sh, 'stability': a.stability,
               'time_limit': budget, 'tick': self.runner.slice(), 'workers': min(a.threads, 6), 'seed': a.seed,
               # a slice chain that stops improving ends early (the rest of the budget goes to the next stage)
               'stall': a.stall or max(5.0, 1.5 * self.runner.slice())}
        nmem = sum(len(m) for m in self.clusters.values())
        self.runner.log('global', items=len(items), clusters=len(self.clusters), members=nmem, nets=len(nets),
                        forbidden=sum(len(v) for v in forb.values()), budget=round(budget, 1))
        res = self.runner.run_worker(job)
        pay = res.get('payload') or {}
        st = {'stage': 'global', 'status': res.get('status'), 'items': len(items), 'clusters': len(self.clusters),
              'members': nmem, 'nets': len(nets), 'hpwl_grid': pay.get('hpwl'), 'phase1_hpwl_grid': pay.get('phase1_hpwl')}
        if res.get('error'):
            st['error'] = res['error']
        if not pay.get('placement'):
            st['note'] = 'no solution (keeping the input placement)'
            self.report['stages'].append(st)
            return None
        state = dict(self.state0)
        for it, (X, Y, k) in zip(items, pay['placement']):
            state.update(prep.item_state_to_parts(it, self.parts, X, Y, k, fr))
        rect = shrink.rect_mm(pay['edges'], fr) if sh and pay.get('edges') else None
        if rect:
            st['outline'] = rect
            st['outline_wh'] = (round(rect[2] - rect[0], 3), round(rect[3] - rect[1], 3))
        self.report['stages'].append(st)
        return state, rect

    def legal(self, state, rect, label):
        from .legalize import legalize
        ch = self.checker(rect)
        state2, fixed, nbad = legalize(ch, state, self.movable, self.g)
        if nbad:
            self.runner.log('legalize', label=label, conflicted=nbad, fixed=fixed)
        return state2

    def lns(self):
        from . import prep
        from .legalize import Index
        a, fr = self.a, self.frame
        rng = random.Random(a.seed)
        elig = [r for r in self.movable if r not in self.edge_refs and (a.lns_all or self.parts[r].npads <= a.cluster_max_pads)]
        if not elig:
            return
        rounds = 0
        no_gain = 0
        while not self.runner.should_stop():
            state, rect = self.best_state()
            ch = self.checker(rect)
            seeds = rng.sample(elig, min(len(elig), a.lns_batch * 3))
            wins, used = [], []
            for s in seeds:
                if len(wins) >= a.lns_batch:
                    break
                sx, sy, _ = state[s]
                near = sorted(elig, key=lambda r: (state[r][0] - sx) ** 2 + (state[r][1] - sy) ** 2)[:a.lns_k]
                bbs = [self.parts[r].bbox_at(*state[r]) for r in near]
                box = [min(b[0] for b in bbs) - 1.5, min(b[1] for b in bbs) - 1.5, max(b[2] for b in bbs) + 1.5,
                       max(b[3] for b in bbs) + 1.5]
                if any(not (box[2] <= u[0] or u[2] <= box[0] or box[3] <= u[1] or u[3] <= box[1]) for u in used):
                    continue
                used.append(box)
                wins.append((near, box))
            if not wins:
                break
            jobs = [self.window_job(state, rect, near, box) for near, box in wins]
            t = min(self.runner.remaining(), a.lns_window_time * len(jobs) + 2)
            if t <= 1:
                break
            res = self.runner.run_worker({'kind': 'place', 'mode': 'windows', 'windows': [j for j, _ in jobs],
                                          'time_limit': t, 'tick': min(self.runner.slice(), a.lns_window_time),
                                          'workers': min(a.threads, 6), 'seed': a.seed + rounds})
            rounds += 1
            gained = False
            cur = dict(state)
            for (wj, items), r in zip(jobs, res.get('payload') or []):
                if not r or not r.get('placement'):
                    continue
                cand = dict(cur)
                for it, (X, Y, k) in zip(items, r['placement']):
                    cand.update(prep.item_state_to_parts(it, self.parts, X, Y, k, fr))
                idx = Index(ch, cand)
                if any(not idx.legal(it.anchor, cand[it.anchor])[0] for it in items):
                    self.runner.log('reject', why='exact check', window=[it.anchor for it in items][:3])
                    continue
                v, m = self.offer(cand, rect, f'lns{rounds}')
                if v == 'improved':
                    gained = True
                    cur = cand
            if not gained and not a.no_greedy and not self.runner.should_stop():
                gained = self.greedy(f'greedy{rounds}') or gained
            no_gain = 0 if gained else no_gain + 1
            if no_gain >= 6 and not a.stall:
                self.runner.log('lns', note='no gain in 6 rounds, local stage done')
                break
        self.report['stages'].append({'stage': 'lns', 'rounds': rounds})

    def window_job(self, state, rect, refs, box):
        from . import prep
        import shapely
        a, g, fr = self.a, self.g, self.frame
        refs = set(refs)
        items = prep.make_items(self.parts, {}, refs, self.rot_abs, g)
        nets, pin_list = prep.objective_nets(self.model0, self.parts, items, fr, state, a.max_net_pads, a.zone_net_weight)
        O = fr['O']
        clip = shapely.box(*box)
        others = [r for r in self.parts if r not in refs]
        fg = prep.forbidden_geoms(self.model0, self.parts, state, fr, self.margin, others, clip=clip, copper=self.copper)
        forb = {s: prep.rasterize(fg[s], O, g, fr['nx'], fr['ny']) for s in fg}
        if rect:
            rb = (rect[0] - 0.025, rect[1] - 0.025, rect[2] + 0.025, rect[3] + 0.025)
        else:
            rb = self.model0['outline_bbox']
        region = {'x0': (rb[0] - O[0]) / g, 'y0': (rb[1] - O[1]) / g, 'x1': (rb[2] - O[0]) / g,
                  'y1': (rb[3] - O[1]) / g, 'margin': self.margin / g}
        gbox = [(box[0] - O[0]) / g, (box[1] - O[1]) / g, (box[2] - O[0]) / g, (box[3] - O[1]) / g]
        jitems = []
        for i, it in enumerate(items):
            rots = prep.item_rots_json(it, self.parts, pin_list[i], fr, False)
            hint = prep.part_corner(it, self.parts, state, fr)
            jitems.append({'id': it.id, 'side': it.side, 'rots': rots, 'hint': hint, 'pos0': hint[:2], 'box': gbox})
        return ({'grid': g, 'items': jitems, 'forbidden': forb, 'region': region, 'stability': a.stability,
                 'nets': [{'w': n['w'], 'pins': n['pins']} for n in nets], 'time_limit': a.lns_window_time}, items)

    def greedy(self, label):
        from .legalize import greedy_moves, Wirelength
        state, rect = self.best_state()
        ch = self.checker(rect)
        wl = Wirelength(self.parts, state)
        st2, gain = greedy_moves(ch, state, self.movable, wl, self.g, budget_s=max(1.0, min(20.0, self.runner.slice())),
                                 rng=random.Random(self.a.seed), edge_refs=self.edge_refs)
        if gain < -1e-6:
            v, m = self.offer(st2, rect, label)
            return v == 'improved'
        return False

    def metrics_input(self):
        from .score import score
        ef = sum(1 for x in self.erows.values() if not x['ok'])
        return score(self.model0, self.model0, self.movable, self.edge_refs, self.margin, self.side_rule,
                     self.bottom_allow, ef, self.copper)

    def run(self):
        from .score import PLACE_RANK, SHRINK_RANK
        a = self.a
        order = a.rank or self.cfg.get('placement', {}).get('rank') or (SHRINK_RANK if a.shrink else PLACE_RANK)
        self.runner = self.ctx.runner(rescore=self.rescore, order=order)
        self.runner.phase = 'place'
        frozen = {r: p.why_frozen for r, p in self.parts.items() if not p.movable}
        self.report.update({'movable': len(self.movable), 'frozen': len(frozen),
                            'frozen_why': dict(sorted(collections.Counter(frozen.values()).items())),
                            'edge_parts': sorted(self.edge_refs),
                            'flipped': sorted(r for r, p in self.parts.items() if p.flip),
                            'clusters': {k: [m[0] for m in v] for k, v in self.clusters.items()}})
        self.runner.log('start', movable=len(self.movable), frozen=len(frozen), edge=len(self.edge_refs),
                        clusters=len(self.clusters), order=order)
        base = self.metrics_input()
        self.report['input'] = base
        if a.resume and self.runner.load_resume():
            pass
        else:
            # 0. baseline: the input board as it is
            self.runner.offer(base, state={'state': {r: list(v) for r, v in self.state0.items()}, 'rect': None,
                                           'input': True},
                              materialize=lambda p: shutil.copy2(self.ws.pcb, p), label='input')
        if not a.no_global and not a.resume and not self.runner.should_stop():
            r = self.global_stage()
            if r:
                state, rect = r
                state = self.legal(state, rect, 'global')
                v, m = self.offer(state, rect, 'global')
                self.report['stages'][-1].update(accepted=v, metrics=m)
        if not a.no_lns and not self.runner.should_stop():
            self.lns()
        elif not a.no_greedy and not self.runner.should_stop():
            self.greedy('greedy')
        reason = self.runner.stop_reason() or 'done'
        best = self.runner.best
        self.runner.close()
        self.report.update(best=best['metrics'], best_label=best.get('label'), stop=reason,
                           outline=best['state'].get('rect'), regressions=self.runner.regressions,
                           elapsed=round(self.runner.elapsed(), 1))
        r = best['state'].get('rect')
        if r:
            bb = self.model0['outline_bbox']
            self.report['shrink'] = {'from_wh': (round(bb[2] - bb[0] - 0.05, 3), round(bb[3] - bb[1] - 0.05, 3)),
                                     'to_wh': (round(r[2] - r[0], 3), round(r[3] - r[1], 3)),
                                     'written': bool(a.write_outline), 'rect': r}
        return os.path.join(self.ws.work, 'best.kicad_pcb')


def run(a):
    from ..cli import Ctx
    ctx = Ctx(a, 'place')
    pl = Placer(a, ctx)
    best = pl.run()
    rep = pl.report
    if a.verify and os.path.exists(best):
        from .. import verify as V
        gates = [x for x in (a.gate or '').split(',') if x]
        vr = V.verify(ctx.ws, best, ctx.cfg, gates=gates, erc=False, edge_args=a.edge, side_rule=a.side,
                      bottom_allow=a.bottom_allow, label='verify')
        rep['verify'] = {'metrics': vr['metrics'], 'drc': {k: v for k, v in vr['drc'].items() if k != 'parity_items'},
                         'gates': vr['gates']}
    dst = ctx.finish(best, rep)
    rep['published'] = dst
    if not a.quiet:
        print(json.dumps({k: v for k, v in rep.items() if k != 'clusters'}, indent=1, default=str))
    if rep.get('verify') and not all(rep['verify']['gates'].values()):
        return 2
    return 0
