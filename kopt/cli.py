"""kopt-py (deprecated Python CLI): inspect | place | route | verify | compare | run (board env). The Rust `kopt` replaces route / place / run."""
import argparse
import json
import os
import sys


def common(p):
    g = p.add_argument_group('project / output')
    g.add_argument('project', help='.kicad_pro, .kicad_pcb or project dir')
    g.add_argument('--out', help='write the result here (.kicad_pcb file or a project dir)')
    g.add_argument('--work', help='work dir (default ./work-<command>); the input is never modified here')
    g.add_argument('--in-place', action='store_true', help='overwrite the input board with the result')
    g.add_argument('--config', help='kopt.toml (default: <project dir>/kopt.toml)')
    g.add_argument('--fresh', action='store_true', help='re-copy the project into the work dir')
    r = p.add_argument_group('run control')
    r.add_argument('--time-limit', type=float, default=600.0, help='total budget, s (one budget for all phases)')
    r.add_argument('--tick', type=float, default=60.0, help='max length of any single solver call, s')
    r.add_argument('--progress', type=float, default=30.0, help='heartbeat at least every N s')
    r.add_argument('--stall', type=float, help='stop after N s without rank-key improvement')
    r.add_argument('--checkpoint-every', type=float, default=60.0)
    r.add_argument('--resume', action='store_true', help='continue from <work>/best.json')
    r.add_argument('--threads', type=int, default=max(1, (os.cpu_count() or 2) - 1))
    r.add_argument('--seed', type=int, default=0)
    r.add_argument('--dry-run', action='store_true', help='compute and report; write nothing outside --work')
    r.add_argument('--target', help='stop when met, e.g. "unrouted=0,drc=0"')
    o = p.add_argument_group('output / ranking')
    o.add_argument('--png', action='store_true', help='per-layer render of each checkpoint')
    o.add_argument('--json-report', help='write the final report here')
    o.add_argument('--rank', help='lexicographic metric order (default unrouted,drc,vias,skew,bends,length,area)')
    o.add_argument('--no-worse', default='', help='reject moves that worsen these metrics, e.g. drc,unrouted')
    o.add_argument('-v', '--verbose', action='store_true')
    o.add_argument('--quiet', action='store_true')
    o.add_argument('--no-telemetry', action='store_true', help='do not record this run in the trial store')
    o.add_argument('--telemetry', metavar='DIR', help='trial store (default $KOPT_TELEMETRY or ~/.local/share/kopt/telemetry)')


class Ctx:
    """Shared per-command context: workspace, config, rules, runner factory."""

    def __init__(self, a, cmd):
        from . import project, config
        self.a = a
        self.cmd = cmd
        work = a.work or os.path.join(os.getcwd(), f'work-{cmd}')
        self.ws = project.Workspace(a.project, work, in_place=getattr(a, 'in_place', False), fresh=getattr(a, 'fresh', False))
        self.cfg = config.load(a.config, self.ws.src_dir)
        self.work = self.ws.work
        from . import telemetry
        if telemetry.CURRENT is not None:
            telemetry.CURRENT.set_context(self)

    def model(self, pcb=None):
        from . import model
        return model.extract(pcb or self.ws.pcb)

    def rules(self, mdl):
        from .rules import Rules
        return Rules(mdl, self.cfg)

    def runner(self, rescore=None, order=None):
        from .runner import Runner
        a = self.a
        r = Runner(self.work, order=order or a.rank or self.cfg.get('rank', {}).get('order'), time_limit=a.time_limit,
                   tick=a.tick, progress=a.progress, stall=a.stall, checkpoint_every=a.checkpoint_every,
                   target=a.target, no_worse=a.no_worse, quiet=a.quiet, rescore=rescore,
                   args={k: v for k, v in vars(a).items() if k != 'func'}, seed=a.seed)
        r.install_sigint()
        from . import telemetry
        if telemetry.CURRENT is not None:
            r.trial = telemetry.CURRENT
            telemetry.CURRENT.attach(r)
        return r

    def finish(self, best_pcb, report=None):
        """Publish the best board (unless --dry-run) and write the json report."""
        a = self.a
        dst = None
        if best_pcb and os.path.exists(best_pcb) and not a.dry_run:
            dst = self.ws.publish(best_pcb, a.out)
        from . import telemetry
        if telemetry.CURRENT is not None:
            telemetry.CURRENT.set_report(report, dst)
        if report is not None:
            report['published'] = dst
            if a.json_report:
                with open(a.json_report, 'w') as f:
                    json.dump(report, f, indent=1, default=str)
        return dst


# ---------------------------------------------------------------- inspect
def cmd_inspect(a):
    ctx = Ctx(a, 'inspect')
    summ = inspect_summary(ctx)
    if a.init_config:
        p = a.init_config if a.init_config != '-' else os.path.join(ctx.ws.src_dir, 'kopt.toml')
        if os.path.exists(p) and not a.force:
            raise SystemExit(f'{p} exists (use --force)')
        with open(p, 'w') as f:
            f.write(starter_config(summ))
        print('wrote', p, file=sys.stderr)
    if not a.quiet:
        print(json.dumps({k: v for k, v in summ.items() if k not in ('netclasses',)}, indent=1))
    return 0


def inspect_summary(ctx):
    """Board model + rules summary for a Ctx (shared by `kopt inspect` and the API gateway)."""
    from . import model as M, rules as R, edges, metrics
    from .route import diffpairs
    import pcbnew
    b = pcbnew.LoadBoard(ctx.ws.pcb)
    mdl = M.extract(ctx.ws.pcb, b)
    M.save(mdl, os.path.join(ctx.work, 'model.json'))
    ru = R.Rules(mdl, ctx.cfg)
    routed_refs = frozen_by_copper(mdl)
    cands = edges.candidates(b)
    ed = edges.survey(b, ctx.cfg)
    pairs = diffpairs.detect(list(mdl['nets']))
    buses = candidate_buses(mdl)
    summ = {
        'board': mdl['board'], 'kicad': mdl['kicad'],
        'layers': [f"{L['name']} ({L['user']}) z={L['z']}" for L in mdl['layers']],
        'outline_bbox': mdl['outline_bbox'], 'area': metrics.area(mdl),
        'rules': ru.summary(), 'netclasses': mdl['netclasses'],
        'counts': {'footprints': len(mdl['footprints']), 'nets': len(mdl['nets']), 'tracks': len(mdl['tracks']),
                   'vias': len(mdl['vias']), 'zones': len(mdl['zones']), 'rule_areas': len(mdl['rule_areas'])},
        'frozen_routed': sorted(routed_refs), 'locked': sorted(f['ref'] for f in mdl['footprints'] if f['locked']),
        'bottom_side': sorted(f['ref'] for f in mdl['footprints'] if f['side'] == 'B'),
        'edge_candidates': cands, 'edge_table_matches': {r: x['fp'] for r, x in ed.items()},
        'diff_pairs': pairs[:200], 'candidate_buses': buses,
    }
    with open(os.path.join(ctx.work, 'inspect.json'), 'w') as f:
        json.dump(summ, f, indent=1)
    return summ


def frozen_by_copper(mdl):
    """Footprints with routed copper attached (a track/via of the same net touching one of their pads)."""
    from .metrics import in_pad
    ends = {}
    for t in mdl['tracks']:
        for p in (t['a'], t['b']):
            ends.setdefault(t['net'], []).append((tuple(p), t['layer']))
    for v in mdl['vias']:
        ends.setdefault(v['net'], []).append(((v['x'], v['y']), '*'))
    out = set()
    for f in mdl['footprints']:
        for p in f['pads']:
            if not p['net'] or p['net'] not in ends:
                continue
            for pt, l in ends[p['net']]:
                if (l == '*' or l in p['layers']) and abs(pt[0] - p['x']) < 10 and abs(pt[1] - p['y']) < 10 and in_pad(pt, p):
                    out.add(f['ref']); break
            if f['ref'] in out:
                break
    return out


def candidate_buses(mdl, min_nets=8):
    """Groups of >= min_nets signal nets (same net class) whose pads all sit on the same two footprints."""
    import collections
    ends = collections.defaultdict(set)
    for f in mdl['footprints']:
        for p in f['pads']:
            if p['net']:
                ends[p['net']].add(f['ref'])
    groups = collections.defaultdict(list)
    for n, refs in ends.items():
        if len(refs) == 2:
            groups[(mdl['nets'].get(n, {}).get('class', 'Default'), tuple(sorted(refs)))].append(n)
    return [{'netclass': c, 'ends': list(r), 'nets': len(ns), 'example': sorted(ns)[:4]}
            for (c, r), ns in sorted(groups.items(), key=lambda kv: -len(kv[1])) if len(ns) >= min_nets][:20]


def starter_config(summ):
    lines = ['# kopt.toml (generated by kopt inspect --init-config). Everything board-specific lives here.', '',
             '[rules]', '# KiCad 10: net-class clearance wins over custom DRC clearance rules', 'dru_clearance = "netclass"', '',
             '# [[rules.region]]  # opt-in fan-out widths, e.g. inside a BGA ball field',
             '# name = "bga-fanout"', '# footprints = "REF"', '# nets = "regex"', '# width = 0.076', '# margin = 0.4', '',
             '[side]', '# rule = "top-only"', '# bottom_allow = "REF1|REF2"', '',
             '[edge_footprints]', '# "footprint-name-regex" = { mate = [0, -1], face = "fab", tol = [-0.6, 0.3] }']
    for r, fp in sorted(summ['edge_table_matches'].items()):
        lines.append(f'# matched: {r} {fp}')
    for r, s in sorted(summ['edge_candidates'].items()):
        lines.append(f'# edge candidate: {r} near {s}')
    lines += ['', '[rank]', 'order = "unrouted,drc,vias,skew,bends,length,area"', '']
    for i, bus in enumerate(summ['candidate_buses'][:5]):
        lines += [f'# [bus.b{i}]   # {bus["nets"]} nets of class {bus["netclass"]}, e.g. {", ".join(bus["example"])}',
                  f'# netclass = "{bus["netclass"]}"', f'# ends = {json.dumps(bus["ends"])}', '']
    lines += ['# [length_groups.g0]', '# nets = "regex"', '# ref = "net regex"', '# tol_mm = 0.635', '# a = "REF"', '# b = "REF"', '']
    return '\n'.join(lines)


# ---------------------------------------------------------------- verify / compare
def cmd_verify(a):
    from . import verify as V
    ctx = Ctx(a, 'verify')
    gates = [g for g in (a.gate or '').split(',') if g]
    rep = V.verify(ctx.ws, a.board, ctx.cfg, gates=gates, erc=not a.no_erc, parity=not a.no_parity,
                   edge_args=a.edge, side_rule=a.side, bottom_allow=a.bottom_allow,
                   drc_ignore=[x for x in (a.drc_ignore or '').split(',') if x], out=a.json_report)
    from . import telemetry
    if telemetry.CURRENT is not None:
        telemetry.CURRENT.set_report({k: rep[k] for k in ('metrics', 'gates', 'drc', 'netlist', 'edges', 'side')
                                      if k in rep}, rep.get('staged'))
    if not a.quiet:
        V.print_report(rep)
    failed = [k for k, v in rep['gates'].items() if not v]
    if failed:
        print('GATE FAIL: ' + ','.join(failed), file=sys.stderr)
        return 2
    return 0


def board_metrics(pcb, cfg, nets=None, drc=False, ws=None):
    import pcbnew
    from . import model as M, metrics
    b = pcbnew.LoadBoard(pcb)
    if drc and ws is not None:
        from . import verify as V
        rep = V.verify(ws, pcb, cfg, erc=False, label='score')
        return rep['metrics']
    mdl = M.extract(pcb, b)
    pcbnew.ZONE_FILLER(b).Fill(b.Zones())
    return metrics.public(metrics.compute(mdl, b, cfg, nets=nets))


def cmd_compare(a):
    from . import rank, config
    cfg = config.load(a.config, os.path.dirname(os.path.abspath(a.boards[0])))
    rows = []
    for p in a.boards:
        if a.drc:
            from . import project
            ws = project.Workspace(p, os.path.join(a.work or os.getcwd(), 'work-compare', os.path.basename(p) + '.d'), fresh=True)
            m = board_metrics(ws.pcb, cfg, drc=True, ws=ws)
        else:
            m = board_metrics(p, cfg)
        rows.append((os.path.relpath(p), m))
    print(rank.table(rows, a.rank or cfg.get('rank', {}).get('order')))
    if a.json_report:
        json.dump(dict(rows), open(a.json_report, 'w'), indent=1)
    return 0


# ---------------------------------------------------------------- dispatch
def main(argv=None):
    ap = argparse.ArgumentParser(prog='kopt', description=__doc__, allow_abbrev=False)
    sub = ap.add_subparsers(dest='cmd', required=True)

    p = sub.add_parser('inspect', allow_abbrev=False, help='board model + rules/net classes/frozen/edge/diff pairs/bus summary')
    common(p)
    p.add_argument('--init-config', nargs='?', const='-', help='write a starter kopt.toml (default next to the project)')
    p.add_argument('--force', action='store_true')
    p.set_defaults(func=cmd_inspect)

    p = sub.add_parser('verify', allow_abbrev=False, help='fill, DRC+parity, ERC, netlist diff, side/edge/keepout, metrics; gates')
    common(p)
    p.add_argument('--board', help='verify this .kicad_pcb inside the project (default: the project board)')
    p.add_argument('--gate', default='', help=f'fail (exit 2) unless these pass: {",".join(__import__("kopt.verify", fromlist=["GATES"]).GATES)}')
    p.add_argument('--no-erc', action='store_true'); p.add_argument('--no-parity', action='store_true')
    p.add_argument('--edge', action='append', help='REF:N|S|E|W|auto (repeatable)')
    p.add_argument('--side', choices=['any', 'top-only']); p.add_argument('--bottom-allow')
    p.add_argument('--drc-ignore', help='violation types not counted as errors')
    p.set_defaults(func=cmd_verify)

    p = sub.add_parser('compare', allow_abbrev=False, help='metric table + rank verdict for boards')
    p.add_argument('boards', nargs='+')
    p.add_argument('--config'); p.add_argument('--rank'); p.add_argument('--json-report'); p.add_argument('--work')
    p.add_argument('--drc', action='store_true', help='also run DRC (staged copies)')
    p.set_defaults(func=cmd_compare)

    from .place import cmd as place_cmd
    p = sub.add_parser('place', allow_abbrev=False, help='placement: spacing for routability, shrink, edge/side rules')
    common(p); place_cmd.add_args(p); p.set_defaults(func=place_cmd.run)

    from .route import cmd as route_cmd
    p = sub.add_parser('route', allow_abbrev=False, help='route selected nets: general router or --bus lattice router')
    common(p); route_cmd.add_args(p); p.set_defaults(func=route_cmd.run)

    from . import pipeline
    p = sub.add_parser('run', allow_abbrev=False, help='place -> route -> verify with one shared budget; A/B over seeds/variants')
    common(p); pipeline.add_args(p); p.set_defaults(func=pipeline.run)

    p = sub.add_parser('serve', allow_abbrev=False, help='HTTP API gateway (FastAPI): inspect/verify/compare + background place/route/run jobs')
    p.add_argument('--host', default='127.0.0.1', help='bind address (default localhost only)')
    p.add_argument('--port', type=int, default=8765)
    p.add_argument('--root', action='append', help='projects must resolve under one of these dirs (repeatable; default cwd)')
    p.add_argument('--max-jobs', type=int, default=2, help='concurrent background jobs')
    p.add_argument('--jobs-dir', help='work dirs of background jobs (default ./kopt-jobs)')
    p.set_defaults(func=lambda a: __import__('kopt.api', fromlist=['serve']).serve(a), no_telemetry=True)

    p = sub.add_parser('telemetry', allow_abbrev=False, help='trial store: list | export (csv/jsonl for model training) | path')
    p.add_argument('action', choices=['list', 'export', 'path'])
    p.add_argument('--store', help='trial store dir (default $KOPT_TELEMETRY or ~/.local/share/kopt/telemetry)')
    p.add_argument('--format', choices=['csv', 'jsonl'], default='csv')
    p.add_argument('--out', help='output file (default stdout)')
    p.add_argument('--curves', help='also write learning curves (long format jsonl) here')
    p.add_argument('--cmd', dest='cmd_filter', help='only trials of this command')
    p.add_argument('--last', type=int, default=30)
    from .telemetry import cmd_telemetry
    p.set_defaults(func=cmd_telemetry, no_telemetry=True)

    argv = sys.argv[1:] if argv is None else list(argv)
    a = ap.parse_args(argv)
    if a.cmd in DEPRECATED:
        print(DEPRECATED[a.cmd], file=sys.stderr)
    return _run_with_trial(a, argv, sub)


# The Python routing / placement engines are superseded by the Rust `kopt` (rust/, `nix run .#kopt`). They keep
# working for this release and will be removed; kopt.model stays (the Rust CLI's pcbnew helper embeds it).
_NOTE = ("kopt-py {cmd}: DEPRECATED. The Python {what} engine is superseded by the Rust `kopt` CLI "
         "(`kopt {rust}`; nix run github:jvishnefske/kopt#kopt) and will be removed in a later release.")
DEPRECATED = {
    'route': _NOTE.format(cmd='route', what='routing', rust='route BOARD.kicad_pcb --preset best --out OUT.kicad_pcb'),
    'place': _NOTE.format(cmd='place', what='placement', rust='legacy place / explode'),
    'run': _NOTE.format(cmd='run', what='place -> route pipeline', rust='route'),
}


def _explicit(a, argv, sub):
    """Destinations of the options actually given on the command line (vs defaults)."""
    sp = sub.choices.get(a.cmd)
    if sp is None:
        return []
    given = {t.split('=', 1)[0] for t in argv if t.startswith('-')}
    out = []
    for act in sp._actions:
        if any(o in given for o in act.option_strings):
            out.append(act.dest)
    return out


def _run_with_trial(a, argv, sub):
    from . import telemetry
    trial = None
    if not getattr(a, 'no_telemetry', False):
        if getattr(a, 'telemetry', None):
            os.environ['KOPT_TELEMETRY'] = os.path.abspath(a.telemetry)
        if telemetry.store_dir():
            trial = telemetry.Trial(a.cmd, a, argv, _explicit(a, argv, sub))
            telemetry.CURRENT = trial
            os.environ['KOPT_PARENT_TRIAL_SELF'] = trial.id
    rc, err, intr = 1, None, False
    try:
        rc = a.func(a) or 0
        return rc
    except KeyboardInterrupt:
        intr, rc = True, 130
        raise
    except SystemExit as e:
        rc = e.code if isinstance(e.code, int) else (0 if e.code is None else 1)
        if rc:
            err = str(e.code)
        raise
    except BaseException:
        import traceback
        err = traceback.format_exc()
        raise
    finally:
        if trial is not None:
            try:
                d = trial.finish(rc, err, intr)
                if d and not getattr(a, 'quiet', False):
                    print(f'[telemetry] trial {trial.id} -> {d}', file=sys.stderr)
            except Exception as e:      # telemetry must never break a run
                print(f'[telemetry] not recorded: {e!r}', file=sys.stderr)
            telemetry.CURRENT = None


if __name__ == '__main__':
    sys.exit(main())
