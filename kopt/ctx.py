"""What the subcommands share: the per-command context and board helpers. The command modules (kopt.place.cmd,
kopt.route.cmd, kopt.pipeline) and the API import them from here, so none of them needs kopt.cli, which imports
the command modules."""
import json
import os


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


def _copper_ends(mdl):
    """Per net, the track ends and vias of that net: ((x, y), layer), a via on layer '*'."""
    ends = {}
    for t in mdl['tracks']:
        for p in (t['a'], t['b']):
            ends.setdefault(t['net'], []).append((tuple(p), t['layer']))
    for v in mdl['vias']:
        ends.setdefault(v['net'], []).append(((v['x'], v['y']), '*'))
    return ends


def _touches(pad, pt, layer, in_pad):
    """Whether copper end pt on layer lies on pad (same layer, or a via)."""
    if layer != '*' and layer not in pad['layers']:
        return False
    return abs(pt[0] - pad['x']) < 10 and abs(pt[1] - pad['y']) < 10 and in_pad(pt, pad)


def _pad_has_copper(pad, ends, in_pad):
    if not pad['net'] or pad['net'] not in ends:
        return False
    return any(_touches(pad, pt, layer, in_pad) for pt, layer in ends[pad['net']])


def frozen_by_copper(mdl):
    """Footprints with routed copper attached (a track/via of the same net touching one of their pads)."""
    from .metrics import in_pad
    ends = _copper_ends(mdl)
    return {f['ref'] for f in mdl['footprints'] if any(_pad_has_copper(p, ends, in_pad) for p in f['pads'])}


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
