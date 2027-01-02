"""kopt run PROJECT --plan plan.toml: chain place -> route -> verify with ONE shared budget, for A/B experiments
over --seeds / variants; rank the outputs and keep the best.

plan.toml:
    [[step]]
    cmd = "place"                 # place | route | verify
    args = ["--spacing", "auto"]
    share = 0.3                   # fraction of the remaining budget this step may use (default: even split)

    [[step]]
    cmd = "route"
    args = ["--nets", "SIG.*"]

    [[step]]
    cmd = "verify"
    args = ["--gate", "drc"]

    [[variant]]                   # optional; default one variant "base"
    name = "wide"
    args.place = ["--spacing-scale", "1.5"]   # extra args appended per command

Each step is a child `kopt` process (streams its own progress; never captured) whose --out project dir is the
next step's input. The final verify of each run gives the metrics; runs are ranked with --rank.
"""
import json
import os
import shutil
import subprocess
import sys
import time
import tomllib

from . import rank
from pathlib import Path


def add_args(p):
    p.add_argument('--plan', required=True, help='plan.toml')
    p.add_argument('--seeds', default=None, help='comma list of seeds, e.g. 0,1,2 (default: --seed)')
    p.add_argument('--variants', help='comma list of variant names to run (default: all in the plan)')


def _child(cmd, project, work, out, budget, seed, extra, a, cfg_path, group=None):
    argv = [sys.executable, '-m', 'kopt.cli', cmd, project, '--work', work, '--seed', str(seed)]
    if cmd != 'verify':
        argv += ['--out', out, '--time-limit', f'{max(1.0, budget):.1f}', '--tick', str(a.tick),
                 '--progress', str(a.progress)]
        if a.stall:
            argv += ['--stall', str(a.stall)]
    if cfg_path:
        argv += ['--config', cfg_path]
    if a.rank and cmd != 'verify':
        argv += ['--rank', a.rank]
    if a.quiet:
        argv += ['--quiet']
    report = os.path.join(work, 'report.json')
    argv += ['--json-report', report] + list(extra)
    print('$ kopt ' + ' '.join(argv[3:]), file=sys.stderr, flush=True)
    env = dict(os.environ)
    if os.environ.get('KOPT_PARENT_TRIAL_SELF'):
        env['KOPT_PARENT_TRIAL'] = os.environ['KOPT_PARENT_TRIAL_SELF']      # link child trials to this run
    for k, v in (group or {}).items():
        env[k] = str(v)
    if getattr(a, 'no_telemetry', False):
        argv.append('--no-telemetry')
    rc = subprocess.call(argv, env=env)  # streams the child's progress straight to the terminal
    rep = json.loads(Path(report).read_text()) if os.path.exists(report) else {}
    return rc, rep


def run(a):
    from .ctx import Ctx
    ctx = Ctx(a, 'run')
    with open(a.plan, 'rb') as f:
        plan = tomllib.load(f)
    steps = plan.get('step', [])
    if not steps:
        raise SystemExit('plan has no [[step]]')
    variants = plan.get('variant') or [{'name': 'base'}]
    if a.variants:
        keep = set(a.variants.split(','))
        variants = [v for v in variants if v['name'] in keep]
    seeds = [int(s) for s in a.seeds.split(',')] if a.seeds else [a.seed]
    runs = [(v, s) for v in variants for s in seeds]
    t0 = time.time()
    deadline = t0 + a.time_limit
    cfg_path = ctx.cfg.get('_path')
    results = []
    for k, (v, seed) in enumerate(runs):
        label = f'{v["name"]}-s{seed}'
        rdir = os.path.join(ctx.work, 'runs', label)
        os.makedirs(rdir, exist_ok=True)
        # each run gets an equal share of what is left; steps split the run share
        run_budget = (deadline - time.time()) / max(1, len(runs) - k)
        cur = ctx.ws.proj
        rep = {}
        rc = 0
        run_end = time.time() + run_budget
        for i, st in enumerate(steps):
            cmd = st['cmd']
            left = max(0.0, run_end - time.time())
            rest = [s for s in steps[i:] if s['cmd'] != 'verify']
            share = st.get('share')
            if share is None:
                share = 1.0 / max(1, len(rest))
            budget = left * share if cmd != 'verify' else 0
            work = os.path.join(rdir, f'{i}-{cmd}')
            out = os.path.join(rdir, f'{i}-{cmd}-out')
            extra = list(st.get('args', [])) + list((v.get('args') or {}).get(cmd, []))
            rc, rep = _child(cmd, cur, work, out, budget, seed, extra, a, cfg_path,
                             {'KOPT_PIPELINE_STEP': f'{i}-{cmd}', 'KOPT_VARIANT': v['name'], 'KOPT_PIPELINE_RUN': label})
            if cmd != 'verify':
                if os.path.exists(out):
                    cur = out
                if rc not in (0,):
                    print(f'[run] {label}: step {i} {cmd} exited {rc}', file=sys.stderr)
        final = rep.get('metrics')
        if final is None:                      # no verify step: score the last output now
            from .ctx import board_metrics
            pcb = next((os.path.join(cur, f) for f in os.listdir(cur) if f.endswith('.kicad_pcb')), None)
            final = board_metrics(pcb, ctx.cfg) if pcb else {}
        results.append({'label': label, 'variant': v['name'], 'seed': seed, 'project': cur, 'metrics': final,
                        'gates': rep.get('gates', {}), 'rc': rc})
        print(f'[run] {label}: ' + ' '.join(f'{k}={final.get(k)}' for k, _ in rank.parse(a.rank)), file=sys.stderr, flush=True)
        if time.time() >= deadline:
            break
    order = a.rank
    rows = [(r['label'], r['metrics']) for r in results]
    print(rank.table(rows, order))
    best = min(results, key=lambda r: rank.key(r['metrics'], order))
    best_pcb = next(os.path.join(best['project'], f) for f in os.listdir(best['project']) if f.endswith('.kicad_pcb'))
    shutil.copy2(best_pcb, os.path.join(ctx.work, 'best.kicad_pcb'))
    report = {'runs': results, 'best': best['label'], 'elapsed': round(time.time() - t0, 1)}
    with open(os.path.join(ctx.work, 'run.json'), 'w') as f:
        json.dump(report, f, indent=1, default=str)
    dst = ctx.finish(os.path.join(ctx.work, 'best.kicad_pcb'), report)
    print(f'best: {best["label"]}' + (f' -> {dst}' if dst else ''), file=sys.stderr)
    return 0
