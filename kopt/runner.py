"""Anytime loop machinery shared by every command (board env; pure python + subprocess).

  * time slicing: solver calls get min(--tick, remaining); long searches chain slices with hints
  * heartbeat: one line at least every --progress s (worker heartbeats are forwarded; a timer covers gaps)
  * progress: terminal + work/progress.jsonl
  * checkpoint: best.json + best.kicad_pcb via tmp + os.replace, only when the rank key improves or ties;
    then re-loaded and re-scored: a re-score worse than the previous checkpoint rolls back (regression error)
  * stop: --time-limit, --stall (no key improvement), --target, Ctrl-C (finish the slice, keep best, exit 0)
  * --no-worse: reject accepted moves that worsen listed metrics even if the key improves
"""
import json
import os
import shutil
import signal
import subprocess
import sys
import threading
import time

from . import rank
from .safe_paths import ROOTS_ENV
from pathlib import Path


class Stop(Exception):
    pass


def _fmt(v):
    if isinstance(v, float):
        return f'{v:.4g}'
    if isinstance(v, (list, tuple)):
        return '(' + ','.join(_fmt(x) for x in v) + ')'
    return str(v)


class Runner:
    def __init__(self, work, order=None, time_limit=600.0, tick=60.0, progress=30.0, stall=None,
                 checkpoint_every=60.0, target=None, no_worse=None, quiet=False, rescore=None, args=None, seed=0):
        self.work = os.path.abspath(work)
        os.makedirs(self.work, exist_ok=True)
        self.order = rank.parse(order)
        self.t0 = time.time()
        self.time_limit = float(time_limit) if time_limit else float('inf')
        self.tick = float(tick)
        self.progress_s = float(progress)
        self.stall = float(stall) if stall else None
        self.ckpt_every = float(checkpoint_every)
        self.target = rank.parse_target(target) if isinstance(target, str) else (target or {})
        self.no_worse = [x for x in (no_worse or '').split(',') if x] if isinstance(no_worse, str) else list(no_worse or [])
        self.quiet = quiet
        self.rescore = rescore            # callable(path_to_best_artifact) -> metrics, for the checkpoint guard
        self.args = args or {}
        self.seed = seed
        self.best = None                  # {'metrics', 'key', 'state'}
        self.best_t = self.t0
        self.ckpt_key = None
        self.last_ckpt = 0.0
        self.dirty = False
        self.materialize = None
        self.phase = ''
        self.interrupted = False
        self.regressions = 0
        self._last_line = time.time()
        self._lock = threading.Lock()
        self._jsonl = open(os.path.join(self.work, 'progress.jsonl'), 'a')
        self._hb_stop = threading.Event()
        self._hb = threading.Thread(target=self._heartbeat, daemon=True)
        self._hb.start()
        self._prev_sigint = None
        self.job_n = 0
        self.trial = None                 # kopt.telemetry.Trial (set by cli.Ctx.runner)
        self.final_reason = None

    # ---------------------------------------------------------------- logging
    def elapsed(self):
        return time.time() - self.t0

    def log(self, event='info', **kv):
        rec = {'t': round(self.elapsed(), 2), 'phase': self.phase, 'event': event}
        rec.update(kv)
        if self.best is not None and 'best_key' not in rec:
            rec['best_key'] = list(self.best['key'])
        if self.trial is not None:
            self.trial.on_event(event)
        with self._lock:
            self._jsonl.write(json.dumps(rec, default=str) + '\n'); self._jsonl.flush()
            self._last_line = time.time()
            if not self.quiet:
                extra = ' '.join(f'{k}={_fmt(v)}' for k, v in kv.items() if k not in ('state',))
                print(f'[{rec["t"]:8.1f}s] {self.phase:10s} {event:10s} {extra}', file=sys.stderr, flush=True)

    def _heartbeat(self):
        while not self._hb_stop.wait(min(1.0, self.progress_s / 4)):
            if time.time() - self._last_line >= self.progress_s:
                self.log('heartbeat', remaining=round(self.remaining(), 1))

    def close(self):
        self.final_reason = self.stop_reason() or 'done'
        self._hb_stop.set()
        self.flush_checkpoint()
        self._jsonl.close()
        if self._prev_sigint is not None:
            signal.signal(signal.SIGINT, self._prev_sigint)

    # ---------------------------------------------------------------- budget / stop
    def remaining(self):
        return max(0.0, self.time_limit - self.elapsed())

    def slice(self, want=None):
        """Seconds for the next solver call: never more than one tick (no silent call > tick)."""
        s = min(self.tick, self.remaining())
        return min(s, want) if want else s

    def stop_reason(self):
        if self.interrupted:
            return 'interrupt'
        if self.remaining() <= 0:
            return 'time'
        if self.best is not None and rank.target_met(self.best['metrics'], self.target):
            return 'target'
        if self.stall and time.time() - self.best_t > self.stall:
            return 'stall'
        return None

    def should_stop(self):
        return self.stop_reason() is not None

    def install_sigint(self):
        def h(sig, frm):
            if self.interrupted:
                raise KeyboardInterrupt
            self.interrupted = True
            self.log('interrupt', msg='Ctrl-C: finishing the current slice, keeping the best result (again to abort)')
        self._prev_sigint = signal.signal(signal.SIGINT, h)

    # ---------------------------------------------------------------- acceptance + checkpoint
    def offer(self, metrics, state=None, materialize=None, label=''):
        """Offer a candidate. Accepted when its key improves or ties the best and no --no-worse metric worsens.
        Returns 'improved' | 'tie' | None (rejected)."""
        k = rank.key(metrics, self.order)
        if self.best is not None:
            if k > self.best['key']:
                return None
            bad = rank.worse_on(metrics, self.best['metrics'], self.no_worse) if self.no_worse else []
            if bad:
                self.log('reject', why='no-worse', metrics_worse=bad, label=label)
                return None
        verdict = 'improved' if self.best is None or k < self.best['key'] else 'tie'
        self.best = {'metrics': dict(metrics), 'key': k, 'state': state, 'label': label}
        if materialize is not None:
            self.materialize = materialize
        self.dirty = True
        if self.trial is not None:
            self.trial.on_offer(verdict, k, metrics, label, self.elapsed())
        if verdict == 'improved':
            self.best_t = time.time()
            self.log('improved', key=list(k), label=label, **{n: metrics.get(n) for n, _ in self.order})
            self.flush_checkpoint()
        elif time.time() - self.last_ckpt >= self.ckpt_every:
            self.flush_checkpoint()
        return verdict

    def flush_checkpoint(self):
        if not self.dirty or self.best is None:
            return
        best_json = os.path.join(self.work, 'best.json')
        best_pcb = os.path.join(self.work, 'best.kicad_pcb')
        prev_json, prev_pcb = best_json + '.prev', best_pcb + '.prev'
        if os.path.exists(best_json):
            shutil.copy2(best_json, prev_json)
        if os.path.exists(best_pcb):
            shutil.copy2(best_pcb, prev_pcb)
        rec = {'metrics': self.best['metrics'], 'key': list(self.best['key']), 'order': self.order,
               'label': self.best.get('label'), 'args': self.args, 'seed': self.seed,
               't': round(self.elapsed(), 2), 'state': self.best['state']}
        tmp = best_json + '.tmp'
        with open(tmp, 'w') as f:
            json.dump(rec, f, default=str)
        if self.materialize is not None:
            tmp_pcb = os.path.join(self.work, 'best.tmp.kicad_pcb')
            self.materialize(tmp_pcb)
            os.replace(tmp_pcb, best_pcb)
        os.replace(tmp, best_json)
        self.dirty = False
        self.last_ckpt = time.time()
        # guard: re-load and re-score what was written; never let a checkpoint get worse
        if self.rescore is not None and os.path.exists(best_pcb):
            m2 = self.rescore(best_pcb)
            k2 = rank.key(m2, self.order)
            if self.trial is not None:
                self.trial.on_rescore(k2, m2, self.elapsed())
            if self.ckpt_key is not None and k2 > self.ckpt_key:
                self.regressions += 1
                self.log('regression', error='checkpoint re-score worse than previous checkpoint; rolled back',
                         rescored=list(k2), previous=list(self.ckpt_key))
                if os.path.exists(prev_pcb):
                    os.replace(prev_pcb, best_pcb)
                if os.path.exists(prev_json):
                    os.replace(prev_json, best_json)
                return
            self.ckpt_key = k2
            if k2 != self.best['key']:
                self.log('rescore', note='re-scored key differs from in-search key', rescored=list(k2),
                         search=list(self.best['key']))
        else:
            self.ckpt_key = self.best['key']
        self.log('checkpoint', path=best_json)

    def load_resume(self):
        """--resume: previous best.json (or None)."""
        p = os.path.join(self.work, 'best.json')
        if not os.path.exists(p):
            return None
        rec = json.loads(Path(p).read_text())
        self.best = {'metrics': rec['metrics'], 'key': tuple(rank.key(rec['metrics'], self.order)),
                     'state': rec.get('state'), 'label': 'resume'}
        self.ckpt_key = self.best['key']
        self.log('resume', key=list(self.best['key']))
        return rec

    # ---------------------------------------------------------------- solver workers
    def run_worker(self, job, on_msg=None, name=None):
        """Run a job in the solver env (separate interpreter: ortools + pcbnew segfault in one process).
        Streams the worker's JSON lines (never capture_output): heartbeats/solutions are logged as they come.
        Returns the worker's final 'result' message (dict) or {'status': 'ERROR', ...}."""
        self.job_n += 1
        jobs = os.path.join(self.work, 'jobs'); os.makedirs(jobs, exist_ok=True)
        name = name or f'{self.job_n:04d}_{job.get("kind", "job")}'
        jp = os.path.join(jobs, name + '.json')
        job = dict(job)
        job.setdefault('progress', self.progress_s)
        job.setdefault('tick', self.tick)
        job.setdefault('seed', self.seed)
        job['result_path'] = os.path.join(jobs, name + '.result.json')
        with open(jp, 'w') as f:
            json.dump(job, f)
        py = os.environ.get('KOPT_SOLVER_PY')
        if not py:
            raise SystemExit('KOPT_SOLVER_PY not set: run through the kopt flake wrapper')
        env = dict(os.environ)
        env['PYTHONPATH'] = os.environ.get('KOPT_HOME', os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
        # the worker only opens job files in an allowed directory: this run's work directory is one
        env[ROOTS_ENV] = os.pathsep.join(x for x in (jobs, env.get(ROOTS_ENV)) if x)
        p = subprocess.Popen([py, '-u', '-m', 'kopt.solver_worker', jp], stdout=subprocess.PIPE, stderr=None,
                             text=True, bufsize=1, env=env)
        result = None
        tj = time.time()
        counts = {}
        try:
            for line in p.stdout:
                line = line.strip()
                if not line:
                    continue
                try:
                    msg = json.loads(line)
                except json.JSONDecodeError:
                    self.log('worker', text=line[:200]); continue
                typ = msg.pop('type', 'msg')
                counts[typ] = counts.get(typ, 0) + 1
                if 't' in msg:
                    msg['wt'] = msg.pop('t')      # worker-relative time; 't' in progress.jsonl is the run clock
                if typ == 'result':
                    result = msg
                    continue
                if on_msg:
                    on_msg(typ, msg)
                if typ in ('hb', 'sol', 'slice', 'phase', 'info', 'warn', 'core'):
                    self.log('w:' + typ, **{k: v for k, v in msg.items() if k not in ('values',)})
        finally:
            rc = p.wait()
        if result is None and os.path.exists(job['result_path']):
            result = json.loads(Path(job['result_path']).read_text())
        if result is None:
            result = {'status': 'ERROR', 'rc': rc}
        elif 'payload_path' in result:
            # the worker's fixed name for the big parts; the path it reports is informational
            payload = os.path.join(jobs, name + '.payload.json')
            if os.path.exists(payload):
                result.update(json.loads(Path(payload).read_text()))
        if self.trial is not None:
            self.trial.on_job(job, result, time.time() - tj, counts)
        return result
