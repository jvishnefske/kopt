"""Solver-env entry point: `python -m kopt.solver_worker JOB.json` (ortools + numpy only; never pcbnew).

Reads a job, dispatches by job['kind'], streams JSON lines on stdout:
  {"type":"hb", t, phase, obj, bound, gap, sols}   at least every job['progress'] s (timer thread)
  {"type":"sol"| "slice" | "phase" | "info" | "core", ...}
  {"type":"result", ...}                            last line (also written to job['result_path'])
SIGINT/SIGTERM: the current CP-SAT search is stopped, the best solution so far is returned, exit 0.
"""
import importlib
import json
import os
import signal
import sys
import threading
import time

from .safe_paths import checked_path
from pathlib import Path

KINDS = {
    'toy': 'kopt.cpsat_util:toy_job',
    'sleep': 'kopt.cpsat_util:sleep_job',
    'place': 'kopt.place.cpsat_place:job',
    'bus': 'kopt.route.bus_jobs:job',
    'bus_diagnose': 'kopt.route.bus_jobs:diagnose_job',
}


class Emitter:
    def __init__(self, progress=30.0):
        self.t0 = time.time()
        self.progress = float(progress)
        self.state = {'phase': '', 'obj': None, 'bound': None, 'sols': 0}
        self.stop = threading.Event()
        self._last = time.time()
        self._lock = threading.Lock()
        self._done = threading.Event()
        self._th = threading.Thread(target=self._hb, daemon=True)
        self._th.start()

    def emit(self, typ, **kv):
        rec = {'type': typ, 't': round(time.time() - self.t0, 2)}
        rec.update(kv)
        with self._lock:
            sys.stdout.write(json.dumps(rec, default=float) + '\n'); sys.stdout.flush()
            self._last = time.time()

    def update(self, **kv):
        with self._lock:
            self.state.update(kv)

    def _hb(self):
        while not self._done.wait(min(1.0, self.progress / 4)):
            if time.time() - self._last >= self.progress:
                s = dict(self.state)
                gap = None
                if s.get('obj') is not None and s.get('bound') is not None:
                    gap = abs(s['obj'] - s['bound']) / max(1.0, abs(s['obj']))
                self.emit('hb', gap=gap, **s)

    def close(self):
        self._done.set()


def main(argv=None):
    argv = argv or sys.argv[1:]
    job = json.loads(Path(checked_path(argv[0])).read_text())
    em = Emitter(job.get('progress', 30))
    def stop(sig, frm):
        em.stop.set()
    signal.signal(signal.SIGINT, stop)
    signal.signal(signal.SIGTERM, stop)
    mod, fn = KINDS[job['kind']].split(':')
    f = getattr(importlib.import_module(mod), fn)
    try:
        res = f(job, em)
    except Exception as e:  # report, never hang the orchestrator
        import traceback
        res = {'status': 'ERROR', 'error': repr(e), 'trace': traceback.format_exc()}
    res = res or {}
    rp = job.get('result_path')
    if rp:
        big = {k: v for k, v in res.items() if k in ('values', 'solution', 'nets', 'placement', 'payload')}
        small = {k: v for k, v in res.items() if k not in big}
        if big:
            pp = rp.replace('.result.json', '.payload.json')
            with open(pp + '.tmp', 'w') as fh:
                json.dump(big, fh)
            os.replace(pp + '.tmp', pp)
            small['payload_path'] = pp
        with open(rp + '.tmp', 'w') as fh:
            json.dump(small, fh, default=float)
        os.replace(rp + '.tmp', rp)
        em.emit('result', **small)
    else:
        em.emit('result', **res)
    em.close()
    return 0


if __name__ == '__main__':
    sys.exit(main())
