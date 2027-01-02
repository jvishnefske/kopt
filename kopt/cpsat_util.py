"""CP-SAT helpers for the solver env: time-sliced anytime solve with hints, heartbeat, shared budget.

Lessons: no call may be silent longer than one tick; lexicographic phases share ONE global budget (the topo
solver's per-phase limits gave up to 5x the time); a stall stops the chain.
"""
import time

from ortools.sat.python import cp_model

OK = (cp_model.OPTIMAL, cp_model.FEASIBLE)


class Budget:
    """One deadline shared by every phase of a job."""

    def __init__(self, seconds):
        self.deadline = time.time() + float(seconds)

    def left(self):
        return max(0.0, self.deadline - time.time())


class Sol:
    """Snapshot of a full solution (all proto vars)."""

    def __init__(self, values, obj, bound, status):
        self.values, self.obj, self.bound, self.status = values, obj, bound, status

    def __call__(self, v):
        """Value of an IntVar/BoolVar (or its negation) or a plain int. Models expose expressions they want
        to read as explicit IntVars."""
        if isinstance(v, int):
            return v
        i = v.Index()
        return self.values[i] if i >= 0 else 1 - self.values[-i - 1]


class _CB(cp_model.CpSolverSolutionCallback):
    def __init__(self, em, phase, stop):
        super().__init__()
        self.em, self.phase, self.stop, self.n = em, phase, stop, 0

    def on_solution_callback(self):
        self.n += 1
        obj, bound = self.ObjectiveValue(), self.BestObjectiveBound()
        if self.em:
            self.em.update(phase=self.phase, obj=obj, bound=bound, sols=self.em.state.get('sols', 0) + 1)
            self.em.emit('sol', phase=self.phase, obj=obj, bound=bound, wall=round(self.WallTime(), 2))
        if self.stop is not None and self.stop.is_set():
            self.StopSearch()


def solve_sliced(model, budget, tick=60.0, em=None, phase='', workers=8, seed=0, stall=None,
                 first_feasible=False, params=None, stop=None):
    """Chain CP-SAT calls of at most `tick` s each until optimal/infeasible/budget/stall/stop.
    Each slice is hinted with the best solution of the previous ones. Returns Sol or None (+status name)."""
    best = None
    status_name = 'UNKNOWN'
    last_imp = time.time()
    proto = model.Proto()
    n = len(proto.variables)
    k = 0
    stop = stop if stop is not None else (em.stop if em else None)
    while True:
        left = budget.left()
        if left <= 0.05 or (stop is not None and stop.is_set()):
            break
        s = cp_model.CpSolver()
        s.parameters.max_time_in_seconds = min(tick, left)
        s.parameters.num_workers = workers
        s.parameters.random_seed = seed + k
        if first_feasible:
            s.parameters.stop_after_first_solution = True
        for kk, vv in (params or {}).items():
            setattr(s.parameters, kk, vv)
        cb = _CB(em, phase, stop)
        if em:
            def bb(v, _em=em):
                _em.update(bound=v)
            try:
                s.best_bound_callback = bb
            except Exception:
                pass  # this OR-Tools build has no best_bound_callback: run without bound updates
        watcher = None
        if stop is not None:
            import threading
            done = threading.Event()
            def watch():
                while not done.wait(0.2):
                    if stop.is_set():
                        s.StopSearch(); return
            watcher = threading.Thread(target=watch, daemon=True); watcher.start()
        st = s.Solve(model, cb)
        if watcher:
            done.set()
        status_name = s.StatusName(st)
        k += 1
        improved = False
        if st in OK:
            obj = s.ObjectiveValue() if proto.has_objective() else 0
            if best is None or obj < best.obj - 1e-9:
                vals = list(s.ResponseProto().solution)
                best = Sol(vals, obj, s.BestObjectiveBound(), status_name)
                improved = True
                last_imp = time.time()
            elif best is not None:
                best.bound = max(best.bound, s.BestObjectiveBound()) if proto.has_objective() else 0
        if em:
            em.emit('slice', phase=phase, k=k, status=status_name, obj=(best.obj if best else None),
                    bound=(best.bound if best else None), improved=improved, wall=round(s.WallTime(), 2))
        if st == cp_model.OPTIMAL or st == cp_model.INFEASIBLE or st == cp_model.MODEL_INVALID:
            if best is not None:
                best.status = status_name
            break
        if first_feasible and best is not None:
            break
        if stall and time.time() - last_imp > stall:
            break
        if best is not None:
            proto.clear_solution_hint()
            proto.solution_hint.vars.extend(range(n))
            proto.solution_hint.values.extend(best.values[:n])
    return best, status_name


# ---------------------------------------------------------------- test jobs
def toy_job(job, em):
    """Toy model whose search runs long (for runner/heartbeat tests): a knapsack-like maximisation."""
    import random
    rnd = random.Random(job.get('seed', 0))
    n = job.get('n', 400)
    m = cp_model.CpModel()
    x = [m.NewBoolVar('') for _ in range(n)]
    w = [rnd.randint(5, 60) for _ in range(n)]
    v = [rnd.randint(5, 60) for _ in range(n)]
    for c in range(job.get('cons', 30)):
        idx = rnd.sample(range(n), n // 3)
        m.Add(sum(w[i] * x[i] for i in idx) <= sum(w[i] for i in idx) // 3)
    m.Minimize(-sum(v[i] * x[i] for i in range(n)))
    b = Budget(job.get('time_limit', 10))
    sol, st = solve_sliced(m, b, tick=job.get('tick', 60), em=em, phase='toy', workers=job.get('workers', 4),
                           seed=job.get('seed', 0), stall=job.get('stall'))
    return {'status': st, 'obj': sol.obj if sol else None}


def sleep_job(job, em):
    """Fake slow solver: silent compute for job['seconds'] (heartbeat thread must still speak)."""
    end = time.time() + job.get('seconds', 5)
    em.update(phase='sleep')
    acc = 0
    while time.time() < end and not em.stop.is_set():
        acc = (acc + sum(i * i for i in range(20000))) % 1000003
    return {'status': 'INTERRUPTED' if em.stop.is_set() else 'OK', 'work': acc}
