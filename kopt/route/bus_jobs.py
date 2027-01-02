"""Solver-env entries for the bus kinds ('bus', 'bus_diagnose' in kopt.solver_worker.KINDS). They live apart from
kopt.route.bus_solve because they dispatch to kopt.route.lns and kopt.route.diagnose, which build on bus_solve."""
import json
from pathlib import Path

from ..cpsat_util import Budget
from .bus_solve import Lattice, solve_set


def job(job, em):
    """Solver-env entry for kind 'bus': modes solve | route (solo + incremental + LNS, streamed)."""
    L = json.loads(Path(job['lat']).read_text())
    lattice = Lattice(L)
    mode = job.get('mode', 'route')
    if mode == 'geom':
        from .geomopt import solve_lp
        return solve_lp(L, job, em)
    budget = Budget(job.get('time_limit', 600))
    workers = int(job.get('workers', 8))
    if mode == 'solve':
        nets = job.get('nets') or L['nets']
        sol, st, obj = solve_set(lattice, nets, budget, em, tick=job.get('tick', 60), workers=workers,
                                 seed=job.get('seed', 0), opts=job.get('opts'), fix=job.get('fix'),
                                 hint=job.get('hint'), feas=job.get('feas', False))
        return {'status': st, 'obj': obj, 'solution': sol}
    from .lns import route
    return route(lattice, job, em, budget)


def diagnose_job(job, em):
    from .diagnose import diagnose
    L = json.loads(Path(job['lat']).read_text())
    return diagnose(Lattice(L), job, em, Budget(job.get('time_limit', 300)))
