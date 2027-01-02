"""kopt HTTP API gateway (board env, FastAPI). Start with `kopt serve`.

Synchronous endpoints (inspect / verify / compare) run in this process, serialised by a lock because pcbnew is
not thread-safe. Long commands (place / route / run / verify) run as background jobs: each is a child
`python -m kopt.cli <cmd> ...` in its own process group and work dir, streaming progress.jsonl over SSE.

Security model:
  * binds 127.0.0.1 by default
  * every project / board / config / plan path must resolve (realpath) under one of the --root dirs, else 403
  * child processes get an argv list (never a shell); job args are validated: options only, no positional
    project, no flags that redirect output (--work/--out/--in-place/--telemetry/--json-report), path-valued
    flags (--config/--plan/--board and @file values) are confined to the roots
  * at most --max-jobs concurrent jobs (429 beyond)
"""
import csv
import io
import json
import os
import re
import shutil
import signal
import subprocess
import sys
import threading
import time
import types
import uuid
import zipfile

from fastapi import FastAPI, HTTPException
from fastapi.responses import FileResponse, PlainTextResponse, StreamingResponse
from pydantic import BaseModel, Field
from pathlib import Path

JOB_CMDS = ('place', 'route', 'run', 'verify')
FORBIDDEN_FLAGS = ('--work', '--out', '--in-place', '--telemetry', '--json-report', '--fresh')
PATH_FLAGS = ('--config', '--plan', '--board')


class InspectReq(BaseModel):
    project: str
    config: str | None = None


# A footprint reference designator as the API takes it in bottom_allow (R1, U3, J_PWR1, TP2.1).
REF_RE = re.compile(r'\w[\w.\-]*', re.ASCII)  # ASCII: \w is [A-Za-z0-9_] here, no Unicode letters


def bottom_allow_rx(value):
    """The API's bottom_allow, footprint references separated by `|`, as the pattern matching exactly those.

    The CLI and kopt.toml take a regex or an @file there; a request takes neither, so a client can neither run a
    pattern of its own on the server nor have it read a file."""
    if not value:
        return None
    refs = value.split('|')
    if not all(REF_RE.fullmatch(r) for r in refs):
        raise HTTPException(422, 'bottom_allow: footprint references separated by |')
    return '|'.join(re.escape(r) for r in refs)


class VerifyReq(BaseModel):
    project: str
    board: str | None = None
    config: str | None = None
    gates: list[str] = Field(default_factory=list)
    no_erc: bool = False
    no_parity: bool = False
    edge: list[str] = Field(default_factory=list)
    side: str | None = None
    bottom_allow: str | None = None
    drc_ignore: list[str] = Field(default_factory=list)


class CompareReq(BaseModel):
    boards: list[str]
    rank: str | None = None
    config: str | None = None


class JobReq(BaseModel):
    cmd: str
    project: str
    args: list[str] = Field(default_factory=list)


def _jsonable(x):
    return json.loads(json.dumps(x, default=str))


class Gateway:
    def __init__(self, roots=None, jobs_dir=None, max_jobs=2):
        self.roots = [os.path.realpath(r) for r in (roots or [os.getcwd()])]
        self.jobs_dir = os.path.realpath(jobs_dir or os.path.join(os.getcwd(), 'kopt-jobs'))
        os.makedirs(self.jobs_dir, exist_ok=True)
        self.max_jobs = max_jobs
        self.jobs = {}
        self.lock = threading.Lock()          # pcbnew in-process work is serialised

    # ---------------------------------------------------------------- confinement
    def confine(self, path, what='path'):
        if not path:
            raise HTTPException(400, f'{what} missing')
        rp = os.path.realpath(os.path.abspath(path))
        for r in self.roots:
            if rp == r:
                return r
            if rp.startswith(r + os.sep):
                return rp
        raise HTTPException(403, f'{what} outside the allowed roots')

    def check_args(self, args):
        """Validate job args. Flags are matched by exact name only (kopt.cli parsers use allow_abbrev=False, and any
        abbreviation of a gateway-controlled or path flag is rejected here as well); path values and @file values are
        confined to the roots in both the `--flag value` and the `--flag=value` form."""
        out = []
        prev = None
        for s in args:
            if not isinstance(s, str):
                raise HTTPException(422, 'args must be strings')
            if s.startswith('-'):
                flag, eq, val = s.partition('=')
                if flag in FORBIDDEN_FLAGS:
                    raise HTTPException(403, f'{flag} is set by the gateway')
                if flag.startswith('--') and any(f != flag and f.startswith(flag) for f in FORBIDDEN_FLAGS + PATH_FLAGS):
                    raise HTTPException(422, f'abbreviated flag {flag} is not allowed; use the full option name')
                if eq:
                    if flag in PATH_FLAGS:
                        val = self.confine(val, flag)
                    elif val.startswith('@'):
                        val = '@' + self.confine(val[1:], flag)
                    s = flag + '=' + val
                    prev = None
                else:
                    prev = flag
            else:
                if prev is None:
                    raise HTTPException(422, 'positional arguments are not allowed (the project is a separate field)')
                if prev in PATH_FLAGS:
                    s = self.confine(s, prev)
                elif s.startswith('@'):
                    s = '@' + self.confine(s[1:], prev)
                prev = None
            out.append(s)
        return out

    # ---------------------------------------------------------------- in-process commands
    def ctx(self, project, config=None, label='api'):
        from .cli import Ctx
        a = types.SimpleNamespace(project=self.confine(project, 'project'), config=self.confine(config, 'config') if config else None,
                                  work=os.path.join(self.jobs_dir, f'{label}-{uuid.uuid4().hex[:8]}'),
                                  in_place=False, fresh=True)
        return Ctx(a, label)

    def inspect(self, req):
        from .cli import inspect_summary
        with self.lock:
            ctx = self.ctx(req.project, req.config, 'inspect')
            return _jsonable(inspect_summary(ctx))

    def verify(self, req):
        from . import verify as V
        with self.lock:
            ctx = self.ctx(req.project, req.config, 'verify')
            board = self.confine(req.board, 'board') if req.board else None
            rep = V.verify(ctx.ws, board, ctx.cfg, gates=req.gates, erc=not req.no_erc, parity=not req.no_parity,
                           edge_args=req.edge, side_rule=req.side, bottom_allow=bottom_allow_rx(req.bottom_allow),
                           drc_ignore=req.drc_ignore)
            return _jsonable(rep)

    def compare(self, req):
        from . import rank, config
        from .cli import board_metrics
        boards = [self.confine(b, 'board') for b in req.boards]
        if not boards:
            raise HTTPException(422, 'no boards')
        cfg = config.load(self.confine(req.config, 'config') if req.config else None, os.path.dirname(boards[0]))
        with self.lock:
            rows = [(b, board_metrics(b, cfg)) for b in boards]
        order = req.rank or cfg.get('rank', {}).get('order')
        ranked = sorted(rows, key=lambda r: rank.key(r[1], order))
        return {'rows': _jsonable(dict(rows)), 'ranking': [b for b, _ in ranked], 'table': rank.table(rows, order)}

    # ---------------------------------------------------------------- background jobs
    def running(self):
        return [j for j in self.jobs.values() if j['proc'].poll() is None]

    def start(self, req):
        if req.cmd not in JOB_CMDS:
            raise HTTPException(422, f'cmd must be one of {JOB_CMDS}')
        project = self.confine(req.project, 'project')
        args = self.check_args(req.args)
        if len(self.running()) >= self.max_jobs:
            raise HTTPException(429, f'{self.max_jobs} jobs already running')
        jid = uuid.uuid4().hex[:12]
        work = os.path.join(self.jobs_dir, jid)
        os.makedirs(work)
        # user args first, gateway-controlled flags last (argparse keeps the last value of a repeated option)
        argv = [sys.executable, '-m', 'kopt.cli', req.cmd, project] + args + ['--work', work, '--quiet']
        if req.cmd != 'verify':
            argv += ['--out', os.path.join(work, 'out')]
        argv += ['--json-report', os.path.join(work, 'report.json')]
        # The child gets its own copy of the log's descriptor; ours is closed once it has started.
        with open(os.path.join(work, 'log.txt'), 'w') as log:
            p = subprocess.Popen(argv, stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
        self.jobs[jid] = {'id': jid, 'cmd': req.cmd, 'project': project, 'args': args, 'work': work, 'proc': p,
                          'started': time.time(), 'interrupted': False}
        return {'id': jid}

    def job(self, jid):
        j = self.jobs.get(jid)
        if j is None:
            raise HTTPException(404, 'no such job')
        return j

    def status(self, jid):
        j = self.job(jid)
        rc = j['proc'].poll()
        st = 'running' if rc is None else ('interrupted' if j['interrupted'] else ('done' if rc == 0 else 'failed'))
        out = {'id': jid, 'cmd': j['cmd'], 'project': j['project'], 'args': j['args'], 'status': st, 'rc': rc,
               'elapsed': round(time.time() - j['started'], 1)}
        w = j['work']
        bj = os.path.join(w, 'best.json')
        if os.path.exists(bj):
            try:
                rec = json.loads(Path(bj).read_text())
                out['best'] = {'metrics': rec.get('metrics'), 'key': rec.get('key'), 'label': rec.get('label')}
            except json.JSONDecodeError:
                pass  # a best.json still being written is read on the next poll
        rp = os.path.join(w, 'report.json')
        if rc is not None and os.path.exists(rp):
            rep = json.loads(Path(rp).read_text())
            out['report'] = {k: rep[k] for k in ('metrics', 'gates', 'published') if k in rep}
        tj = os.path.join(w, 'trial.json')
        if os.path.exists(tj):
            out['trial'] = json.loads(Path(tj).read_text()).get('id')
        out['board'] = self.board_path(jid) is not None
        return out

    def board_path(self, jid):
        w = self.job(jid)['work']
        for p in (os.path.join(w, 'best.kicad_pcb'),):
            if os.path.exists(p):
                return p
        od = os.path.join(w, 'out')
        if os.path.isdir(od):
            for f in os.listdir(od):
                if f.endswith('.kicad_pcb'):
                    return os.path.join(od, f)
        return None

    def stop(self, jid):
        j = self.job(jid)
        if j['proc'].poll() is None:
            j['interrupted'] = True
            try:
                os.killpg(j['proc'].pid, signal.SIGINT)        # like Ctrl-C: finish the slice, keep the best
            except ProcessLookupError:
                pass  # the job's process group has already exited
        return self.status(jid)

    def progress(self, jid, poll=0.25):
        j = self.job(jid)
        path = os.path.join(j['work'], 'progress.jsonl')

        def gen():
            pos = 0
            buf = ''
            while True:
                done = j['proc'].poll() is not None
                if os.path.exists(path):
                    with open(path) as f:
                        f.seek(pos)
                        chunk = f.read()
                        pos = f.tell()
                    buf += chunk
                    *lines, buf = buf.split('\n')
                    for line in lines:
                        if line.strip():
                            yield f'data: {line}\n\n'
                if done:
                    yield f'event: end\ndata: {json.dumps({"rc": j["proc"].returncode})}\n\n'
                    return
                time.sleep(poll)
        return gen()

    def gerbers(self, jid):
        from .project import kicad_cli
        pcb = self.board_path(jid)
        if pcb is None:
            raise HTTPException(404, 'job has no board yet')
        d = os.path.join(self.job(jid)['work'], 'gerbers')
        if os.path.exists(d):
            shutil.rmtree(d)
        os.makedirs(d)
        cli = kicad_cli()
        for argv in ([cli, 'pcb', 'export', 'gerbers', '-o', d + os.sep, pcb], [cli, 'pcb', 'export', 'drill', '-o', d + os.sep, pcb]):
            r = subprocess.run(argv, capture_output=True, text=True)
            if r.returncode != 0:
                raise HTTPException(500, f'kicad-cli failed: {r.stderr[-300:]}')
        zp = os.path.join(self.job(jid)['work'], 'gerbers.zip')
        with zipfile.ZipFile(zp, 'w', zipfile.ZIP_DEFLATED) as z:
            for f in sorted(os.listdir(d)):
                z.write(os.path.join(d, f), f)
        return zp


def create_app(roots=None, jobs_dir=None, max_jobs=2):
    from . import __version__, telemetry
    gw = Gateway(roots, jobs_dir, max_jobs)
    app = FastAPI(title='kopt', version=__version__, description='KiCad placement / routing / verification gateway')
    app.state.gw = gw

    @app.get('/health')
    def health():
        import platform
        import pcbnew
        return {'kopt': __version__, 'kicad': pcbnew.Version(), 'python': platform.python_version(),
                'roots': gw.roots, 'jobs_running': len(gw.running()), 'max_jobs': gw.max_jobs}

    @app.post('/inspect')
    def inspect(req: InspectReq):
        return gw.inspect(req)

    @app.post('/verify', responses={422: {'description': 'bottom_allow is not a |-separated list of footprint references'}})
    def verify(req: VerifyReq):
        return gw.verify(req)

    @app.post('/compare')
    def compare(req: CompareReq):
        return gw.compare(req)

    @app.post('/jobs', status_code=202)
    def start(req: JobReq):
        return gw.start(req)

    @app.get('/jobs')
    def jobs():
        return [gw.status(j) for j in list(gw.jobs)]

    @app.get('/jobs/{jid}')
    def job(jid: str):
        return gw.status(jid)

    @app.get('/jobs/{jid}/progress')
    def progress(jid: str):
        return StreamingResponse(gw.progress(jid), media_type='text/event-stream')

    @app.get('/jobs/{jid}/log', response_class=PlainTextResponse)
    def log(jid: str):
        p = os.path.join(gw.job(jid)['work'], 'log.txt')
        return Path(p).read_text()[-20000:] if os.path.exists(p) else ''

    @app.get('/jobs/{jid}/board')
    def board(jid: str):
        p = gw.board_path(jid)
        if p is None:
            raise HTTPException(404, 'job has no board yet')
        return FileResponse(p, filename=os.path.basename(p) if not p.endswith('best.kicad_pcb') else f'{jid}.kicad_pcb',
                            media_type='application/octet-stream')

    @app.delete('/jobs/{jid}')
    def stop(jid: str):
        return gw.stop(jid)

    @app.get('/artifacts/{jid}/gerbers')
    def gerbers(jid: str):
        with gw.lock:
            zp = gw.gerbers(jid)
        return FileResponse(zp, filename=f'{jid}-gerbers.zip', media_type='application/zip')

    @app.get('/telemetry/trials')
    def trials(last: int = 50, cmd: str | None = None):
        rows = []
        for t in telemetry.load_trials()[-last:]:
            if cmd and t.get('cmd') != cmd:
                continue
            res = t.get('result') or {}
            rows.append({'id': t['id'], 'cmd': t['cmd'], 'status': t.get('status'), 'parent': t.get('parent'),
                         'wall': (t.get('resources') or {}).get('wall'), 'stop_reason': res.get('stop_reason'),
                         'best_key': res.get('best_key'), 'nets_routed': res.get('nets_routed'),
                         'nets_total': res.get('nets_total')})
        return rows

    @app.get('/telemetry/export')
    def export(format: str = 'csv', cmd: str | None = None):
        rows = [telemetry.flatten(t) for t in telemetry.load_trials()]
        if cmd:
            rows = [r for r in rows if r['cmd'] == cmd]
        if format == 'jsonl':
            return PlainTextResponse(''.join(json.dumps(r, default=str) + '\n' for r in rows), media_type='application/x-ndjson')
        if format != 'csv':
            raise HTTPException(422, 'format must be csv or jsonl')
        cols = sorted({k for r in rows for k in r}, key=lambda k: (k != 'id', k))
        s = io.StringIO()
        w = csv.DictWriter(s, fieldnames=cols)
        w.writeheader()
        for r in rows:
            w.writerow(r)
        return PlainTextResponse(s.getvalue(), media_type='text/csv')

    return app


def serve(a):
    import uvicorn
    app = create_app(a.root, a.jobs_dir, a.max_jobs)
    if a.host not in ('127.0.0.1', 'localhost', '::1'):
        print(f'[kopt serve] WARNING: binding {a.host}: the gateway has no authentication', file=sys.stderr)
    uvicorn.run(app, host=a.host, port=a.port, log_level='info')
    return 0
