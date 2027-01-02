"""Project handling: work on a full copy, never touch the input unless --in-place.

pcbnew Board.Save() rewrites the .kicad_pro next to the board, so every save through `save_board` restores the
original project file bytes afterwards (lesson: verify_board.sh had to restore it from git).
"""
import glob
import os
import re
import shutil
import subprocess
from pathlib import Path

KICAD_EXT = ('.kicad_pcb', '.kicad_pro', '.kicad_sch', '.kicad_dru', '.kicad_sym', '.kicad_prl', '.kicad_wks',
             '.lib', '.dcm')
KICAD_FILES = ('fp-lib-table', 'sym-lib-table', 'kopt.toml')


def load_board(path):
    """pcbnew.LoadBoard with the two failure modes made loud. KiCad picks the reader by extension, so a board saved
    as `x.kicad_pcb.new` loads as None, and `ZONE_FILLER(None)` then segfaults (DESIGN-AUTOROUTER section 13, E11)."""
    import pcbnew
    if not str(path).endswith('.kicad_pcb'):
        raise ValueError(f'not a .kicad_pcb path (pcbnew would return None): {path}')
    b = pcbnew.LoadBoard(str(path))
    if b is None:
        raise ValueError(f'pcbnew.LoadBoard returned None: {path}')
    return b


def kicad_cli():
    p = os.environ.get('KOPT_KICAD_CLI') or shutil.which('kicad-cli')
    if not p:
        raise SystemExit('kicad-cli not found: run through the kopt flake (nix run) or set KOPT_KICAD_CLI')
    return p


def resolve(project):
    """PROJECT may be a .kicad_pro, a .kicad_pcb or a directory with one .kicad_pro. Returns (dir, stem)."""
    project = os.path.abspath(project)
    if os.path.isdir(project):
        pros = glob.glob(os.path.join(project, '*.kicad_pro'))
        if len(pros) != 1:
            raise SystemExit(f'{project}: expected exactly one .kicad_pro, found {len(pros)}')
        project = pros[0]
    d, f = os.path.split(project)
    stem = os.path.splitext(f)[0]
    if not os.path.exists(os.path.join(d, stem + '.kicad_pcb')):
        raise SystemExit(f'no {stem}.kicad_pcb next to {project}')
    return d, stem


def _lib_dirs(d):
    """Directories referenced as ${KIPRJMOD}/x by the project's library tables."""
    out = set()
    for t in ('fp-lib-table', 'sym-lib-table'):
        p = os.path.join(d, t)
        if os.path.exists(p):
            for m in re.finditer(r'\$\{KIPRJMOD\}/([^")]+)', Path(p).read_text()):
                out.add(m.group(1).split('/')[0])
    return out


def copy_project(src_dir, stem, dst_dir):
    """Copy the KiCad-relevant files of a project (all KiCad file types, lib tables, *.pretty, *.3dshapes and
    dirs the lib tables reference). Other dirs (scripts, outputs) are not copied."""
    os.makedirs(dst_dir, exist_ok=True)
    libdirs = _lib_dirs(src_dir)
    for e in os.listdir(src_dir):
        s = os.path.join(src_dir, e)
        dpath = os.path.join(dst_dir, e)
        if os.path.isdir(s):
            if e.endswith(('.pretty', '.3dshapes')) or e in libdirs:
                if os.path.exists(dpath):
                    shutil.rmtree(dpath)
                shutil.copytree(s, dpath)
        elif e.endswith(KICAD_EXT) or e in KICAD_FILES:
            shutil.copy2(s, dpath)
    return os.path.join(dst_dir, stem + '.kicad_pcb')


class Workspace:
    """A work copy of a project. All modifications happen here; `publish` copies the result out."""

    def __init__(self, project, work=None, in_place=False, fresh=False):
        self.src_dir, self.stem = resolve(project)
        self.in_place = in_place
        self.work = os.path.abspath(work or os.path.join(os.getcwd(), 'work'))
        self.proj = os.path.join(self.work, 'project')
        if fresh and os.path.exists(self.proj):
            shutil.rmtree(self.proj)
        if not os.path.exists(os.path.join(self.proj, self.stem + '.kicad_pcb')):
            copy_project(self.src_dir, self.stem, self.proj)
        self.pcb = os.path.join(self.proj, self.stem + '.kicad_pcb')
        self.pro = os.path.join(self.proj, self.stem + '.kicad_pro')
        self._pro_bytes = Path(os.path.join(self.src_dir, self.stem + '.kicad_pro')).read_bytes()
        os.makedirs(self.work, exist_ok=True)

    @property
    def src_pcb(self):
        return os.path.join(self.src_dir, self.stem + '.kicad_pcb')

    def restore_pro(self, d=None):
        with open(os.path.join(d or self.proj, self.stem + '.kicad_pro'), 'wb') as f:
            f.write(self._pro_bytes)

    def save_board(self, board, path=None):
        """pcbnew save + .kicad_pro restore. Atomic: tmp then os.replace."""
        import pcbnew
        path = path or self.pcb
        tmp = path + '.tmp.kicad_pcb'
        pcbnew.SaveBoard(tmp, board, True) if hasattr(pcbnew, 'SaveBoard') else board.Save(tmp)
        os.replace(tmp, path)
        d = os.path.dirname(path)
        for junk in glob.glob(os.path.join(d, os.path.basename(tmp)[:-10] + '*')):
            if junk != path and os.path.isfile(junk) and junk.endswith(('.kicad_pro', '.kicad_prl')):
                os.remove(junk)
        if os.path.abspath(d) == os.path.abspath(self.proj):
            self.restore_pro()
        return path

    def stage(self, pcb_path, name):
        """Make a full project copy dir around a candidate board (for DRC with schematic parity)."""
        d = os.path.join(self.work, name)
        copy_project(self.proj, self.stem, d)
        shutil.copy2(pcb_path, os.path.join(d, self.stem + '.kicad_pcb'))
        self.restore_pro(d)
        return os.path.join(d, self.stem + '.kicad_pcb')

    def publish(self, pcb_path, out=None):
        """Copy a result board to --out (file or dir) or, with --in-place, over the input board."""
        if self.in_place:
            dst = self.src_pcb
        elif out:
            dst = out if out.endswith('.kicad_pcb') else os.path.join(out, self.stem + '.kicad_pcb')
            if not out.endswith('.kicad_pcb'):
                copy_project(self.proj, self.stem, out)
                self.restore_pro(out)
        else:
            return pcb_path
        os.makedirs(os.path.dirname(os.path.abspath(dst)), exist_ok=True)
        tmp = dst + '.tmp'
        shutil.copy2(pcb_path, tmp)
        os.replace(tmp, dst)
        return dst


def fill_zones(pcb_path, ws=None):
    """Refill all zones in place (pcbnew). Restores .kicad_pro."""
    import pcbnew
    b = load_board(pcb_path)
    pcbnew.ZONE_FILLER(b).Fill(b.Zones())
    if ws:
        ws.save_board(b, pcb_path)
    else:
        pro = os.path.splitext(pcb_path)[0] + '.kicad_pro'
        keep = Path(pro).read_bytes() if os.path.exists(pro) else None
        tmp = pcb_path + '.tmp.kicad_pcb'
        pcbnew.SaveBoard(tmp, b, True)
        os.replace(tmp, pcb_path)
        if keep is not None:
            Path(pro).write_bytes(keep)
    return b


def run_cli(args, **kw):
    """kicad-cli call; streams nothing (fast), returns CompletedProcess."""
    return subprocess.run([kicad_cli()] + args, capture_output=True, text=True, **kw)
