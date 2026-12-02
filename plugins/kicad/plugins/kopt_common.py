# SPDX-License-Identifier: MIT
# Copyright (c) 2026 kopt contributors
"""Pure logic for the kopt KiCad plugin.

No kipy import here: binary discovery, CLI argv, JSON parsing, edits JSON ->
abstract item operations (integer nanometres, layer names), summary text.
"""
from __future__ import annotations

import json
import os
import platform
import re
import shutil
import subprocess
from dataclasses import dataclass
from typing import Callable, Mapping, Optional, Sequence, Tuple, Union

ROUTE_TIMEOUT_S = 30 * 60
CHECK_TIMEOUT_S = 10 * 60
TEARDROP_TOL_NM = 1000  # 1 um
PRESETS = ("best", "fast")


class KoptError(Exception):
    """A user-facing failure (message is shown as-is)."""


# ---------------------------------------------------------------- units/layers

def mm_to_nm(v: float) -> int:
    """mm -> KiCad API nanometres, rounded to the nearest nm (kipy's from_mm truncates)."""
    return int(round(float(v) * 1_000_000))


_LAYER_RE = re.compile(r"^(F|B|In([1-9]|[12][0-9]|30))\.Cu$")


def check_layer(name: str) -> str:
    if not isinstance(name, str) or not _LAYER_RE.match(name):
        raise KoptError(f"unsupported copper layer {name!r}")
    return name


def layer_enum_name(name: str) -> str:
    """'F.Cu' -> 'BL_F_Cu', 'In2.Cu' -> 'BL_In2_Cu' (kipy BoardLayer member name)."""
    return "BL_" + check_layer(name).replace(".", "_")


def layer_stack_index(name: str) -> int:
    """F.Cu=0, In1..In30 = 1..30, B.Cu=1000 (only order matters)."""
    check_layer(name)
    if name == "F.Cu":
        return 0
    if name == "B.Cu":
        return 1000
    return int(name[2:-3])


# ---------------------------------------------------------------- ops

Pt = Tuple[int, int]


@dataclass(frozen=True)
class RemoveById:
    uuid: str


@dataclass(frozen=True)
class RemoveTeardrop:
    net: str
    bbox: Tuple[int, int, int, int]  # x0, y0, x1, y1 nm, normalised


@dataclass(frozen=True)
class AddTrack:
    net: str
    layer: str
    a: Pt
    b: Pt
    width: int


@dataclass(frozen=True)
class AddVia:
    net: str
    xy: Pt
    diameter: int
    drill: int
    kind: str  # "through" | "blind" | "buried"
    layers: Optional[Tuple[str, str]]  # None for through; (top, bottom) in stack order


@dataclass(frozen=True)
class MoveFootprint:
    ref: str
    x: int
    y: int
    rot: float  # degrees
    side: str  # "F" | "B"


@dataclass(frozen=True)
class MoveCopper:
    uuid: str
    dx: int
    dy: int


Op = Union[RemoveById, RemoveTeardrop, AddTrack, AddVia, MoveFootprint, MoveCopper]


def _pt(v, what: str) -> Pt:
    if not isinstance(v, (list, tuple)) or len(v) != 2:
        raise KoptError(f"bad point in {what}: {v!r}")
    return (mm_to_nm(v[0]), mm_to_nm(v[1]))


def norm_bbox(b) -> Tuple[int, int, int, int]:
    if not isinstance(b, (list, tuple)) or len(b) != 4:
        raise KoptError(f"bad bbox {b!r}")
    x0, y0, x1, y1 = (mm_to_nm(v) for v in b)
    return (min(x0, x1), min(y0, y1), max(x0, x1), max(y0, y1))


def bbox_match(a: Sequence[int], b: Sequence[int], tol: int = TEARDROP_TOL_NM) -> bool:
    return all(abs(int(p) - int(q)) <= tol for p, q in zip(a, b))


def via_kind(layers) -> Tuple[str, Optional[Tuple[str, str]]]:
    if layers is None:
        return "through", None
    if not isinstance(layers, (list, tuple)) or len(layers) != 2:
        raise KoptError(f"bad via layers {layers!r}")
    top, bot = sorted((check_layer(layers[0]), check_layer(layers[1])), key=layer_stack_index)
    if top == bot:
        raise KoptError(f"via spans a single layer {top}")
    if (top, bot) == ("F.Cu", "B.Cu"):
        return "through", None
    if top == "F.Cu" or bot == "B.Cu":
        return "blind", (top, bot)
    return "buried", (top, bot)


def edits_to_ops(edits: Mapping) -> list:
    """Map the kopt write-back edits JSON to ordered abstract ops.

    Order: removals, teardrop removals, copper moves, footprint moves, additions.
    """
    if not isinstance(edits, Mapping):
        raise KoptError("edits JSON is not an object")
    rip_mode = edits.get("rip_mode", "none") or "none"
    if rip_mode != "none":
        raise KoptError(f"rip_mode {rip_mode!r} is not supported by the plugin (only 'none')")
    if edits.get("outline") is not None:
        raise KoptError("edits with an outline change are not supported by the plugin")

    ops: list = []
    seen = set()
    for u in edits.get("rip_uuids") or []:
        if not isinstance(u, str) or not u:
            raise KoptError(f"bad rip uuid {u!r}")
        if u not in seen:
            seen.add(u)
            ops.append(RemoveById(u))
    for t in edits.get("rip_teardrops") or []:
        ops.append(RemoveTeardrop(str(t["net"]), norm_bbox(t["bbox"])))
    for m in edits.get("copper_moves") or []:
        ops.append(MoveCopper(str(m["uuid"]), mm_to_nm(m["dx"]), mm_to_nm(m["dy"])))
    for m in edits.get("moves") or []:
        side = m.get("side", "F")
        if side not in ("F", "B"):
            raise KoptError(f"bad side {side!r} for {m.get('ref')}")
        ops.append(MoveFootprint(str(m["ref"]), mm_to_nm(m["x"]), mm_to_nm(m["y"]),
                                 float(m.get("rot", 0.0)), side))
    for net, r in sorted((edits.get("routes") or {}).items()):
        for s in r.get("segs") or []:
            a, b = _pt(s["a"], net), _pt(s["b"], net)
            if a == b:
                continue  # zero-length after rounding: KiCad would flag it
            ops.append(AddTrack(net, check_layer(s["layer"]), a, b, mm_to_nm(s["w"])))
        for v in r.get("vias") or []:
            kind, lay = via_kind(v.get("layers"))
            ops.append(AddVia(net, _pt(v["xy"], net), mm_to_nm(v["d"]), mm_to_nm(v["drill"]),
                              kind, lay))
    return ops


def count_ops(ops: Sequence) -> dict:
    c = {"remove": 0, "teardrops": 0, "tracks": 0, "vias": 0, "moves": 0, "copper_moves": 0}
    key = {RemoveById: "remove", RemoveTeardrop: "teardrops", AddTrack: "tracks",
           AddVia: "vias", MoveFootprint: "moves", MoveCopper: "copper_moves"}
    for o in ops:
        c[key[type(o)]] += 1
    return c


# ---------------------------------------------------------------- binary / argv

def platform_tag(system: Optional[str] = None, machine: Optional[str] = None) -> str:
    s = (system or platform.system()).lower()
    s = {"darwin": "macos", "win32": "windows"}.get(s, s)
    m = (machine or platform.machine()).lower()
    m = {"amd64": "x86_64", "x64": "x86_64", "arm64": "aarch64"}.get(m, m)
    return f"{s}-{m}"


def find_kopt(env: Optional[Mapping[str, str]] = None,
              which: Callable[[str], Optional[str]] = shutil.which,
              plugin_dir: Optional[str] = None,
              tag: Optional[str] = None,
              is_file: Callable[[str], bool] = os.path.isfile) -> str:
    """$KOPT_BIN, then `kopt` on PATH, then <plugin_dir>/bin/<os>-<arch>/kopt[.exe]."""
    env = os.environ if env is None else env
    explicit = env.get("KOPT_BIN")
    if explicit:
        if not is_file(explicit):
            raise KoptError(f"KOPT_BIN={explicit} does not exist")
        return explicit
    found = which("kopt")
    if found:
        return found
    plugin_dir = plugin_dir or os.path.dirname(os.path.abspath(__file__))
    tag = tag or platform_tag()
    exe = "kopt.exe" if tag.startswith("windows") else "kopt"
    bundled = os.path.join(plugin_dir, "bin", tag, exe)
    if is_file(bundled):
        return bundled
    raise KoptError("kopt binary not found: set KOPT_BIN, put kopt on PATH, "
                    f"or install it at {bundled}")


def route_argv(kopt: str, board: str, preset: str, edits_path: str) -> list:
    if preset not in PRESETS:
        raise KoptError(f"unknown preset {preset!r}")
    return [kopt, "route", board, "--preset", preset, "--json",
            "--emit-edits", edits_path, "--no-apply"]


def check_argv(kopt: str, board: str) -> list:
    return [kopt, "check", board, "all", "--json"]


# ---------------------------------------------------------------- CLI I/O

def parse_cli_json(stdout: str, stderr: str = "", returncode: int = 0) -> dict:
    """Parse the single JSON object kopt prints; tolerate log lines before it."""
    text = (stdout or "").strip()
    obj = None
    if text:
        try:
            obj = json.loads(text)
        except ValueError:
            for line in reversed(text.splitlines()):
                line = line.strip()
                if line.startswith("{"):
                    try:
                        obj = json.loads(line)
                        break
                    except ValueError:
                        continue
    if not isinstance(obj, dict):
        tail = "\n".join((stderr or "").strip().splitlines()[-5:])
        raise KoptError(f"kopt exited {returncode} without JSON output"
                        + (f":\n{tail}" if tail else ""))
    return obj


def run_cli(argv: Sequence[str], timeout: float,
            runner: Callable = subprocess.run) -> Tuple[int, dict]:
    kw = {}
    if os.name == "nt":
        kw["creationflags"] = getattr(subprocess, "CREATE_NO_WINDOW", 0)
    try:
        p = runner(list(argv), capture_output=True, text=True, timeout=timeout, **kw)
    except subprocess.TimeoutExpired:
        raise KoptError(f"kopt timed out after {int(timeout)} s")
    except OSError as e:
        raise KoptError(f"cannot run kopt: {e}")
    return p.returncode, parse_cli_json(p.stdout, p.stderr, p.returncode)


def check_route_result(rc: int, res: Mapping) -> str:
    """Validate a `kopt route --json` result; return the edits path."""
    if rc != 0 or res.get("status") != "ok":
        raise KoptError("kopt route failed: " + str(res.get("error") or f"exit {rc}"))
    edits = res.get("edits")
    if not edits:
        raise KoptError("kopt route returned no edits path")
    return str(edits)


def load_edits(path: str) -> dict:
    try:
        with open(path, encoding="utf-8") as f:
            return json.load(f)
    except (OSError, ValueError) as e:
        raise KoptError(f"cannot read edits {path}: {e}")


# ---------------------------------------------------------------- summaries

def format_route_summary(res: Mapping, applied: Optional[Mapping] = None) -> str:
    un = res.get("unrouted") or {}
    line = (f"kopt route ({res.get('preset', '?')}, {res.get('entry', '?')}): "
            f"unrouted {un.get('before', '?')} -> {un.get('after', '?')}")
    wall = res.get("wall_s")
    if isinstance(wall, (int, float)):
        line += f" in {wall:.1f} s"
    if applied:
        line += (f"; applied {applied.get('tracks', 0)} segs, {applied.get('vias', 0)} vias, "
                 f"removed {applied.get('removed', 0)} items, "
                 f"{applied.get('teardrops', 0)} teardrops, {applied.get('moves', 0)} moves")
        missing = applied.get("missing", 0)
        if missing:
            line += f" ({missing} rip targets not found on the open board)"
    return line


def format_check_summary(res: Mapping) -> str:
    checks = res.get("checks") or []
    head = f"kopt check: {'PASS' if res.get('pass') else 'FAIL'} ({len(checks)} checks)"
    rows = [f"  [{c.get('status', '?')}] {c.get('name', '?')}: {c.get('summary', '')}".rstrip()
            for c in checks]
    return "\n".join([head] + rows)
