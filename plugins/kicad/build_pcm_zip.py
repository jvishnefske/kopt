#!/usr/bin/env python3
# SPDX-License-Identifier: MIT
# Copyright (c) 2026 kopt contributors
"""Build dist/kopt-kicad-<ver>.zip in the KiCad PCM layout (stdlib only).

  python3 build_pcm_zip.py           # (re)generate icons if missing, build the zip
  python3 build_pcm_zip.py --icons   # force icon regeneration

Archive layout: metadata.json, plugins/ (plugin.json, *.py, requirements.txt,
icons/, optional bin/<os>-<arch>/kopt), resources/icon.png.
Prints sha256 / download_size / install_size for the repository metadata
(download_* keys belong only in the repository copy, not in the archive).
"""
from __future__ import annotations

import hashlib
import json
import math
import os
import struct
import sys
import zipfile
import zlib

HERE = os.path.dirname(os.path.abspath(__file__))


# ---------------------------------------------------------------- tiny PNG writer

def write_png(path: str, size: int, pixel) -> None:
    raw = bytearray()
    for y in range(size):
        raw.append(0)
        for x in range(size):
            raw.extend(pixel(x + 0.5, y + 0.5))

    def chunk(tag: bytes, data: bytes) -> bytes:
        return (struct.pack(">I", len(data)) + tag + data
                + struct.pack(">I", zlib.crc32(tag + data) & 0xFFFFFFFF))

    png = (b"\x89PNG\r\n\x1a\n"
           + chunk(b"IHDR", struct.pack(">IIBBBBB", size, size, 8, 6, 0, 0, 0))
           + chunk(b"IDAT", zlib.compress(bytes(raw), 9)) + chunk(b"IEND", b""))
    os.makedirs(os.path.dirname(path), exist_ok=True)
    with open(path, "wb") as f:
        f.write(png)


def _seg_dist(px, py, ax, ay, bx, by):
    dx, dy = bx - ax, by - ay
    t = max(0.0, min(1.0, ((px - ax) * dx + (py - ay) * dy) / (dx * dx + dy * dy)))
    return math.hypot(px - ax - t * dx, py - ay - t * dy)


# glyphs in a 24-unit box: (polyline points, stroke half-width), plus pad circles
GLYPHS = {
    "route_best": ([[(4, 18), (10, 18), (16, 8), (20, 8)]], [(4, 18), (20, 8)]),
    "route_fast": ([[(4, 18), (10, 18), (16, 8), (20, 8)], [(3, 6), (9, 6)], [(5, 10), (9, 10)]],
                   [(4, 18), (20, 8)]),
    "check": ([[(4, 13), (10, 19), (20, 5)]], []),
}


def glyph_pixel(name: str, size: int, rgb):
    lines, pads = GLYPHS[name]
    s = size / 24.0

    def pixel(x, y):
        ux, uy = x / s, y / s
        d = min(_seg_dist(ux, uy, *a, *b) for pl in lines for a, b in zip(pl, pl[1:])) - 1.3
        for cx, cy in pads:
            d = min(d, math.hypot(ux - cx, uy - cy) - 2.6)
        a = max(0.0, min(1.0, 0.5 - d * s))  # 1px anti-alias
        return bytes((*rgb, int(round(a * 255))))
    return pixel


def make_icons() -> None:
    themes = {"light": (0x20, 0x60, 0xB0), "dark": (0x9C, 0xC8, 0xFF)}
    for name in GLYPHS:
        for theme, rgb in themes.items():
            for size in (24, 48):
                write_png(os.path.join(HERE, "plugins", "icons", f"{name}_{theme}_{size}.png"),
                          size, glyph_pixel(name, size, rgb))
    # 64x64 PCM icon: route glyph on a rounded tile
    tile = glyph_pixel("route_best", 64, (255, 255, 255))

    def pcm(x, y):
        r = 10.0
        qx, qy = max(abs(x - 32) - (32 - r), 0), max(abs(y - 32) - (32 - r), 0)
        inside = max(0.0, min(1.0, 0.5 - (math.hypot(qx, qy) - r)))
        g = tile(x, y)[3] / 255.0
        bg = (0x20, 0x60, 0xB0)
        rgb = tuple(int(round(c * (1 - g) + 255 * g)) for c in bg)
        return bytes((*rgb, int(round(inside * 255))))
    write_png(os.path.join(HERE, "resources", "icon.png"), 64, pcm)


# ---------------------------------------------------------------- zip

SKIP_DIRS = {"__pycache__", ".pytest_cache"}


def package_files():
    yield os.path.join(HERE, "metadata.json"), "metadata.json"
    for top in ("plugins", "resources"):
        for root, dirs, files in os.walk(os.path.join(HERE, top)):
            dirs[:] = sorted(d for d in dirs if d not in SKIP_DIRS)
            for f in sorted(files):
                if f.endswith((".pyc", ".pyo")):
                    continue
                full = os.path.join(root, f)
                yield full, os.path.relpath(full, HERE).replace(os.sep, "/")


def plain_version(text: str) -> str:
    """The PCM version (`1`, `1.2` or `1.2.3`) rebuilt from its numbers, so it is safe in a file name."""
    parts = [int(p) for p in text.split(".")]
    if len(parts) > 3 or min(parts) < 0:
        raise ValueError(f"not a PCM version: {text!r}")
    return ".".join(str(p) for p in parts)


def build() -> str:
    with open(os.path.join(HERE, "metadata.json"), encoding="utf-8") as f:
        meta = json.load(f)
    for v in meta["versions"]:
        for k in ("download_url", "download_sha256", "download_size", "install_size"):
            v.pop(k, None)  # repository-only keys
    ver = plain_version(meta["versions"][0]["version"])
    out = os.path.join(HERE, "dist", f"kopt-kicad-{ver}.zip")
    os.makedirs(os.path.dirname(out), exist_ok=True)
    install = 0
    with zipfile.ZipFile(out, "w", zipfile.ZIP_DEFLATED) as z:
        for full, arc in package_files():
            if arc == "metadata.json":
                data = (json.dumps(meta, indent=2) + "\n").encode()
            else:
                with open(full, "rb") as f:
                    data = f.read()
            info = zipfile.ZipInfo(arc, date_time=(2026, 1, 1, 0, 0, 0))
            info.compress_type = zipfile.ZIP_DEFLATED
            # keep bundled binaries executable
            info.external_attr = (0o755 if "/bin/" in arc else 0o644) << 16
            z.writestr(info, data)
            install += len(data)
    with open(out, "rb") as f:
        blob = f.read()
    print(json.dumps({"zip": out, "download_sha256": hashlib.sha256(blob).hexdigest(),
                      "download_size": len(blob), "install_size": install}, indent=2))
    return out


if __name__ == "__main__":
    if "--icons" in sys.argv or not os.path.isfile(os.path.join(HERE, "resources", "icon.png")):
        make_icons()
    build()
