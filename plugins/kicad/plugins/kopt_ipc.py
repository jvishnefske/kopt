# SPDX-License-Identifier: MIT
# Copyright (c) 2026 kopt contributors
"""Thin kipy adapter: snapshot the open board, apply abstract ops in ONE commit.

kipy is only imported inside load_api() so tests can inject a fake `api`.
"""
from __future__ import annotations

import os
import shutil
from types import SimpleNamespace

from kopt_common import (AddTrack, AddVia, KoptError, MoveCopper, MoveFootprint,
                         RemoveById, RemoveTeardrop, bbox_match, layer_enum_name)


def load_api() -> SimpleNamespace:
    from kipy.board_types import ArcTrack, Track, Via
    from kipy.geometry import Angle, Vector2
    from kipy.proto.board.board_types_pb2 import BoardLayer, ViaType, ZoneType
    from kipy.proto.common.types.base_types_pb2 import KIID
    return SimpleNamespace(Track=Track, ArcTrack=ArcTrack, Via=Via, Vector2=Vector2,
                           Angle=Angle, BoardLayer=BoardLayer, ViaType=ViaType,
                           ZoneType=ZoneType, KIID=KIID)


# ---------------------------------------------------------------- snapshot

def board_disk_path(board) -> str:
    """Absolute path of the board file as KiCad knows it."""
    name = board.document.board_filename
    if os.path.isabs(name):
        return name
    return os.path.join(board.get_project().path, name)


def snapshot_board(board, tmpdir: str):
    """Save a copy of the *in-memory* board (with project + custom rules) into tmpdir.

    Returns (path, note). Falls back to the on-disk file if save_as is unavailable.
    The user's file is never written by the plugin.
    """
    src = board_disk_path(board)
    dst = os.path.join(tmpdir, os.path.basename(src))
    try:
        board.save_as(dst, overwrite=True, include_project=True)
    except Exception as e:  # older KiCad / API error: use the saved file as-is
        if not os.path.isfile(src):
            raise KoptError(f"cannot snapshot board ({e}) and {src} does not exist; save it first")
        return src, f"note: routed the saved file ({e}); unsaved edits are not seen by kopt"
    if not os.path.isfile(dst):
        raise KoptError(f"KiCad did not write the board snapshot {dst}")
    stem_src = os.path.splitext(src)[0]
    stem_dst = os.path.splitext(dst)[0]
    for ext in (".kicad_dru", ".kicad_pro"):
        if os.path.isfile(stem_src + ext) and not os.path.isfile(stem_dst + ext):
            shutil.copyfile(stem_src + ext, stem_dst + ext)
    # the project's kopt.toml goes along as an auto-discovered (untrusted) config: kopt honours its routing
    # settings but ignores any tool paths in it ([kicad] cli/python), see `kopt --help` --trust-project-config
    cfg = os.path.join(os.path.dirname(src), "kopt.toml")
    if os.path.isfile(cfg) and not os.path.isfile(os.path.join(tmpdir, "kopt.toml")):
        shutil.copyfile(cfg, os.path.join(tmpdir, "kopt.toml"))
    return dst, ""


# ---------------------------------------------------------------- apply

def _layer(api, name: str):
    return getattr(api.BoardLayer, layer_enum_name(name))


def _via_type(api, kind: str):
    if kind == "through":
        return api.ViaType.VT_THROUGH
    exact = "VT_BLIND" if kind == "blind" else "VT_BURIED"
    return getattr(api.ViaType, exact, None) or api.ViaType.VT_BLIND_BURIED


def _id(item) -> str:
    return item.id.value


def _bbox_nm(zone):
    try:
        box = zone.outline.bounding_box()
    except IndexError:  # kipy: zone without an outline polygon
        return None
    x0, y0 = box.pos.x, box.pos.y
    return (x0, y0, x0 + box.size.x, y0 + box.size.y)


def _make_track(api, op: AddTrack, net):
    t = api.Track()
    t.start = api.Vector2.from_xy(*op.a)
    t.end = api.Vector2.from_xy(*op.b)
    t.width = op.width
    t.layer = _layer(api, op.layer)
    t.net = net
    return t


def _make_via(api, op: AddVia, net):
    v = api.Via()
    v.position = api.Vector2.from_xy(*op.xy)
    v.net = net
    if op.kind != "through":
        v.padstack.drill.start_layer = _layer(api, op.layers[0])
        v.padstack.drill.end_layer = _layer(api, op.layers[1])
        v.type = _via_type(api, op.kind)
    v.diameter = op.diameter
    v.drill_diameter = op.drill
    return v


def apply_ops(board, ops, message: str, api=None) -> dict:
    """Apply ops to the open board as one undoable commit; drop it on any error."""
    api = api or load_api()
    nets = {n.name: n for n in board.get_nets()}
    wanted = sorted({o.net for o in ops if isinstance(o, (AddTrack, AddVia))} - set(nets))
    if wanted:
        raise KoptError("nets missing on the open board: " + ", ".join(wanted[:10]))

    copper = {_id(i): i for i in list(board.get_tracks()) + list(board.get_vias())}
    footprints = {fp.reference_field.text.value: fp for fp in board.get_footprints()}
    stats = {"removed": 0, "missing": 0, "teardrops": 0, "tracks": 0, "vias": 0,
             "moves": 0, "copper_moves": 0}

    commit = board.begin_commit()
    try:
        rm = [o.uuid for o in ops if isinstance(o, RemoveById)]
        present = [u for u in rm if u in copper]
        stats["missing"] = len(rm) - len(present)
        if present:
            board.remove_items_by_id([api.KIID(value=u) for u in present])
        stats["removed"] = len(present)

        tds = [o for o in ops if isinstance(o, RemoveTeardrop)]
        if tds:
            zones = [z for z in board.get_zones() if z.type == api.ZoneType.ZT_TEARDROP]
            hit = []
            for z in zones:
                zn = z.net.name if z.net is not None else ""
                bb = _bbox_nm(z)
                if bb is not None and any(t.net == zn and bbox_match(t.bbox, bb) for t in tds):
                    hit.append(z)
            if hit:
                board.remove_items(hit)
            stats["teardrops"] = len(hit)

        moved = []
        for o in ops:
            if isinstance(o, MoveCopper):
                it = copper.get(o.uuid)
                if it is None or o.uuid in present:
                    stats["missing"] += 1
                    continue
                d = api.Vector2.from_xy(o.dx, o.dy)
                if isinstance(it, api.Via):
                    it.position = it.position + d
                else:
                    it.start = it.start + d
                    it.end = it.end + d
                    if isinstance(it, api.ArcTrack):
                        it.mid = it.mid + d
                moved.append(it)
        if moved:
            board.update_items(moved)
        stats["copper_moves"] = len(moved)

        fps = []
        for o in ops:
            if not isinstance(o, MoveFootprint):
                continue
            fp = footprints.get(o.ref)
            if fp is None:
                raise KoptError(f"footprint {o.ref} not found on the open board")
            want = api.BoardLayer.BL_B_Cu if o.side == "B" else api.BoardLayer.BL_F_Cu
            if fp.layer != want:
                flipped = board.flip_items([fp])
                if not flipped:
                    raise KoptError(f"could not flip {o.ref}")
                fp = flipped[0]
            fp.position = api.Vector2.from_xy(o.x, o.y)
            fp.orientation = api.Angle.from_degrees(o.rot)
            fps.append(fp)
        if fps:
            board.update_items(fps)
        stats["moves"] = len(fps)

        new = []
        for o in ops:
            if isinstance(o, AddTrack):
                new.append(_make_track(api, o, nets[o.net]))
                stats["tracks"] += 1
            elif isinstance(o, AddVia):
                new.append(_make_via(api, o, nets[o.net]))
                stats["vias"] += 1
        if new:
            board.create_items(new)

        board.push_commit(commit, message)
    except BaseException:
        try:
            board.drop_commit(commit)
        except Exception:
            pass  # keep the original error
        raise
    return stats
