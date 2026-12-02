# SPDX-License-Identifier: MIT
# Copyright (c) 2026 kopt contributors
"""kopt_ipc against a fake board implementing the subset of kipy the plugin uses."""
import json
import os
import sys
import types
from types import SimpleNamespace as NS

import pytest

import kopt_common as kc
import kopt_ipc


# ---------------------------------------------------------------- fake kipy

class V2:
    def __init__(self, x=0, y=0):
        self.x, self.y = x, y

    @classmethod
    def from_xy(cls, x, y):
        return cls(x, y)

    def __add__(self, o):
        return V2(self.x + o.x, self.y + o.y)

    def __eq__(self, o):
        return (self.x, self.y) == (o.x, o.y)


class Angle:
    def __init__(self, deg=0.0):
        self.degrees = deg

    @classmethod
    def from_degrees(cls, d):
        return cls(d)


class KIID:
    def __init__(self, value=""):
        self.value = value


class Item:
    def __init__(self, uuid="", **kw):
        self.id = KIID(uuid)
        self.__dict__.update(kw)


class Track(Item):
    pass


class ArcTrack(Item):
    pass


class Via(Item):
    def __init__(self, uuid="", **kw):
        super().__init__(uuid, **kw)
        self.type = "VT_THROUGH"
        self.padstack = NS(drill=NS(start_layer="BL_F_Cu", end_layer="BL_B_Cu"))


LAYERS = ["BL_F_Cu", "BL_B_Cu"] + [f"BL_In{i}_Cu" for i in range(1, 31)]
API = NS(Track=Track, ArcTrack=ArcTrack, Via=Via, Vector2=V2, Angle=Angle, KIID=KIID,
         BoardLayer=NS(**{n: n for n in LAYERS}),
         ViaType=NS(VT_THROUGH="VT_THROUGH", VT_BLIND="VT_BLIND", VT_BURIED="VT_BURIED",
                    VT_BLIND_BURIED="VT_BLIND_BURIED"),
         ZoneType=NS(ZT_TEARDROP="ZT_TEARDROP", ZT_COPPER="ZT_COPPER"))


def zone(uuid, net, x0, y0, x1, y1, ztype="ZT_TEARDROP"):
    box = NS(pos=V2(x0, y0), size=V2(x1 - x0, y1 - y0))
    return Item(uuid, type=ztype, net=NS(name=net) if net else None,
                outline=NS(bounding_box=lambda: box))


def footprint(uuid, ref, layer="BL_F_Cu"):
    return Item(uuid, layer=layer, position=V2(), orientation=Angle(),
                reference_field=NS(text=NS(value=ref)))


class FakeBoard:
    def __init__(self, fail_on=None):
        self.nets = [NS(name=n) for n in ("GND", "N1", "N2")]
        self.tracks = [Track("t1", start=V2(0, 0), end=V2(10, 0)),
                       ArcTrack("a1", start=V2(0, 0), mid=V2(5, 5), end=V2(10, 0)),
                       Track("t2", start=V2(1, 1), end=V2(2, 2))]
        self.vias = [Via("v1", position=V2(3, 3))]
        self.zones = [zone("z1", "GND", 1_000_000, 1_000_000, 2_000_000, 3_000_000),
                      zone("z2", "GND", 5, 5, 9, 9),
                      zone("z3", "GND", 1_000_000, 1_000_000, 2_000_000, 3_000_000, "ZT_COPPER")]
        self.fps = [footprint("f1", "R1"), footprint("f2", "C1")]
        self.log = []
        self.fail_on = fail_on

    def _rec(self, name, *a):
        self.log.append((name,) + a)
        if name == self.fail_on:
            raise RuntimeError(f"boom in {name}")

    def get_nets(self):
        return self.nets

    def get_tracks(self):
        return self.tracks

    def get_vias(self):
        return self.vias

    def get_zones(self):
        return self.zones

    def get_footprints(self):
        return self.fps

    def begin_commit(self):
        self._rec("begin")
        return "C"

    def push_commit(self, c, msg):
        self._rec("push", c, msg)

    def drop_commit(self, c):
        self._rec("drop", c)

    def remove_items_by_id(self, ids):
        self._rec("remove_ids", [i.value for i in ids])

    def remove_items(self, items):
        self._rec("remove", [i.id.value for i in items])

    def update_items(self, items):
        self._rec("update", [i.id.value for i in items])

    def flip_items(self, items):
        self._rec("flip", [i.id.value for i in items])
        for i in items:
            i.layer = "BL_B_Cu" if i.layer == "BL_F_Cu" else "BL_F_Cu"
        return list(items)

    def create_items(self, items):
        self._rec("create", items)
        return items

    def names(self):
        return [e[0] for e in self.log]


EDITS = {
    "rip_mode": "none", "outline": None,
    "rip_uuids": ["t1", "v1", "gone"],
    "rip_teardrops": [{"net": "GND", "bbox": [1.0, 1.0, 2.0, 3.0]}],
    "copper_moves": [{"uuid": "t2", "dx": 0.001, "dy": 0}, {"uuid": "a1", "dx": 0, "dy": 0.002}],
    "moves": [{"ref": "R1", "x": 5.0, "y": 6.0, "rot": 90, "side": "B"},
              {"ref": "C1", "x": 1.0, "y": 1.0, "rot": 0, "side": "F"}],
    "routes": {"N1": {"segs": [{"layer": "F.Cu", "a": [0, 0], "b": [1, 0], "w": 0.2},
                               {"layer": "In2.Cu", "a": [1, 0], "b": [1, 1], "w": 0.1}],
                      "vias": [{"xy": [1, 0], "d": 0.45, "drill": 0.2, "layers": None},
                               {"xy": [1, 1], "d": 0.3, "drill": 0.15,
                                "layers": ["In2.Cu", "F.Cu"]},
                               {"xy": [2, 1], "d": 0.3, "drill": 0.15,
                                "layers": ["In1.Cu", "In2.Cu"]}]}},
}


def apply(board, edits=EDITS):
    return kopt_ipc.apply_ops(board, kc.edits_to_ops(edits), "kopt route (best)", api=API)


# ---------------------------------------------------------------- apply_ops

def test_single_commit_pushed_with_message():
    b = FakeBoard()
    apply(b)
    n = b.names()
    assert n[0] == "begin" and n[-1] == "push" and n.count("begin") == 1
    assert "drop" not in n
    assert b.log[-1] == ("push", "C", "kopt route (best)")


def test_removal_by_id_skips_unknown():
    b = FakeBoard()
    stats = apply(b)
    assert ("remove_ids", ["t1", "v1"]) in b.log
    assert stats["removed"] == 2 and stats["missing"] == 1


def test_teardrop_matched_by_net_type_and_bbox():
    b = FakeBoard()
    stats = apply(b)
    assert ("remove", ["z1"]) in b.log  # z2 wrong bbox, z3 not a teardrop
    assert stats["teardrops"] == 1


def test_creation_counts_and_values():
    b = FakeBoard()
    stats = apply(b)
    (created,) = [e[1] for e in b.log if e[0] == "create"]
    tracks = [i for i in created if isinstance(i, Track)]
    vias = [i for i in created if isinstance(i, Via)]
    assert (len(tracks), len(vias)) == (2, 3)
    assert stats["tracks"] == 2 and stats["vias"] == 3
    t = tracks[1]
    assert (t.start, t.end, t.width, t.layer, t.net.name) == (
        V2(1_000_000, 0), V2(1_000_000, 1_000_000), 100_000, "BL_In2_Cu", "N1")
    through, blind, buried = vias
    assert through.type == "VT_THROUGH" and through.diameter == 450_000
    assert through.drill_diameter == 200_000 and through.position == V2(1_000_000, 0)
    assert blind.type == "VT_BLIND"
    assert (blind.padstack.drill.start_layer, blind.padstack.drill.end_layer) == (
        "BL_F_Cu", "BL_In2_Cu")
    assert buried.type == "VT_BURIED"


def test_blind_buried_fallback_for_older_enum():
    api = NS(**{**API.__dict__, "ViaType": NS(VT_THROUGH="VT_THROUGH",
                                              VT_BLIND_BURIED="VT_BLIND_BURIED")})
    b = FakeBoard()
    kopt_ipc.apply_ops(b, kc.edits_to_ops(EDITS), "m", api=api)
    (created,) = [e[1] for e in b.log if e[0] == "create"]
    assert [v.type for v in created if isinstance(v, Via)] == [
        "VT_THROUGH", "VT_BLIND_BURIED", "VT_BLIND_BURIED"]


def test_copper_moves():
    b = FakeBoard()
    apply(b)
    t2 = b.tracks[2]
    a1 = b.tracks[1]
    assert (t2.start, t2.end) == (V2(1001, 1), V2(1002, 2))
    assert (a1.start, a1.mid, a1.end) == (V2(0, 2000), V2(5, 2005), V2(10, 2000))


def test_footprint_moves_flip_only_when_side_changes():
    b = FakeBoard()
    stats = apply(b)
    assert ("flip", ["f1"]) in b.log and all(e[1] != ["f2"] for e in b.log if e[0] == "flip")
    r1 = b.fps[0]
    assert r1.layer == "BL_B_Cu" and r1.position == V2(5_000_000, 6_000_000)
    assert r1.orientation.degrees == 90.0
    assert ("update", ["f1", "f2"]) in b.log and stats["moves"] == 2


def test_drop_commit_on_error():
    b = FakeBoard(fail_on="create")
    with pytest.raises(RuntimeError, match="boom"):
        apply(b)
    assert b.names()[-1] == "drop" and "push" not in b.names()


def test_missing_footprint_drops_commit():
    b = FakeBoard()
    edits = {**EDITS, "moves": [{"ref": "U99", "x": 0, "y": 0, "rot": 0, "side": "F"}]}
    with pytest.raises(kc.KoptError, match="U99"):
        apply(b, edits)
    assert b.names()[-1] == "drop"


def test_unknown_net_refused_before_commit():
    b = FakeBoard()
    edits = {"routes": {"NOPE": {"segs": [{"layer": "F.Cu", "a": [0, 0], "b": [1, 0],
                                           "w": 0.2}]}}}
    with pytest.raises(kc.KoptError, match="NOPE"):
        apply(b, edits)
    assert b.log == []


def test_empty_ops_still_single_commit():
    b = FakeBoard()
    apply(b, {"routes": {}})
    assert b.names() == ["begin", "push"]


# ---------------------------------------------------------------- snapshot

class SnapBoard:
    def __init__(self, proj_dir, fail=False):
        self.document = NS(board_filename="rex.kicad_pcb")
        self._proj = proj_dir
        self.fail = fail
        self.saved = []

    def get_project(self):
        return NS(path=self._proj)

    def save_as(self, path, overwrite=False, include_project=True):
        if self.fail:
            raise RuntimeError("no SaveCopyOfDocument")
        self.saved.append((path, overwrite, include_project))
        with open(path, "w") as f:
            f.write("(kicad_pcb)")


def test_snapshot_uses_save_as_and_copies_rules(tmp_path):
    proj = tmp_path / "proj"
    proj.mkdir()
    (proj / "rex.kicad_pcb").write_text("(kicad_pcb)")
    (proj / "rex.kicad_dru").write_text("(rules)")
    (proj / "kopt.toml").write_text("[route]\npreset = 'fast'\n")
    snap = tmp_path / "snap"
    snap.mkdir()
    b = SnapBoard(str(proj))
    path, note = kopt_ipc.snapshot_board(b, str(snap))
    assert path == str(snap / "rex.kicad_pcb") and note == ""
    assert b.saved == [(path, True, True)]
    assert (snap / "rex.kicad_dru").read_text() == "(rules)"
    assert (snap / "kopt.toml").exists()
    assert (proj / "rex.kicad_pcb").read_text() == "(kicad_pcb)"


def test_snapshot_falls_back_to_saved_file(tmp_path):
    (tmp_path / "rex.kicad_pcb").write_text("x")
    path, note = kopt_ipc.snapshot_board(SnapBoard(str(tmp_path), fail=True), str(tmp_path))
    assert path == str(tmp_path / "rex.kicad_pcb") and "unsaved" in note


def test_snapshot_fails_without_any_file(tmp_path):
    with pytest.raises(kc.KoptError):
        kopt_ipc.snapshot_board(SnapBoard(str(tmp_path / "none"), fail=True), str(tmp_path))


# ---------------------------------------------------------------- action end-to-end (fakes)

def test_action_route_end_to_end(tmp_path, monkeypatch):
    import kopt_action
    board = FakeBoard()
    board.refill_zones = lambda: board.log.append(("refill",))
    fake_kipy = types.ModuleType("kipy")
    fake_kipy.KiCad = lambda: NS(get_board=lambda: board)
    monkeypatch.setitem(sys.modules, "kipy", fake_kipy)
    monkeypatch.setattr(kopt_ipc, "snapshot_board", lambda b, tmp: ("/snap/rex.kicad_pcb", ""))
    monkeypatch.setattr(kopt_ipc, "load_api", lambda: API)
    monkeypatch.setattr(kc, "find_kopt", lambda: "kopt")
    edits = tmp_path / "e.json"
    edits.write_text(json.dumps(EDITS))
    calls = []

    def fake_run(argv, timeout):
        calls.append(argv)
        return 0, {"status": "ok", "preset": "fast", "entry": "e",
                   "unrouted": {"before": 2, "after": 0}, "edits": str(edits), "wall_s": 1.0}
    monkeypatch.setattr(kc, "run_cli", fake_run)
    assert kopt_action.main("route-fast") == 0
    assert calls[0][:5] == ["kopt", "route", "/snap/rex.kicad_pcb", "--preset", "fast"]
    assert ("push", "C", "kopt route (fast)") in board.log and board.log[-1] == ("refill",)


def test_action_reports_errors(monkeypatch, capsys):
    import kopt_action
    monkeypatch.setattr(kc, "find_kopt", lambda: (_ for _ in ()).throw(kc.KoptError("nope")))
    monkeypatch.setitem(sys.modules, "kipy", types.ModuleType("kipy"))
    assert kopt_action.main("route-best") == 2
    assert "kopt: nope" in capsys.readouterr().err
    assert kopt_action.main("bogus") == 2


def test_manifest_entrypoints_exist():
    here = os.path.join(os.path.dirname(__file__), "..", "plugins")
    with open(os.path.join(here, "plugin.json")) as f:
        manifest = json.load(f)
    ids = [a["identifier"] for a in manifest["actions"]]
    assert ids == ["kopt-route-best", "kopt-route-fast", "kopt-check"]
    for a in manifest["actions"]:
        assert os.path.isfile(os.path.join(here, a["entrypoint"]))
        for icon in a["icons-light"] + a["icons-dark"]:
            assert os.path.isfile(os.path.join(here, icon))
