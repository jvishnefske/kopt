# SPDX-License-Identifier: MIT
# Copyright (c) 2026 kopt contributors
import json
import subprocess
from types import SimpleNamespace

import pytest

import kopt_common as kc


# ---------------------------------------------------------------- units / layers

def test_mm_to_nm_rounds_not_truncates():
    assert kc.mm_to_nm(0.1) == 100_000
    assert kc.mm_to_nm(1.0000004) == 1_000_000
    assert kc.mm_to_nm(0.0000006) == 1
    assert kc.mm_to_nm(-12.3456789) == -12_345_679


@pytest.mark.parametrize("name,enum", [("F.Cu", "BL_F_Cu"), ("B.Cu", "BL_B_Cu"),
                                       ("In2.Cu", "BL_In2_Cu"), ("In30.Cu", "BL_In30_Cu")])
def test_layer_enum_name(name, enum):
    assert kc.layer_enum_name(name) == enum


@pytest.mark.parametrize("bad", ["F.Mask", "In0.Cu", "In31.Cu", "Edge.Cuts", "", None])
def test_bad_layers_rejected(bad):
    with pytest.raises(kc.KoptError):
        kc.layer_enum_name(bad)


# ---------------------------------------------------------------- discovery

def test_discovery_env_first(tmp_path):
    b = tmp_path / "kopt"
    b.write_text("")
    assert kc.find_kopt(env={"KOPT_BIN": str(b)}, which=lambda n: "/usr/bin/kopt") == str(b)


def test_discovery_env_missing_file_is_error():
    with pytest.raises(kc.KoptError, match="KOPT_BIN"):
        kc.find_kopt(env={"KOPT_BIN": "/nope/kopt"}, which=lambda n: "/usr/bin/kopt")


def test_discovery_path_second(tmp_path):
    assert kc.find_kopt(env={}, which=lambda n: "/usr/bin/kopt",
                        plugin_dir=str(tmp_path)) == "/usr/bin/kopt"


def test_discovery_bundled_third(tmp_path):
    d = tmp_path / "bin" / "linux-x86_64"
    d.mkdir(parents=True)
    (d / "kopt").write_text("")
    got = kc.find_kopt(env={}, which=lambda n: None, plugin_dir=str(tmp_path), tag="linux-x86_64")
    assert got == str(d / "kopt")


def test_discovery_bundled_windows_exe(tmp_path):
    d = tmp_path / "bin" / "windows-x86_64"
    d.mkdir(parents=True)
    (d / "kopt.exe").write_text("")
    got = kc.find_kopt(env={}, which=lambda n: None, plugin_dir=str(tmp_path),
                       tag="windows-x86_64")
    assert got.endswith("kopt.exe")


def test_discovery_not_found(tmp_path):
    with pytest.raises(kc.KoptError, match="not found"):
        kc.find_kopt(env={}, which=lambda n: None, plugin_dir=str(tmp_path), tag="linux-x86_64")


@pytest.mark.parametrize("sysname,mach,tag", [("Linux", "x86_64", "linux-x86_64"),
                                              ("Darwin", "arm64", "macos-aarch64"),
                                              ("Windows", "AMD64", "windows-x86_64")])
def test_platform_tag(sysname, mach, tag):
    assert kc.platform_tag(sysname, mach) == tag


# ---------------------------------------------------------------- argv

def test_route_argv():
    assert kc.route_argv("kopt", "/t/b.kicad_pcb", "best", "/t/e.json") == [
        "kopt", "route", "/t/b.kicad_pcb", "--preset", "best", "--json",
        "--emit-edits", "/t/e.json", "--no-apply"]


def test_route_argv_bad_preset():
    with pytest.raises(kc.KoptError):
        kc.route_argv("kopt", "b", "slow", "e")


def test_check_argv():
    assert kc.check_argv("kopt", "b.kicad_pcb") == ["kopt", "check", "b.kicad_pcb", "all", "--json"]


# ---------------------------------------------------------------- edits -> ops

EDITS = {
    "engine": "pfan-tail-fx-r5p",
    "rip_nets": [], "rip_mode": "none",
    "rip_uuids": ["u1", "u2", "u1"],
    "rip_teardrops": [{"net": "GND", "bbox": [2.0, 3.0, 1.0, 1.0]}],
    "moves": [{"ref": "R1", "x": 10.0, "y": 20.5, "rot": 90, "side": "B"}],
    "copper_moves": [{"uuid": "c1", "dx": 0.1, "dy": -0.2}],
    "routes": {
        "N1": {"segs": [{"layer": "F.Cu", "a": [1.0, 2.0], "b": [3.0000004, 2.0], "w": 0.127},
                        {"layer": "In1.Cu", "a": [1.0, 1.0], "b": [1.0000001, 1.0], "w": 0.1}],
               "vias": [{"xy": [3.0, 2.0], "d": 0.45, "drill": 0.2, "layers": None},
                        {"xy": [4.0, 2.0], "d": 0.45, "drill": 0.2, "layers": ["In2.Cu", "F.Cu"]},
                        {"xy": [5.0, 2.0], "d": 0.45, "drill": 0.2, "layers": ["In1.Cu", "In2.Cu"]},
                        {"xy": [6.0, 2.0], "d": 0.45, "drill": 0.2, "layers": ["B.Cu", "F.Cu"]}]},
    },
    "outline": None, "no_merge": False, "metrics": {},
}


def test_edits_to_ops_mapping():
    ops = kc.edits_to_ops(EDITS)
    rm = [o for o in ops if isinstance(o, kc.RemoveById)]
    assert [o.uuid for o in rm] == ["u1", "u2"]  # de-duplicated
    (td,) = [o for o in ops if isinstance(o, kc.RemoveTeardrop)]
    assert td == kc.RemoveTeardrop("GND", (1_000_000, 1_000_000, 2_000_000, 3_000_000))
    (mv,) = [o for o in ops if isinstance(o, kc.MoveFootprint)]
    assert mv == kc.MoveFootprint("R1", 10_000_000, 20_500_000, 90.0, "B")
    (cm,) = [o for o in ops if isinstance(o, kc.MoveCopper)]
    assert cm == kc.MoveCopper("c1", 100_000, -200_000)
    tracks = [o for o in ops if isinstance(o, kc.AddTrack)]
    assert tracks == [kc.AddTrack("N1", "F.Cu", (1_000_000, 2_000_000), (3_000_000, 2_000_000),
                                  127_000)]  # zero-length (after rounding) segment dropped
    vias = [o for o in ops if isinstance(o, kc.AddVia)]
    assert [(v.kind, v.layers) for v in vias] == [
        ("through", None), ("blind", ("F.Cu", "In2.Cu")),
        ("buried", ("In1.Cu", "In2.Cu")), ("through", None)]
    assert vias[0].diameter == 450_000 and vias[0].drill == 200_000


def test_ops_order_removals_before_additions():
    kinds = [type(o).__name__ for o in kc.edits_to_ops(EDITS)]
    first_add = min(i for i, k in enumerate(kinds) if k.startswith("Add"))
    assert all(not k.startswith("Remove") for k in kinds[first_add:])


def test_count_ops():
    c = kc.count_ops(kc.edits_to_ops(EDITS))
    assert c == {"remove": 2, "teardrops": 1, "tracks": 1, "vias": 4, "moves": 1,
                 "copper_moves": 1}


@pytest.mark.parametrize("patch,msg", [({"rip_mode": "existing"}, "rip_mode"),
                                       ({"rip_mode": "area:0,0,1,1"}, "rip_mode"),
                                       ({"outline": [0, 0, 10, 10]}, "outline")])
def test_refusals(patch, msg):
    with pytest.raises(kc.KoptError, match=msg):
        kc.edits_to_ops({**EDITS, **patch})


def test_minimal_edits_ok():
    assert kc.edits_to_ops({"routes": {}}) == []


def test_bad_via_layers():
    bad = {"routes": {"N": {"vias": [{"xy": [0, 0], "d": 0.4, "drill": 0.2,
                                      "layers": ["In1.Cu", "In1.Cu"]}]}}}
    with pytest.raises(kc.KoptError):
        kc.edits_to_ops(bad)


def test_bad_side():
    with pytest.raises(kc.KoptError):
        kc.edits_to_ops({"moves": [{"ref": "R1", "x": 0, "y": 0, "rot": 0, "side": "X"}]})


def test_bbox_match_tolerance():
    a = (0, 0, 1_000_000, 1_000_000)
    assert kc.bbox_match(a, (1000, -1000, 1_001_000, 999_000))
    assert not kc.bbox_match(a, (1001, 0, 1_000_000, 1_000_000))


# ---------------------------------------------------------------- CLI JSON

ROUTE_OK = {"status": "ok", "preset": "best", "entry": "pfan-tail-fx-r5p",
            "unrouted": {"before": 12, "after": 0}, "edits": "/t/e.json",
            "writeback": {"rip_uuids": 3, "segs": 40, "vias": 6, "moves": 0,
                          "rip_teardrops": 1, "check": 0}, "wall_s": 12.34}


def test_parse_plain_json():
    assert kc.parse_cli_json(json.dumps(ROUTE_OK)) == ROUTE_OK


def test_parse_json_after_log_lines():
    out = "loading board\nrouting...\n" + json.dumps(ROUTE_OK) + "\n"
    assert kc.parse_cli_json(out)["entry"] == "pfan-tail-fx-r5p"


def test_parse_no_json_reports_stderr():
    with pytest.raises(kc.KoptError, match="exited 101") as e:
        kc.parse_cli_json("", "a\nb\npanicked at x", 101)
    assert "panicked" in str(e.value)


def test_parse_non_object():
    with pytest.raises(kc.KoptError):
        kc.parse_cli_json("[1, 2]")


def test_run_cli_with_fake_runner():
    seen = {}

    def runner(argv, **kw):
        seen["argv"], seen["timeout"] = argv, kw["timeout"]
        return SimpleNamespace(returncode=0, stdout=json.dumps(ROUTE_OK), stderr="")
    rc, res = kc.run_cli(["kopt", "x"], 5, runner=runner)
    assert rc == 0 and res["status"] == "ok" and seen == {"argv": ["kopt", "x"], "timeout": 5}


def test_run_cli_timeout_and_oserror():
    def slow(argv, **kw):
        raise subprocess.TimeoutExpired(argv, kw["timeout"])

    def missing(argv, **kw):
        raise FileNotFoundError("no such file")
    with pytest.raises(kc.KoptError, match="timed out"):
        kc.run_cli(["kopt"], 7, runner=slow)
    with pytest.raises(kc.KoptError, match="cannot run"):
        kc.run_cli(["kopt"], 7, runner=missing)


def test_check_route_result():
    assert kc.check_route_result(0, ROUTE_OK) == "/t/e.json"
    with pytest.raises(kc.KoptError, match="no route found"):
        kc.check_route_result(2, {"status": "error", "error": "no route found"})
    with pytest.raises(kc.KoptError, match="no edits"):
        kc.check_route_result(0, {"status": "ok"})


def test_load_edits(tmp_path):
    p = tmp_path / "e.json"
    p.write_text(json.dumps(EDITS))
    assert kc.load_edits(str(p))["engine"] == "pfan-tail-fx-r5p"
    p.write_text("{nope")
    with pytest.raises(kc.KoptError):
        kc.load_edits(str(p))
    with pytest.raises(kc.KoptError):
        kc.load_edits(str(tmp_path / "missing.json"))


# ---------------------------------------------------------------- summaries

def test_route_summary():
    s = kc.format_route_summary(ROUTE_OK, {"tracks": 40, "vias": 6, "removed": 3,
                                           "teardrops": 1, "moves": 0, "missing": 2})
    assert s.startswith("kopt route (best, pfan-tail-fx-r5p): unrouted 12 -> 0 in 12.3 s")
    assert "applied 40 segs, 6 vias, removed 3 items" in s
    assert "2 rip targets not found" in s


def test_route_summary_minimal():
    assert kc.format_route_summary({}) == "kopt route (?, ?): unrouted ? -> ?"


def test_check_summary():
    res = {"board": "b", "pass": False, "checks": [
        {"name": "drc", "status": "pass", "summary": "0 violations"},
        {"name": "unrouted", "status": "fail", "summary": "3 unrouted"}]}
    assert kc.format_check_summary(res) == (
        "kopt check: FAIL (2 checks)\n  [pass] drc: 0 violations\n  [fail] unrouted: 3 unrouted")
