"""make_sim_map.py (nav modules P3): the profile's mapper builds a map bundle in the simulator. These run dora (a
coordinator must be up, as for test_loc_suite_dora.py) with the fixture package's mapper stand-in, which writes a
test_map2d bundle when it is stopped (or nothing, TEST_MAPPER_SAVE "0"). Without a reachable coordinator they skip,
as test_loc_suite_dora.py does: dora_util.running() only asks `dora list`, it never starts one."""
import os
import shutil
import sys

import pytest
import yaml

HERE = os.path.dirname(os.path.abspath(__file__))
CONF = os.path.dirname(HERE)
REPO = os.path.dirname(os.path.dirname(CONF))
sys.path.insert(0, CONF)
sys.path.insert(0, os.path.join(REPO, "tools", "profile"))
FIX = os.path.join(HERE, "fixtures", "loc_noisy_pkg")

import make_sim_map  # noqa: E402
from conflib import dora_util  # noqa: E402
from conflib.report import EnvError  # noqa: E402
from profile_lib.bundles import resolve_bundle  # noqa: E402


def _coordinator():
    try:
        dora_util.running()
    except EnvError as e:
        pytest.skip("no dora coordinator: %s" % e)


def _run(pkg, ws, out):
    return make_sim_map.main(["--robot", "twod_noisy", "--site", "garage_20261121", "--package", pkg, "--workspace", ws,
                              "--out", out, "--waypoints", "0.4,0.0", "--seconds", "60", "--save-timeout", "20"])


def _not_saving(tmp_path):
    pkg = str(tmp_path / "pkg_nosave")
    shutil.copytree(FIX, pkg)
    f = os.path.join(pkg, "modules", "_catalog", "test_mapper2d.yaml")
    doc = yaml.safe_load(open(f))
    doc["nodes"][0]["env"]["TEST_MAPPER_SAVE"] = "0"
    yaml.safe_dump(doc, open(f, "w"), sort_keys=False)
    return pkg


def test_make_sim_map_writes_a_new_bundle_version(tmp_path):
    _coordinator()
    out = str(tmp_path / "maps" / "sim_test")
    assert _run(FIX, str(tmp_path / "ws"), out) == 0
    assert os.readlink(os.path.join(out, "current")).startswith("versions/")
    vdir = resolve_bundle(os.path.join(out, "current"), {"files": ["map.txt"]}, "test", "test_map2d")
    text = open(os.path.join(vdir, "map.txt")).read()
    assert "origin -0.06,0.015,4.4" in text and "scans 0" not in text, text


def test_a_mapper_that_saves_nothing_is_an_env_error(tmp_path, capsys):   # Review Focus 1
    _coordinator()
    out = str(tmp_path / "maps" / "sim_test")
    assert _run(_not_saving(tmp_path), str(tmp_path / "ws"), out) == 2
    assert "wrote no new version" in capsys.readouterr().err


def test_an_old_current_is_not_taken_for_a_new_map(tmp_path, capsys):   # Review Focus 1
    _coordinator()
    out = str(tmp_path / "maps" / "sim_test")
    assert _run(FIX, str(tmp_path / "ws"), out) == 0
    capsys.readouterr()
    assert _run(_not_saving(tmp_path), str(tmp_path / "ws2"), out) == 2
    assert "wrote no new version" in capsys.readouterr().err


def test_the_map_tour_waits_for_a_mapper_that_reports_its_state():   # P3 Task 7: the first node is the start pose
    m = {"module": "x", "provides": {"localization.state": {"from": "carto/state", "type": "loc.state/v1"}}}
    n = make_sim_map.map_tour(m, [(1.0, 0.0)], 4.4)
    assert n["inputs"]["ready"] == "carto/state" and n["env"]["SIM_TOUR_HOLD_S"] == "%g" % make_sim_map.READY_HOLD_S
    n = make_sim_map.map_tour({"module": "y", "provides": {}}, [(1.0, 0.0)], 4.4)
    assert "ready" not in n["inputs"] and n["env"]["SIM_TOUR_HOLD_S"] == "%g" % make_sim_map.BLIND_HOLD_S


def test_make_sim_map_holds_the_tour_for_a_mapper_without_state(tmp_path):
    _coordinator()
    # the fixture's mapper is role mapper only: no localization.state (safety rule 1), so the tour holds BLIND_HOLD_S;
    # the ready path (carto2d, role localization also mapper) is map_tour's unit test above and the real sim map run
    out = str(tmp_path / "maps" / "sim_test")
    assert _run(FIX, str(tmp_path / "ws"), out) == 0
    logs = [os.path.join(dp, f) for dp, _, fs in os.walk(str(tmp_path / "ws")) for f in fs if f == "log_sim_tour.jsonl"]
    text = open(logs[0]).read()
    assert "sim_tour: start after" in text and "no ready input, hold 5 s" in text, text


def _run_short(pkg, ws, out):     # stops before the tour can start (BLIND_HOLD_S 5 s): "did not finish"
    return make_sim_map.main(["--robot", "twod_noisy", "--site", "garage_20261121", "--package", pkg, "--workspace", ws,
                              "--out", out, "--waypoints", "0.4,0.0", "--seconds", "3", "--save-timeout", "20"])


def test_a_failed_map_run_leaves_current_as_it_was(tmp_path):     # final review I2
    _coordinator()
    out, ws = str(tmp_path / "maps" / "sim_test"), str(tmp_path / "ws")
    assert _run(FIX, ws, out) == 0
    before = os.readlink(os.path.join(out, "current"))
    assert _run_short(FIX, ws, out) == 2
    assert os.readlink(os.path.join(out, "current")) == before        # the mapper saved on Stop; put back
    assert len(os.listdir(os.path.join(out, "versions"))) == 2        # the failed run's version is kept to look at
    fresh = str(tmp_path / "maps" / "sim_fresh")
    assert _run_short(FIX, str(tmp_path / "ws2"), fresh) == 2
    assert not os.path.lexists(os.path.join(fresh, "current"))         # no map before: none after a failed run
