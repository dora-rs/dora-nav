"""make_sim_map.py (nav modules P3): the profile's mapper builds a map bundle in the simulator. These run dora (a
coordinator must be up, as for test_loc_suite_dora.py) with the fixture package's mapper stand-in, which writes a
test_map2d bundle when it is stopped (or nothing, TEST_MAPPER_SAVE "0")."""
import os
import shutil
import sys

import yaml

HERE = os.path.dirname(os.path.abspath(__file__))
CONF = os.path.dirname(HERE)
REPO = os.path.dirname(os.path.dirname(CONF))
sys.path.insert(0, CONF)
sys.path.insert(0, os.path.join(REPO, "tools", "profile"))
FIX = os.path.join(HERE, "fixtures", "loc_noisy_pkg")

import make_sim_map  # noqa: E402
from profile_lib.bundles import resolve_bundle  # noqa: E402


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
    out = str(tmp_path / "maps" / "sim_test")
    assert _run(FIX, str(tmp_path / "ws"), out) == 0
    assert os.readlink(os.path.join(out, "current")).startswith("versions/")
    vdir = resolve_bundle(os.path.join(out, "current"), {"files": ["map.txt"]}, "test", "test_map2d")
    text = open(os.path.join(vdir, "map.txt")).read()
    assert "origin -0.06,0.015,4.4" in text and "scans 0" not in text, text


def test_a_mapper_that_saves_nothing_is_an_env_error(tmp_path, capsys):   # Review Focus 1
    out = str(tmp_path / "maps" / "sim_test")
    assert _run(_not_saving(tmp_path), str(tmp_path / "ws"), out) == 2
    assert "wrote no new version" in capsys.readouterr().err


def test_an_old_current_is_not_taken_for_a_new_map(tmp_path, capsys):   # Review Focus 1
    out = str(tmp_path / "maps" / "sim_test")
    assert _run(FIX, str(tmp_path / "ws"), out) == 0
    capsys.readouterr()
    assert _run(_not_saving(tmp_path), str(tmp_path / "ws2"), out) == 2
    assert "wrote no new version" in capsys.readouterr().err
