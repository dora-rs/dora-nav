"""The render matrix and the baseline renders, tests/render_baseline/<BASELINE>/ (nav modules P1a, Task 1)."""
import os

import pytest

from profile_lib.matrix import (BASELINE, compare_dirs, normalize_text, package_cases, snapshot, strip_comments, tree_cases)

REPO = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", "..", ".."))


def test_tree_cases_cover_every_robot_and_flow():
    got = {(c.robot, c.flow) for c in tree_cases()}
    assert {"tracer_mini", "hunter_se", "ref_ackermann", "go2_mid360", "sensor_rig_helios_wit"} == {r for r, _ in got}
    assert all({(r, f) for f in ("nav", "localization", "mapping")} <= got for r, _ in got)


def test_normalize_drops_render_id_and_roots():
    t = "# render id: 0123456789abcdef\npath: /core/build/x\nRENDER_ID=0123456789abcdef\n"
    assert normalize_text(t, {"@CORE@": "/core"}) == "path: @CORE@/build/x\n"


def test_strip_comments():
    assert strip_comments("# a\n  x: 1   # note\n\n  y: \"1\"\n") == "  x: 1\n  y: \"1\"\n"


def test_tree_renders_match_baseline(tmp_path):            # P1a changes no render
    snapshot(REPO, tree_cases(), str(tmp_path / "snap"), None, str(tmp_path / "ws"))
    assert compare_dirs(os.path.join(REPO, "tests", "render_baseline", BASELINE), str(tmp_path / "snap")) == []


def test_package_renders_are_snapshotted(tmp_path):
    d = os.environ.get("NAV_TEST_PACKAGES_DIR")
    if not d:
        pytest.skip("NAV_TEST_PACKAGES_DIR not set: the two robot packages are not on this machine's path")
    snapshot(REPO, package_cases(d), str(tmp_path / "snap"), d, str(tmp_path / "ws"))
    snap = tmp_path / "snap"
    assert len(os.listdir(snap)) == 6
    # a failed case still leaves a directory, holding only an ERROR file: that is not a snapshot of a render
    assert [str(p) for p in snap.rglob("ERROR")] == []
    for d in snap.iterdir():
        assert list(d.glob("*.gen.yml")), "%s: no dataflow (*.gen.yml)" % d.name
