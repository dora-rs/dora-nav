"""The render matrix and the baseline renders, tests/render_baseline/<BASELINE>/ (nav modules P1a, Task 1; P1b Task 6:
render.py assembles from the module descriptions and still renders the baseline, dataflows compared without comments;
the package cases against tests/render_baseline/<BASELINE>-packages/, package_oracle.py)."""
import os

import pytest

import package_oracle
import render_matrix
from profile_lib.matrix import (BASELINE, CASES, case_dirname, compare_dirs, normalize_text, package_cases, snapshot,
                                strip_comments, tree_cases)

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


def test_render_outputs_equal_baseline(tmp_path):
    # every tree case through render.py's render_outputs (the assembler since P1b Task 6): the baseline's files, a
    # dataflow's comments (its banner) aside
    snapshot(REPO, tree_cases(), str(tmp_path / "snap"), None, str(tmp_path / "ws"))
    assert compare_dirs(os.path.join(REPO, "tests", "render_baseline", BASELINE), str(tmp_path / "snap")) == []


def _write(root, files):
    for rel, text in files.items():
        p = root / rel
        p.parent.mkdir(parents=True, exist_ok=True)
        p.write_text(text)
    return str(root)


def test_compare_strips_comments_of_dataflows_only(tmp_path):
    a = _write(tmp_path / "a", {"c/x.gen.yml": "# banner a\nnodes:\n  - id: x   # note\n",
                                "c/gen/f.yaml": "# header a\nk: 1\n", "c/gen/same.json": "{}\n"})
    b = _write(tmp_path / "b", {"c/x.gen.yml": "# banner b\n# render id: 0123456789abcdef\nnodes:\n  - id: x\n",
                                "c/gen/f.yaml": "k: 1\n", "c/gen/same.json": "{}\n"})
    assert compare_dirs(a, b) == ["differs: c/gen/f.yaml"]            # a config's bytes, comments included
    (tmp_path / "b" / "c" / "x.gen.yml").write_text("nodes:\n  - id: y\n")
    assert compare_dirs(a, b) == ["differs: c/gen/f.yaml", "differs: c/x.gen.yml"]


def test_compare_refuses_missing_dirs(tmp_path, capsys):
    good = _write(tmp_path / "good", {"c/gen/f.json": "{}\n"})
    (tmp_path / "empty" / "c").mkdir(parents=True)            # a directory, but no file in it
    missing, empty = str(tmp_path / "missing"), str(tmp_path / "empty")
    for a, b, bad in ((good, missing, missing), (missing, good, missing), (good, empty, empty), (empty, good, empty)):
        with pytest.raises(ValueError) as e:
            compare_dirs(a, b)
        assert bad in str(e.value), str(e.value)
    assert render_matrix.main(["compare", good, missing]) == 2
    err = capsys.readouterr().err
    assert err.count("\n") == 1 and missing in err and "render_matrix.py" in err, err
    assert render_matrix.main(["compare", good, good]) == 0


@pytest.mark.parametrize("case", package_oracle.cases(), ids=str)
def test_package_render_equals_its_oracle(case, tmp_path):
    # the package cases through render.py's render_outputs, against tests/render_baseline/<BASELINE>-packages/ (the
    # template renderer's, at the package commits recorded beside it); skipped with the reason when a package moved
    reason = package_oracle.skip_reason(case)
    if reason:
        pytest.skip(reason)
    snapshot(REPO, [case], str(tmp_path / "snap"), package_oracle.packages_dir(), str(tmp_path / "ws"))
    assert compare_dirs(package_oracle.oracle_dir(case), str(tmp_path / "snap" / case_dirname(case))) == []


def test_package_oracle_covers_the_package_cases():
    # every package case of the matrix has its oracle and its package's commit recorded (no case can go untested by
    # lacking one); the oracle holds nothing else
    import json
    cases = [c for c in CASES if c.package]
    assert sorted(os.listdir(package_oracle.ORACLE)) == sorted(case_dirname(c) for c in cases)
    with open(package_oracle.COMMITS) as f:
        commits = json.load(f)
    assert sorted(commits) == sorted({c.package for c in cases})
    assert all(len(v["commit"]) == 40 for v in commits.values())


def test_package_oracle_skips_with_the_reason(tmp_path, monkeypatch):
    # a package at another commit, with uncommitted changes, without a recorded commit or without its oracle: a stated
    # skip reason, never a silent pass
    import json
    import subprocess
    case = [c for c in CASES if c.package][0]
    root = tmp_path / "pkgs" / case.package
    root.mkdir(parents=True)
    git = ["git", "-C", str(root), "-c", "user.name=t", "-c", "user.email=t@t"]
    subprocess.run(git + ["init", "-q"], check=True)
    (root / "f").write_text("1\n")
    subprocess.run(git + ["add", "f"], check=True)
    subprocess.run(git + ["commit", "-q", "-m", "x"], check=True)
    head = subprocess.run(git + ["rev-parse", "HEAD"], check=True, capture_output=True, text=True).stdout.strip()
    monkeypatch.setenv("NAV_TEST_PACKAGES_DIR", str(tmp_path / "pkgs"))
    commits = tmp_path / "commits.json"
    monkeypatch.setattr(package_oracle, "COMMITS", str(commits))
    commits.write_text(json.dumps({case.package: {"commit": "0" * 40}}))
    assert "is at %s" % head[:12] in package_oracle.skip_reason(case)
    commits.write_text(json.dumps({case.package: {"commit": head}}))
    assert package_oracle.skip_reason(case) is None
    (root / "f").write_text("2\n")
    assert "uncommitted changes" in package_oracle.skip_reason(case)
    commits.write_text(json.dumps({}))
    assert "records no commit of %s" % case.package in package_oracle.skip_reason(case)
    monkeypatch.setattr(package_oracle, "ORACLE", str(tmp_path / "none"))
    assert "no package oracle" in package_oracle.skip_reason(case)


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
