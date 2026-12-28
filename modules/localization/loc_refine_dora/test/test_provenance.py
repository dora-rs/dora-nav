"""Exercise provenance checking with a real, self-contained upstream Git fixture."""
import difflib
import os
from pathlib import Path
import shutil
import subprocess

import pytest


MODULE = Path(__file__).resolve().parents[1]
FILES = (
    "include/superlio_loc_refine/reloc_solver.hpp",
    "include/superlio_loc_refine/scan_accumulator.hpp",
    "include/superlio_loc_refine/reloc_fsm.hpp",
    "include/superlio_loc_refine/pose_util.hpp",
    "src/reloc_solver.cpp", "src/scan_accumulator.cpp", "src/reloc_fsm.cpp", "src/reloc_bench.cpp",
    "test/scene.hpp", "test/test_pose_util.cpp", "test/test_reloc_fsm.cpp",
    "test/test_reloc_solver.cpp", "test/test_scan_accumulator.cpp",
)
pytestmark = pytest.mark.skipif(shutil.which("git") is None, reason="Git required for provenance verification")


def write_patch(path, relative, before, after):
    path.write_text("".join(difflib.unified_diff(
        before.splitlines(keepends=True), after.splitlines(keepends=True),
        fromfile="a/" + relative, tofile="b/" + relative,
    )))


@pytest.fixture
def trees(tmp_path):
    module, upstream = tmp_path / "module", tmp_path / "upstream"
    upstream.mkdir()
    for name in FILES:
        text = "upstream fixture for " + name + "\n"
        for base in (module / "core", upstream / "superlio_loc_refine"):
            path = base / name
            path.parent.mkdir(parents=True, exist_ok=True)
            path.write_text(text)
    (module / "test").mkdir()
    shutil.copy2(MODULE / "test/check_provenance.sh", module / "test/check_provenance.sh")
    # A named fixture ref exercises the pinned-ref lookup without requiring the
    # external project. This fixture is not a claim about the real upstream.
    subprocess.run(["git", "init", "-q", str(upstream)], check=True)
    subprocess.run(["git", "symbolic-ref", "HEAD", "refs/heads/36bee3d"], cwd=upstream, check=True)
    subprocess.run(["git", "add", "."], cwd=upstream, check=True)
    subprocess.run([
        "git", "-c", "user.name=Provenance Fixture", "-c", "user.email=fixture@example.invalid",
        "-c", "commit.gpgsign=false", "-c", "core.hooksPath=/dev/null",
        "commit", "-q", "-m", "controlled upstream fixture",
    ], cwd=upstream, check=True)
    relative = "test/test_reloc_solver.cpp"
    path = module / "core" / relative
    original = path.read_text()
    patched = original + "documented test fixture change\n"
    path.write_text(patched)
    write_patch(module / "LOCAL_PATCHES.patch", relative, original, patched)
    return module, upstream


def verify(module, upstream):
    return subprocess.run(
        ["bash", str(module / "test/check_provenance.sh")],
        cwd=module,
        env={**os.environ, "SUPERLIO_STACK": str(upstream)},
        capture_output=True, text=True, timeout=15,
    )


def test_documented_test_patch_matches_upstream(trees):
    result = verify(*trees)
    assert result.returncode == 0, result.stdout + result.stderr


def test_checker_and_temporary_copy_inside_another_git_worktree(trees, monkeypatch):
    module, upstream = trees
    nested = upstream / "local-copy"
    shutil.move(str(module), nested)
    scratch = upstream / "scratch"
    scratch.mkdir()
    monkeypatch.setenv("TMPDIR", str(scratch))
    result = verify(nested, upstream)
    assert result.returncode == 0, result.stdout + result.stderr


@pytest.mark.parametrize("relative", [FILES[0], "src/reloc_solver.cpp", "test/scene.hpp", "test/test_reloc_solver.cpp"])
def test_unrecorded_core_change_is_rejected(trees, relative):
    module, upstream = trees
    path = module / "core" / relative
    path.write_text(path.read_text() + "unrecorded change\n")
    assert verify(module, upstream).returncode == 1


def test_missing_core_file_is_rejected(trees):
    module, upstream = trees
    (module / "core/src/reloc_fsm.cpp").unlink()
    assert verify(module, upstream).returncode == 1


def test_extra_core_file_is_rejected(trees):
    module, upstream = trees
    (module / "core/src/unrecorded.cpp").write_text("extra source\n")
    assert verify(module, upstream).returncode == 1


def test_invalid_patch_is_rejected(trees):
    module, upstream = trees
    (module / "LOCAL_PATCHES.patch").write_text("invalid patch\n")
    assert verify(module, upstream).returncode == 1


def test_patch_to_production_source_is_rejected(trees):
    module, upstream = trees
    relative = "src/reloc_solver.cpp"
    path = module / "core" / relative
    original = path.read_text()
    patched = original + "documented production change\n"
    path.write_text(patched)
    write_patch(module / "LOCAL_PATCHES.patch", relative, original, patched)
    assert verify(module, upstream).returncode == 1


def test_missing_upstream_is_reported_as_skipped(trees):
    module, upstream = trees
    assert verify(module, upstream / "missing").returncode == 77
