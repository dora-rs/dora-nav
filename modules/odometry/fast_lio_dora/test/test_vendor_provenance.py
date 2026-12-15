"""Undocumented vendor edits must be detected independently from algorithm tests."""
import shutil
import subprocess
import sys
from pathlib import Path

MODULE = Path(__file__).resolve().parents[1]
CHECKER = MODULE / "test" / "check_provenance.py"


def check(module):
    return subprocess.run([sys.executable, str(CHECKER), "--module", str(module)], capture_output=True, text=True)


def test_recorded_vendor_patch_reconstructs_the_source_snapshot():
    result = check(MODULE)
    assert result.returncode == 0, result.stdout + result.stderr


def test_unrecorded_algorithm_edit_is_rejected(tmp_path):
    module = tmp_path / "module"
    shutil.copytree(MODULE / "core", module / "core")
    for name in ("UPSTREAM_SHA256.json", "LOCAL_PATCHES.patch"):
        shutil.copy2(MODULE / name, module / name)
    changed = module / "core" / "fast-lio" / "src" / "model.rs"
    changed.write_text(changed.read_text() + "\n// unrecorded change\n")
    result = check(module)
    assert result.returncode != 0
    assert "hash" in result.stdout + result.stderr
