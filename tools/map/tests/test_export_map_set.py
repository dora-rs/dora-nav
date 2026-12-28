import json
from pathlib import Path
import subprocess
import sys

import pytest


def run_export(tmp_path, *, source="hdl_graph_slam", frames="0,0,1000000000\n0.2,0,1200000000\n", far=2):
    pcd = tmp_path / "input.pcd"
    pcd.write_text("VERSION 0.7\nFIELDS x y z\nSIZE 4 4 4\nTYPE F F F\nCOUNT 1 1 1\n"
                   "WIDTH 3\nHEIGHT 1\nPOINTS 3\nDATA ascii\n"
                   f"1 0 0.5\n{far} 0 0.5\n0.5 0 -1\n")
    Path(str(pcd) + ".keyframes.csv").write_text("x,y,stamp_ns\n" + frames)
    return subprocess.run([sys.executable, str(Path(__file__).parents[1] / "export_map_set.py"),
                           "--pcd", str(pcd), "--source", source, "--out", str(tmp_path / "site"),
                           "--z-min", "0.1", "--z-max", "1.0", "--res", "0.1"],
                          capture_output=True, text=True)


@pytest.mark.parametrize("source", ["hdl_graph_slam", "fast_lio", "lightning_lm"])
def test_grid_preserves_occluded_space_and_snapshot_identity(tmp_path, source):
    result = run_export(tmp_path, source=source)
    assert result.returncode == 0, result.stderr
    out = tmp_path / "site"
    manifest = json.loads((out / "map_set.yml").read_text())
    assert manifest["source"] == source
    assert manifest["frame_id"] == "map"
    assert manifest["stamp_ns"] == 1200000000
    assert manifest["keyframes"] == 2
    assert (out / "map.pcd").read_bytes() == (tmp_path / "input.pcd").read_bytes()
    _, size, _, pixels = (out / "map.pgm").read_bytes().split(b"\n", 3)
    assert size == b"31 21"
    assert pixels[10 * 31 + 5] == 254
    assert pixels[10 * 31 + 10] == 0
    assert pixels[10 * 31 + 15] == 205
    assert pixels[10 * 31 + 20] == 0
    assert run_export(tmp_path).returncode != 0


@pytest.mark.parametrize("args", [dict(frames=""), dict(frames="nan,0,1\n"),
                                  dict(frames="0,0,2\n0,0,1\n"), dict(far=1e9)])
def test_bad_survey_never_publishes_a_partial_set(tmp_path, args):
    result = run_export(tmp_path, **args)
    assert result.returncode != 0
    assert not (tmp_path / "site").exists()


def test_diagonal_rays_cannot_cross_a_blocked_corner():
    import numpy as np
    from export_map_set import visible_free

    occupied = np.zeros((6, 6), dtype=bool)
    occupied[0, 1] = occupied[1, 0] = occupied[5, 5] = True
    free = visible_free(occupied, (0, 0), 1, [(0.5, 0.5)], 8)
    assert free[0, 0]
    assert free.sum() == 1
