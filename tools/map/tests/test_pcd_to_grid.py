"""pcd_to_grid: point-cloud map + mapping trajectory -> trinary occupancy grid (Hunter SE plan 3, Task 3).
The grid is read back the way nav_costmap's occupancy_grid.cpp reads it (PGM row r -> grid row h-1-r,
cell centre = origin + (c+.5)*res)."""
import json
import re
import struct

import numpy as np
import pytest
import yaml

from make_box_site import make_box_site
from pcd_to_grid import main

RES = 0.05
BAND = ["--z-min", "0.10", "--z-max", "0.60"]


def _read_pgm(path):
    data = open(path, "rb").read()
    toks, pos = [], 0
    while len(toks) < 4:
        while data[pos:pos + 1].isspace():
            pos += 1
        s = pos
        while not data[pos:pos + 1].isspace():
            pos += 1
        toks.append(data[s:pos].decode())
    pos += 1
    w, h = int(toks[1]), int(toks[2])
    assert toks[0] == "P5" and toks[3] == "255"
    return np.frombuffer(data[pos:], np.uint8).reshape(h, w)[::-1]     # grid[j, i], j from the bottom


def _cell(out, x, y):
    meta = yaml.safe_load(open(out / "map.yaml"))
    ox, oy = meta["origin"][:2]
    return _read_pgm(out / "map.pgm")[int(np.floor((y - oy) / RES)), int(np.floor((x - ox) / RES))]


def _read_box_pcd(path):
    data = open(path, "rb").read()
    body = data[data.index(b"DATA binary\n") + len(b"DATA binary\n"):]
    return np.array([struct.unpack_from("<ffff", body, i) for i in range(0, len(body), 16)])


def _write_pcd(path, pts, ascii_=False):
    pts = np.asarray(pts, np.float32)
    hdr = ("VERSION 0.7\nFIELDS x y z intensity\nSIZE 4 4 4 4\nTYPE F F F F\nCOUNT 1 1 1 1\n"
           f"WIDTH {len(pts)}\nHEIGHT 1\nVIEWPOINT 0 0 0 1 0 0 0\nPOINTS {len(pts)}\n")
    with open(path, "wb") as f:
        if ascii_:
            f.write((hdr + "DATA ascii\n").encode())
            for p in pts:
                f.write((" ".join(repr(float(v)) if np.isfinite(v) else "nan" for v in p) + "\n").encode())
        else:
            f.write((hdr + "DATA binary\n").encode())
            f.write(pts.astype("<f4").tobytes())


def _traj_csv(path, y=1.6):
    path.write_text("x,y\n" + "".join(f"{x:.2f},{y}\n" for x in np.arange(0.5, 4.2, 0.1)))
    return path


@pytest.fixture
def box(tmp_path):
    make_box_site(str(tmp_path / "box"))
    return tmp_path / "box" / "map.pcd", tmp_path


def run(args, capsys=None):
    return main([str(a) for a in args])


def test_box_walls_free_inside_unknown_outside(box):
    pcd, tmp = box
    traj = _traj_csv(tmp / "traj.csv")
    out = tmp / "out"
    assert run(["--pcd", pcd, "--out", out, *BAND, "--trajectory", traj]) == 0
    assert _cell(out, 0.0, 1.6) == 0        # wall
    assert _cell(out, 2.3, 1.6) == 254      # interior
    assert _cell(out, -0.9, 1.6) == 205     # ~1 m outside the walls
    meta = yaml.safe_load(open(out / "map.yaml"))
    img = _read_pgm(out / "map.pgm")
    assert meta["resolution"] == RES and meta["mode"] == "trinary" and meta["negate"] == 0
    assert meta["occupied_thresh"] == 0.65 and meta["free_thresh"] == 0.196
    assert set(np.unique(img)) <= {0, 205, 254}
    # origin is the grid's lower-left corner: cell (0,0) centre lies at origin + res/2
    assert meta["origin"][0] == pytest.approx(-1.0, abs=0.06) and meta["origin"][1] == pytest.approx(-1.0, abs=0.06)
    assert (meta["origin"][0] / RES) == pytest.approx(round(meta["origin"][0] / RES), abs=1e-6)


def test_reads_ascii_and_binary_pcd(box):
    pcd, tmp = box
    pts = _read_box_pcd(pcd)
    _write_pcd(tmp / "a.pcd", pts, ascii_=True)
    _write_pcd(tmp / "b.pcd", pts, ascii_=False)
    traj = _traj_csv(tmp / "traj.csv")
    for n in "ab":
        assert run(["--pcd", tmp / f"{n}.pcd", "--out", tmp / n, *BAND, "--trajectory", traj]) == 0
    assert (tmp / "a" / "map.pgm").read_bytes() == (tmp / "b" / "map.pgm").read_bytes()
    assert 0 in _read_pgm(tmp / "a" / "map.pgm")


def test_nan_points_are_dropped(box):
    pcd, tmp = box
    pts = _read_box_pcd(pcd)
    bad = np.array([[np.nan, 1.0, 0.3, 1], [1.0, np.nan, 0.3, 1], [1.0, 1.0, np.nan, 1]])
    _write_pcd(tmp / "clean.pcd", pts)
    _write_pcd(tmp / "nan.pcd", np.vstack([pts, bad]))
    _write_pcd(tmp / "nan_ascii.pcd", np.vstack([pts, bad]), ascii_=True)
    for n in ("clean", "nan", "nan_ascii"):
        assert run(["--pcd", tmp / f"{n}.pcd", "--out", tmp / n, *BAND]) == 0
    ref = (tmp / "clean" / "map.pgm").read_bytes()
    assert (tmp / "nan" / "map.pgm").read_bytes() == ref
    assert (tmp / "nan_ascii" / "map.pgm").read_bytes() == ref


def test_empty_band_is_an_error(box, capsys):
    pcd, tmp = box
    assert run(["--pcd", pcd, "--out", tmp / "out", "--z-min", "5", "--z-max", "6"]) == 2
    cap = capsys.readouterr()
    assert "5" in cap.err and "6" in cap.err and "band" in cap.err
    assert "z histogram" in cap.out
    assert not (tmp / "out" / "map.pgm").exists()


def _odom_row(x, y, recv):
    return {"recv": recv, "msg": {"header": {"timestamp": recv, "seq": 1, "frame_id": "odom", "child_frame_id": "base"},
                                  "pose": {"position": {"x": x, "y": y, "z": 0.0},
                                           "orientation": {"x": 0, "y": 0, "z": 0, "w": 1}}}}


def test_jsonl_trajectory(box, capsys):
    pcd, tmp = box
    csv = _traj_csv(tmp / "traj.csv")
    rows = [json.dumps(_odom_row(float(l.split(",")[0]), float(l.split(",")[1]), i))
            for i, l in enumerate(csv.read_text().splitlines()[1:])]
    rows.insert(2, json.dumps({"recv": 1.0, "msg": {"hello": 1}}))   # not odometry
    rows.insert(4, "{ not json")                                      # malformed
    (tmp / "lio_odom.jsonl").write_text("\n".join(rows) + "\n")
    assert run(["--pcd", pcd, "--out", tmp / "c", *BAND, "--trajectory", csv]) == 0
    capsys.readouterr()
    assert run(["--pcd", pcd, "--out", tmp / "j", *BAND, "--trajectory", tmp / "lio_odom.jsonl"]) == 0
    assert "2 skipped" in capsys.readouterr().out
    assert (tmp / "c" / "map.pgm").read_bytes() == (tmp / "j" / "map.pgm").read_bytes()


def test_trajectory_without_poses_is_an_error(box, capsys):
    pcd, tmp = box
    t = tmp / "lio_odom.jsonl"
    t.write_text(json.dumps({"recv": 1.0, "msg": {"hello": 1}}) + "\n")
    assert run(["--pcd", pcd, "--out", tmp / "o", *BAND, "--trajectory", t]) == 2
    assert "lio_odom.jsonl" in capsys.readouterr().err


def test_multiple_pcd_fragments_are_merged(box):
    pcd, tmp = box
    pts = _read_box_pcd(pcd)
    left = pts[pts[:, 0] < 2.0]
    right = pts[pts[:, 0] >= 2.0]
    _write_pcd(tmp / "l.pcd", left)
    _write_pcd(tmp / "r.pcd", right)
    traj = _traj_csv(tmp / "traj.csv")
    assert run(["--pcd", pcd, "--out", tmp / "one", *BAND, "--trajectory", traj]) == 0
    assert run(["--pcd", tmp / "l.pcd", tmp / "r.pcd", "--out", tmp / "two", *BAND, "--trajectory", traj]) == 0
    assert (tmp / "one" / "map.pgm").read_bytes() == (tmp / "two" / "map.pgm").read_bytes()


def test_isolated_cells_reported_and_dropped(box, capsys):
    pcd, tmp = box
    pts = np.vstack([_read_box_pcd(pcd), [[2.0, 1.0, 0.3, 1.0]]])
    _write_pcd(tmp / "iso.pcd", pts)
    traj = _traj_csv(tmp / "traj.csv")
    args = ["--pcd", tmp / "iso.pcd", *BAND, "--trajectory", traj]
    # the synthetic wall (float32 points every 0.05 m) has a few gaps of its own; only the lone point is ours
    assert run(["--pcd", pcd, "--out", tmp / "base", *BAND, "--trajectory", traj]) == 0
    base = int(re.search(r"isolated occupied cells: (\d+)", capsys.readouterr().out).group(1))
    assert run([*args, "--out", tmp / "keep"]) == 0
    out = capsys.readouterr().out
    assert int(re.search(r"isolated occupied cells: (\d+)", out).group(1)) == base + 1
    listed = [(float(a), float(b)) for a, b in re.findall(r"^  \((-?[\d.]+), (-?[\d.]+)\)$", out, re.M)]
    assert len([p for p in listed if abs(p[0] - 2.0) <= 0.05 and abs(p[1] - 1.0) <= 0.05]) == 1
    assert _cell(tmp / "keep", 2.0, 1.0) == 0
    assert run([*args, "--out", tmp / "drop", "--drop-isolated"]) == 0
    assert _cell(tmp / "drop", 2.0, 1.0) == 254


def test_free_bounds_clip(box):
    pcd, tmp = box
    traj = _traj_csv(tmp / "traj.csv")
    assert run(["--pcd", pcd, "--out", tmp / "full", *BAND, "--trajectory", traj]) == 0
    assert run(["--pcd", pcd, "--out", tmp / "clip", *BAND, "--trajectory", traj,
                "--free-bounds", "0", "0", "2", "3.2"]) == 0
    assert _cell(tmp / "full", 3.5, 1.6) == 254 and _cell(tmp / "clip", 3.5, 1.6) == 205
    assert _cell(tmp / "clip", 1.0, 1.6) == 254


def _jsonl(path, xy):
    path.write_text("".join(json.dumps(_odom_row(x, y, float(i))) + "\n" for i, (x, y) in enumerate(xy)))
    return path


def test_trajectory_summary_line(box, capsys):
    pcd, tmp = box
    xy = [(0.1 * i, 0.0) for i in range(11)]
    assert run(["--pcd", pcd, "--out", tmp / "o", *BAND, "--trajectory", _jsonl(tmp / "t.jsonl", xy)]) == 0
    out = capsys.readouterr().out
    assert ("trajectory: 11 poses, first (0.00, 0.00), last (1.00, 0.00), end-to-origin 1.00 m, "
            "largest step 0.10 m") in out


def test_trajectory_jump_is_exit_2(box, capsys):
    pcd, tmp = box
    xy = [(0.1 * i, 0.0) for i in range(6)] + [(0.5 + 1.2 + 0.1 * i, 0.0) for i in range(5)]   # step 5 -> 6 is 1.2 m
    t = _jsonl(tmp / "t.jsonl", xy)
    assert run(["--pcd", pcd, "--out", tmp / "o", *BAND, "--trajectory", t]) == 2
    err = capsys.readouterr().err
    assert "1.20 m" in err and "step 5" in err and "restart" in err
    assert not (tmp / "o" / "map.pgm").exists()


def _floor_pcd(tmp, pcd, z):
    gx, gy = np.meshgrid(np.arange(0.1, 4.6, 0.1), np.arange(0.1, 3.2, 0.1))
    floor = np.stack([gx.ravel(), gy.ravel(), np.full(gx.size, z), np.ones(gx.size)], axis=1)
    out = tmp / "floor.pcd"
    _write_pcd(out, np.vstack([_read_box_pcd(pcd), floor]))
    return out


def test_floor_estimate_line(box, capsys):
    pcd, tmp = box
    f = _floor_pcd(tmp, pcd, 0.03)
    assert run(["--pcd", f, "--out", tmp / "o", *BAND, "--trajectory", _traj_csv(tmp / "t.csv")]) == 0
    out = capsys.readouterr().out
    m = re.search(r"^floor estimate: z = (-?[\d.]+) m \(densest 0\.02 m bin below 0\.3 m, (\d+) points\)$", out, re.M)
    assert m and abs(float(m.group(1)) - 0.03) <= 0.01 and int(m.group(2)) >= 40 * 30
    assert "WARNING" not in out.replace("WARNING: without --trajectory", "")


def test_floor_close_to_z_min_warns(box, capsys):
    pcd, tmp = box
    f = _floor_pcd(tmp, pcd, 0.03)
    assert run(["--pcd", f, "--out", tmp / "o", "--z-min", "0.06", "--z-max", "0.60",
                "--trajectory", _traj_csv(tmp / "t.csv")]) == 0
    out = capsys.readouterr().out
    assert re.search(r"^WARNING: --z-min 0\.06 is within 0\.05 m of the floor estimate", out, re.M)


def test_no_trajectory_warns_that_unknown_is_lost(box, capsys):
    pcd, tmp = box
    assert run(["--pcd", pcd, "--out", tmp / "o", *BAND]) == 0
    assert re.search(r"^WARNING: .*every non-occupied cell becomes free", capsys.readouterr().out, re.M)


def test_drop_isolated_does_not_free_cells_outside_free_bounds(box):
    pcd, tmp = box
    pts = np.vstack([_read_box_pcd(pcd), [[2.0, 1.0, 0.3, 1.0]]])
    _write_pcd(tmp / "iso.pcd", pts)
    args = ["--pcd", tmp / "iso.pcd", *BAND, "--trajectory", _traj_csv(tmp / "traj.csv"),
            "--free-bounds", "0", "0", "1.5", "3.2", "--drop-isolated"]
    assert run([*args, "--out", tmp / "o"]) == 0
    assert _cell(tmp / "o", 2.0, 1.0) == 205          # outside the bounds: stays unknown


def _sloped_floor_pcd(tmp, pcd, a=0.03, b=0.02, c=-0.08):
    """A 1-2 deg sloped floor (as in the Hunter's test room): z = a x + b y + c, 0.05 m spacing."""
    gx, gy = np.meshgrid(np.arange(0.05, 4.6, 0.05), np.arange(0.05, 3.2, 0.05))
    z = a * gx + b * gy + c
    floor = np.stack([gx.ravel(), gy.ravel(), z.ravel(), np.ones(gx.size)], axis=1)
    out = tmp / "sloped.pcd"
    _write_pcd(out, np.vstack([_read_box_pcd(pcd), floor]))
    return out


def test_sloped_floor_enters_a_flat_band(box):
    # the far corner's floor (z ~ +0.12) is inside [0.10, 0.60]: without the plane option it becomes obstacles
    pcd, tmp = box
    f = _sloped_floor_pcd(tmp, pcd)
    assert run(["--pcd", f, "--out", tmp / "o", *BAND, "--trajectory", _traj_csv(tmp / "t.csv")]) == 0
    assert _cell(tmp / "o", 4.3, 2.9) == 0


def test_floor_plane_band_is_height_above_the_fitted_floor(box, capsys):
    pcd, tmp = box
    f = _sloped_floor_pcd(tmp, pcd)
    out = tmp / "o"
    assert run(["--pcd", f, "--out", out, *BAND, "--trajectory", _traj_csv(tmp / "t.csv"),
                "--floor-plane", "0.2", "0.2", "4.4", "3.0"]) == 0
    text = capsys.readouterr().out
    m = re.search(r"^floor plane: z = (-?[\d.]+) x \+ (-?[\d.]+) y \+ (-?[\d.]+) \(slope ([\d.]+) deg, (\d+) points\)",
                  text, re.M)
    assert m, text
    assert float(m.group(1)) == pytest.approx(0.03, abs=0.002) and float(m.group(2)) == pytest.approx(0.02, abs=0.002)
    assert float(m.group(3)) == pytest.approx(-0.08, abs=0.005) and int(m.group(5)) > 3000
    fe = re.search(r"^floor estimate: z = (-?[\d.]+) m", text, re.M)
    assert fe and abs(float(fe.group(1))) <= 0.01          # heights are now above the fitted floor
    assert _cell(out, 4.3, 2.9) != 0                        # the sloped floor is no obstacle
    assert _cell(out, 0.0, 1.6) == 0                        # walls stay
    assert _cell(out, 2.3, 1.6) == 254


def test_floor_plane_without_floor_points_is_an_error(box, capsys):
    pcd, tmp = box
    assert run(["--pcd", pcd, "--out", tmp / "o", *BAND, "--floor-plane", "10", "10", "11", "11"]) == 2
    assert "floor plane" in capsys.readouterr().err


def _with_blob(tmp, pcd, cx, cy, half=0.1):
    """A 0.2 m blob 0.1-0.6 m high (a person standing in the map) added to the box room."""
    gx, gy, gz = np.meshgrid(np.arange(cx - half, cx + half, 0.02), np.arange(cy - half, cy + half, 0.02),
                             np.arange(0.15, 0.6, 0.05))
    blob = np.stack([gx.ravel(), gy.ravel(), gz.ravel(), np.ones(gx.size)], axis=1)
    out = tmp / "blob.pcd"
    _write_pcd(out, np.vstack([_read_box_pcd(pcd), blob]))
    return out


def test_clear_box_frees_occupied_cells_inside_only(box, capsys):
    pcd, tmp = box
    f = _with_blob(tmp, pcd, 2.3, 1.0)
    traj = _traj_csv(tmp / "t.csv")
    assert run(["--pcd", f, "--out", tmp / "a", *BAND, "--trajectory", traj]) == 0
    assert _cell(tmp / "a", 2.3, 1.0) == 0                      # the blob is an obstacle
    out = tmp / "b"
    assert run(["--pcd", f, "--out", out, *BAND, "--trajectory", traj,
                "--clear-box", "2.1", "0.8", "2.5", "1.2", "--clear-box", "-0.2", "1.5", "0.1", "1.7"]) == 0
    text = capsys.readouterr().out
    assert re.search(r"^clear box \[2\.1, 0\.8, 2\.5, 1\.2\]: (\d+) occupied cells -> free$", text, re.M)
    assert re.search(r"^clear box \[-0\.2, 1\.5, 0\.1, 1\.7\]: [1-9]\d* occupied cells -> free$", text, re.M)
    assert _cell(out, 2.3, 1.0) == 254                          # cleared
    assert _cell(out, 0.0, 1.6) == 254                          # the wall inside the second box is cleared too
    assert _cell(out, 0.0, 1.0) == 0                            # the wall outside the boxes stays


def test_clear_box_outside_free_bounds_becomes_unknown(box):
    pcd, tmp = box
    out = tmp / "o"
    assert run(["--pcd", pcd, "--out", out, *BAND, "--trajectory", _traj_csv(tmp / "t.csv"),
                "--free-bounds", "0.5", "0.5", "4.0", "2.7", "--clear-box", "-0.2", "1.5", "0.1", "1.7"]) == 0
    assert _cell(out, 0.0, 1.6) == 205


def test_clear_box_frees_cells_no_ray_reaches(box):
    # a blob outside the room's walls: no ray from the trajectory reaches it, so only the clear box can make it free
    pcd, tmp = box
    f = _with_blob(tmp, pcd, -0.6, 1.6)
    out = tmp / "o"
    assert run(["--pcd", f, "--out", out, *BAND, "--trajectory", _traj_csv(tmp / "t.csv"),
                "--clear-box", "-0.75", "1.45", "-0.45", "1.75"]) == 0
    assert _cell(out, -0.6, 1.6) == 254
    assert _cell(out, -0.9, 1.6) == 205                       # beside it, still unknown


def test_clear_box_with_nothing_inside_warns(box, capsys):
    pcd, tmp = box
    assert run(["--pcd", pcd, "--out", tmp / "o", *BAND, "--trajectory", _traj_csv(tmp / "t.csv"),
                "--clear-box", "2.5", "1.0", "2.0", "1.2"]) == 0   # inverted
    assert re.search(r"^WARNING: clear box \[2\.5, 1, 2, 1\.2\] holds no occupied cell", capsys.readouterr().out, re.M)


def test_floor_plane_on_a_line_is_an_error(box, capsys):
    pcd, tmp = box
    line = np.array([[x, 1.6, 0.0, 1.0] for x in np.arange(0.5, 4.0, 0.05)])
    f = tmp / "line.pcd"
    _write_pcd(f, np.vstack([_read_box_pcd(pcd), line]))
    assert run(["--pcd", f, "--out", tmp / "o", *BAND, "--floor-plane", "0.4", "1.55", "4.1", "1.65"]) == 2
    assert "lie on a line" in capsys.readouterr().err
