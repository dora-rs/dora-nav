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
