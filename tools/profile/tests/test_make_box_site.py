"""The synthetic 3.2 x 4.6 m box site generator (Hunter SE plan 2, Task 8). Maps are written to tmp_path; the grid is
read back the way nav_costmap's occupancy_grid.cpp reads it (PGM row r -> grid row h-1-r, cell centre = origin + (c+.5)*res)."""
import os
import struct

import yaml

from make_box_site import make_box_site
from profile_lib.schema import load_site

REPO = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", "..", ".."))
SITE = os.path.join(REPO, "sites", "sim_box_3p2x4p6", "site.yaml")


def _read_pgm(path):
    with open(path, "rb") as f:
        data = f.read()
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
    px = data[pos:]
    assert len(px) == w * h
    return w, h, px


def _cell_at(path, x, y, origin=-0.35, res=0.05):
    """The pixel value at map (x, y), loaded as the planner does (grid row j = h-1-r)."""
    w, h, px = _read_pgm(path)
    c, j = int((x - origin) // res), int((y - origin) // res)
    return px[(h - 1 - j) * w + c]


def test_pgm_header_and_cells(tmp_path):
    make_box_site(str(tmp_path))
    p = str(tmp_path / "map.pgm")
    w, h, _ = _read_pgm(p)
    assert (w, h) == (106, 78)
    assert _cell_at(p, 2.3, 1.6) == 254
    assert _cell_at(p, 0.025, 0.025) == 254            # first free cell, inner corner
    assert _cell_at(p, 4.575, 3.175) == 254            # last free cell
    assert _cell_at(p, -0.025, 1.6) == 0 and _cell_at(p, -0.075, 1.6) == 0   # west wall
    assert _cell_at(p, 4.625, 1.6) == 0 and _cell_at(p, 4.675, 1.6) == 0     # east wall
    assert _cell_at(p, 2.3, -0.075) == 0 and _cell_at(p, 2.3, 3.275) == 0    # south / north wall
    assert _cell_at(p, -0.125, 1.6) == 205 and _cell_at(p, 4.725, 1.6) == 205
    assert _cell_at(p, -0.325, -0.325) == 205 and _cell_at(p, 4.925, 3.525) == 205
    # row order: row 0 is the top (largest y): top-left pixel is outside the walls, a pixel in row 1.. is not free
    _, _, px = _read_pgm(p)
    assert px[0] == 205
    assert px[5 * 106 + 53] == 0                    # pixel row 5 = grid row 72 = y 3.275, the north wall


def test_yaml_origin(tmp_path):
    make_box_site(str(tmp_path))
    m = yaml.safe_load(open(tmp_path / "map.yaml"))
    assert m["image"] == "map.pgm"
    assert m["resolution"] == 0.05
    assert [round(v, 9) for v in m["origin"]] == [-0.35, -0.35, 0.0]
    assert m["negate"] == 0 and m["occupied_thresh"] == 0.65 and m["free_thresh"] == 0.196
    assert m["mode"] == "trinary"


def test_pcd_points_on_walls(tmp_path):
    make_box_site(str(tmp_path))
    raw = open(tmp_path / "map.pcd", "rb").read()
    head, _, body = raw.partition(b"DATA binary\n")
    lines = head.decode().splitlines()
    assert lines[0].startswith("# .PCD v0.7") and "FIELDS x y z intensity" in lines
    n = int([l for l in lines if l.startswith("POINTS")][0].split()[1])
    assert len(body) == 16 * n and n > 0
    for x, y, z, _i in struct.iter_unpack("<ffff", body):
        d = min(abs(x), abs(x - 4.6), abs(y), abs(y - 3.2))
        assert d <= 0.06
        assert -0.06 <= x <= 4.66 and -0.06 <= y <= 3.26
        assert 0.1 - 1e-6 <= z <= 1.0 + 1e-6


def test_site_loads():
    s = load_site(SITE)
    assert [g["id"] for g in s["test_goals"]] == ["A", "B", "C", "D"]
    assert s["start_pose"]["x"] == 1.0 and s["start_pose"]["y"] == 1.6
    assert s["map"]["pcd"].endswith("sim_box_3p2x4p6/map.pcd")


def test_committed_maps_are_the_generators_output(tmp_path):
    """The site's maps are committed (so the site works from any checkout) and must stay exactly what
    make_box_site.py writes: regenerate and compare byte for byte."""
    import filecmp
    import subprocess
    import sys
    gen = os.path.join(REPO, "tools", "profile", "make_box_site.py")
    subprocess.run([sys.executable, gen, str(tmp_path)], check=True, cwd=REPO, stdout=subprocess.PIPE)
    site_dir = os.path.dirname(SITE)
    for f in ("map.pcd", "map.pgm", "map.yaml"):
        assert filecmp.cmp(str(tmp_path / f), os.path.join(site_dir, f), shallow=False), f
    s = load_site(SITE)
    assert s["map"]["pcd"] == os.path.join(site_dir, "map.pcd") and os.path.isfile(s["map"]["grid_yaml"])
