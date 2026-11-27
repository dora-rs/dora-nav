#!/usr/bin/env python3
"""Generate the synthetic box site: a rectangular room with walls, as an occupancy grid (map.pgm + map.yaml) and a
wall point cloud (map.pcd). Usage: python3 tools/profile/make_box_site.py <out_dir>

The free area is x in [0, inner_x], y in [0, inner_y]; the walls are the `wall` band around it; the `border` band
outside the walls is unknown. The grid origin is (-(wall+border), -(wall+border)); PGM row 0 is the top (largest y),
as ROS map_server writes it and nav_costmap reads it. Cell classes are decided by integer cell index (cell centres
fall mid-cell, never on a boundary)."""
import os
import struct
import sys

import numpy as np


def make_box_site(out_dir, inner_x=4.6, inner_y=3.2, wall=0.10, border=0.25, res=0.05):
    os.makedirs(out_dir, exist_ok=True)
    nb = round(border / res)                       # unknown cells per side
    nw = round(wall / res)                         # wall cells per side
    nx, ny = round(inner_x / res), round(inner_y / res)
    margin = nb + nw
    w, h = nx + 2 * margin, ny + 2 * margin
    grid = np.full((h, w), 205, np.uint8)          # grid[j, i], j = y index from the bottom
    grid[nb:h - nb, nb:w - nb] = 0
    grid[margin:h - margin, margin:w - margin] = 254
    with open(os.path.join(out_dir, "map.pgm"), "wb") as f:
        f.write(b"P5\n%d %d\n255\n" % (w, h))
        f.write(np.ascontiguousarray(grid[::-1]).tobytes())   # row 0 = top = largest y
    org = -(wall + border)
    with open(os.path.join(out_dir, "map.yaml"), "w") as f:
        f.write("image: map.pgm\nresolution: %g\norigin: [%.6g, %.6g, 0.0]\nnegate: 0\n"
                "occupied_thresh: 0.65\nfree_thresh: 0.196\nmode: trinary\n" % (res, org, org))

    # wall surface (the inner face of the walls), a point every `res`, layers z = 0.1 .. 1.0
    xs = np.arange(nx + 1) * res
    ys = np.arange(ny + 1) * res
    xy = {(round(float(x), 6), 0.0) for x in xs} | {(round(float(x), 6), round(ny * res, 6)) for x in xs}
    xy |= {(0.0, round(float(y), 6)) for y in ys} | {(round(nx * res, 6), round(float(y), 6)) for y in ys}
    pts = [(x, y, round(0.1 * k, 6), 100.0) for x, y in sorted(xy) for k in range(1, 11)]
    with open(os.path.join(out_dir, "map.pcd"), "wb") as f:
        f.write(("# .PCD v0.7 - Point Cloud Data file format\nVERSION 0.7\nFIELDS x y z intensity\n"
                 "SIZE 4 4 4 4\nTYPE F F F F\nCOUNT 1 1 1 1\nWIDTH %d\nHEIGHT 1\nVIEWPOINT 0 0 0 1 0 0 0\n"
                 "POINTS %d\nDATA binary\n" % (len(pts), len(pts))).encode())
        for p in pts:
            f.write(struct.pack("<ffff", *p))


if __name__ == "__main__":
    if len(sys.argv) != 2:
        sys.exit("usage: make_box_site.py <out_dir>")
    make_box_site(os.path.expanduser(sys.argv[1]))
