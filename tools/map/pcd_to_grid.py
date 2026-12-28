#!/usr/bin/env python3
"""pcd_to_grid -- point-cloud map + mapping trajectory -> trinary occupancy grid (map.pgm + map.yaml), no ROS.

Ported from ~/nvme/superlio/superlio_stack/superlio_map_tools/superlio_map_tools/pcd_to_pgm.py (numpy only).
Kept from the original: the PCD reader (ascii / binary), the height-band projection, the ray-traced free space
(free = cells on a ray from a trajectory position to an occupied cell within --max-range, endpoint excluded; the
rest stays unknown, when --trajectory is given), the --free-bounds clip, the floor-height histogram, and the PGM /
yaml layout.
Changed: several --pcd fragments are merged; NaN / inf points are dropped; --trajectory also takes nav_logger's lio_odom.jsonl ({"recv","msg"} rows, msg.pose.position.x/y; rows that are not
odometry or malformed are skipped and counted); isolated occupied cells (no occupied 8-neighbour) are listed
with their x,y and --drop-isolated turns them into free cells (before ray casting, so they carve no rays);
input errors exit 2 with the reason on stderr; the unused --xy-bounds crop is gone. Added: a 0.02 m floor
histogram and one `floor estimate:` line (and a WARNING when --z-min is within 0.05 m of it); with --trajectory a
summary line (poses, first / last, end-to-origin distance, largest step) and exit 2 on a step > 0.5 m between
consecutive poses (a super_lio restart or a jump). Without --trajectory every non-occupied cell is free, as in the
original (a WARNING says so: unknown-is-lethal protection is lost). --floor-plane fits the floor plane inside the
given bounds and makes every height relative to it, for a sloped floor (Hunter SE room, 1-2 deg).

Output: occupied 0, free 254, unknown 205; yaml mode trinary, negate 0, occupied_thresh 0.65, free_thresh 0.196,
origin = lower-left corner of the grid (nav_costmap::loadMapYaml reads PGM row r as grid row h-1-r).
Usage: python3 tools/map/pcd_to_grid.py --pcd F [F ...] --out DIR --z-min Z --z-max Z [--res 0.05]
       [--trajectory T] [--max-range 8.0] [--free-bounds XMIN YMIN XMAX YMAX] [--drop-isolated]
       [--floor-plane XMIN YMIN XMAX YMAX] [--clear-box XMIN YMIN XMAX YMAX ...]
Exit codes: 0 ok, 2 input error."""
import argparse
import json
import sys
from pathlib import Path

import numpy as np

_NP = {("F", 4): "<f4", ("F", 8): "<f8", ("U", 1): "u1", ("U", 2): "<u2", ("U", 4): "<u4",
       ("I", 1): "i1", ("I", 2): "<i2", ("I", 4): "<i4"}


class InputError(Exception):
    pass


def read_pcd_xyz(path):
    """(N, 3) float array of the finite points of one .pcd (ascii or binary)."""
    try:
        f = open(path, "rb")
    except OSError as e:
        raise InputError(f"cannot read {path}: {e.strerror}")
    with f:
        hdr = {}
        while True:
            line = f.readline()
            if not line:
                raise InputError(f"{path}: no DATA line, not a .pcd")
            parts = line.decode("ascii", "replace").split()
            if not parts or parts[0].startswith("#"):
                continue
            hdr[parts[0].upper()] = parts[1:]
            if parts[0].upper() == "DATA":
                break
        try:
            fields = hdr["FIELDS"]
            counts = [int(c) for c in hdr.get("COUNT", ["1"] * len(fields))]
            n = int(hdr["POINTS"][0])
            kind = hdr["DATA"][0].lower()
            if not {"x", "y", "z"} <= set(fields):
                raise InputError(f"{path}: FIELDS {' '.join(fields)} has no x y z")
            if kind == "ascii":
                cols = np.loadtxt(f, ndmin=2) if n else np.zeros((0, sum(counts)))
                idx, k = {}, 0
                for name, c in zip(fields, counts):
                    idx[name] = k
                    k += c
                pts = cols[:, [idx["x"], idx["y"], idx["z"]]].astype(float)
            elif kind == "binary":
                dt = np.dtype([(name, _NP[(t, int(s))]) if c == 1 else (name, _NP[(t, int(s))], (c,))
                               for name, t, s, c in zip(fields, hdr["TYPE"], hdr["SIZE"], counts)])
                buf = f.read(n * dt.itemsize)
                if len(buf) < n * dt.itemsize:
                    raise InputError(f"{path}: truncated ({len(buf)} of {n * dt.itemsize} bytes)")
                a = np.frombuffer(buf, dt, n)
                pts = np.stack([a["x"], a["y"], a["z"]], axis=1).astype(float)
            else:
                raise InputError(f"{path}: DATA {kind} not supported (binary or ascii)")
        except (KeyError, ValueError, IndexError) as e:
            raise InputError(f"{path}: bad .pcd ({e})")
    return pts[np.isfinite(pts).all(axis=1)]


def project(points, z_min, z_max, res=0.05, pad=1.0, *, max_cells=None):
    """Occupied = any point with z_min <= z <= z_max in the cell. Returns (occ[h, w] with row 0 = lowest y, (ox, oy))."""
    band = points[(points[:, 2] >= z_min) & (points[:, 2] <= z_max)]
    if len(band) == 0:
        raise InputError(f"no points in the height band {z_min} <= z <= {z_max} (see the z histogram above)")
    x_min, y_min = band[:, 0].min(), band[:, 1].min()
    x_max, y_max = band[:, 0].max(), band[:, 1].max()
    ox = float(np.floor((x_min - pad) / res) * res)
    oy = float(np.floor((y_min - pad) / res) * res)
    w = int(np.ceil((x_max + pad - ox) / res)) + 1
    h = int(np.ceil((y_max + pad - oy) / res)) + 1
    if max_cells is not None and (w * h > max_cells or max(w, h) > 65536):
        raise InputError("projected map exceeds planner dimensions")
    occ = np.zeros((h, w), bool)
    cols = np.floor((band[:, 0] - ox) / res + 1e-9).astype(int)
    rows = np.floor((band[:, 1] - oy) / res + 1e-9).astype(int)
    occ[rows, cols] = True
    return occ, (ox, oy)


def read_trajectory(path):
    """Sensor positions (N, 2) in the map frame from an x,y csv (header line / bad lines skipped) or a nav_logger
    lio_odom.jsonl. Returns (positions, skipped_rows)."""
    try:
        text = Path(path).read_text()
    except OSError as e:
        raise InputError(f"cannot read trajectory {path}: {e.strerror}")
    rows, skipped = [], 0
    lines = [l for l in text.splitlines() if l.strip()]
    if lines and lines[0].lstrip().startswith("{"):
        for line in lines:
            try:
                p = json.loads(line)["msg"]["pose"]["position"]
                x, y = float(p["x"]), float(p["y"])
                if not (np.isfinite(x) and np.isfinite(y)):
                    raise ValueError
            except (ValueError, KeyError, TypeError):
                skipped += 1
                continue
            rows.append([x, y])
    else:
        for i, line in enumerate(lines):
            try:
                x, y = (float(v) for v in line.split(",")[:2])
            except ValueError:
                if i:                      # the first line may be a header
                    skipped += 1
                continue
            rows.append([x, y])
    if not rows:
        raise InputError(f"trajectory {path} has no pose rows ({skipped} rows skipped)")
    return np.array(rows, float), skipped


MAX_STEP_M = 0.5          # largest believable distance between consecutive odometry poses
FLOOR_BINS = np.linspace(-0.3, 0.3, 31)   # 0.02 m
FLOOR_WARN_M = 0.05


def trajectory_summary(traj, skipped, path):
    """One summary line; InputError on a step > MAX_STEP_M between consecutive poses (a restart or a jump)."""
    steps = np.hypot(*np.diff(traj, axis=0).T) if len(traj) > 1 else np.zeros(0)
    if len(steps) and steps.max() > MAX_STEP_M:
        i = int(steps.argmax())
        raise InputError(f"trajectory {path}: step {i} (pose {i} -> {i + 1}) is {steps[i]:.2f} m, more than "
                         f"{MAX_STEP_M} m between consecutive poses: super_lio restarted or the odometry jumped; "
                         f"the map and the trajectory are not one frame, redo the mapping run")
    return (f"trajectory: {len(traj)} poses, first ({traj[0][0]:.2f}, {traj[0][1]:.2f}), "
            f"last ({traj[-1][0]:.2f}, {traj[-1][1]:.2f}), end-to-origin {float(np.hypot(*traj[-1])):.2f} m, "
            f"largest step {float(steps.max()) if len(steps) else 0.0:.2f} m, {skipped} skipped")


def free_from_rays(occ, origin_xy, res, sensor_xy, max_range=8.0):
    """free = cells a ray from some sensor position to an occupied cell within max_range passes through, endpoints
    excluded. Everything else stays unknown, so a planner with unknown_is_lethal cannot route into unseen space."""
    h, w = occ.shape
    free = np.zeros_like(occ, bool)
    oy, ox = np.nonzero(occ)
    tx = origin_xy[0] + (ox + 0.5) * res
    ty = origin_xy[1] + (oy + 0.5) * res
    for sx, sy in sensor_xy:
        d = np.hypot(tx - sx, ty - sy)
        keep = (d <= max_range) & (d > res)
        if not keep.any():
            continue
        ex, ey, dk = tx[keep], ty[keep], d[keep]
        n = int(np.ceil(dk.max() / (res * 0.5))) + 1
        f = np.linspace(0.0, 1.0, n)[None, :] * np.maximum(0.0, 1.0 - res / dk)[:, None]   # stop short of the hit
        px = sx + (ex - sx)[:, None] * f
        py = sy + (ey - sy)[:, None] * f
        c = np.floor((px - origin_xy[0]) / res).astype(int).ravel()
        r = np.floor((py - origin_xy[1]) / res).astype(int).ravel()
        ok = (c >= 0) & (c < w) & (r >= 0) & (r < h)
        free[r[ok], c[ok]] = True
    return free & ~occ


def clip_free(free, origin_xy, res, bounds):
    """Keep free cells only inside bounds = (xmin, ymin, xmax, ymax) in map metres; outside becomes unknown."""
    h, w = free.shape
    xs = origin_xy[0] + (np.arange(w) + 0.5) * res
    ys = origin_xy[1] + (np.arange(h) + 0.5) * res
    inside = ((ys[:, None] >= bounds[1]) & (ys[:, None] <= bounds[3]) &
              (xs[None, :] >= bounds[0]) & (xs[None, :] <= bounds[2]))
    return free & inside


def isolated_cells(occ):
    """Boolean mask of occupied cells with no occupied cell in their 8-neighbourhood."""
    p = np.pad(occ, 1)
    h, w = occ.shape
    n = sum(p[1 + dr:1 + dr + h, 1 + dc:1 + dc + w].astype(int)
            for dr in (-1, 0, 1) for dc in (-1, 0, 1) if dr or dc)
    return occ & (n == 0)


def write_map(out_dir, occ, origin_xy, res, free=None):
    """free None: every non-occupied cell is free. free given: occupied 0, free 254, unknown 205 (trinary)."""
    out = Path(out_dir)
    out.mkdir(parents=True, exist_ok=True)
    if free is None:
        img = np.where(occ[::-1], 0, 254).astype(np.uint8)     # row 0 of the image = highest y
    else:
        img = np.where(occ, 0, np.where(free, 254, 205))[::-1].astype(np.uint8)
    h, w = img.shape
    pgm = out / "map.pgm"
    pgm.write_bytes(f"P5\n{w} {h}\n255\n".encode() + img.tobytes())
    yml = out / "map.yaml"
    yml.write_text(f"image: map.pgm\nmode: trinary\nresolution: {res}\n"
                   f"origin: [{origin_xy[0]}, {origin_xy[1]}, 0.0]\n"
                   "negate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.196\n")
    return pgm, yml


def fit_floor_plane(pts, bounds, iters=4, keep_m=0.03):
    """Least-squares plane z = a x + b y + c through the floor inside bounds (XMIN YMIN XMAX YMAX): start from the
    points within 0.15 m of the densest 0.02 m z bin in [-0.3, 0.3], then refit on the points within keep_m of the
    plane. The plane is applied to every point, also outside the bounds (a planar floor). Raises InputError when the
    floor points do not span a plane (fewer than 3, or all on one line). Returns (a, b, c, n_points)."""
    x0, y0, x1, y1 = bounds
    inb = (pts[:, 0] >= x0) & (pts[:, 0] <= x1) & (pts[:, 1] >= y0) & (pts[:, 1] <= y1)
    low = inb & (np.abs(pts[:, 2]) <= 0.3)
    hist, edges = np.histogram(pts[low, 2], bins=FLOOR_BINS)
    if not low.any() or hist.max() == 0:
        raise InputError(f"floor plane: no points with -0.3 <= z <= 0.3 inside {bounds}")
    k = int(hist.argmax())
    m = low & (np.abs(pts[:, 2] - (edges[k] + edges[k + 1]) / 2) <= 0.15)
    coef = None
    for _ in range(iters):
        if m.sum() < 3:
            raise InputError(f"floor plane: too few floor points inside {bounds}")
        A = np.c_[pts[m, 0], pts[m, 1], np.ones(m.sum())]
        coef, _, rank, _ = np.linalg.lstsq(A, pts[m, 2], rcond=None)
        if rank < 3:
            raise InputError(f"floor plane: the floor points inside {bounds} lie on a line; widen the bounds")
        m = low & (np.abs(pts[:, 2] - _xy1(pts) @ coef) <= keep_m)
    return float(coef[0]), float(coef[1]), float(coef[2]), int(m.sum())


def _xy1(pts):
    return np.c_[pts[:, 0], pts[:, 1], np.ones(len(pts))]


def _run(a):
    pts = np.vstack([read_pcd_xyz(p) for p in a.pcd])
    if len(pts) == 0:
        raise InputError("no finite points in " + " ".join(a.pcd))
    if a.floor_plane:
        fa, fb, fc, n = fit_floor_plane(pts, a.floor_plane)
        slope = np.degrees(np.arctan(np.hypot(fa, fb)))
        print(f"floor plane: z = {fa:.4f} x + {fb:.4f} y + {fc:.3f} (slope {slope:.2f} deg, {n} points); "
              "heights below are above this plane")
        pts = pts.copy()
        pts[:, 2] -= _xy1(pts) @ np.array([fa, fb, fc])
    hist, edges = np.histogram(pts[:, 2], bins=np.arange(np.floor(pts[:, 2].min()), pts[:, 2].max() + 0.2, 0.1))
    print("z histogram (0.1 m bins; the floor is the densest low bin):")
    for c, e in zip(hist, edges):
        if c:
            print(f"  {e:6.2f} {c}")
    hist2, edges2 = np.histogram(pts[:, 2], bins=FLOOR_BINS)
    print("fine z histogram (0.02 m bins, -0.30 .. 0.30):")
    for c, e in zip(hist2, edges2):
        if c:
            print(f"  {e:6.2f} {c}")
    floor_z = None
    if hist2.max() > 0:
        k = int(hist2.argmax())
        floor_z = float((edges2[k] + edges2[k + 1]) / 2)
        print(f"floor estimate: z = {floor_z:.2f} m (densest 0.02 m bin below 0.3 m, {int(hist2[k])} points)")
        if abs(a.z_min - floor_z) <= FLOOR_WARN_M:
            print(f"WARNING: --z-min {a.z_min} is within {FLOOR_WARN_M} m of the floor estimate {floor_z:.2f} m: "
                  "floor points may enter the band and show up as speckle obstacles")
    else:
        print("floor estimate: none (no points with -0.3 <= z <= 0.3)")
    occ, origin = project(pts, a.z_min, a.z_max, a.res, a.pad)
    iso = isolated_cells(occ)
    rr, cc = np.nonzero(iso)
    print(f"isolated occupied cells: {len(rr)}")
    for r, c in zip(rr, cc):
        print(f"  ({origin[0] + (c + 0.5) * a.res:.2f}, {origin[1] + (r + 0.5) * a.res:.2f})")
    if a.drop_isolated:
        occ = occ & ~iso
    cleared = np.zeros_like(occ)
    for b in a.clear_box or []:
        m = clip_free(occ, origin, a.res, b)            # occupied cells inside the box
        print(f"clear box [{b[0]:g}, {b[1]:g}, {b[2]:g}, {b[3]:g}]: {int(m.sum())} occupied cells -> free")
        if not m.any():
            print(f"WARNING: clear box [{b[0]:g}, {b[1]:g}, {b[2]:g}, {b[3]:g}] holds no occupied cell "
                  "(outside the grid, inverted, or nothing there)")
        cleared |= m
    occ = occ & ~cleared
    free = None
    if a.trajectory:
        traj, skipped = read_trajectory(a.trajectory)
        print(trajectory_summary(traj, skipped, a.trajectory))
        free = free_from_rays(occ, origin, a.res, traj, a.max_range)
        if a.free_bounds:
            free = clip_free(free, origin, a.res, a.free_bounds)
        if a.drop_isolated:
            free |= iso & (clip_free(iso, origin, a.res, a.free_bounds) if a.free_bounds else True)
        free |= clip_free(cleared, origin, a.res, a.free_bounds) if a.free_bounds else cleared
        print(f"ray-traced free cells: {free.sum()} (unknown: {occ.size - free.sum() - occ.sum()})")
    if free is None:
        print("WARNING: without --trajectory every non-occupied cell becomes free (also the pad outside the walls): "
              "the unknown-space protection is lost; pass the mapping run's lio_odom.jsonl")
    pgm, yml = write_map(a.out, occ, origin, a.res, free=free)
    n_free = int(free.sum()) if free is not None else int(occ.size - occ.sum())
    print(f"{len(pts)} points; band [{a.z_min}, {a.z_max}] -> {occ.sum()} occupied, {n_free} free, "
          f"{occ.size - occ.sum() - n_free} unknown of {occ.size} cells; origin {origin}; wrote {pgm} {yml}")


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--pcd", nargs="+", required=True, help="one or more .pcd fragments, merged")
    ap.add_argument("--out", required=True)
    ap.add_argument("--z-min", type=float, required=True, help="map-frame metres (height above the plane with --floor-plane)")
    ap.add_argument("--z-max", type=float, required=True, help="map-frame metres (height above the plane with --floor-plane)")
    ap.add_argument("--res", type=float, default=0.05)
    ap.add_argument("--pad", type=float, default=1.0)
    ap.add_argument("--trajectory", default=None,
                    help="x,y csv or nav_logger lio_odom.jsonl of sensor positions (map frame); only ray-traced "
                         "cells become free, the rest unknown (default: every non-occupied cell is free)")
    ap.add_argument("--max-range", type=float, default=8.0)
    ap.add_argument("--free-bounds", type=float, nargs=4, default=None, metavar=("XMIN", "YMIN", "XMAX", "YMAX"),
                    help="with --trajectory: free only inside these map-frame bounds")
    ap.add_argument("--drop-isolated", action="store_true", help="turn isolated occupied cells into free cells")
    ap.add_argument("--floor-plane", type=float, nargs=4, default=None, metavar=("XMIN", "YMIN", "XMAX", "YMAX"),
                    help="fit the floor plane inside these map-frame bounds and take every z (the band, the "
                         "histograms) as height above it -- for a sloped floor")
    ap.add_argument("--clear-box", type=float, nargs=4, action="append", default=None,
                    metavar=("XMIN", "YMIN", "XMAX", "YMAX"),
                    help="repeatable: occupied cells inside become free (a person recorded in the map); like "
                         "--drop-isolated, before ray casting; with --trajectory --free-bounds, only inside the bounds")
    try:
        a = ap.parse_args(argv)
    except SystemExit as e:
        return 2 if e.code else 0
    try:
        _run(a)
    except InputError as e:
        print(f"pcd_to_grid: error: {e}", file=sys.stderr)
        return 2
    return 0


if __name__ == "__main__":
    sys.exit(main())
