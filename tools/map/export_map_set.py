"""Publish one offline A* map set from a finalized map-frame PCD and optimized keyframes."""

import argparse
import csv
import json
from pathlib import Path
import shutil
import tempfile

import numpy as np

from pcd_to_grid import InputError, project, read_pcd_xyz, write_map


def keyframes(path):
    rows = []
    stamp = 0
    with path.open(newline="") as f:
        reader = csv.reader(f)
        if next(reader, []) != ["x", "y", "stamp_ns"]:
            raise InputError("expected x,y,stamp_ns in map coordinates")
        for x, y, ns in reader:
            xy = (float(x), float(y))
            if not np.isfinite(xy).all() or not stamp < int(ns) < 2**63:
                raise InputError("invalid keyframe or non-increasing source time")
            stamp = int(ns)
            rows.append(xy)
    if not rows:
        raise InputError("no keyframes")
    return rows, stamp


def visible_free(occ, origin, res, poses, radius):
    """March from each sensor towards nearby hits, stopping at the first occupied cell.

    The PCD is aggregated. Never extrapolate free space from missing returns.
    Batch the rays to bound scratch storage independently of map size.
    """
    free = np.zeros_like(occ)
    h, w = occ.shape
    reach = int(np.ceil(radius / res))
    for xy in poses:
        x, y = (np.array(xy) - origin) / res
        if not (0 <= x < w and 0 <= y < h) or occ[int(y), int(x)]:
            continue
        x0, y0 = max(0, int(x)-reach), max(0, int(y)-reach)
        rows, cols = np.nonzero(occ[y0:int(y)+reach+1, x0:int(x)+reach+1])
        dx, dy = cols + x0 + 0.5 - x, rows + y0 + 0.5 - y
        distance = np.hypot(dx, dy)
        hits = np.flatnonzero(distance <= radius / res)
        for start in range(0, len(hits), 256):
            idx = hits[start:start+256]
            steps = int(np.ceil(2 * distance[idx].max()))
            t = np.linspace(0, 1, steps + 1)
            c = (x + dx[idx, None] * t).astype(int)
            r = (y + dy[idx, None] * t).astype(int)
            # Each half-cell step can cross both a row and a column. Check
            # both side cells so a diagonal step cannot slip past a corner.
            blocked = occ[r, c]
            blocked[:, 1:] |= occ[r[:, :-1], c[:, 1:]] | occ[r[:, 1:], c[:, :-1]]
            clear = ~np.logical_or.accumulate(blocked, axis=1)
            free[r[clear], c[clear]] = True
    if not free.any():
        raise InputError("no visible free cells from the supplied keyframes")
    return free


def export(args):
    if not (0.001 <= args.res <= 10 and 0 < args.max_range / args.res <= 4096
            and np.isfinite([args.z_min, args.z_max]).all() and args.z_min < args.z_max):
        raise InputError("invalid height band, range or resolution")
    if args.out.exists() or args.out.is_symlink():
        raise InputError("choose a new output directory")
    if not args.source.strip() or len(args.source) > 128:
        raise InputError("expected a backend name")
    if args.pcd.stat().st_size > 512 << 20:
        raise InputError("map.pcd exceeds planner file limit")
    poses, stamp = keyframes(args.keyframes or Path(str(args.pcd) + ".keyframes.csv"))
    args.out.parent.mkdir(parents=True, exist_ok=True)
    with tempfile.TemporaryDirectory(dir=args.out.parent) as tmp:
        site = Path(tmp) / "site"
        site.mkdir()
        cloud = site / "map.pcd"
        shutil.copyfile(args.pcd, cloud)
        header = {}
        with cloud.open("rb") as f:
            for _ in range(64):
                raw = f.readline(4096)
                if not raw.endswith(b"\n"):
                    raise InputError("truncated or overlong PCD header")
                line = raw.decode("ascii").split()
                if line and not line[0].startswith("#"):
                    if line[0] in header:
                        raise InputError("duplicate PCD header")
                    header[line[0]] = line[1:]
                    if line[0] == "DATA":
                        break
            offset = f.tell()
        count = int(header["POINTS"][0])
        fields = header["FIELDS"]
        counts = list(map(int, header.get("COUNT", ["1"] * len(fields))))
        sizes = list(map(int, header["SIZE"]))
        if not (float(header["VERSION"][0]) == 0.7 and header["FIELDS"][:3] == ["x", "y", "z"]
                and len(fields) == len(set(fields)) == len(counts) == len(sizes) == len(header["TYPE"])
                and counts[:3] == [1, 1, 1] and min(counts) >= 1 and min(sizes) >= 1
                and header["TYPE"][:3] == ["F"] * 3 and header["SIZE"][:3] == ["4"] * 3
                and header["DATA"] in (["binary"], ["ascii"]) and 0 < count <= 50_000_000
                and int(header["HEIGHT"][0]) > 0 and int(header["WIDTH"][0]) * int(header["HEIGHT"][0]) == count):
            raise InputError("expected PCD 0.7 with float32 XYZ")
        if header["DATA"] == ["binary"]:
            stride = sum(n * size for n, size in zip(counts, sizes))
            if cloud.stat().st_size - offset != count * stride:
                raise InputError("inconsistent binary PCD payload length")
        xyz = read_pcd_xyz(cloud)
        if len(xyz) != count or np.max(np.abs(xyz[:, :2])) > 999_990:
            raise InputError("invalid PCD coordinates or point count")
        occ, origin = project(xyz, args.z_min, args.z_max, args.res, max_cells=4_194_304)
        free = visible_free(occ, origin, args.res, poses, args.max_range)
        write_map(site, occ, origin, args.res, free)
        manifest = dict(source=args.source, frame_id="map", stamp_ns=stamp, keyframes=len(poses))
        manifest.update({name: name for name in ("map.pcd", "map.pgm", "map.yaml")})
        (site / "map_set.yml").write_text(json.dumps(manifest, indent=2) + "\n")
        site.rename(args.out)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--pcd", type=Path, required=True)
    parser.add_argument("--keyframes", type=Path, help="default is PCD filename plus .keyframes.csv")
    parser.add_argument("--source", required=True)
    parser.add_argument("--out", type=Path, required=True)
    parser.add_argument("--z-min", type=float, required=True)
    parser.add_argument("--z-max", type=float, required=True)
    parser.add_argument("--res", type=float, default=.05)
    parser.add_argument("--max-range", type=float, default=8.)
    try:
        export(parser.parse_args())
    except (InputError, OSError, KeyError, IndexError, ValueError, OverflowError, csv.Error) as err:
        parser.error(str(err))


if __name__ == "__main__":
    main()
