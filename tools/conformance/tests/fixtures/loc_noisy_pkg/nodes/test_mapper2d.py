#!/usr/bin/env python3
"""test_mapper2d -- the test package's mapper (make_sim_map's tests, nav modules P3). Counts the scans; on dora's STOP
writes the test_map2d bundle NAV_MAP_OUT/versions/<UTC>/{map.txt, manifest.yaml} and switches NAV_MAP_OUT/current to
it (a relative symlink, renamed into place), unless TEST_MAPPER_SAVE is "0"."""
import datetime
import hashlib
import os

import yaml


def save(out, origin, scans):
    """The bundle version directory written under out (the format profile_lib/bundles.py reads)."""
    stamp = datetime.datetime.now(datetime.timezone.utc).strftime("%Y%m%dT%H%M%SZ")
    name, k = stamp, 0
    while os.path.exists(os.path.join(out, "versions", name)):
        k += 1
        name = "%s-%d" % (stamp, k)
    vdir = os.path.join(out, "versions", name)
    os.makedirs(vdir)
    data = ("origin %s\nscans %d\n" % (origin, scans)).encode()
    with open(os.path.join(vdir, "map.txt"), "wb") as f:
        f.write(data)
    manifest = {"bundle": "test_map2d", "bundle_version": 1, "created_utc": stamp,
                "files": [{"name": "map.txt", "sha256": hashlib.sha256(data).hexdigest(), "bytes": len(data)}]}
    with open(os.path.join(vdir, "manifest.yaml"), "w") as f:
        yaml.safe_dump(manifest, f, sort_keys=False)
    tmp = os.path.join(out, "current.tmp")
    if os.path.lexists(tmp):
        os.remove(tmp)
    os.symlink(os.path.join("versions", name), tmp)
    os.rename(tmp, os.path.join(out, "current"))
    return vdir


def main():
    from dora import Node
    out, origin = os.environ.get("NAV_MAP_OUT", ""), os.environ.get("MAPPER_ORIGIN", "")
    scans = 0
    for ev in Node():
        if ev["type"] == "STOP":
            break
        if ev["type"] == "INPUT" and ev["id"] == "scan":
            scans += 1
    if os.environ.get("TEST_MAPPER_SAVE", "1") != "0" and out:
        print("test_mapper2d: saved %s" % save(out, origin, scans), flush=True)
    else:
        print("test_mapper2d: not saving (TEST_MAPPER_SAVE=0)", flush=True)


if __name__ == "__main__":
    main()
