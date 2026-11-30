"""Port type registry (types/types.yaml; profile_lib/types.py; spec section 7)."""
import copy
import os

import pytest
import yaml

from profile_lib.schema import ProfileError
from profile_lib.types import CLOCKS, TYPE_NAME_RE, load_types, type_accepts

REPO = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", "..", ".."))


def good_entry():
    return {"name": "demo.x/v1", "encoding": "binary", "clock": "mono", "frame": None, "doc": "docs/x.md",
            "summary": "demo", "stamp": {"binary_f64_at": 0},
            "layout": [{"name": "stamp", "type": "f64"}, {"name": "n", "type": "u32"},
                       {"name": "v", "type": "f32", "count": "n"}]}


def write_root(tmp_path, entries, sub="root"):
    root = tmp_path / sub
    (root / "types").mkdir(parents=True)
    (root / "types" / "types.yaml").write_text(yaml.safe_dump({"types": entries}))
    return str(root)


def test_registry_loads_and_has_the_spec_types():
    t = load_types([REPO])
    for name in ("pose.map_base/v1", "pose.map_odom/v1", "loc.trust/v1", "loc.state/v1", "odom.wheel/v1",
                 "odom.wheel/v2", "odom.lio/v1", "scan.sensor/v1", "scan.base/v1", "cloud.MID360/v1",
                 "cloud.XYZITRR/v1", "cloud.XYZI/v1", "imu/v1", "goal/v1", "goal_status/v1", "path/v1",
                 "grid.costmap/v1", "cmd_vel/v1", "chassis.state/v1", "gate.state/v1", "gate.cancel/v1", "arm/v1",
                 "estop/v1", "cancel_request/v1", "initialpose/v1"):
        assert name in t, name
    assert t["odom.wheel/v1"]["clock"] == "proc" and t["odom.wheel/v2"]["stamp"] == {"json": "header.stamp_mono"}
    assert [f["name"] for f in t["scan.sensor/v1"]["layout"]] == [
        "stamp", "scan_time", "angle_min", "angle_increment", "time_increment", "range_min", "range_max", "n", "ranges"]
    assert t["scan.sensor/v1"]["stamp"] == {"binary_f64_at": 0}
    assert "negative" in t["scan.sensor/v1"]["summary"]            # decision 5
    assert [f["name"] for f in t["scan.base/v1"]["layout"]] == [
        "stamp", "angle_min", "angle_increment", "range_min", "range_max", "n", "ranges"]
    assert t["grid.costmap/v1"]["layout"][-1] == {"name": "cells", "type": "u8", "count": "width*height"}
    assert t["chassis.state/v1"]["clock"] == "wall"
    assert all(t[n]["clock"] == "none" for n in ("gate.state/v1", "gate.cancel/v1", "arm/v1", "estop/v1"))


def test_every_registered_entry_is_consistent():
    for name, e in load_types([REPO]).items():
        assert TYPE_NAME_RE.match(name) and e["name"] == name and e["clock"] in CLOCKS
        assert os.path.exists(os.path.join(REPO, e["doc"])), (name, e["doc"])
        if e["clock"] == "mono":
            assert "stamp" in e, name


def test_accepts_is_exact_no_wildcards():
    assert type_accepts("cloud.XYZI/v1", ["cloud.MID360/v1", "cloud.XYZITRR/v1"]) is False
    assert type_accepts("cloud.MID360/v1", ["cloud.MID360/v1"]) is True
    with pytest.raises(ProfileError, match="wildcard"):
        type_accepts("cloud.MID360/v1", ["cloud.*"])


@pytest.mark.parametrize("mut,field", [
    ({"name": "Pose/v1"}, "name"), ({"encoding": "arrow"}, "encoding"), ({"clock": "gps"}, "clock"),
    ({"clock": "mono", "stamp": None}, "stamp"), ({"stamp": {"binary_f64_at": 4}}, "stamp"),
    ({"stamp": {"json": "a.b"}}, "stamp"),
    ({"layout": None}, "layout"), ({"layout": [{"name": "a", "type": "f16"}]}, "layout"),
    ({"layout": [{"name": "a", "type": "u8", "count": "zz"}]}, "layout"),
    ({"layout": [{"name": "a", "type": "u8"}, {"name": "b", "type": "u8", "count": "a*zz"}]}, "layout"),
    ({"doc": ""}, "doc"), ({"summary": None}, "summary"), ({"frame": 3}, "frame"),
])
def test_bad_entries_name_the_field(tmp_path, mut, field):
    e = copy.deepcopy(good_entry())
    e.update(mut)
    root = write_root(tmp_path, [e])
    with pytest.raises(ProfileError) as ei:
        load_types([root])
    assert ("types/types.yaml: %s.%s:" % (e["name"], field)) in str(ei.value), str(ei.value)


def test_good_entry_loads(tmp_path):
    assert "demo.x/v1" in load_types([write_root(tmp_path, [good_entry()])])


def test_duplicate_type_across_roots_is_an_error(tmp_path):
    e = good_entry()
    e["name"] = "pkg.x/v1"
    a = _with(write_root(tmp_path, [e], "pkg"), "pkg")
    b = write_root(tmp_path, [e], "core")
    with pytest.raises(ProfileError, match="pkg.x/v1.*both"):
        load_types([a, b])


def test_root_without_registry_is_skipped(tmp_path):
    (tmp_path / "empty").mkdir()
    assert "goal/v1" in load_types([str(tmp_path / "empty"), REPO])


def write_manifest(root, name):
    with open(os.path.join(root, "dora_nav_package.yaml"), "w") as f:
        f.write("package: %s\n" % name)


def test_package_type_needs_the_package_prefix(tmp_path):
    e = good_entry()
    e["name"] = "esdf/v1"                    # no "<package>." prefix
    pkg = write_root(tmp_path, [e], "pkg")
    write_manifest(pkg, "my-pkg")
    with pytest.raises(ProfileError, match="must start with 'my_pkg.'"):
        load_types([pkg, REPO])
    e["name"] = "my_pkg.esdf/v1"             # "-" of the package name is "_" in the prefix
    assert "my_pkg.esdf/v1" in load_types([_with(write_root(tmp_path, [e], "pkg2"), "my-pkg"), REPO])


def _with(root, name):
    write_manifest(root, name)
    return root


def test_xyzi_layout_is_n_records_of_four_floats():
    lay = load_types([REPO])["cloud.XYZI/v1"]["layout"]      # [f64 stamp][u32 n][n x (x,y,z,i) f32]
    assert [(f["name"], f["type"], f.get("count")) for f in lay] == [
        ("stamp", "f64", None), ("n", "u32", None), ("points", "f32", "4*n")]
    size = {"f64": 8, "f32": 4, "u32": 4, "i32": 4, "u8": 1}
    n = 7
    total = sum(size[f["type"]] * ((n * 4) if f.get("count") == "4*n" else 1) for f in lay)
    assert total == 12 + 16 * n


def test_uturn_types_are_registered_with_their_wall_clock():
    # pure_pursuit's replan / phase and the Hybrid-A* planner's plan_info: JSON stamped with system_clock (wall)
    t = load_types([REPO])
    for name, field in (("replan_request/v1", "seq"), ("tracker.phase/v1", "phase"), ("plan_info/v1", "cusps")):
        assert t[name]["encoding"] == "json" and t[name]["clock"] == "wall" and t[name]["frame"] is None, name
        assert field in t[name]["summary"] and "wall" in t[name]["summary"], name
