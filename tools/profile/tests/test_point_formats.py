"""Point cloud formats (plan 4 wrap-up, B3 / W12): one list in the schema (POINT_FORMATS), the consumers' accepted
sets checked against their C++ sources, point_format required in lidar drivers, rendered into both hdl and
super_lio, and a format super_lio cannot parse (XYZI: no per-point time) refused when the profile is rendered."""
import os
import re

import pytest
import yaml

from profile_lib.layout import PACKAGE_MANIFEST, Layout
from profile_lib.render_configs import check_point_format, render_configs, render_mapping_configs
from profile_lib.render_dataflow import render_dataflow
from profile_lib.schema import (POINT_FORMATS, SUPER_LIO_POINT_FORMATS, ProfileError, load_driver, load_robot,
                                load_site)

REPO = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", "..", ".."))
DRIVERS = os.path.join(REPO, "robots", "_drivers")
TRACER = os.path.join(REPO, "robots", "tracer_mini", "robot.yaml")
HUNTER = os.path.join(REPO, "robots", "hunter_se", "robot.yaml")
SITE = os.path.join(REPO, "sites", "garage_20261121", "site.yaml")
HUNTER_SITE = os.path.join(REPO, "sites", "area_3p2x4p6_20261127", "site.yaml")
LIO_KEY = "lio.dora.point_format"


def _read(rel):
    with open(os.path.join(REPO, rel)) as f:
        return f.read()


def test_hdl_accepts_exactly_the_schema_formats():
    src = _read("modules/localization/hdl_localization_dora/src/config_manager.cpp")
    m = re.search(r"if \((f == \"\w+\"(?: \|\| f == \"\w+\")*)\) return f;", src)
    assert m, "getScanInputFormat's accepted list not found"
    assert set(re.findall(r"\"(\w+)\"", m.group(1))) == set(POINT_FORMATS)


def test_super_lio_accepts_exactly_its_schema_subset():
    src = _read("modules/odometry/super_lio_dora/src/param_loader.h")
    m = re.search(r"kPointFormats\[\] = \{([^}]*)\}", src)
    assert m, "kPointFormats not found"
    assert set(re.findall(r"\"(\w+)\"", m.group(1))) == set(SUPER_LIO_POINT_FORMATS)
    assert set(SUPER_LIO_POINT_FORMATS) <= set(POINT_FORMATS)
    assert "XYZI" not in SUPER_LIO_POINT_FORMATS


def test_every_lidar_driver_in_the_tree_declares_a_format():
    for name in sorted(os.listdir(DRIVERS)):
        d = load_driver(name[:-5], DRIVERS)
        assert ("point_format" in d) == (d["kind"] == "lidar"), name


def _driver_file(tmp_path, **fields):
    d = tmp_path / "drivers"
    d.mkdir(exist_ok=True)
    doc = dict({"name": "x_lidar", "kind": "lidar", "implemented": True, "node": {"path": "x"}}, **fields)
    (d / ("%s.yaml" % doc["name"])).write_text(yaml.safe_dump(doc))
    return str(d), doc["name"]


def test_lidar_driver_without_point_format_is_refused(tmp_path):
    d, name = _driver_file(tmp_path)
    with pytest.raises(ProfileError) as e:
        load_driver(name, d)
    assert "point_format: missing required field" in str(e.value)


def test_point_format_on_another_kind_is_refused(tmp_path):
    d, name = _driver_file(tmp_path, name="x_chassis", kind="chassis", point_format="MID360")
    with pytest.raises(ProfileError) as e:
        load_driver(name, d)
    assert "only lidar drivers" in str(e.value)


def test_super_lio_gets_the_declared_format():
    tracer = render_configs(load_robot(TRACER), load_site(SITE), {}, REPO)
    assert LIO_KEY not in tracer["super_lio.yaml"]["/**"]["ros__parameters"]     # MID360 = the node default
    assert tracer["hdl.json"]["scan_matching"]["input_format"] == "MID360"
    hunter = render_configs(load_robot(HUNTER), load_site(HUNTER_SITE), {}, REPO)
    assert hunter["super_lio.yaml"]["/**"]["ros__parameters"][LIO_KEY] == "XYZITRR"
    assert hunter["hdl.json"]["scan_matching"]["input_format"] == "XYZITRR"


def test_super_lio_format_is_derived_not_tunable(tmp_path):
    with open(HUNTER) as f:
        doc = yaml.safe_load(f)
    doc.setdefault("modules", {}).setdefault("super_lio", {})[LIO_KEY] = "MID360"
    doc.pop("studio", None)
    p = tmp_path / "robots" / "hunter_se" / "robot.yaml"
    p.parent.mkdir(parents=True)
    p.write_text(yaml.safe_dump(doc))
    with pytest.raises(ProfileError) as e:
        render_configs(load_robot(str(p)), load_site(HUNTER_SITE), {}, REPO)
    assert "derived from the profile" in str(e.value)


def test_check_point_format():
    check_point_format(load_robot(TRACER), {"name": "a", "point_format": "MID360"})
    check_point_format(load_robot(TRACER), {"name": "a", "point_format": "XYZITRR"})
    with pytest.raises(ProfileError) as e:
        check_point_format(load_robot(TRACER), {"name": "xyzi_lidar", "point_format": "XYZI"})
    assert "xyzi_lidar declares point_format XYZI" in str(e.value) and "per-point time" in str(e.value)


def _xyzi_package(tmp_path):
    """A robot package holding an XYZI lidar driver and a robot (the Tracer's profile) using it."""
    pkg = tmp_path / "pkg"
    (pkg / "robots" / "_drivers").mkdir(parents=True)
    (pkg / PACKAGE_MANIFEST).write_text("name: xyzi_pkg\n")
    with open(os.path.join(DRIVERS, "livox_mid360.yaml")) as f:
        drv = yaml.safe_load(f)
    drv.update(name="xyzi_lidar", point_format="XYZI")
    drv["config"]["default"] = os.path.join(REPO, drv["config"]["default"])
    (pkg / "robots" / "_drivers" / "xyzi_lidar.yaml").write_text(yaml.safe_dump(drv))
    with open(TRACER) as f:
        doc = yaml.safe_load(f)
    doc.pop("studio", None)
    doc["robot"] = "xyzi_bot"
    doc["sensors"]["lidar"]["driver"] = "xyzi_lidar"
    (pkg / "robots" / "xyzi_bot").mkdir()
    (pkg / "robots" / "xyzi_bot" / "robot.yaml").write_text(yaml.safe_dump(doc))
    layout = Layout(REPO, str(pkg), str(tmp_path / "ws"))
    return layout, load_robot(str(pkg / "robots" / "xyzi_bot" / "robot.yaml"))


def test_xyzi_lidar_is_refused_by_every_render(tmp_path):
    layout, robot = _xyzi_package(tmp_path)
    for render in (lambda: render_configs(robot, load_site(SITE), {}, layout),
                   lambda: render_mapping_configs(robot, layout, str(tmp_path / "map")),
                   lambda: render_dataflow(robot, load_site(SITE), layout)):
        with pytest.raises(ProfileError) as e:
            render()
        assert "declares point_format XYZI" in str(e.value)
