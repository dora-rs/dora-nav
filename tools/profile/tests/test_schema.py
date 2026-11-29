import os

import pytest
import yaml

from profile_lib.schema import ProfileError, load_driver, load_robot, load_site

MINIMAL = """
robot: tracer_mini
robot_id: tracer
base:
  footprint: [[0.09, 0.20], [0.09, -0.20], [-0.31, -0.20], [-0.31, 0.20]]
kinematics: {type: differential, max_linear: 0.2, max_angular: 0.6}
chassis: {driver: tracer_agilex, node_id: tracer, params: {port: can_usb}}
sensors:
  lidar:
    driver: livox_mid360
    mount: {xyz: [0.03, 0, 0.414], rpy: [0, 0, 0]}
"""


def write(tmp_path, text, name="robot.yaml"):
    p = tmp_path / name
    p.write_text(text)
    return str(p)


def test_tracer_profile_loads(tmp_path):
    p = load_robot(write(tmp_path, MINIMAL))
    assert p["robot"] == "tracer_mini"
    assert p["apps_dir"] == "tracer"
    assert p["dataflow_name"] == "tracer-nav"
    k = p["kinematics"]
    assert k["min_linear"] == 0.0
    assert k["rotate_to_heading"] == {"min_angle": 0.785, "angular_vel": 0.6}
    assert k["final_heading"] == {"min_angular_vel": 0.15, "gain": 1.5}
    lid = p["sensors"]["lidar"]
    assert lid["imu_accel_unit"] == "g"
    assert lid["imu_in_lidar"] == {"xyz": [0.0, 0.0, 0.0], "rpy": [0.0, 0.0, 0.0]}
    assert lid["mount"]["xyz"] == [0.03, 0.0, 0.414]
    assert p["obstacles"] == {"z_band": [0.10, 0.60], "range": [0.15, 8.0]}
    assert p["modules"] == {}
    assert p["bringup"] == {"wait_for": None, "conflicting_user_units": []}   # None: derived (Task 4, ruling R7)
    assert p["studio"] == {}
    assert p["base"]["footprint"][0] == [0.09, 0.2]


def test_full_optional_fields(tmp_path):
    extra = """
apps_dir: x
dataflow_name: y
base_extra: 0
"""
    text = MINIMAL.replace("robot_id: tracer\n", "robot_id: tracer\napps_dir: a\ndataflow_name: d\n")
    text += """
modules: {pure_pursuit: {lookahead: 0.5}}
bringup: {wait_for: [{ping: 192.168.2.158}], conflicting_user_units: [a]}
studio: {model: {file: model/t.stl, color: [64, 64, 64, 255], pose: {xyz: [0, 0, 0], rpy: [0, 0, 0]}}}
"""
    p = load_robot(write(tmp_path, text))
    assert p["apps_dir"] == "a" and p["dataflow_name"] == "d"
    assert p["modules"]["pure_pursuit"] == {"lookahead": 0.5}
    assert p["studio"]["model"]["color"] == [64, 64, 64, 255]


def err(tmp_path, text):
    path = write(tmp_path, text)
    with pytest.raises(ProfileError) as e:
        load_robot(path)
    return str(e.value), path


def test_unknown_field_is_an_error(tmp_path):
    msg, path = err(tmp_path, MINIMAL.replace("max_angular: 0.6", "max_angular: 0.6, max_linaer: 0.2"))
    assert msg.startswith(path + ": kinematics.max_linaer: ")


def test_wrong_type_is_an_error(tmp_path):
    msg, path = err(tmp_path, MINIMAL.replace("max_linear: 0.2", 'max_linear: "fast"'))
    assert msg.startswith(path + ": kinematics.max_linear: ")


def test_bool_is_not_a_number(tmp_path):
    msg, _ = err(tmp_path, MINIMAL.replace("max_linear: 0.2", "max_linear: true"))
    assert "kinematics.max_linear" in msg


def test_unsupported_kinematics(tmp_path):
    msg, path = err(tmp_path, MINIMAL.replace("differential", "omni"))
    assert "kinematics.type" in msg and "not implemented" in msg


@pytest.mark.parametrize("needle,field", [
    ("robot: tracer_mini\n", "robot"),
    ("robot_id: tracer\n", "robot_id"),
    ("chassis: {driver: tracer_agilex, node_id: tracer, params: {port: can_usb}}\n", "chassis.driver"),
])
def test_missing_required(tmp_path, needle, field):
    msg, path = err(tmp_path, MINIMAL.replace(needle, ""))
    assert msg == f"{path}: {field}: missing required field"


def test_missing_nested_required(tmp_path):
    msg, _ = err(tmp_path, MINIMAL.replace(", max_angular: 0.6", ""))
    assert "kinematics.max_angular: missing required field" in msg
    msg, _ = err(tmp_path, MINIMAL.split("sensors:")[0])
    assert "sensors.lidar.driver: missing required field" in msg


def test_footprint_needs_three_points(tmp_path):
    msg, _ = err(tmp_path, MINIMAL.replace(", [-0.31, -0.20], [-0.31, 0.20]", ""))
    assert "base.footprint" in msg and "at least 3" in msg


def test_min_linear_le_max_linear(tmp_path):
    msg, _ = err(tmp_path, MINIMAL.replace("max_linear: 0.2", "max_linear: 0.2, min_linear: 0.5"))
    assert "kinematics.min_linear" in msg


def test_module_must_be_dict(tmp_path):
    msg, _ = err(tmp_path, MINIMAL + "modules: {hdl: 3}\n")
    assert "modules.hdl" in msg


def test_pose_shape_error(tmp_path):
    msg, _ = err(tmp_path, MINIMAL.replace("xyz: [0.03, 0, 0.414]", "xyz: [0.03, 0]"))
    assert "sensors.lidar.mount.xyz" in msg


def test_not_a_mapping_and_bad_yaml(tmp_path):
    msg, path = err(tmp_path, "- a\n- b\n")
    assert msg.startswith(path + ": ")
    msg, path = err(tmp_path, "a: [\n")
    assert msg.startswith(path + ": ")


def test_site(tmp_path):
    p = write(tmp_path, """
site: garage_20261121
map: {pcd: /m/map.pcd, grid_yaml: /m/map.yaml}
start_pose: {x: -0.06, y: 0.015, yaw_deg: 4.4}
""", "site.yaml")
    s = load_site(p)
    assert s["start_pose"] == {"x": -0.06, "y": 0.015, "yaw_deg": 4.4}
    p2 = write(tmp_path, "site: g\nmap: {pcd: a}\nstart_pose: {x: 0, y: 0, yaw_deg: 0}\n", "s2.yaml")
    with pytest.raises(ProfileError) as e:
        load_site(p2)
    assert "map.grid_yaml" in str(e.value)


def test_driver_not_implemented_flag(tmp_path):
    (tmp_path / "go2_twist.yaml").write_text(
        "name: go2_twist\nkind: chassis\nimplemented: false\nnode: {}\n")
    (tmp_path / "tracer_agilex.yaml").write_text(
        "name: tracer_agilex\nkind: chassis\nimplemented: true\nnode: {path: /x}\n")
    assert load_driver("go2_twist", tmp_path)["implemented"] is False
    assert load_driver("tracer_agilex", tmp_path)["implemented"] is True
    with pytest.raises(ProfileError) as e:
        load_driver("nope", tmp_path)
    assert "nope.yaml" in str(e.value)
    (tmp_path / "bad.yaml").write_text("name: bad\nkind: wheel\nimplemented: true\nnode: {}\n")
    with pytest.raises(ProfileError) as e:
        load_driver("bad", tmp_path)
    assert "kind" in str(e.value)


def test_duplicate_key_is_an_error(tmp_path):
    msg, path = err(tmp_path, MINIMAL.replace("max_angular: 0.6", "max_angular: 0.6, max_linear: 0.3"))
    assert msg == path + ": kinematics.max_linear: duplicate key"
    msg, path = err(tmp_path, MINIMAL + "robot: other\n")
    assert msg == path + ": robot: duplicate key"


@pytest.mark.parametrize("bad", [".nan", ".inf", "-.inf"])
def test_non_finite_number_is_an_error(tmp_path, bad):
    msg, path = err(tmp_path, MINIMAL.replace("max_linear: 0.2", "max_linear: " + bad))
    assert msg.startswith(path + ": kinematics.max_linear: ")
    msg, _ = err(tmp_path, MINIMAL.replace("xyz: [0.03, 0, 0.414]", "xyz: [0.03, .nan, 0.414]"))
    assert "sensors.lidar.mount.xyz" in msg


@pytest.mark.parametrize("pcd,grid", [("maps/map.pcd", "/m/map.yaml"), ("/m/map.pcd", "map.yaml"),
                                      ("../shared/map.pcd", "./map.yaml")])
def test_relative_site_map_path_is_relative_to_the_site_dir(tmp_path, pcd, grid):
    """Step 3 (2026-11-28): a relative map path resolves against the site file's directory, made absolute at load (the
    nodes run in apps/<apps_dir>/); an absolute one stays as it is."""
    p = write(tmp_path, "site: g\nmap: {pcd: %s, grid_yaml: %s}\nstart_pose: {x: 0, y: 0}\n" % (pcd, grid), "s.yaml")
    s = load_site(p)
    here = os.path.dirname(os.path.abspath(p))
    for key, v in (("pcd", pcd), ("grid_yaml", grid)):
        want = v if os.path.isabs(v) else os.path.normpath(os.path.join(here, v))
        assert s["map"][key] == want and os.path.isabs(s["map"][key])


@pytest.mark.parametrize("pcd,field", [("~/maps/map.pcd", "map.pcd")])
def test_home_relative_site_map_path_is_an_error(tmp_path, pcd, field):
    """~ is not expanded (it would differ per user and per container): absolute or relative to the site dir only."""
    p = write(tmp_path, "site: g\nmap: {pcd: %s, grid_yaml: /m/map.yaml}\nstart_pose: {x: 0, y: 0}\n" % pcd, "s.yaml")
    with pytest.raises(ProfileError) as e:
        load_site(p)
    assert str(e.value).startswith(p + ": " + field + ": ") and "relative to the site directory" in str(e.value)
