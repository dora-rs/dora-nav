"""Node configs rendered from robots/tracer_mini + sites/garage_20261121 equal today's hand-written Tracer configs.

The golden files in tests/golden/tracer_mini/ are byte copies of the live configs at 06fac01 (and of the bridge
config installed on the car, opt/nav-bridge/tracer.json, as bridge_installed.json). They are compared parsed:
keys starting with "_" are ignored, numbers match within 1e-6, everything else exactly, no missing or extra keys.

Allowed differences, and only these:
  - super_lio lio.extrinsic.odom_robo: today's translation (0.041, 0.023, 0.370) was rounded from the URDF; the
    derived one is exact, (0.041, 0.02329, 0.36988): the translation is compared within 1 mm (design 2.).
  - keys added by Task 1 (746b80a) may appear in the rendered file only, and only with the node's code default
    (so the node behaves as without them): pure_pursuit min_linear_vel 0.0, final_heading_min_angular_vel 0.15,
    final_heading_gain 1.5; hdl imu.acceleration_unit "g".
"""
import copy
import json
import math
import os
import re

import pytest
import yaml

from profile_lib.render_configs import render_configs, write_configs
from profile_lib.schema import ProfileError, load_robot, load_site

REPO = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", "..", ".."))
GOLDEN = os.path.join(REPO, "tests", "golden", "tracer_mini")
ROBOT = os.path.join(REPO, "robots", "tracer_mini", "robot.yaml")
SITE = os.path.join(REPO, "sites", "garage_20261121", "site.yaml")

PAIRS = [
    ("hdl_tracer_live.json", "hdl.json"),
    ("super_lio_tracer.yaml", "super_lio.yaml"),
    ("loc_refine_tracer.yaml", "loc_refine.yaml"),
    ("loc_trust_tracer.json", "loc_trust.json"),
    ("goal_resume_tracer.json", "goal_resume.json"),
    ("astar_planner_tracer.json", "astar_planner.json"),
    ("pure_pursuit_tracer.json", "pure_pursuit.json"),
    ("cmd_gate_tracer.json", "cmd_gate.json"),
    ("tracer_mini.json", "chassis.json"),
    ("MID360_tracer.json", "lidar.json"),
]
ALL_FILES = {g for _, g in PAIRS} | {"cloud_to_scan.json", "sim2d.json"}

# Task 1 keys: allowed only in the rendered file, only with the code default
NEW_KEYS = {
    "pure_pursuit.json": {("min_linear_vel",): 0.0, ("final_heading_min_angular_vel",): 0.15,
                          ("final_heading_gain",): 1.5},
    "hdl.json": {("imu", "acceleration_unit"): "g"},
}
ODOM_ROBO = ("/**", "ros__parameters", "lio.extrinsic.odom_robo")

# module defaults created by this task: none may hold a Tracer physical / site / deployment value
NEW_DEFAULTS = [
    "modules/localization/hdl_localization_dora/config/hdl_default.json",
    "modules/odometry/super_lio_dora/config/super_lio_default.yaml",
    "modules/localization/loc_refine_dora/config/loc_refine_default.yaml",
    "modules/localization/loc_trust_dora/config/loc_trust_default.json",
    "modules/interface/goal_resume_dora/config/goal_resume_default.json",
    "modules/safety/cmd_gate_dora/config/cmd_gate_default.json",
    "modules/chassis/tracer_dora_node/config/tracer_agilex_default.json",
    "modules/drivers/livox_driver/config/MID360_default.json",
]
PHYSICAL = ["0.414", "192.168.2.", "can_usb", "garage_20261121"]


def parse(path):
    with open(path) as f:
        return json.load(f) if path.endswith(".json") else yaml.safe_load(f)


def _number(v):
    return isinstance(v, (int, float)) and not isinstance(v, bool)


def differences(a, b, path="", tol=1e-6):
    """a = rendered, b = golden. Returns a list of "path: reason" (empty = semantically equal)."""
    if isinstance(a, dict) and isinstance(b, dict):
        out = []
        ka = {k for k in a if not str(k).startswith("_")}
        kb = {k for k in b if not str(k).startswith("_")}
        out += ["%s.%s: extra key (rendered only)" % (path, k) for k in sorted(ka - kb, key=str)]
        out += ["%s.%s: missing key (golden only)" % (path, k) for k in sorted(kb - ka, key=str)]
        for k in sorted(ka & kb, key=str):
            out += differences(a[k], b[k], "%s.%s" % (path, k), tol)
        return out
    if isinstance(a, list) and isinstance(b, list):
        if len(a) != len(b):
            return ["%s: length %d != %d" % (path, len(a), len(b))]
        out = []
        for i, (x, y) in enumerate(zip(a, b)):
            out += differences(x, y, "%s[%d]" % (path, i), tol)
        return out
    if _number(a) and _number(b):
        if isinstance(b, int) and not isinstance(a, int):   # the C++ loaders read some keys as int
            return ["%s: %r is not an integer like %r" % (path, a, b)]
        return [] if abs(a - b) <= tol else ["%s: %r != %r" % (path, a, b)]
    if type(a) is not type(b) or a != b:
        return ["%s: %r != %r" % (path, a, b)]
    return []


def pop_path(d, path):
    for k in path[:-1]:
        d = d[k]
    return d.pop(path[-1])


def has_path(d, path):
    for k in path:
        if not isinstance(d, dict) or k not in d:
            return False
        d = d[k]
    return True


def render_tracer(env=None):
    return render_configs(load_robot(ROBOT), load_site(SITE), env or {}, REPO)


@pytest.fixture(scope="module")
def gen_dir(tmp_path_factory):
    out = tmp_path_factory.mktemp("gen")
    write_configs(render_tracer(), str(out))
    return out


def test_rendered_file_set():
    assert set(render_tracer()) == ALL_FILES


@pytest.mark.parametrize("golden,gen", PAIRS, ids=[g for _, g in PAIRS])
def test_each_config_matches_golden(gen_dir, golden, gen):
    want = parse(os.path.join(GOLDEN, golden))
    got = parse(str(gen_dir / gen))
    for path, value in NEW_KEYS.get(gen, {}).items():
        assert not has_path(want, path), "golden %s already has %s" % (golden, path)
        assert pop_path(got, path) == value, "%s %s must equal the code default" % (gen, ".".join(path))
    if gen == "super_lio.yaml":
        o_got, o_want = pop_path(got, ODOM_ROBO), pop_path(want, ODOM_ROBO)
        assert len(o_got) == len(o_want) == 6
        assert all(abs(a - b) <= 1e-3 for a, b in zip(o_got[:3], o_want[:3])), (o_got, o_want)
        assert all(abs(a - b) <= 1e-6 for a, b in zip(o_got[3:], o_want[3:])), (o_got, o_want)
        assert all(abs(a - b) <= 1e-9 for a, b in zip(o_got[:3], (0.041, 0.02329, 0.36988))), o_got
    assert differences(got, want, gen) == []


def test_cloud_to_scan_matches_code_defaults(gen_dir):
    with open(os.path.join(REPO, "modules/planner/nav_costmap/src/cloud_to_scan.h")) as f:
        line = next(l for l in f if "double z_min" in l)
    code = {k: float(v) for k, v in re.findall(r"(\w+) = ([-+0-9.]+)", line)}
    assert code == {"z_min": 0.10, "z_max": 0.60, "range_min": 0.15, "range_max": 8.0}
    got = {k: v for k, v in parse(str(gen_dir / "cloud_to_scan.json")).items() if not k.startswith("_")}
    assert differences(got, code, "cloud_to_scan") == []
    for k in ("angle_min", "angle_max", "increment"):
        assert k not in got        # angles and step stay at the code defaults


def underscore_keys(v, path=""):
    """Every key starting with "_", at any depth."""
    if isinstance(v, dict):
        return [path + "." + k for k in v if str(k).startswith("_")] + \
            [p for k, x in v.items() for p in underscore_keys(x, "%s.%s" % (path, k))]
    if isinstance(v, list):
        return [p for i, x in enumerate(v) for p in underscore_keys(x, "%s[%d]" % (path, i))]
    return []


def test_rendered_lidar_json_has_no_comment(gen_dir):
    """gen/lidar.json is parsed by the prebuilt Livox SDK2, which nobody has checked for unknown members: the render
    leaves out the _comment of the driver's default (which keeps it). The golden comparison ignores "_" keys anyway."""
    assert underscore_keys(render_tracer()["lidar.json"]) == []
    assert underscore_keys(parse(str(gen_dir / "lidar.json"))) == []
    assert "_comment" not in (gen_dir / "lidar.json").read_text()
    assert "_comment" in parse(os.path.join(REPO, "modules/drivers/livox_driver/config/MID360_default.json"))


def test_no_physical_value_in_module_defaults():
    for rel in NEW_DEFAULTS:
        with open(os.path.join(REPO, rel)) as f:
            text = f.read()
        for bad in PHYSICAL:
            assert bad not in text, "%s holds %r" % (rel, bad)
        parse(os.path.join(REPO, rel))   # and parses


def test_render_is_deterministic_and_env_isolated(tmp_path, monkeypatch):
    def written(name, env):
        d = tmp_path / name
        write_configs(render_tracer(env), str(d))
        return {p.name: p.read_bytes() for p in sorted(d.iterdir())}

    first = written("a", {})
    assert set(first) == ALL_FILES
    assert written("b", {}) == first
    monkeypatch.setenv("FOO", "1")
    assert written("c", {"FOO": "1"}) == first


# --- overrides: merge order, derived keys, typos ---

def tracer_with(**patch):
    robot = load_robot(ROBOT)
    for dotted, value in patch.items():
        d = robot
        keys = dotted.split("__")
        for k in keys[:-1]:
            d = d.setdefault(k, {})
        d[keys[-1]] = value
    return robot


def render(robot):
    return render_configs(robot, load_site(SITE), {}, REPO)


def test_module_override_applies_and_keeps_the_rest():
    robot = tracer_with(modules__pure_pursuit__lookahead_dist=0.7, modules__super_lio={"lio.sensor.blind": 1.0})
    files = render(robot)
    assert files["pure_pursuit.json"]["lookahead_dist"] == 0.7
    assert files["pure_pursuit.json"]["max_lookahead_dist"] == 0.9        # the profile's other override stays
    assert files["super_lio.yaml"]["/**"]["ros__parameters"]["lio.sensor.blind"] == 1.0


@pytest.mark.parametrize("patch,field,instead", [
    ({"modules__pure_pursuit": {"max_angular_vel": 1.0}}, "modules.pure_pursuit.max_angular_vel",
     "kinematics.max_angular"),
    ({"modules__cmd_gate": {"max_vx": 0.5}}, "modules.cmd_gate.max_vx", "kinematics.max_linear"),
    ({"modules__hdl": {"transform": {"lidar_to_base_link": {"x": 0.1}}}},
     "modules.hdl.transform.lidar_to_base_link", "sensors.lidar.mount"),
    ({"modules__super_lio": {"lio.extrinsic.odom_robo": [0, 0, 0, 0, 0, 0]}},
     "modules.super_lio.lio.extrinsic.odom_robo", "sensors.lidar"),
    ({"modules__astar_planner": {"robot_radius": 0.3}}, "modules.astar_planner.robot_radius", "base.footprint"),
    ({"modules__loc_refine": {"map_pcd": "/x.pcd"}}, "modules.loc_refine.map_pcd", "map.pcd"),
    ({"chassis__params": {"port": "can0", "max_v": 1.0}}, "chassis.params.max_v", "kinematics.max_linear"),
])
def test_override_of_a_derived_key_is_an_error(patch, field, instead):
    with pytest.raises(ProfileError) as e:
        render(tracer_with(**patch))
    msg = str(e.value)
    assert "robots/tracer_mini/robot.yaml" in msg and field in msg, msg
    assert "is derived from the profile; set" in msg and instead in msg, msg


@pytest.mark.parametrize("patch,field", [
    ({"modules__pure_pursit": {"lookahead_dist": 0.7}}, "modules.pure_pursit"),
    ({"modules__pure_pursuit": {"lookahed_dist": 0.7}}, "modules.pure_pursuit.lookahed_dist"),
    ({"modules__pure_pursuit": {"lookahead_dist": "far"}}, "modules.pure_pursuit.lookahead_dist"),
    ({"modules__hdl": {"ndt": 1.0}}, "modules.hdl.ndt"),
    ({"chassis__params": {"port": "can0", "prot": "can0"}}, "chassis.params.prot"),
    ({"chassis__params": {}}, "chassis.params.port"),
    ({"sensors__lidar__imu_accel_unit": "furlongs"}, "sensors.lidar.imu_accel_unit"),
    ({"sensors__lidar__network": {"host_ip": "10.0.0.1"}}, "sensors.lidar.network.lidar_ip"),
])
def test_bad_override_names_the_field(patch, field):
    with pytest.raises(ProfileError) as e:
        render(tracer_with(**patch))
    assert field in str(e.value), str(e.value)


def test_render_does_not_mutate_the_profile():
    robot = load_robot(ROBOT)
    before = copy.deepcopy(robot)
    render(robot)
    assert robot == before


# --- derivations with rotations (the Tracer's are all zero) ---

def test_pitched_mount():
    """Go2-like: lidar pitched down 15 deg (0.2618 rad), IMU aligned with the lidar."""
    p = 0.2618
    files = render(tracer_with(sensors__lidar__mount={"xyz": [0.1, 0.0, 0.4], "rpy": [0.0, p, 0.0]},
                               sensors__lidar__imu_in_lidar={"xyz": [0.0, 0.0, 0.0], "rpy": [0.0, 0.0, 0.0]}))
    c, s = math.cos(p), math.sin(p)
    # inverse of (t, Ry(p)): R^T = Ry(-p), t' = -R^T t with R^T = [[c, 0, -s], [0, 1, 0], [s, 0, c]]
    want = {"x": -(c * 0.1 - s * 0.4), "y": 0.0, "z": -(s * 0.1 + c * 0.4), "roll": 0.0, "pitch": -p, "yaw": 0.0}
    assert differences(files["hdl.json"]["transform"]["lidar_to_base_link"], want, "l2b", tol=1e-9) == []
    # hdl initial pose = the lidar pose: start pose (yaw 4.4 deg) composed with the pitched mount
    q = files["hdl.json"]["initial_pose"]["orientation"]
    y2, p2 = math.radians(4.4) / 2, p / 2
    want_q = {"x": -math.sin(y2) * math.sin(p2), "y": math.cos(y2) * math.sin(p2),
              "z": math.sin(y2) * math.cos(p2), "w": math.cos(y2) * math.cos(p2)}
    assert differences(q, want_q, "q", tol=1e-9) == []
    # odom_robo = the IMU pose in base_footprint: translation, then roll / pitch / yaw in degrees
    o = files["super_lio.yaml"]["/**"]["ros__parameters"]["lio.extrinsic.odom_robo"]
    assert differences(o, [0.1, 0.0, 0.4, 0.0, math.degrees(p), 0.0], "odom_robo", 1e-9) == []


def test_yawed_imu():
    """lidar_imu = inverse(imu_in_lidar): R = Rz(-yaw), written column-major (Eigen M3(ptr), param_loader.cpp)."""
    yaw = 0.3
    files = render(tracer_with(sensors__lidar__mount={"xyz": [0.0, 0.0, 0.5], "rpy": [0.0, 0.0, 0.0]},
                               sensors__lidar__imu_in_lidar={"xyz": [0.01, 0.02, -0.04], "rpy": [0.0, 0.0, yaw]}))
    params = files["super_lio.yaml"]["/**"]["ros__parameters"]
    c, s = math.cos(yaw), math.sin(yaw)
    # t' = -Rz(-yaw) t; Rz(-yaw) = [[c, s, 0], [-s, c, 0], [0, 0, 1]], columns (c, -s, 0), (s, c, 0), (0, 0, 1)
    t = [-(c * 0.01 + s * 0.02), -(-s * 0.01 + c * 0.02), 0.04]
    assert differences(params["lio.extrinsic.lidar_imu"], t + [c, -s, 0.0, s, c, 0.0, 0.0, 0.0, 1.0],
                       "lidar_imu", 1e-9) == []
    assert differences(params["lio.extrinsic.odom_robo"], [0.01, 0.02, 0.46, 0.0, 0.0, math.degrees(yaw)],
                       "odom_robo", 1e-9) == []


def test_stop_zone_grows_any_convex_footprint_outward():
    fp = [[0.09, 0.20], [0.09, -0.20], [-0.31, -0.20], [-0.31, 0.20]]
    want = [[0.19, 0.30], [0.19, -0.30], [-0.41, -0.30], [-0.41, 0.30]]
    for order in (fp, fp[::-1]):                     # clockwise and counter-clockwise
        got = render(tracer_with(base__footprint=order))["pure_pursuit.json"]["stop_zone"]
        exp = want if order is fp else want[::-1]
        assert differences(got, exp, "stop_zone", 1e-9) == []
