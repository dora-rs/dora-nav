"""The Go2 profile robots/go2_mid360 (a draft in phase 1, the Go2 kit since phase 2): it validates, and render.py
--configs-only renders every node config, the chassis's included, carrying the tilted Mid-360 mount end to end into
hdl and super_lio. (A full render refusing a driver that is not implemented is covered by test_golden_dataflow.py
with tracer_agilex.)

Expected values are computed here with explicit 4x4 homogeneous matrices (no profile_lib.geometry), as Task 2's
test_go2_tilted_mount: the Go2 reference has base_link at (0, 0, 0.31) in base_footprint and the Mid-360 at
(0.15825, 0, 0.14451) in base_link, pitched 0.2618 rad (15 deg, nose down)."""
import json
import math
import os
import shutil
import subprocess
import sys

import yaml

from profile_lib.render_configs import render_configs
from profile_lib.schema import load_driver, load_robot, load_site

REPO = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", "..", ".."))
GO2 = os.path.join(REPO, "robots", "go2_mid360", "robot.yaml")
TRACER = os.path.join(REPO, "robots", "tracer_mini", "robot.yaml")
# pure_pursuit's safety keys: the neutral default (pure_pursuit_default.json) has no collision check and no path / scan
# timeouts, so a robot profile must set them (docs/ROBOT_PROFILE.md, "怎么加一台车")
RPP_SAFETY_KEYS = ("use_collision_detection", "stop_zone_max_points", "max_allowed_time_to_collision", "path_timeout_s",
                   "scan_timeout_s", "pose_timeout_s")
SITE = os.path.join(REPO, "sites", "garage_20261121", "site.yaml")
RENDER = os.path.join(REPO, "tools", "profile", "render.py")

PITCH = 0.2618
BASE_LINK = (0.0, 0.0, 0.31)            # in base_footprint, no rotation
LIDAR_IN_BASE_LINK = (0.15825, 0.0, 0.14451)
GO2_CONFIGS = {"hdl.json", "super_lio.yaml", "loc_refine.yaml", "loc_trust.json", "goal_resume.json",
               "astar_planner.json", "pure_pursuit.json", "cmd_gate.json", "cloud_to_scan.json", "lidar.json",
               "sim2d.json", "chassis.json"}


def ry(p):
    c, s = math.cos(p), math.sin(p)
    return [[c, 0.0, s], [0.0, 1.0, 0.0], [-s, 0.0, c]]


def hom(R, t):
    return [R[0] + [t[0]], R[1] + [t[1]], R[2] + [t[2]], [0.0, 0.0, 0.0, 1.0]]


def mm(A, B):
    return [[sum(A[i][k] * B[k][j] for k in range(4)) for j in range(4)] for i in range(4)]


def hinv(T):
    R = [[T[j][i] for j in range(3)] for i in range(3)]
    return hom(R, [-sum(R[i][k] * T[k][3] for k in range(3)) for i in range(3)])


def lidar_in_footprint():
    eye = [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]]
    return mm(hom(eye, BASE_LINK), hom(ry(PITCH), LIDAR_IN_BASE_LINK))


def close(a, b, tol):
    return all(abs(x - y) <= tol for x, y in zip(a, b)) and len(a) == len(b)


def run_cli(*args):
    env = {k: v for k, v in os.environ.items() if not k.startswith("NAV_VIZ_")}
    return subprocess.run([sys.executable, RENDER] + list(args), capture_output=True, text=True, env=env, timeout=60)


def scratch_repo(root):
    for rel in ("robots", "sites", "contracts", os.path.join("tools", "profile", "templates"),
                os.path.join("modules", "_catalog"), "types"):
        shutil.copytree(os.path.join(REPO, rel), os.path.join(root, rel))
    for dirpath, dirnames, _ in os.walk(os.path.join(REPO, "modules")):
        if os.path.basename(dirpath) == "config":
            shutil.copytree(dirpath, os.path.join(root, os.path.relpath(dirpath, REPO)))
            dirnames[:] = []
    return root


def test_go2_profile_validates():
    robot = load_robot(GO2)
    assert (robot["robot"], robot["robot_id"], robot["apps_dir"], robot["dataflow_name"]) == \
        ("go2_mid360", "go2", "go2", "go2-nav")
    assert robot["base"]["footprint"] == [[0.35, 0.155], [0.35, -0.155], [-0.35, -0.155], [-0.35, 0.155]]
    assert robot["base"]["base_link"] == {"xyz": list(BASE_LINK), "rpy": [0.0, 0.0, 0.0]}
    k = robot["kinematics"]
    assert (k["type"], k["max_linear"], k["min_linear"]) == ("differential", 0.2, 0.2)
    # the mount is the reference's lidar-in-base_link carried into base_footprint (written out by hand in the profile)
    T = lidar_in_footprint()
    mount = robot["sensors"]["lidar"]["mount"]
    assert close(mount["xyz"], [T[0][3], T[1][3], T[2][3]], 1e-9), mount
    assert close(mount["rpy"], [0.0, PITCH, 0.0], 1e-12), mount
    assert robot["sensors"]["lidar"]["network"] == {"nic": "enP3p49s0", "host_ip": "192.168.123.102",
                                                    "lidar_ip": "192.168.123.20"}
    ch = robot["chassis"]
    assert ch["driver"] == "go2_twist"
    assert ch["params"]["dds_domain"] == 0 and "cmd_vel_topic" not in ch["params"]     # no /cmd_vel on the Go2
    assert "cyclonedds_config" in ch["params"]
    assert robot["studio"].get("model") is None                 # no Studio model yet
    d = load_driver("go2_twist", os.path.join(REPO, "robots", "_drivers"))
    assert (d["kind"], d["implemented"]) == ("chassis", True)


def test_go2_configs_only_renders(tmp_path):
    apps_go2 = os.path.join(REPO, "apps", "go2")
    existed = os.path.exists(apps_go2)
    out = tmp_path / "go2_gen"
    r = run_cli("--robot", "go2_mid360", "--site", "garage_20261121", "--configs-only", "--out", str(out))
    assert r.returncode == 0, r.stderr
    assert os.path.exists(apps_go2) == existed               # --out: nothing written into the repository
    assert set(os.listdir(str(out))) == GO2_CONFIGS | {"bridge.json"}

    hdl = json.loads((out / "hdl.json").read_text())
    l2b = hdl["transform"]["lidar_to_base_link"]
    assert abs(l2b["pitch"] - (-PITCH)) <= 1e-6 and abs(l2b["roll"]) <= 1e-12 and abs(l2b["yaw"]) <= 1e-12, l2b
    Ti = hinv(lidar_in_footprint())
    assert close([l2b["x"], l2b["y"], l2b["z"]], [Ti[0][3], Ti[1][3], Ti[2][3]], 1e-6), l2b
    # by hand: -(R^T t) with R^T = Ry(-p), t = (0.15825, 0, 0.45451)
    c, s = math.cos(PITCH), math.sin(PITCH)
    assert close([l2b["x"], l2b["z"]], [-(c * 0.15825 - s * 0.45451), -(s * 0.15825 + c * 0.45451)], 1e-6)

    lio = yaml.safe_load((out / "super_lio.yaml").read_text())["/**"]["ros__parameters"]
    assert abs(lio["lio.extrinsic.odom_robo"][4] - math.degrees(PITCH)) <= 1e-6     # the IMU is pitched with the lidar
    lidar = json.loads((out / "lidar.json").read_text())
    assert "_comment" not in lidar                       # the prebuilt Livox SDK2 parses it
    assert lidar["lidar_configs"][0]["ip"] == "192.168.123.20"
    assert lidar["MID360"]["host_net_info"]["point_data_ip"] == "192.168.123.102"
    rpp = json.loads((out / "pure_pursuit.json").read_text())
    assert (rpp["desired_linear_vel"], rpp["min_linear_vel"]) == (0.2, 0.2)
    bridge = json.loads((out / "bridge.json").read_text())
    assert bridge["robot_id"] == "go2" and bridge["robot_model"] is None
    # chassis.json: the profile's DDS link and the speed caps from kinematics (driver config.from_profile)
    robot = load_robot(GO2)
    chassis = json.loads((out / "chassis.json").read_text())
    assert {k: chassis[k] for k in ("dds_domain", "cyclonedds_config")} == robot["chassis"]["params"]
    assert (chassis["max_v"], chassis["max_w"]) == (robot["kinematics"]["max_linear"],
                                                    robot["kinematics"]["max_angular"])
    # the library gives the same set
    assert set(render_configs(load_robot(GO2), load_site(SITE), {}, REPO)) == GO2_CONFIGS


def test_go2_draft_has_collision_stop(tmp_path):
    """The rendered Go2 pure_pursuit.json stops for obstacles: collision detection on, a stop zone (the footprint grown
    by 0.10 m), and the Tracer's path / scan / pose timeouts. The profile sets the keys itself (not inherited from the
    neutral default, which has them off)."""
    out = tmp_path / "go2_gen"
    r = run_cli("--robot", "go2_mid360", "--site", "garage_20261121", "--configs-only", "--out", str(out))
    assert r.returncode == 0, r.stderr
    rpp = json.loads((out / "pure_pursuit.json").read_text())
    assert rpp["use_collision_detection"] is True
    want_zone = [[0.45, 0.255], [0.45, -0.255], [-0.45, -0.255], [-0.45, 0.255]]
    assert len(rpp["stop_zone"]) == 4 and all(close(a, b, 1e-9) for a, b in zip(rpp["stop_zone"], want_zone)), \
        rpp["stop_zone"]
    tracer = render_configs(load_robot(TRACER), load_site(SITE), {}, REPO)["pure_pursuit.json"]
    assert {k: rpp[k] for k in RPP_SAFETY_KEYS} == {k: tracer[k] for k in RPP_SAFETY_KEYS}
    assert (rpp["path_timeout_s"], rpp["scan_timeout_s"], rpp["pose_timeout_s"]) == (2.5, 1.0, 0.5)
    assert set(RPP_SAFETY_KEYS) <= set(load_robot(GO2)["modules"].get("pure_pursuit", {}))
