"""The mapping and localization dataflows (Hunter SE plan 3, Task 2): sensors + super_lio saving a map + a logger, and
sensors + the localization chain + a logger. The car is only ever driven by the user's RC remote, so neither flow has a
chassis, a planner or a controller. The nav flow (no --flow) stays as it was (test_golden_dataflow)."""
import os

import pytest
import yaml

from profile_lib.render_configs import _ros_params, render_configs, render_mapping_configs
from profile_lib.render_dataflow import _check_graph, render_dataflow
from profile_lib.schema import ProfileError, load_robot, load_site
from test_golden_dataflow import repo, run_cli  # noqa: F401  (repo: a scratch copy of the inputs)

REPO = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", "..", ".."))
RIG = load_robot(os.path.join(REPO, "robots", "sensor_rig_helios_wit", "robot.yaml"))
TRACER = load_robot(os.path.join(REPO, "robots", "tracer_mini", "robot.yaml"))
SITE = load_site(os.path.join(REPO, "sites", "garage_20261121", "site.yaml"))
MAP_DIR = "/data/maps/area_test"
LOG_DIR = "/data/logs/loc"
FORBIDDEN_IDS = {"astar_planner", "pure_pursuit", "cmd_gate", "sim", "goal_resume", "cloud_to_scan"}


def nodes(text):
    return {n["id"]: n for n in yaml.safe_load(text)["nodes"]}


def mapping(robot, map_dir=MAP_DIR):
    return render_dataflow(robot, None, REPO, flow="mapping", map_dir=map_dir)


def localization(robot, **kw):
    return render_dataflow(robot, SITE, REPO, flow="localization", **kw)


def lio_params(doc):
    return _ros_params(doc, "super_lio.yaml")


def test_nav_flow_is_the_default():
    for robot in (TRACER, RIG):
        assert render_dataflow(robot, SITE, REPO) == render_dataflow(robot, SITE, REPO, flow="nav")


def test_mapping_flow_rig():
    n = nodes(mapping(RIG))
    nav = nodes(render_dataflow(RIG, SITE, REPO))
    lidar, imu = nav_lidar(nav), nav_imu(nav)
    assert lidar != imu                                                   # the rig has a separate IMU
    assert set(n) == {lidar, imu, "super_lio", "nav_logger"}
    assert n["super_lio"]["args"] == "gen/super_lio_mapping.yaml"
    assert n["super_lio"]["inputs"]["imu"]["source"] == imu + "/imu"
    assert n["super_lio"]["inputs"]["pointcloud"]["source"] == lidar + "/pointcloud"
    assert n["nav_logger"]["env"] == {"NAV_LOG_DIR": MAP_DIR + "/log"}
    assert n["nav_logger"]["inputs"] == {"lio_odom": "super_lio/odom"}


def test_mapping_super_lio_is_never_restarted():
    # a restart wipes PCD/ and starts a new frame: a mapping run that loses super_lio must be redone, not resumed
    for robot in (RIG, TRACER):
        assert "restart_policy" not in nodes(mapping(robot))["super_lio"]
    # the localization flow keeps its restart policies (super_lio there is the odometry source, and restarts are handled)
    loc = nodes(localization(RIG))
    assert loc["super_lio"]["restart_policy"] == "on-failure"
    assert loc["navcmd"]["restart_policy"] == "on-failure"


def test_mapping_super_lio_config_is_navs_with_the_map_keys():
    mapped = render_mapping_configs(RIG, REPO, MAP_DIR)
    nav = render_configs(RIG, SITE, {}, REPO)["super_lio.yaml"]
    got, base = lio_params(mapped["super_lio_mapping.yaml"]), lio_params(nav)
    assert got["lio.map.save_map"] is True
    assert got["lio.map.save_map_dir"] == MAP_DIR
    assert got["lio.map.map_name"] == "map.pcd"
    assert got["lio.map.if_filter"] is True
    assert got["lio.map.ds_size"] == 0.05
    keys = ("lio.map.save_map", "lio.map.save_map_dir", "lio.map.map_name", "lio.map.if_filter", "lio.map.ds_size")
    assert {k: v for k, v in got.items() if k not in keys} == {k: v for k, v in base.items() if k not in keys}
    assert set(mapped) == {"super_lio_mapping.yaml", "lidar.json", "imu.json"}


def test_mapping_flow_imu_in_lidar():
    n = nodes(mapping(TRACER))
    lidar = nodes(render_dataflow(TRACER, SITE, REPO))["super_lio"]["inputs"]["pointcloud"]["source"].split("/")[0]
    assert set(n) == {lidar, "super_lio", "nav_logger"}
    assert n["super_lio"]["inputs"]["imu"]["source"] == lidar + "/imu"


def test_mapping_needs_absolute_map_dir():
    for bad in ("maps/x", "", None):
        with pytest.raises(ProfileError) as e:
            mapping(RIG, map_dir=bad)
        assert "--map-dir" in str(e.value)


def test_localization_flow_rig():
    n = nodes(localization(RIG))
    nav = nodes(render_dataflow(RIG, SITE, REPO))
    assert {"hdl", "loc_refine", "loc_trust", "pose_fuser", "nav_logger", "navcmd", "super_lio"} <= set(n)
    assert set(n) == {nav_lidar(nav), nav_imu(nav), "super_lio", "hdl", "pose_fuser", "loc_refine", "loc_trust",
                      "navcmd", "nav_logger"}
    # no --log-dir: the robot's own directory, as nav (W2: by robot_id)
    assert n["nav_logger"]["env"] == {"NAV_LOG_DIR": "~/nvme/%s_nav/dora_logs" % RIG["robot_id"]}
    assert nodes(render_dataflow(RIG, SITE, REPO))["nav_logger"]["env"] == n["nav_logger"]["env"]
    assert set(n["nav_logger"]["inputs"]) >= {"refine_state", "refine_initialpose", "trust", "map_base", "hdl_pose",
                                              "lio_odom"}
    for name, src in n["nav_logger"]["inputs"].items():                   # the nav template's wiring, input by input
        assert nav["nav_logger"]["inputs"][name] == src
    for node in ("hdl", "loc_refine", "loc_trust", "pose_fuser", "super_lio"):
        assert {k: v for k, v in n[node].items()} == {k: v for k, v in nav[node].items()}
    n = nodes(localization(RIG, log_dir=LOG_DIR))
    assert n["nav_logger"]["env"] == {"NAV_LOG_DIR": LOG_DIR}


def nav_lidar(nav):
    return nav["super_lio"]["inputs"]["pointcloud"]["source"].split("/")[0]


def nav_imu(nav):
    return nav["super_lio"]["inputs"]["imu"]["source"].split("/")[0]


def test_localization_needs_absolute_log_dir():
    with pytest.raises(ProfileError) as e:
        localization(RIG, log_dir="logs")
    assert "--log-dir" in str(e.value)


@pytest.mark.parametrize("robot", [RIG, TRACER], ids=["rig", "tracer_mini"])
@pytest.mark.parametrize("flow", ["mapping", "localization"])
def test_no_motion_in_new_flows(robot, flow):
    text = mapping(robot) if flow == "mapping" else localization(robot)
    n = nodes(text)
    assert robot["chassis"]["node_id"] not in n
    assert not set(n) & FORBIDDEN_IDS
    for node in n.values():
        assert "cmd_vel" not in (node.get("outputs") or [])
    for node in n.values():              # no input reads a motion output either
        for v in (node.get("inputs") or {}).values():
            assert (v["source"] if isinstance(v, dict) else v).split("/")[0] not in FORBIDDEN_IDS | {
                robot["chassis"]["node_id"]}
    _check_graph(text, {}, {})


@pytest.mark.parametrize("robot", [RIG, TRACER], ids=["rig", "tracer_mini"])
def test_nav_logger_path_exists_from_the_apps_dir(robot):
    for text in (mapping(robot), localization(robot)):
        path = nodes(text)["nav_logger"]["path"]
        assert os.path.isfile(os.path.normpath(os.path.join(REPO, "apps", robot["apps_dir"], path))), path


def test_cli_flow_arguments(repo):  # noqa: F811
    base = ("--repo", str(repo))
    r = run_cli(*base, "--robot", "tracer_mini", "--flow", "mapping")
    assert r.returncode == 2 and "--map-dir" in r.stderr
    r = run_cli(*base, "--robot", "tracer_mini", "--flow", "mapping", "--map-dir", "rel/dir")
    assert r.returncode == 2 and "--map-dir" in r.stderr
    r = run_cli(*base, "--robot", "tracer_mini", "--flow", "localization")
    assert r.returncode == 2 and "--site" in r.stderr
    for flow, extra in (("mapping", ("--map-dir", MAP_DIR)), ("localization", ("--site", "garage_20261121"))):
        r = run_cli(*base, "--robot", "tracer_mini", "--flow", flow, "--configs-only", *extra)
        assert r.returncode == 2 and "--configs-only" in r.stderr and "--flow" in r.stderr, r.stderr
    r = run_cli(*base, "--robot", "tracer_mini", "--site", "garage_20261121", "--map-dir", MAP_DIR)
    assert r.returncode == 2 and "--map-dir" in r.stderr
    r = run_cli(*base, "--robot", "tracer_mini", "--flow", "mapping", "--map-dir", MAP_DIR, "--site", "garage_20261121")
    assert r.returncode == 2 and "--site" in r.stderr
    assert not (repo / "apps").exists()                       # nothing was written by any refusal

    r = run_cli(*base, "--robot", "sensor_rig_helios_wit", "--flow", "mapping", "--map-dir", MAP_DIR)
    assert r.returncode == 0, r.stderr
    app = repo / "apps" / "rig"
    assert sorted(os.listdir(str(app))) == ["gen", "rig-nav-mapping.gen.yml"]
    assert set(os.listdir(str(app / "gen"))) == {"lidar.json", "imu.json", "super_lio_mapping.yaml"}
    assert "# render id: " in (app / "rig-nav-mapping.gen.yml").read_text()

    r = run_cli(*base, "--robot", "sensor_rig_helios_wit", "--site", "garage_20261121", "--flow", "localization",
                "--log-dir", LOG_DIR)
    assert r.returncode == 0, r.stderr
    assert sorted(os.listdir(str(app))) == ["gen", "rig-nav-localization.gen.yml", "rig-nav-mapping.gen.yml"]
    assert "bringup.env" not in os.listdir(str(app / "gen"))
    gen = set(os.listdir(str(app / "gen")))
    assert {"hdl.json", "super_lio.yaml", "loc_refine.yaml", "loc_trust.json", "lidar.json", "imu.json"} <= gen
    assert gen == (set(render_configs(RIG, SITE, {}, str(repo))) | {"bridge.json", "super_lio_mapping.yaml"})
    n = nodes((app / "rig-nav-localization.gen.yml").read_text())
    assert n["nav_logger"]["env"] == {"NAV_LOG_DIR": LOG_DIR}


def test_nav_logger_path_follows_apps_dir():
    # nav_logger.py lives in apps/common/ and nodes run in apps/<apps_dir>/: the nav flow of any other apps_dir must
    # reach it through ../common/ (the bare name only resolved for the Tracer, whose apps/tracer/nav_logger.py links
    # to it; found running the Hunter on 2026-11-28)
    hunter = load_robot(os.path.join(REPO, "robots", "hunter_se", "robot.yaml"))
    for robot, want in ((TRACER, "nav_logger.py"), (RIG, "../common/nav_logger.py"),
                        (hunter, "../common/nav_logger.py")):
        path = nodes(render_dataflow(robot, SITE, REPO))["nav_logger"]["path"]
        assert path == want
        assert os.path.isfile(os.path.normpath(os.path.join(REPO, "apps", robot["apps_dir"], path)))


def test_mapping_and_localization_flows_reach_the_shared_logger():
    for text in (mapping(RIG), localization(RIG)):
        assert nodes(text)["nav_logger"]["path"] == "../common/nav_logger.py"


def test_nav_logger_dir_by_robot_id():
    """W2 (plan 4 boundary report): every robot's nav_logger writes to ~/nvme/<robot_id>_nav/dora_logs; for the
    Tracer (robot_id tracer) that is the logger's own default, so its dataflow has no env (golden unchanged)."""
    tracer = load_robot(os.path.join(REPO, "robots", "tracer_mini", "robot.yaml"))
    hunter = load_robot(os.path.join(REPO, "robots", "hunter_se", "robot.yaml"))
    assert "env" not in nodes(render_dataflow(tracer, load_site(os.path.join(REPO, "sites", "garage_20261121",
                                                                            "site.yaml")), REPO))["nav_logger"]
    hsite = load_site(os.path.join(REPO, "sites", "area_3p2x4p6_20261127", "site.yaml"))
    assert nodes(render_dataflow(hunter, hsite, REPO))["nav_logger"]["env"] == \
        {"NAV_LOG_DIR": "~/nvme/hunter_nav/dora_logs"}
