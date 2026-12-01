"""Profile parameters of the plan 4 wrap-up, stage 1: obstacles.angle_min / angle_max (B4), base.stop_zone_margin /
plan_clearance (W5), kinematics.max_reverse on a differential robot (W6), nav_api.operator_port / app_port (W9).
Each one left out renders exactly as before (the Tracer golden files: test_golden_configs / test_golden_dataflow)."""
import json
import math
import os

import pytest
import yaml

from profile_lib.render_configs import _grow, dumps_config, render_configs
from profile_lib.render_dataflow import render_bridge, render_dataflow
from profile_lib.schema import ProfileError, load_robot, load_site

REPO = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", "..", ".."))
TRACER = os.path.join(REPO, "robots", "tracer_mini", "robot.yaml")
HUNTER = os.path.join(REPO, "robots", "hunter_se", "robot.yaml")
SITE = os.path.join(REPO, "sites", "garage_20261121", "site.yaml")
HUNTER_SITE = os.path.join(REPO, "sites", "area_3p2x4p6_20261127", "site.yaml")


def _doc(path=TRACER):
    with open(path) as f:
        doc = yaml.safe_load(f)
    doc.pop("studio", None)          # the model path is relative to the robot's directory
    return doc


def _load(tmp_path, doc, name="p4_bot"):
    d = tmp_path / "robots" / name
    d.mkdir(parents=True)
    (d / "robot.yaml").write_text(yaml.safe_dump(dict(doc, robot=name)))
    return load_robot(str(d / "robot.yaml"))


def _configs(robot, site=SITE):
    return render_configs(robot, load_site(site), {}, REPO)


# --- B4: obstacles.angle_min / angle_max ---

def test_cloud_to_scan_without_angles_is_as_before(tmp_path):
    base = _configs(load_robot(TRACER))["cloud_to_scan.json"]
    assert "angle_min" not in base and "angle_max" not in base
    again = _configs(_load(tmp_path, _doc()))["cloud_to_scan.json"]
    base.pop("_comment"), again.pop("_comment")
    assert dumps_config("cloud_to_scan.json", again) == dumps_config("cloud_to_scan.json", base)


def test_cloud_to_scan_angles_rendered(tmp_path):
    doc = _doc()
    doc["obstacles"] = dict(doc.get("obstacles") or {}, angle_min=-2.0, angle_max=1.5)
    c = _configs(_load(tmp_path, doc))["cloud_to_scan.json"]
    assert (c["angle_min"], c["angle_max"]) == (-2.0, 1.5)
    doc["obstacles"] = {"angle_max": 1.0}                       # one alone: the other stays at the code default
    c = _configs(_load(tmp_path, doc, "p4_bot2"))["cloud_to_scan.json"]
    assert c["angle_max"] == 1.0 and "angle_min" not in c


@pytest.mark.parametrize("angles", [{"angle_min": -3.2}, {"angle_max": 3.2}, {"angle_min": 1.0, "angle_max": 1.0},
                                    {"angle_min": 1.0, "angle_max": -1.0}, {"angle_min": 3.2, "angle_max": 3.3}])
def test_cloud_to_scan_angle_range_checked(tmp_path, angles):
    doc = _doc()
    doc["obstacles"] = angles
    with pytest.raises(ProfileError, match="obstacles.angle_m"):
        _load(tmp_path, doc)


def test_cloud_to_scan_full_circle_allowed(tmp_path):
    doc = _doc()
    doc["obstacles"] = {"angle_min": -math.pi, "angle_max": math.pi}
    _load(tmp_path, doc)


# --- W5: base.stop_zone_margin / plan_clearance ---

def test_margins_default_as_before():
    b = load_robot(TRACER)["base"]
    assert (b["stop_zone_margin"], b["plan_clearance"]) == (0.10, 0.05)


def test_margins_reach_stop_zone_and_hybrid_footprint(tmp_path):
    doc = _doc(HUNTER)
    doc["base"].update(stop_zone_margin=0.2, plan_clearance=0.08)
    robot = _load(tmp_path, doc)
    c = _configs(robot, HUNTER_SITE)
    fp = robot["base"]["footprint"]
    assert c["pure_pursuit.json"]["stop_zone"] == _grow(fp, 0.2)
    assert c["hybrid_astar.json"]["footprint"] == _grow(fp, 0.28)
    default = _configs(load_robot(HUNTER), HUNTER_SITE)
    assert default["pure_pursuit.json"]["stop_zone"] == _grow(fp, 0.10)
    assert default["hybrid_astar.json"]["footprint"] == _grow(fp, 0.15)
    # the start escape (hybrid_astar_dora README): the planner may start where only the stop zone is clear
    assert c["hybrid_astar.json"]["start_escape_footprint"] == _grow(fp, 0.2)
    assert default["hybrid_astar.json"]["start_escape_footprint"] == _grow(fp, 0.10)
    assert default["hybrid_astar.json"]["start_escape_m"] == 1.0
    assert default["hybrid_astar.json"]["final_approach_m"] == 0.8   # the final approach (staging pose)


def test_start_escape_tunable_but_its_footprint_derived(tmp_path):
    doc = _doc(HUNTER)
    doc.setdefault("modules", {}).setdefault("hybrid_astar", {})["start_escape_m"] = 0.0   # 0 = off
    c = _configs(_load(tmp_path, doc), HUNTER_SITE)
    assert c["hybrid_astar.json"]["start_escape_m"] == 0.0
    doc["modules"]["hybrid_astar"]["final_approach_m"] = 0.0                              # 0 = off
    assert _configs(_load(tmp_path / "fa", doc), HUNTER_SITE)["hybrid_astar.json"]["final_approach_m"] == 0.0
    doc["modules"]["hybrid_astar"] = {"start_escape_footprint": [[0.1, 0.1], [0.1, -0.1], [-0.1, 0.0]]}
    with pytest.raises(ProfileError, match="start_escape_footprint.*derived"):
        _configs(_load(tmp_path / "b", doc), HUNTER_SITE)


@pytest.mark.parametrize("field", ["stop_zone_margin", "plan_clearance"])
def test_margins_not_negative(tmp_path, field):
    doc = _doc()
    doc["base"][field] = -0.01
    with pytest.raises(ProfileError, match="base." + field):
        _load(tmp_path, doc)


# --- W6: kinematics.max_reverse on a differential robot ---

def test_differential_max_reverse_opens_the_gate_floor(tmp_path):
    assert "min_vx" not in _configs(load_robot(TRACER))["cmd_gate.json"]        # default 0: as before
    doc = _doc()
    doc["kinematics"]["max_reverse"] = 0.1
    robot = _load(tmp_path, doc)
    assert robot["kinematics"]["max_reverse"] == 0.1
    c = _configs(robot)
    assert c["cmd_gate.json"]["min_vx"] == -0.1
    # the differential planner and controller never plan reversing: their configs do not change
    tracer = _configs(load_robot(TRACER))
    for name in ("pure_pursuit.json", "astar_planner.json"):
        a, b = dict(c[name]), dict(tracer[name])
        a.pop("_comment", None), b.pop("_comment", None)
        assert a == b, name


def test_differential_explicit_zero_is_as_before(tmp_path):
    doc = _doc()
    doc["kinematics"]["max_reverse"] = 0.0
    assert "min_vx" not in _configs(_load(tmp_path, doc))["cmd_gate.json"]


@pytest.mark.parametrize("value", [-0.1, 5.0])
def test_differential_max_reverse_bounds(tmp_path, value):
    doc = _doc()
    doc["kinematics"]["max_reverse"] = value
    with pytest.raises(ProfileError, match="kinematics.max_reverse"):
        _load(tmp_path, doc)


# --- W9: nav_api.operator_port / app_port ---

def _navcmd_env(text):
    nodes = {n["id"]: n for n in yaml.safe_load(text)["nodes"]}
    return nodes["navcmd"].get("env", {})


def test_default_ports_render_as_before():
    robot = load_robot(TRACER)
    assert _navcmd_env(render_dataflow(robot, load_site(SITE), REPO)) == {"NAV_ROBOT_ID": "tracer"}
    assert render_bridge(robot, load_site(SITE), {}, REPO)["cmd"]["forward"] == "127.0.0.1:9998"


@pytest.mark.parametrize("flow", ["nav", "localization"])
def test_ports_one_value_for_dataflow_and_bridge(tmp_path, flow):
    doc = _doc()
    doc["nav_api"] = {"operator_port": 19990, "app_port": 19991}
    robot = _load(tmp_path, doc)
    env = _navcmd_env(render_dataflow(robot, load_site(SITE), REPO, flow=flow))
    assert env["NAV_COMMAND_PORT"] == "19990" and env["NAV_API_PORT"] == "19991"
    assert render_bridge(robot, load_site(SITE), {}, REPO)["cmd"]["forward"] == "127.0.0.1:19990"


def test_app_port_reaches_the_zenoh_gateway(tmp_path):
    doc = _doc()
    doc["nav_api"] = {"app_port": 19991, "zenoh": {"listen": ["tcp/127.0.0.1:7460"]}}
    robot = _load(tmp_path, doc)
    nodes = {n["id"]: n for n in yaml.safe_load(render_dataflow(robot, load_site(SITE), REPO))["nodes"]}
    assert nodes["nav_api_zenoh"]["env"]["NAV_API_PORT"] == "19991"
    assert nodes["navcmd"]["env"] == {"NAV_ROBOT_ID": "tracer", "NAV_API_PORT": "19991"}


@pytest.mark.parametrize("ports,field", [({"operator_port": 0}, "operator_port"),
                                         ({"app_port": 70000}, "app_port"),
                                         ({"operator_port": "9998"}, "operator_port"),
                                         ({"operator_port": 9999}, "app_port")])
def test_ports_checked(tmp_path, ports, field):
    doc = _doc()
    doc["nav_api"] = ports
    with pytest.raises(ProfileError, match="nav_api." + field):
        _load(tmp_path, doc)


def test_bridge_template_has_no_forward():
    with open(os.path.join(REPO, "tools", "profile", "templates", "bridge.json")) as f:
        assert "forward" not in json.load(f)["cmd"]
