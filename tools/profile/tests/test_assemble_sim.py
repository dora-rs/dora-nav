"""The simulation dataflow assembled from the descriptions (profile_lib/assemble_sim.py, nav modules P2, spec 11.3):
sim2d stands in for the sensors, the chassis and the obstacle scan; the localization module runs in the loop when its
description has sim:, else sim_truth stands in for it."""
import copy
import os

import pytest

from profile_lib.assemble_sim import SIM_ABSENT_PORTS, assemble_sim, sim_ports
from profile_lib.layout import Layout
from profile_lib.schema import ProfileError
from render import load_profiles
from test_sensors_pipeline import FRONT, REPO, TEST_LOC, make_pkg, profiles

GEN = "/abs/gen"


def _by_id(a):
    return {n["id"]: n for n in a.nodes}


def _src(v):
    return v["source"] if isinstance(v, dict) else v


def _tree(robot, site):
    layout = Layout(REPO)
    r, s = load_profiles(layout, robot, site)
    return assemble_sim(r, s, layout, REPO, GEN)


def test_tracer_sim_uses_sim_truth_and_today_s_wiring():
    a = _tree("tracer_mini", "garage_20261121")
    n = _by_id(a)
    assert a.localization == "sim_truth" and a.in_loop is False
    assert [x["id"] for x in a.nodes] == ["sim2d", "sim_truth", "navcmd", "goal_resume", "astar_planner",
                                          "pure_pursuit", "cmd_gate"]
    assert n["sim_truth"]["inputs"]["pose"] == "sim2d/map_base"
    for planner in ("astar_planner", "pure_pursuit"):
        assert _src(n[planner]["inputs"]["pose"]) == "sim_truth/pose"
        assert _src(n[planner]["inputs"]["scan"]) == "sim2d/scan"
    assert _src(n["cmd_gate"]["inputs"]["status"]) == "sim_truth/trust"
    assert _src(n["goal_resume"]["inputs"]["trust"]) == "sim_truth/trust"
    assert _src(n["goal_resume"]["inputs"]["refine_state"]) == "sim_truth/state"
    assert "chassis" not in n["cmd_gate"]["inputs"] and "chassis" not in n["navcmd"]["inputs"]
    assert n["sim2d"] == {"id": "sim2d", "path": os.path.join(REPO, "build/modules/simulation/sim2d_dora/sim2d_dora_node"),
                          "args": GEN + "/sim2d.json", "inputs": {"cmd_vel": "cmd_gate/cmd_vel", "tick": "dora/timer/millis/50"},
                          "outputs": ["map_base", "scan", "sim_state"]}
    assert SIM_ABSENT_PORTS == ("chassis.state",)


def _loop_loc():
    doc = copy.deepcopy(TEST_LOC)
    doc["sim"] = {"slots": ["lidar2d"], "odom": True}
    doc["nodes"][0]["inputs"]["odom"] = {"port": "chassis.odom", "accepts": ["odom.wheel/v2"], "queue_size": 100}
    return doc


def test_a_sim_capable_localization_runs_in_the_loop(tmp_path):
    layout = make_pkg(tmp_path, {"lidar2d": FRONT}, {"localization": "test_loc"}, modules=[("test_loc", _loop_loc())])
    robot, site = profiles(layout)
    a = assemble_sim(robot, site, layout, REPO, GEN)
    n = _by_id(a)
    assert a.localization == "test_loc" and a.in_loop is True
    assert n["test_loc"]["inputs"]["scan"] == {"source": "sim2d/scan_sensor", "queue_size": 4}
    assert n["test_loc"]["inputs"]["odom"] == {"source": "sim2d/odom", "queue_size": 100}
    assert n["test_loc"]["args"] == GEN + "/test_loc.json"
    assert n["sim2d"]["outputs"] == ["map_base", "scan", "sim_state", "scan_sensor", "odom"]
    assert _src(n["pure_pursuit"]["inputs"]["pose"]) == "test_loc/pose"
    assert a.ports["sim.truth"].source == "sim2d/map_base"


def test_ackermann_sim_wires_replan_like_today():
    n = _by_id(_tree("ref_ackermann", "sim_box_3p2x4p6"))
    assert _src(n["astar_planner"]["inputs"]["replan"]) == "pure_pursuit/replan"
    assert "replan" in n["pure_pursuit"]["outputs"] and "phase" in n["pure_pursuit"]["outputs"]
    assert "plan_info" in n["astar_planner"]["outputs"]


def test_a_missing_source_other_than_chassis_state_is_an_error(tmp_path):
    doc = _loop_loc()
    doc["nodes"][0]["inputs"]["lio"] = {"port": "odom.lio", "accepts": ["odom.lio/v1"]}
    layout = make_pkg(tmp_path, {"lidar2d": FRONT}, {"localization": "test_loc"}, modules=[("test_loc", doc)])
    robot, site = profiles(layout)
    with pytest.raises(ProfileError) as e:
        assemble_sim(robot, site, layout, REPO, GEN)
    assert "odom.lio" in str(e.value) and "no producer" in str(e.value), str(e.value)


def test_core_paths_are_absolute_under_core():
    n = _by_id(_tree("tracer_mini", "garage_20261121"))
    assert n["navcmd"]["path"] == os.path.join(REPO, "modules/interface/nav_command/nav_command.py")
    assert n["sim_truth"]["path"] == os.path.join(REPO, "modules/simulation/sim_truth/sim_truth.py")
    assert n["cmd_gate"]["path"] == os.path.join(REPO, "build/modules/safety/cmd_gate_dora/cmd_gate_dora_node")
    assert n["cmd_gate"]["args"] == GEN + "/cmd_gate.json"


def test_sim_ports_table():
    p = sim_ports()
    assert {k: (v.source, v.type) for k, v in p.items()} == {
        "sensor.lidar2d.scan": ("sim2d/scan_sensor", "scan.sensor/v1"), "chassis.odom": ("sim2d/odom", "odom.wheel/v2"),
        "obstacle.scan": ("sim2d/scan", "scan.base/v1"), "sim.truth": ("sim2d/map_base", "pose.map_base/v1")}
    assert set(sim_ports(scan=False, odom=False)) == {"obstacle.scan", "sim.truth"}
