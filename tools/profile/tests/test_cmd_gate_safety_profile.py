"""Tests for robot_profile 1.6 optional cmd_gate safety pipeline (collision_monitor & velocity_smoother)
and sim2d.boxes schema validation."""
import copy
import os

import pytest
import yaml

from profile_lib import assemble, geometry, versions
from profile_lib.render_configs import render_configs
from profile_lib.render_dataflow import render_dataflow
from profile_lib.schema import ProfileError, load_robot, load_site, validate_sim2d

REPO = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", "..", ".."))
TRACER_YAML = os.path.join(REPO, "robots", "tracer_mini", "robot.yaml")
REF_ACK_YAML = os.path.join(REPO, "robots", "ref_ackermann", "robot.yaml")
HUNTER_YAML = os.path.join(REPO, "robots", "hunter_se", "robot.yaml")
SITE_YAML = os.path.join(REPO, "sites", "sim_box_3p2x4p6", "site.yaml")


def _load_raw(path):
    with open(path) as f:
        return yaml.safe_load(f)


def _write_robot(tmp_path, raw):
    p = tmp_path / "robot.yaml"
    p.write_text(yaml.safe_dump(raw, sort_keys=False))
    return str(p)


def test_default_robots_unchanged_no_scan_on_cmd_gate():
    site = load_site(SITE_YAML)
    for robot_yaml in (TRACER_YAML, HUNTER_YAML, REF_ACK_YAML):
        robot = load_robot(robot_yaml)
        assert not assemble.gate_needs_scan(robot)
        df_text = render_dataflow(robot, site, REPO)
        df = yaml.safe_load(df_text)
        gate = next(n for n in df["nodes"] if n["id"] == "cmd_gate")
        assert "scan" not in gate["inputs"]
        cfgs = render_configs(robot, site, {}, REPO)
        assert "collision_monitor" not in cfgs["cmd_gate.json"]
        assert "velocity_smoother" not in cfgs["cmd_gate.json"]


def test_safety_collision_monitor_wires_scan_and_derives_polygons(tmp_path):
    raw = _load_raw(TRACER_YAML)
    raw["obstacles"]["self_filter_margin"] = 0.04
    raw["obstacles"]["range"] = [0.20, 6.5]
    raw["safety"] = {
        "collision_monitor": {
            "enabled": True,
            "scan_timeout_s": 0.8,
            "zones": [
                {"name": "stop", "action": "stop", "margin_m": 0.10, "min_points": 4},
                {"name": "slowdown", "action": "slowdown", "margin_m": 0.35, "min_points": 4, "slowdown_ratio": 0.5},
                {"name": "approach", "action": "approach", "min_points": 4,
                 "time_before_collision_s": 1.0, "simulation_time_step_s": 0.1},
                {"name": "ring", "action": "slowdown", "radius": 0.9, "min_points": 3, "slowdown_ratio": 0.7},
            ],
        }
    }
    robot = load_robot(_write_robot(tmp_path, raw))
    site = load_site(SITE_YAML)
    assert assemble.gate_needs_scan(robot)

    df = yaml.safe_load(render_dataflow(robot, site, REPO))
    gate = next(n for n in df["nodes"] if n["id"] == "cmd_gate")
    assert gate["inputs"]["scan"] == {"source": "cloud_to_scan/scan", "queue_size": 2}

    cfgs = render_configs(robot, site, {}, REPO)
    cm = cfgs["cmd_gate.json"]["collision_monitor"]
    assert cm["enabled"] is True
    assert cm["scan_timeout_s"] == 0.8
    assert cm["min_range_m"] == 0.20
    assert cm["max_range_m"] == 6.5
    fp = robot["base"]["footprint"]
    assert cm["self_filter"] == geometry.grow_polygon(fp, 0.04)
    zones = {z["name"]: z for z in cm["zones"]}
    assert zones["stop"]["shape"] == "polygon"
    assert zones["stop"]["polygon"] == geometry.grow_polygon(fp, 0.10)
    assert zones["slowdown"]["shape"] == "polygon"
    assert zones["slowdown"]["polygon"] == geometry.grow_polygon(fp, 0.35)
    assert zones["slowdown"]["slowdown_ratio"] == 0.5
    assert zones["approach"]["shape"] == "polygon"
    assert zones["approach"]["polygon"] == [list(pt) for pt in fp]
    assert zones["approach"]["time_before_collision_s"] == 1.0
    assert zones["approach"]["simulation_time_step_s"] == 0.1
    assert zones["ring"]["shape"] == "circle"
    assert zones["ring"]["radius"] == 0.9


def test_safety_velocity_smoother_derives_velocity_bounds_from_kinematics(tmp_path):
    site = load_site(SITE_YAML)

    # Differential robot
    raw_diff = _load_raw(TRACER_YAML)
    raw_diff["kinematics"]["max_linear"] = 0.3
    raw_diff["kinematics"]["max_angular"] = 0.8
    raw_diff["safety"] = {
        "velocity_smoother": {
            "enabled": True,
            "scale_velocities": True,
            "max_accel": [0.5, 0.0, 1.5],
            "max_decel": [-0.8, 0.0, -2.0],
            "deadband_velocity": [0.02, 0.0, 0.02],
        }
    }
    diff = load_robot(_write_robot(tmp_path, raw_diff))
    vs = render_configs(diff, site, {}, REPO)["cmd_gate.json"]["velocity_smoother"]
    assert vs["enabled"] is True
    assert vs["scale_velocities"] is True
    assert vs["max_velocity"] == [0.3, 0.0, 0.8]
    assert vs["min_velocity"] == [0.0, 0.0, -0.8]
    assert vs["max_accel"] == [0.5, 0.0, 1.5]
    assert vs["max_decel"] == [-0.8, 0.0, -2.0]
    assert vs["deadband_velocity"] == [0.02, 0.0, 0.02]

    # Ackermann robot with max_reverse
    raw_ack = _load_raw(REF_ACK_YAML)
    raw_ack["kinematics"]["max_reverse"] = 0.15
    raw_ack["safety"] = copy.deepcopy(raw_diff["safety"])
    ack = load_robot(_write_robot(tmp_path, raw_ack))
    vs_ack = render_configs(ack, site, {}, REPO)["cmd_gate.json"]["velocity_smoother"]
    assert vs_ack["min_velocity"][0] == -0.15
    assert vs_ack["max_velocity"][0] == ack["kinematics"]["max_linear"]

    # Overriding derived safety keys in modules.cmd_gate must be rejected
    raw_override = copy.deepcopy(raw_diff)
    raw_override.setdefault("modules", {})["cmd_gate"] = {"velocity_smoother": {"enabled": False}}
    ov = load_robot(_write_robot(tmp_path, raw_override))
    with pytest.raises(ProfileError, match="derived from the profile"):
        render_configs(ov, site, {}, REPO)


def test_schema_rejects_self_filter_wider_than_stop_or_slowdown_margin(tmp_path):
    raw = _load_raw(TRACER_YAML)
    raw["base"]["stop_zone_margin"] = 0.20
    raw["obstacles"]["self_filter_margin"] = 0.12
    raw["safety"] = {
        "collision_monitor": {
            "enabled": True,
            "zones": [
                {"name": "stop", "action": "stop", "margin_m": 0.10, "min_points": 4},
            ],
        }
    }
    with pytest.raises(ProfileError, match="self_filter_margin"):
        load_robot(_write_robot(tmp_path, raw))


def test_assemble_fails_when_collision_monitor_enabled_without_obstacle_scan(tmp_path, monkeypatch):
    raw = _load_raw(TRACER_YAML)
    raw["safety"] = {
        "collision_monitor": {
            "enabled": True,
            "zones": [
                {"name": "stop", "action": "stop", "margin_m": 0.10, "min_points": 4},
            ],
        }
    }
    robot = load_robot(_write_robot(tmp_path, raw))
    site = load_site(SITE_YAML)

    orig_plan = assemble.plan

    def plan_without_obstacle_scan(*args, **kwargs):
        p = orig_plan(*args, **kwargs)
        orig_ports = p.ports

        def no_scan_ports():
            pts = dict(orig_ports())
            pts.pop("obstacle.scan", None)
            return pts

        p.ports = no_scan_ports
        return p

    monkeypatch.setattr(assemble, "plan", plan_without_obstacle_scan)
    with pytest.raises(ProfileError, match="obstacle.scan"):
        assemble.assemble_dataflow(robot, site, REPO)


def test_module_description_fingerprint_unchanged():
    v = versions.load_versions(REPO)
    assert str(v["interfaces"]["module_description"]["version"]) == "1.2"
    assert v["interfaces"]["module_description"]["fingerprint"] == "3b6ce5b97d37498e"
    assert versions.fingerprints()["module_description"] == "3b6ce5b97d37498e"


def test_sim2d_spec_validates_boxes():
    def fail(field, reason):
        raise ProfileError(f"{field}: {reason}")

    ok = validate_sim2d({
        "boxes": [
            {"x": 1.2, "y": 0.0, "w": 0.4, "h": 0.4, "t_on": 2.0, "t_off": 6.0},
            {"x": 2.0, "y": 0.5, "w": 0.3, "h": 0.5, "yaw_deg": 45.0, "t_on": 1.0, "t_off": 5.0, "trigger_dist": 1.5},
        ]
    }, fail)
    assert len(ok["boxes"]) == 2
    assert ok["boxes"][0]["t_on"] == 2.0
    assert ok["boxes"][1]["trigger_dist"] == 1.5

    # Reject t_off <= t_on
    with pytest.raises(ProfileError, match="t_off"):
        validate_sim2d({"boxes": [{"x": 1.0, "y": 0.0, "w": 0.4, "h": 0.4, "t_on": 5.0, "t_off": 5.0}]}, fail)

    # Reject w <= 0
    with pytest.raises(ProfileError, match="w"):
        validate_sim2d({"boxes": [{"x": 1.0, "y": 0.0, "w": 0.0, "h": 0.4, "t_on": 1.0, "t_off": 5.0}]}, fail)


def test_schema_rejects_tiny_approach_step_and_asymmetric_zero_accel_decel(tmp_path):
    # Tiny simulation_time_step_s (< 1e-3) or excessive step count (> 1000)
    raw = _load_raw(TRACER_YAML)
    raw["safety"] = {
        "collision_monitor": {
            "enabled": True,
            "zones": [
                {"name": "approach", "action": "approach",
                 "time_before_collision_s": 1.0, "simulation_time_step_s": 1e-5},
            ],
        }
    }
    with pytest.raises(ProfileError, match="simulation_time_step_s"):
        load_robot(_write_robot(tmp_path, raw))

    raw_many = _load_raw(TRACER_YAML)
    raw_many["safety"] = {
        "collision_monitor": {
            "enabled": True,
            "zones": [
                {"name": "approach", "action": "approach",
                 "time_before_collision_s": 20.0, "simulation_time_step_s": 0.01},
            ],
        }
    }
    with pytest.raises(ProfileError, match="steps"):
        load_robot(_write_robot(tmp_path, raw_many))

    # Asymmetric zero accel/decel (max_accel[0] > 0 with max_decel[0] == 0)
    raw_asym = _load_raw(TRACER_YAML)
    raw_asym["safety"] = {
        "velocity_smoother": {
            "enabled": True,
            "max_accel": [0.5, 0.0, 1.5],
            "max_decel": [0.0, 0.0, -2.0],
        }
    }
    with pytest.raises(ProfileError, match="max_decel"):
        load_robot(_write_robot(tmp_path, raw_asym))
