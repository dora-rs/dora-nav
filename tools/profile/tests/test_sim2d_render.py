"""sim2d.json derived from the profiles; site test_goals."""
import json
import os

import pytest

from profile_lib.render_configs import render_configs
from profile_lib.schema import ProfileError, load_robot, load_site

REPO = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", "..", ".."))
ROBOT = os.path.join(REPO, "robots", "tracer_mini", "robot.yaml")
SITE = os.path.join(REPO, "sites", "garage_20261121", "site.yaml")
HAND = os.path.join(REPO, "modules", "simulation", "sim2d_dora", "config", "sim2d_garage.json")


def render():
    return render_configs(load_robot(ROBOT), load_site(SITE), {}, REPO)


def close(a, b):
    if isinstance(a, list):
        return len(a) == len(b) and all(close(x, y) for x, y in zip(a, b))
    return abs(a - b) <= 1e-9 if isinstance(a, (int, float)) else a == b


def test_tracer_sim2d_matches_hand_written():
    got = render()["sim2d.json"]
    want = json.load(open(HAND))
    keys = {k for k in want if not k.startswith("_") and k != "start"}
    assert {k for k in got if not k.startswith("_")} == keys | {"start"}
    for k in keys:
        assert close(got[k], want[k]), (k, got[k], want[k])
    # the derived sim starts at the site's cold-start pose (yaw in degrees), not at the hand-written P5 origin
    assert close(got["start"], [-0.06, 0.015, 4.4])
    assert got["sensor_xy"] == [0.03, 0.0]
    assert got["cmd_timeout_s"] == 0.5


def test_sim2d_cmd_timeout_from_chassis_config(monkeypatch):
    import profile_lib.render_configs as rc
    robot, site = load_robot(ROBOT), load_site(SITE)
    assert rc._render_sim2d(robot, site, {"cmd_timeout_s": 0.3}, REPO)["cmd_timeout_s"] == 0.3
    assert rc._render_sim2d(robot, site, {}, REPO)["cmd_timeout_s"] == 0.5


def write_site(tmp_path, goals):
    text = open(SITE).read().split("# Conformance sim goals")[0] + "test_goals: %s\n" % goals
    p = tmp_path / "site.yaml"
    p.write_text(text)
    return p


def test_site_test_goals_parse_and_reject_bad(tmp_path):
    site = load_site(write_site(tmp_path, "[{id: P, x: 0, y: 1, yaw_deg: 0}]"))
    assert site["test_goals"] == [{"id": "P", "x": 0.0, "y": 1.0, "yaw_deg": 0.0}]
    assert load_site(write_site(tmp_path, "[{id: P, x: 0, y: 1}]"))["test_goals"][0]["yaw_deg"] == 0.0
    with pytest.raises(ProfileError, match=r"test_goals\[0\]\.id"):
        load_site(write_site(tmp_path, "[{x: 0, y: 1}]"))
    with pytest.raises(ProfileError, match=r"test_goals\[0\]\.x"):
        load_site(write_site(tmp_path, "[{id: P, x: a, y: 1}]"))


def test_garage_site_has_goals():
    goals = {g["id"]: (g["x"], g["y"], g["yaw_deg"]) for g in load_site(SITE)["test_goals"]}
    assert goals == {"P": (0.0, 1.0, 0.0), "P5": (0.0, 0.0, 0.0)}


# --- modules.sim2d: optional realism (schema.SIM2D_SPEC) ---

def write_robot(tmp_path, sim2d_yaml, base=ROBOT):
    """The robot file with modules.sim2d set to the given YAML."""
    import yaml
    doc = yaml.safe_load(open(base))
    doc.setdefault("modules", {})["sim2d"] = yaml.safe_load(sim2d_yaml)
    d = tmp_path / os.path.basename(os.path.dirname(base))
    d.mkdir(exist_ok=True)
    p = d / "robot.yaml"
    p.write_text(yaml.safe_dump(doc, sort_keys=False))
    return p


def test_sim2d_realism_absent_writes_no_group():
    got = render()["sim2d.json"]
    assert "actuator" not in got and "pose_error" not in got


def test_sim2d_realism_rendered_as_given(tmp_path):
    robot = load_robot(write_robot(tmp_path, "actuator: {latency_s: 0.1, steer_zero_at_stop: true, v_gain: 0.9}\n"
                                             "pose_error: {drift_xy: 0.025, tau_s: 1, seed: 3}"))
    got = render_configs(robot, load_site(SITE), {}, REPO)["sim2d.json"]
    assert got["actuator"] == {"latency_s": 0.1, "steer_zero_at_stop": True, "v_gain": 0.9}
    assert got["pose_error"] == {"drift_xy": 0.025, "tau_s": 1.0, "seed": 3}
    # nothing else changes
    plain = render()["sim2d.json"]
    assert {k: v for k, v in got.items() if k not in ("actuator", "pose_error")} == plain


def test_sim2d_realism_one_group(tmp_path):
    robot = load_robot(write_robot(tmp_path, "pose_error: {white_xy: 0.01}"))
    got = render_configs(robot, load_site(SITE), {}, REPO)["sim2d.json"]
    assert got["pose_error"] == {"white_xy": 0.01} and "actuator" not in got


@pytest.mark.parametrize("block, match", [
    ("actuator: {latency: 0.1}", r"modules\.sim2d\.actuator\.latency: unknown field"),
    ("noise: {}", r"modules\.sim2d\.noise: unknown field"),
    ("actuator: {accel: -0.5}", r"modules\.sim2d\.actuator\.accel: expected a number >= 0"),
    ("actuator: {v_gain: 0}", r"modules\.sim2d\.actuator\.v_gain: expected a number > 0"),
    ("actuator: {steer_zero_at_stop: 1}", r"modules\.sim2d\.actuator\.steer_zero_at_stop"),
    ("pose_error: {tau_s: 0}", r"modules\.sim2d\.pose_error\.tau_s: expected a number > 0"),
    ("pose_error: {seed: 1.5}", r"modules\.sim2d\.pose_error\.seed: expected an integer"),
    ("pose_error: 3", r"modules\.sim2d\.pose_error: expected a mapping"),
])
def test_sim2d_realism_rejected(tmp_path, block, match):
    with pytest.raises(ProfileError, match=match):
        load_robot(write_robot(tmp_path, block))
