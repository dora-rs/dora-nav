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
