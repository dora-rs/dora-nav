"""nav_command: the loopback-only UDP entry for human commands (Plan 7 design §4.5: arm only from a person)."""
import json
import math
import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
import nav_command as nc  # noqa: E402


def cmd(**kw):
    return json.dumps(kw).encode()


def test_parse_each_command():
    assert nc.parse_command(cmd(cmd="arm")) == [("arm", {"arm": True})]
    assert nc.parse_command(cmd(cmd="disarm")) == [("arm", {"arm": False})]
    assert nc.parse_command(cmd(cmd="estop")) == [("estop", {"estop": True})]
    [(out, g)] = nc.parse_command(cmd(cmd="goal", x=1.5, y=1.5, yaw=0.0, id="Q"))
    assert out == "goal" and g == {"id": "Q", "source": "user", "x": 1.5, "y": 1.5, "yaw": 0.0}
    [(out, p)] = nc.parse_command(cmd(cmd="initialpose", x=0.5, y=0.0, yaw=math.pi / 6))
    assert out == "initialpose"
    assert p["header"]["frame_id"] == "map" and isinstance(p["header"]["timestamp"], float)
    assert p["pose"]["position"] == {"x": 0.5, "y": 0.0, "z": 0.0}
    q = p["pose"]["orientation"]
    assert abs(q["z"] - math.sin(math.pi / 12)) < 1e-12 and abs(q["w"] - math.cos(math.pi / 12)) < 1e-12


def test_goal_without_yaw_or_id():
    [(out, g)] = nc.parse_command(cmd(cmd="goal", x=1, y=2))
    assert out == "goal" and "yaw" not in g and g["id"].startswith("g") and g["source"] == "user"


def test_bad_json_ignored():
    assert nc.parse_command(b"{not json") == []
    assert nc.parse_command(cmd(cmd="fly")) == []
    assert nc.parse_command(b"[1, 2]") == []


def test_goal_needs_xy():
    assert nc.parse_command(cmd(cmd="goal", x=1.0)) == []
    assert nc.parse_command(cmd(cmd="goal", x="a", y=1.0)) == []
    assert nc.parse_command(cmd(cmd="initialpose", x=1.0, y=2.0)) == []  # an initial pose needs a heading


def test_estop_release_maps_to_estop_false():
    assert nc.parse_command(cmd(cmd="release")) == [("estop", {"estop": False})]


def test_binds_loopback_only():
    s = nc.make_socket(0)
    try:
        assert s.getsockname()[0] == "127.0.0.1"
    finally:
        s.close()
