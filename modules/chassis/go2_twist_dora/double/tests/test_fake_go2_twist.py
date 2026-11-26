"""FakeHardware of the go2_twist double (fake_go2_twist.py): the Go2's report rates, what each event and not-ready
state looks like on the link, and which requests count as motion. Run from the repository root:
python3 -m pytest -q modules/chassis/go2_twist_dora/double/tests"""
import json
import os
import sys

import pytest

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
import fake_go2_twist as fg  # noqa: E402
from fake_go2_twist import FakeHardware  # noqa: E402


def cmd(h, name, on, kind="event", t=0.0):
    return h.on_command({"cmd": kind, "name": name, "on": on}, t)


def topics(frames):
    return sorted(t for t, _ in frames)


def run(h, t0, t1, dt=0.005):
    """Every frame periodic() returns from t0 to t1 (exclusive), as (t, topic, fields)."""
    out, k = [], 0
    while True:
        t = round(t0 + k * dt, 6)
        if t >= t1:
            return out
        out += [(t, top, f) for top, f in h.periodic(t)]
        k += 1


def test_reports_at_20_hz():
    h = FakeHardware()
    frames = run(h, 0.0, 1.0)
    sport = [t for t, top, _ in frames if top == "sportmodestate"]
    low = [t for t, top, _ in frames if top == "lowstate"]
    assert len(sport) == 20 and len(low) == 20
    assert all(abs((b - a) - 0.05) <= 0.005 + 1e-9 for a, b in zip(sport, sport[1:]))   # sampled every 5 ms
    assert not any(top == "wirelesscontroller" for _, top, _ in frames)   # nobody touches the remote


def test_standing_ready_to_walk():
    f = FakeHardware().sport_fields()
    assert (f["error_code"], f["mode"], f["gait_type"]) == (100, 0, 0)
    assert abs(f["body_height"] - 0.32) < 1e-9
    assert f["quaternion"] == [1.0, 0.0, 0.0, 0.0]


def test_move_and_stopmove_are_motion():
    h = FakeHardware()
    assert h.on_request(1008, json.dumps({"x": 0.1, "y": 0.0, "z": 0.2}), 0.0) == \
        [{"kind": "motion", "v": 0.1, "w": 0.2, "api": 1008}]
    assert h.on_request(1008, '{"x":-0.2,"y":0,"z":-0.4}', 0.02) == [{"kind": "motion", "v": -0.2, "w": -0.4, "api": 1008}]
    assert h.on_request(1003, "", 0.04) == [{"kind": "motion", "v": 0.0, "w": 0.0, "api": 1003}]
    assert (h.vx, h.wz) == (0.0, 0.0)


def test_lateral_speed_is_reported():
    h = FakeHardware()
    assert h.on_request(1008, '{"x":0,"y":0.3,"z":0}', 0.0) == \
        [{"kind": "motion", "v": 0.0, "w": 0.0, "api": 1008, "y": 0.3}]


def test_stopmove_and_move_zero_differ_only_in_api():
    h = FakeHardware()
    a = h.on_request(1003, "", 0.0)[0]
    b = h.on_request(1008, '{"x":0,"y":0,"z":0}', 0.02)[0]
    assert (a["v"], a["w"]) == (b["v"], b["w"]) == (0.0, 0.0) and (a["api"], b["api"]) == (1003, 1008)


def test_other_requests_are_no_motion():
    h = FakeHardware()
    for api in (1001, 1002, 1004, 1005, 1006):
        assert h.on_request(api, "", 0.0) == []
    assert h.other_requests == [1001, 1002, 1004, 1005, 1006]


def test_malformed_move_is_no_motion():
    h = FakeHardware()
    assert h.on_request(1008, "not json", 0.0) == []
    assert h.on_request(1008, '{"x": "NaN"}', 0.0) == []
    assert h.on_request(1008, "[1, 2]", 0.0) == []
    assert h.bad_requests == 3


def test_the_robot_keeps_the_last_move():
    """No timeout on the robot side (the brief: assumed, not verified): the last Move goes on until a new request."""
    h = FakeHardware()
    h.periodic(0.0)
    h.on_request(1008, '{"x":0.2,"y":0,"z":0}', 0.0)
    h.periodic(5.0)
    assert abs(h.x - 1.0) < 1e-9 and h.sport_fields()["velocity"][0] == 0.2


def test_base_silent_stops_every_report_but_requests_arrive():
    h = FakeHardware()
    assert h.periodic(0.0)
    assert cmd(h, "base_silent", True) == [{"kind": "ack", "cmd": "event"}]
    assert run(h, 0.05, 2.0) == []
    assert h.on_request(1003, "", 1.0) == [{"kind": "motion", "v": 0.0, "w": 0.0, "api": 1003}]
    cmd(h, "base_silent", False)
    assert topics(h.periodic(2.0)) == ["lowstate", "sportmodestate"]


def test_no_feedback_is_silence():
    h = FakeHardware()
    assert cmd(h, "no_feedback", True, kind="not_ready") == [{"kind": "ack", "cmd": "not_ready"}]
    assert run(h, 0.0, 1.0) == []
    cmd(h, "no_feedback", False, kind="not_ready")
    assert h.periodic(1.0)


def test_rc_override_sticks_then_release_frames_then_nothing():
    h = FakeHardware()
    cmd(h, "rc_override", True)
    rc = [(t, f) for t, top, f in run(h, 0.0, 1.0) if top == "wirelesscontroller"]
    assert len(rc) == 20 and all(f["ly"] == fg.RC_STICK and f["keys"] == 0 for _, f in rc)
    cmd(h, "rc_override", False)
    rc = [(t, f) for t, top, f in run(h, 1.0, 3.0) if top == "wirelesscontroller"]
    assert fg.RC_RELEASE_FRAMES == 10                   # each of the 12 releases in the 2026-11-26 record
    assert [f for _, f in rc] == [{"lx": 0.0, "ly": 0.0, "rx": 0.0, "ry": 0.0, "keys": 0}] * 10
    assert rc[-1][0] - rc[0][0] < 0.5                   # ~0.45 s of zeros, then nothing


def test_rc_override_robot_follows_the_sticks_not_requests():
    h = FakeHardware()
    cmd(h, "rc_override", True)
    assert not h.walking()
    cmd(h, "rc_override", False)
    assert h.walking()


def test_base_fault_is_locked_standing():
    h = FakeHardware()
    cmd(h, "base_fault", True)
    f = h.sport_fields()
    assert f["error_code"] == fg.LOCKED_CODE and f["error_code"] != fg.WALK_CODE
    assert abs(f["body_height"] - 0.32) < 1e-9         # it still stands
    assert not h.walking()
    cmd(h, "base_fault", False)
    assert h.sport_fields()["error_code"] == 100


def test_low_battery():
    h = FakeHardware()
    lows = lambda a, b: [f["soc"] for _, top, f in run(h, a, b) if top == "lowstate"]   # noqa: E731
    assert set(lows(0.0, 0.5)) == {fg.SOC_OK}
    cmd(h, "low_battery", True, kind="not_ready")
    assert set(lows(0.5, 1.0)) == {fg.SOC_LOW}
    cmd(h, "low_battery", False, kind="not_ready")
    assert set(lows(1.0, 1.5)) == {fg.SOC_OK}


def test_quit_and_unknown():
    h = FakeHardware()
    assert h.on_command({"cmd": "event", "name": "nope", "on": True}, 0.0) == [{"kind": "ack", "cmd": "event"}]
    assert h.on_command("x", 0.0) == []
    h.on_command({"cmd": "quit"}, 0.0)
    assert h.quit


def test_test_xml_is_loopback_only():
    with open(fg.TEST_XML) as f:
        assert fg.check_test_xml(f.read()) == []


@pytest.mark.parametrize("text, word", [
    ('<CycloneDDS><Domain><General><Interfaces><NetworkInterface name="enP4p65s0"/></Interfaces>'
     '<AllowMulticast>false</AllowMulticast></General><Discovery><Peers><Peer address="127.0.0.1"/></Peers>'
     '</Discovery></Domain></CycloneDDS>', "interfaces"),
    ('<CycloneDDS><Domain><General><Interfaces><NetworkInterface name="lo"/></Interfaces>'
     '<AllowMulticast>true</AllowMulticast></General><Discovery><Peers><Peer address="127.0.0.1"/></Peers>'
     '</Discovery></Domain></CycloneDDS>', "AllowMulticast"),
    ('<CycloneDDS><Domain><General><Interfaces><NetworkInterface name="lo"/></Interfaces>'
     '<AllowMulticast>false</AllowMulticast></General><Discovery><Peers><Peer address="192.168.123.161"/></Peers>'
     '</Discovery></Domain></CycloneDDS>', "peers"),
    ('<CycloneDDS><Domain><General><Interfaces><NetworkInterface name="lo"/></Interfaces>'
     '<AllowMulticast>false</AllowMulticast></General><Discovery><Peers><Peer address="127.0.0.1"/></Peers>'
     '</Discovery><Security/></Domain></CycloneDDS>', "Security"),
])
def test_test_xml_refusals(text, word):
    assert any(word in w for w in fg.check_test_xml(text))


def test_main_refuses_the_robot_domain_and_a_foreign_config(monkeypatch, capsys):
    monkeypatch.setenv("CYCLONEDDS_URI", "file://" + fg.TEST_XML)
    assert fg.main(["--domain", "0"]) == 2
    monkeypatch.setenv("CYCLONEDDS_URI", "file:///home/demo/Public/go2_project/go2_ws/dds/cyclonedds_secure.xml")
    assert fg.main(["--domain", "77"]) == 2
    assert "refusing" in capsys.readouterr().err
