"""The ref_ackermann double (tools/conformance/selftest/fake_ackermann_base.py): FakeAckermannBase holds the logic (no
sockets, no clock), main() the I/O and the vcan-only refusal."""
import pytest

import ackermann_can as ac
import fake_ackermann_base as fbmod
from fake_ackermann_base import FakeAckermannBase


def cmd(b, name, on, kind="event", t=0.0):
    return b.on_command({"cmd": kind, "name": name, "on": on}, t)


def ids(frames):
    return [f[0] for f in frames]


def test_fake_base_reports_steer():
    b = FakeAckermannBase()
    ev = b.on_frame(ac.MOTION_CMD_ID, ac.encode_motion_cmd(0.2, 0.4, 1), 0.0)
    assert ev == [{"kind": "motion", "v": 0.2, "steer": 0.4}]


@pytest.mark.parametrize("v, steer", [(-1.0, 1.107), (1.0, -0.9), (0.05, 0.30628), (0.0, 0.0)])
def test_fake_base_reports_what_it_got_never_clamps(v, steer):
    """The double reports the received values as they are: limiting is the driver's job (C3 judges it)."""
    b = FakeAckermannBase()
    ev = b.on_frame(ac.MOTION_CMD_ID, ac.encode_motion_cmd(v, steer, 1), 0.0)
    assert ev == [{"kind": "motion", "v": round(v, 3), "steer": round(steer, 3)}]
    for enable in (0, 1):                               # enable does not hide a command: a stop is a zero frame
        assert b.on_frame(ac.MOTION_CMD_ID, ac.encode_motion_cmd(v, steer, enable), 0.0)[0]["v"] == round(v, 3)


def test_motion_state_echoes_the_last_command():
    b = FakeAckermannBase()
    b.on_frame(ac.MOTION_CMD_ID, ac.encode_motion_cmd(-0.15, 0.2, 1), 0.0)
    assert ac.decode_motion_state(dict(b.periodic(0.0))[ac.MOTION_STATE_ID]) == (-0.15, 0.2)


def test_mode_command_and_standby():
    b = FakeAckermannBase()
    assert b.on_frame(ac.MODE_ID, ac.encode_mode(1), 0.0) == [{"kind": "mode", "mode": "command"}]
    assert b.control_mode == ac.CONTROL_COMMAND
    s = ac.decode_system_state(dict(b.periodic(0.0))[ac.SYSTEM_STATE_ID])
    assert s["control_mode"] == 1
    assert b.on_frame(ac.MODE_ID, ac.encode_mode(0), 0.1) == [{"kind": "mode", "mode": "standby"}]
    assert b.control_mode == ac.CONTROL_STANDBY


def test_unknown_and_short_frames_ignored():
    b = FakeAckermannBase()
    assert b.on_frame(0x111, bytes(8), 0.0) == []                       # another protocol's id
    assert b.on_frame(ac.MOTION_CMD_ID, b"\x00\x01", 0.0) == []           # short: not a command
    assert b.on_frame(ac.MODE_ID, b"", 0.0) == [] and b.control_mode == 0
    assert b.on_frame(ac.MODE_ID, ac.encode_mode(7), 0.0) == []


def test_rc_override_holds_remote_mode():
    b = FakeAckermannBase()
    assert cmd(b, "rc_override", True) == [{"kind": "ack", "cmd": "event"}]
    assert b.control_mode == ac.CONTROL_REMOTE
    b.on_frame(ac.MODE_ID, ac.encode_mode(1), 0.0)
    b.on_frame(ac.MODE_ID, ac.encode_mode(0), 0.1)                     # the remote keeps control either way
    assert b.control_mode == ac.CONTROL_REMOTE
    cmd(b, "rc_override", False)
    assert b.control_mode == ac.CONTROL_STANDBY


def test_base_fault():
    b = FakeAckermannBase()
    cmd(b, "base_fault", True)
    assert ac.decode_system_state(dict(b.periodic(0.0))[ac.SYSTEM_STATE_ID])["fault"] != 0
    cmd(b, "base_fault", False)
    assert ac.decode_system_state(dict(b.periodic(1.0))[ac.SYSTEM_STATE_ID])["fault"] == 0


@pytest.mark.parametrize("name, kind", [("base_silent", "event"), ("no_feedback", "not_ready")])
def test_silent_sends_nothing(name, kind):
    b = FakeAckermannBase()
    assert b.periodic(0.0)
    cmd(b, name, True, kind=kind)
    assert b.periodic(1.0) == []
    cmd(b, name, False, kind=kind)
    assert b.periodic(2.0)


def test_low_battery():
    b = FakeAckermannBase()
    cmd(b, "low_battery", True, kind="not_ready")
    assert ac.decode_system_state(dict(b.periodic(0.0))[ac.SYSTEM_STATE_ID])["battery_v"] == 20.0
    cmd(b, "low_battery", False, kind="not_ready")
    assert ac.decode_system_state(dict(b.periodic(1.0))[ac.SYSTEM_STATE_ID])["battery_v"] == 26.0


def test_periodic_rates_and_count():
    b = FakeAckermannBase()
    assert sorted(ids(b.periodic(0.0))) == [ac.MOTION_STATE_ID, ac.SYSTEM_STATE_ID]
    assert ids(b.periodic(0.01)) == []
    assert ids(b.periodic(0.02)) == [ac.MOTION_STATE_ID]
    assert ids(b.periodic(0.19)) == [ac.MOTION_STATE_ID]
    n = 0
    t = 0.2
    counts = []
    while t < 1.2:
        for cid, data in b.periodic(t):
            n += cid == ac.MOTION_STATE_ID
            if cid == ac.SYSTEM_STATE_ID:
                counts.append(ac.decode_system_state(data)["count"])
        t = round(t + 0.007, 6)
    assert 49 <= n <= 51 and len(counts) == 5 and counts == list(range(counts[0], counts[0] + 5))


def test_quit_ack_and_non_dict_commands():
    b = FakeAckermannBase()
    assert b.on_command({"cmd": "quit"}, 0.0) == [{"kind": "ack", "cmd": "quit"}] and b.quit is True
    assert FakeAckermannBase().on_command([], 0.0) == [] and FakeAckermannBase().on_command(5, 0.0) == []


# --- the double runs on a vcan interface only ------------------------------------------------------------------------

def no_socket(monkeypatch):
    def refuse(*a, **k):
        pytest.fail("the double opened a socket")
    monkeypatch.setattr(fbmod.socket, "socket", refuse)


@pytest.mark.parametrize("argv", [["--iface", "can0"], ["--iface", "can_usb"], ["--iface=can_ref"], ["--iface", ""],
                                  ["--iface", "xvcan0"]])
def test_fake_base_vcan_only(monkeypatch, capsys, argv):
    no_socket(monkeypatch)
    assert fbmod.main(argv) == 2
    err = capsys.readouterr().err.strip().splitlines()
    assert len(err) == 1 and "vcan" in err[0] and "refus" in err[0]


def test_fake_base_accepts_a_vcan_iface(monkeypatch, capsys):
    def fail(*a, **k):
        raise OSError(19, "No such device")
    monkeypatch.setattr(fbmod.socket, "socket", fail)
    assert fbmod.main(["--iface", "vcan0"]) == 2
    assert "cannot open CAN interface vcan0" in capsys.readouterr().err
