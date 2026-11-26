import pytest

import fake_tracer_base as fbmod
import tracer_can as tc
from fake_tracer_base import FakeBase


def cmd(b, name, on, kind="event", t=0.0):
    return b.on_command({"cmd": kind, "name": name, "on": on}, t)


def ids(frames):
    return [f[0] for f in frames]


def test_mode_command_and_standby():
    b = FakeBase()
    ev = b.on_frame(0x421, tc.encode_mode(1), 0.0)
    assert b.control_mode == 1
    assert ev == [{"kind": "mode", "mode": "command"}]
    ev = b.on_frame(0x421, tc.encode_mode(0), 0.1)
    assert b.control_mode == 0 and ev == [{"kind": "mode", "mode": "standby"}]


def test_motion_event_and_echo():
    b = FakeBase()
    ev = b.on_frame(0x111, tc.encode_motion_cmd(0.1, -0.2), 0.0)
    assert ev[0]["kind"] == "motion" and abs(ev[0]["v"] - 0.1) < 1e-9
    frames = dict(b.periodic(0.0))
    v, w = tc.decode_motion_state(frames[0x221])
    assert abs(v - 0.1) < 1e-9 and abs(w + 0.2) < 1e-9


def test_rc_override_blocks_command_mode():
    b = FakeBase()
    ack = cmd(b, "rc_override", True)
    assert ack == [{"kind": "ack", "cmd": "event"}] and b.control_mode == 3
    b.on_frame(0x421, tc.encode_mode(1), 0.0)
    assert b.control_mode == 3
    cmd(b, "rc_override", False)
    assert b.control_mode == 0


def test_base_fault():
    b = FakeBase()
    cmd(b, "base_fault", True)
    assert b.vehicle_state == 1 and b.error_code == 1
    cmd(b, "base_fault", False)
    assert b.vehicle_state == 0 and b.error_code == 0


def test_silent_returns_nothing():
    b = FakeBase()
    assert b.periodic(0.0)
    cmd(b, "base_silent", True)
    assert b.periodic(1.0) == []
    cmd(b, "base_silent", False)
    assert b.periodic(2.0)
    cmd(b, "no_feedback", True, kind="not_ready")
    assert b.periodic(3.0) == []


def test_periodic_rates():
    b = FakeBase()
    assert sorted(ids(b.periodic(0.0))) == [0x211, 0x221]
    assert ids(b.periodic(0.01)) == []
    assert ids(b.periodic(0.02)) == [0x221]
    assert ids(b.periodic(0.18)) == [0x221]
    assert ids(b.periodic(0.19)) == []
    assert sorted(ids(b.periodic(0.2))) == [0x211, 0x221]


def test_low_battery():
    b = FakeBase()
    cmd(b, "low_battery", True, kind="not_ready")
    s = tc.decode_system_state(dict(b.periodic(0.0))[0x211])
    assert abs(s["battery_v"] - 20.0) < 1e-9
    cmd(b, "low_battery", False, kind="not_ready")
    s = tc.decode_system_state(dict(b.periodic(1.0))[0x211])
    assert abs(s["battery_v"] - 26.0) < 1e-9


def test_quit_and_ack():
    b = FakeBase()
    assert b.on_command({"cmd": "quit"}, 0.0) == [{"kind": "ack", "cmd": "quit"}]
    assert b.quit is True


def test_system_state_reflects_mode():
    b = FakeBase()
    b.on_frame(0x421, tc.encode_mode(1), 0.0)
    s = tc.decode_system_state(dict(b.periodic(0.0))[0x211])
    assert s["control_mode"] == 1


def test_irregular_calls_keep_rate():
    b = FakeBase()
    n221 = n211 = 0
    t = 0.0
    while t < 1.0:
        f = ids(b.periodic(t))
        n221 += f.count(0x221)
        n211 += f.count(0x211)
        t += 0.007
    assert 49 <= n221 <= 51
    assert n211 == 5


def test_resync_after_long_gap():
    b = FakeBase()
    b.periodic(0.0)
    assert 0x221 in ids(b.periodic(5.0))
    assert ids(b.periodic(5.01)) == []


def test_non_dict_command_ignored():
    assert FakeBase().on_command([], 0.0) == []
    assert FakeBase().on_command(5, 0.0) == []


# --- final fix wave 2, G4 (R42): the double runs on a vcan interface only ---------------------------------------------

def no_socket(monkeypatch):
    """Any socket the double would open fails the test first: nothing is ever bound, least of all a real CAN link."""
    def refuse(*a, **k):
        pytest.fail("the double opened a socket")
    monkeypatch.setattr(fbmod.socket, "socket", refuse)


@pytest.mark.parametrize("argv", [["--iface", "can_usb"], ["--iface=can_usb"], ["--iface", "can0"],
                                  ["--iface", ""], ["--iface", "xvcan0"], ["--iface", "slcan0"]])
def test_main_refuses_a_non_vcan_iface(monkeypatch, capsys, argv):
    no_socket(monkeypatch)
    assert fbmod.main(argv) == 2
    err = capsys.readouterr().err.strip().splitlines()
    assert len(err) == 1 and "vcan" in err[0] and "refus" in err[0]


@pytest.mark.parametrize("iface", ["vcan0", "vcan1"])
def test_main_accepts_a_vcan_iface(monkeypatch, capsys, iface):
    """Past the refusal: the socket is the next thing main does (here it fails to open: exit 2, its own message)."""
    def fail(*a, **k):
        raise OSError(19, "No such device")
    monkeypatch.setattr(fbmod.socket, "socket", fail)
    assert fbmod.main(["--iface", iface]) == 2
    assert "cannot open CAN interface %s" % iface in capsys.readouterr().err
