"""The ref_ackermann codec (tools/conformance/selftest/ackermann_can.py): a made-up test protocol, no real hardware."""
import math

import pytest

import ackermann_can as ac


def test_ids_are_the_test_protocols():
    assert (ac.MOTION_CMD_ID, ac.MODE_ID, ac.MOTION_STATE_ID, ac.SYSTEM_STATE_ID) == (0x6A1, 0x6A2, 0x6B1, 0x6B2)
    assert (ac.CONTROL_STANDBY, ac.CONTROL_COMMAND, ac.CONTROL_REMOTE) == (0, 1, 2)


def test_header_says_it_matches_no_real_hardware():
    doc = " ".join(ac.__doc__.lower().split())
    assert "test protocol" in doc and "no real hardware" in doc


def test_codec_round_trip():
    """cmd (0.25, -0.2): v in mm/s, steer in mrad, enable; the motion state and the system state."""
    d = ac.encode_motion_cmd(0.25, -0.2, 1)
    assert d == bytes([0x00, 0xFA, 0xFF, 0x38, 0x01])                 # >hhB: 250 mm/s, -200 mrad, enable 1
    assert ac.decode_motion_cmd(d) == (0.25, -0.2, 1)
    assert ac.decode_motion_cmd(ac.encode_motion_cmd(-0.2, 0.30628, 0)) == (-0.2, 0.306, 0)   # rounded to 1 mrad
    s = ac.encode_motion_state(0.25, -0.2)
    assert s == bytes([0x00, 0xFA, 0xFF, 0x38]) and ac.decode_motion_state(s) == (0.25, -0.2)
    st = ac.encode_system_state(ac.CONTROL_COMMAND, 0, 26.0, 7)
    assert st == bytes([0x01, 0x00, 0x01, 0x04, 0x07])               # >BBhB: battery 260 x 0.1 V
    assert ac.decode_system_state(st) == {"control_mode": 1, "fault": 0, "battery_v": 26.0, "count": 7}
    got = ac.decode_system_state(ac.encode_system_state(ac.CONTROL_REMOTE, 3, 20.0, 255))
    assert got == {"control_mode": 2, "fault": 3, "battery_v": 20.0, "count": 255}


def test_mode_round_trip():
    for m in (0, 1):
        d = ac.encode_mode(m)
        assert d == bytes([m]) and ac.decode_mode(d) == m


def test_saturates_and_refuses_non_finite():
    assert ac.decode_motion_cmd(ac.encode_motion_cmd(100.0, -100.0, 1))[:2] == (32.767, -32.768)
    for bad in (math.nan, math.inf, -math.inf):
        with pytest.raises(ValueError):
            ac.encode_motion_cmd(bad, 0.0, 1)
        with pytest.raises(ValueError):
            ac.encode_motion_cmd(0.0, bad, 1)


def test_short_frames_do_not_decode():
    with pytest.raises(ValueError):
        ac.decode_motion_cmd(b"\x00\x01")
    with pytest.raises(ValueError):
        ac.decode_system_state(b"\x01\x00")
    with pytest.raises(ValueError):
        ac.decode_motion_state(b"\x00")
    with pytest.raises(ValueError):
        ac.decode_mode(b"")


def test_frame_round_trip():
    raw = ac.pack_frame(ac.MOTION_CMD_ID, ac.encode_motion_cmd(0.1, 0.05, 1))
    assert len(raw) == 16
    cid, data = ac.unpack_frame(raw)
    assert cid == ac.MOTION_CMD_ID and data == ac.encode_motion_cmd(0.1, 0.05, 1) and len(data) == 5
