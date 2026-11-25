import tracer_can as tc


def test_ids():
    assert (tc.MOTION_CMD_ID, tc.MODE_CFG_ID, tc.SYSTEM_STATE_ID, tc.MOTION_STATE_ID) == (
        0x111, 0x421, 0x211, 0x221)


def test_motion_cmd_bytes_and_roundtrip():
    assert tc.encode_motion_cmd(0.1, -0.2) == bytes([0x00, 0x64, 0xFF, 0x38, 0, 0, 0, 0])
    v, w = tc.decode_motion_cmd(tc.encode_motion_cmd(0.1, -0.2))
    assert abs(v - 0.1) < 1e-9 and abs(w + 0.2) < 1e-9


def test_mode_roundtrip():
    for m in (0, 1, 3):
        d = tc.encode_mode(m)
        assert len(d) == 8 and d[0] == m
        assert tc.decode_mode(d) == m


def test_system_state_bytes_and_roundtrip():
    d = tc.encode_system_state(0, 1, 26.0, 0, 5)
    assert len(d) == 8 and d[2:4] == bytes([0x01, 0x04]) and d[7] == 5
    s = tc.decode_system_state(d)
    assert s["vehicle_state"] == 0 and s["control_mode"] == 1
    assert abs(s["battery_v"] - 26.0) < 1e-9 and s["error_code"] == 0 and s["count"] == 5
    s = tc.decode_system_state(tc.encode_system_state(1, 3, 20.0, 0x0102, 255))
    assert s["error_code"] == 0x0102 and abs(s["battery_v"] - 20.0) < 1e-9


def test_motion_state_roundtrip():
    v, w = tc.decode_motion_state(tc.encode_motion_state(-0.25, 0.5))
    assert abs(v + 0.25) < 1e-9 and abs(w - 0.5) < 1e-9


def test_frame_roundtrip():
    raw = tc.pack_frame(0x111, tc.encode_motion_cmd(0.1, 0.0))
    assert len(raw) == 16
    cid, data = tc.unpack_frame(raw)
    assert cid == 0x111 and data == tc.encode_motion_cmd(0.1, 0.0)
