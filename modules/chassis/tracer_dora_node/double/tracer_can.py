"""AgileX Tracer (ugv_sdk protocol V2) CAN codec. Pure functions, standard library only.

Layouts follow ugv_sdk agilex_protocol_v2.h / agilex_msg_parser_v2.c. With
USE_LITTLE_ENDIAN struct16_t is {high_byte, low_byte}, so multi-byte fields are
big-endian on the wire.
"""
import struct

MOTION_CMD_ID = 0x111
MODE_CFG_ID = 0x421
SYSTEM_STATE_ID = 0x211
MOTION_STATE_ID = 0x221

_FRAME = struct.Struct("=IB3x8s")  # Linux struct can_frame, 16 bytes


def _i16(x: float) -> int:
    return max(-32768, min(32767, int(round(x))))


def encode_motion_cmd(v: float, w: float) -> bytes:
    """v in m/s, w in rad/s -> int16 mm/s and 0.001 rad/s; lateral/steering zero."""
    return struct.pack(">hhhh", _i16(v * 1000), _i16(w * 1000), 0, 0)


def decode_motion_cmd(data: bytes):
    v, w, _lat, _steer = struct.unpack(">hhhh", bytes(data[:8]).ljust(8, b"\0"))
    return v / 1000.0, w / 1000.0


def encode_mode(mode: int) -> bytes:
    return bytes([mode & 0xFF]) + bytes(7)


def decode_mode(data: bytes) -> int:
    return data[0]


def encode_system_state(vehicle_state: int, control_mode: int, battery_v: float,
                        error_code: int, count: int) -> bytes:
    return struct.pack(">BBhHBB", vehicle_state & 0xFF, control_mode & 0xFF,
                       _i16(battery_v * 10), error_code & 0xFFFF, 0, count & 0xFF)


def decode_system_state(data: bytes) -> dict:
    vs, cm, bat, err, _res, count = struct.unpack(">BBhHBB", bytes(data[:8]))
    return {"vehicle_state": vs, "control_mode": cm, "battery_v": bat / 10.0,
            "error_code": err, "count": count}


def encode_motion_state(v: float, w: float) -> bytes:
    return struct.pack(">hhhh", _i16(v * 1000), _i16(w * 1000), 0, 0)


def decode_motion_state(data: bytes):
    return decode_motion_cmd(data)


def pack_frame(can_id: int, data: bytes) -> bytes:
    data = bytes(data)
    return _FRAME.pack(can_id, len(data), data.ljust(8, b"\0"))


def unpack_frame(raw: bytes):
    can_id, dlc, data = _FRAME.unpack(raw[:16])
    return can_id & 0x1FFFFFFF, data[:dlc]
