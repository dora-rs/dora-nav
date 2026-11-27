"""ref_ackermann CAN codec: a TEST PROTOCOL, made up for the conformance tool's Ackermann reference kit
(robots/ref_ackermann: minimal_ackermann_driver.py talking to fake_ackermann_base.py on vcan0). It matches
no real hardware and no vendor's protocol, and no real car speaks it: never write a real car's driver from it.

Pure functions, standard library only. Multi-byte fields are big-endian, every frame has its own length (dlc):

  id      name           layout  fields
  0x6A1   command        >hhB    v (mm/s, signed: + forward), steer (mrad, signed: + left), enable (1: the driver is
                                 armed and commanding, 0: a stop frame of its stop sequence)
  0x6A2   mode           B       0 standby, 1 command (the driver asks for command mode when it arms)
  0x6B1   motion state   >hh     v (mm/s), steer (mrad): what the base is doing
  0x6B2   system state   >BBhB   control_mode (0 standby, 1 command, 2 remote: someone else drives), fault (0 none),
                                 battery (0.1 V), count (wraps at 255)

The base sends 0x6B1 at 50 Hz and 0x6B2 at 5 Hz; the driver sends 0x6A1 and 0x6A2."""
import math
import struct

MOTION_CMD_ID = 0x6A1
MODE_ID = 0x6A2
MOTION_STATE_ID = 0x6B1
SYSTEM_STATE_ID = 0x6B2

CONTROL_STANDBY, CONTROL_COMMAND, CONTROL_REMOTE = 0, 1, 2

_CMD = struct.Struct(">hhB")
_MOTION = struct.Struct(">hh")
_SYSTEM = struct.Struct(">BBhB")
_FRAME = struct.Struct("=IB3x8s")  # Linux struct can_frame, 16 bytes


def _i16(x: float) -> int:
    """Rounded and saturated to int16; ValueError on NaN or infinity (never a command on the wire)."""
    if not math.isfinite(x):
        raise ValueError("not a finite number: %r" % (x,))
    return max(-32768, min(32767, int(round(x))))


def _unpack(st, data, what):
    b = bytes(data)
    if len(b) < st.size:
        raise ValueError("%s: %d bytes, need %d" % (what, len(b), st.size))
    return st.unpack(b[:st.size])


def encode_motion_cmd(v: float, steer: float, enable: int) -> bytes:
    """v in m/s, steer in rad -> int16 mm/s and mrad; enable 0 or 1."""
    return _CMD.pack(_i16(v * 1000), _i16(steer * 1000), 1 if enable else 0)


def decode_motion_cmd(data: bytes):
    """(v m/s, steer rad, enable)."""
    v, steer, enable = _unpack(_CMD, data, "command 0x6A1")
    return v / 1000.0, steer / 1000.0, enable


def encode_mode(mode: int) -> bytes:
    return bytes([mode & 0xFF])


def decode_mode(data: bytes) -> int:
    b = bytes(data)
    if not b:
        raise ValueError("mode 0x6A2: empty")
    return b[0]


def encode_motion_state(v: float, steer: float) -> bytes:
    return _MOTION.pack(_i16(v * 1000), _i16(steer * 1000))


def decode_motion_state(data: bytes):
    """(v m/s, steer rad)."""
    v, steer = _unpack(_MOTION, data, "motion state 0x6B1")
    return v / 1000.0, steer / 1000.0


def encode_system_state(control_mode: int, fault: int, battery_v: float, count: int) -> bytes:
    return _SYSTEM.pack(control_mode & 0xFF, fault & 0xFF, _i16(battery_v * 10), count & 0xFF)


def decode_system_state(data: bytes) -> dict:
    cm, fault, bat, count = _unpack(_SYSTEM, data, "system state 0x6B2")
    return {"control_mode": cm, "fault": fault, "battery_v": bat / 10.0, "count": count}


def pack_frame(can_id: int, data: bytes) -> bytes:
    data = bytes(data)
    return _FRAME.pack(can_id, len(data), data.ljust(8, b"\0"))


def unpack_frame(raw: bytes):
    can_id, dlc, data = _FRAME.unpack(raw[:16])
    return can_id & 0x1FFFFFFF, data[:dlc]
