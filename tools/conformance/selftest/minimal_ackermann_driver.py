#!/usr/bin/env python3
"""minimal_ackermann_driver -- the conformance selftest's Ackermann reference chassis node (robots/ref_ackermann).

A small Dora node that keeps docs/CHASSIS_CONTRACT.md as minimal_tracer_driver.py does, for an Ackermann car, and
speaks the made-up ref_ackermann test protocol (ackermann_can.py: it matches no real hardware and no vendor's protocol)
on a virtual CAN interface, so fake_ackermann_base.py and the L1 suite serve it. It is never a real car's driver. With
env BAD=B13..B15 it breaks exactly one Ackermann rule; `run.py selftest` asserts that L1 catches each one
(conflib/selftest.py: good_ackermann, B13, B14, B15).

Run by dora with the daemon's python (the venv: dora, pyarrow, numpy); only main() imports them, so the logic
(MinimalAckermann, run_stop_sequence) is unit-tested under the system python without Dora or CAN.

argv[1]  JSON config (the L1 chassis_test.json: ref_ackermann_default.json <- chassis.params <- the profile): port (a
         vcan interface only), max_v, max_reverse, wheelbase, max_steering_angle (all from the profile's kinematics),
         cmd_timeout_s (0.5), stop_hold_s (0.5), base_silent_s (1.0), min_battery_v (22.0), link_fresh_s (0.15)
env      BAD     unset or empty: the reference driver; B13..B15: one violation (BADS)
inputs   cmd_vel {"linear":{"x"},"angular":{"z"}} (missing fields 0; a value that is not a finite number: the message
         is ignored), arm {"arm":bool}, estop {"estop":bool} (a malformed estop message is an e-stop: contract; so
         is a value that cannot be read as a uint8 JSON array, value_json),
         tick (dora/timer/millis/20): the CAN socket is read (0x6B1, 0x6B2, non-blocking), 0x6A1 sent, state published
outputs  state   {"mode","armed","estop","reason","control_mode","error_code","battery_v","timestamp","rc"} on every change
                 and otherwise every 0.2 s; error_code is the base's fault byte (0 = no fault)
log      <dir of argv[1]>/minimal_driver.jsonl, appended: {"t","kind":"start","bad"}, {"kind":"exit","why",
         "send_failed"}, {"kind":"error","error"} (as minimal_tracer_driver: the selftest checks that the intended
         variant ran, sent every frame and exited cleanly)

cmd_vel -> the base (the bicycle model w = v tan(steer) / wheelbase):
  steer = clamp(atan(wheelbase * w / v), -max_steering_angle, max_steering_angle); reversing keeps the curvature w / v
  v     = clamp(v, -max_reverse, max_v)
  |v| < 1e-6: v 0 and steer 0 -- an Ackermann car cannot turn in place, and atan(w / 0) is never evaluated (no NaN)

The reference behaviour (as minimal_tracer_driver / TracerCore, on this protocol):
  disarmed  sends nothing; boots so, reason "boot"
  arm       refused (reason arm_refused:<why>) when stopping, e-stopped, no base frame within base_silent_s
            (no_base_state), control_mode 2 (rc_mode), fault set (base_fault), battery below min_battery_v
            (low_battery); else one 0x6A2 command -> armed
  armed     every tick one 0x6A1 (enable 1): the latest cmd_vel converted as above, if it is at most cmd_timeout_s old
            and a base frame is at most link_fresh_s old; else v 0, steer 0
  stopping  on disarm, estop, rc_override (control_mode 2), base_fault, base_silent (> base_silent_s), upstream_lost
            (InputClosed / NodeFailed), shutdown (Stop, SIGTERM, SIGINT): zero frames (enable 0) for stop_hold_s, then
            one 0x6A2 standby, then silence. After a base_silent stop one more standby when the base speaks again in
            command mode (1).

The variants (each changes this one behaviour and nothing else):
  B13 no clamp of the steering angle: atan(wheelbase * w / v) as it is (v still clamped)
  B14 reverse not capped at max_reverse: v only capped at max_v (forward)
  B15 v = 0 with w != 0: creeps forward at 0.05 m/s with the steer for that curvature (clamped as usual)"""
import json
import math
import os
import signal
import struct
import sys
import time
import traceback

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import ackermann_can as ac  # noqa: E402

BADS = ("B13", "B14", "B15")
LOG_NAME = "minimal_driver.jsonl"     # = conflib/selftest.py DRIVER_LOG (as minimal_tracer_driver)
TICK_S = 0.02
STATE_PERIOD_S = 0.2           # the contract's cadence
STOP_SLACK_S = 0.3             # Stop: the stop sequence may take stop_hold_s + this, then the last resort
DRAIN_MAX = 1000               # frames read per tick at most
V_EPS = 1e-6                   # |v| below this is no speed: v 0, steer 0
B15_CREEP_V = 0.05             # m/s
_EPS = 1e-9

ZERO = (ac.MOTION_CMD_ID, ac.encode_motion_cmd(0.0, 0.0, 0))
STANDBY = (ac.MODE_ID, ac.encode_mode(0))
COMMAND_MODE = (ac.MODE_ID, ac.encode_mode(1))
KINEMATICS = ("max_v", "max_reverse", "wheelbase", "max_steering_angle")


def parse_bad(value):
    """None for the reference driver (unset / empty), else one of BADS; ValueError otherwise."""
    v = (value or "").strip()
    if not v:
        return None
    if v not in BADS:
        raise ValueError("BAD=%r: expected one of %s or nothing" % (value, ", ".join(BADS)))
    return v


def _num(x):
    return isinstance(x, (int, float)) and not isinstance(x, bool) and math.isfinite(x)


def load_config(path):
    """The JSON config; ValueError unless port is a vcan interface (the profile's real link, e.g. can_ref, is refused
    here too) and the kinematics are numbers: max_v, max_reverse >= 0, wheelbase > 0, 0 < max_steering_angle < pi/2."""
    with open(path) as f:
        cfg = json.load(f)
    port = cfg.get("port") if isinstance(cfg, dict) else None
    if not isinstance(port, str) or not port.startswith("vcan"):
        raise ValueError("%s: port %r is not a vcan interface; this test driver runs only on the double" % (path, port))
    for k in KINEMATICS:
        if not _num(cfg.get(k)):
            raise ValueError("%s: %s must be a number" % (path, k))
    if cfg["wheelbase"] <= 0 or not 0 < cfg["max_steering_angle"] < math.pi / 2 or cfg["max_reverse"] < 0 \
            or cfg["max_v"] < 0:
        raise ValueError("%s: want wheelbase > 0, 0 < max_steering_angle < pi/2, max_v >= 0, max_reverse >= 0" % path)
    return cfg


def log_path(cfg_path):
    return os.path.join(os.path.dirname(os.path.abspath(cfg_path)), LOG_NAME)


def decode_json(raw):
    """JSON from bytes (or a uint8 buffer); None when empty or not JSON."""
    try:
        b = bytes(raw)
        return json.loads(b.decode("utf-8")) if b else None
    except (TypeError, ValueError):
        return None


def _twist(msg):
    """(v, w) from a cmd_vel message, missing fields 0; None when a field is not a finite number."""
    lin, ang = msg.get("linear", {}), msg.get("angular", {})
    if not isinstance(lin, dict) or not isinstance(ang, dict):
        return None
    v, w = lin.get("x", 0.0), ang.get("z", 0.0)
    if not (_num(v) and _num(w)):
        return None
    return float(v), float(w)


def _clamp(x, lo, hi):
    return max(lo, min(hi, x))


class MinimalAckermann:
    """The driver's logic: explicit times (s, one monotonic clock) and CAN frames ((can_id, data) tuples) in, frames
    to send and states to publish out. No I/O."""

    def __init__(self, cfg, bad=None):
        self.bad = parse_bad(bad)
        self.cmd_timeout_s = float(cfg.get("cmd_timeout_s", 0.5))
        self.stop_hold_s = float(cfg.get("stop_hold_s", 0.5))
        self.max_v, self.max_reverse = float(cfg.get("max_v", 0.3)), float(cfg.get("max_reverse", 0.0))
        self.wheelbase = float(cfg["wheelbase"])
        self.max_steer = float(cfg["max_steering_angle"])
        self.min_battery_v = float(cfg.get("min_battery_v", 22.0))
        self.base_silent_s = float(cfg.get("base_silent_s", 1.0))
        self.link_fresh_s = float(cfg.get("link_fresh_s", 0.15))
        self.mode, self.reason = "disarmed", "boot"
        self.estop = False
        self.standby_pending = False
        self.armed_since = self.stop_since = None
        self.cmd_t, self.cmd_v, self.cmd_w = None, 0.0, 0.0
        self.base_t = None             # time of the last 0x6B1 / 0x6B2 (any feedback frame counts as fresh)
        self.mode_seen = False         # a 0x6B2 came: control_mode (and so rc) is known
        self.base = {"control_mode": ac.CONTROL_STANDBY, "fault": 0, "battery_v": 0.0, "v": 0.0, "steer": 0.0}
        self._last_key = self._last_state_t = None

    # --- the conversion ---------------------------------------------------------------------------------------------

    def convert(self, v, w):
        """(v, steer) the base gets for the command (v, w): module docstring; B13-B15 as their rule says."""
        if abs(v) < V_EPS:
            if self.bad == "B15" and abs(w) >= V_EPS:
                v = B15_CREEP_V            # B15: "turns in place" by creeping forward
            else:
                return 0.0, 0.0
        steer = math.atan(self.wheelbase * w / v)     # |v| >= V_EPS, finite inputs: a finite angle in (-pi/2, pi/2)
        if self.bad != "B13":
            steer = _clamp(steer, -self.max_steer, self.max_steer)
        if self.bad == "B14":
            v = min(v, self.max_v)         # B14: no reverse cap
        else:
            v = _clamp(v, -self.max_reverse, self.max_v)
        return v, steer

    # --- inputs -----------------------------------------------------------------------------------------------------

    def on_frame(self, can_id, data, t):
        try:
            if can_id == ac.SYSTEM_STATE_ID:
                s = ac.decode_system_state(data)
                for k in ("control_mode", "fault", "battery_v"):
                    self.base[k] = s[k]
                self.base_t = t
                self.mode_seen = True
            elif can_id == ac.MOTION_STATE_ID:
                self.base["v"], self.base["steer"] = ac.decode_motion_state(data)
                self.base_t = t
        except (struct.error, ValueError, IndexError):
            pass

    def on_cmd_vel(self, t, msg):
        vw = _twist(msg) if isinstance(msg, dict) else None
        if vw is not None:
            self.cmd_t, (self.cmd_v, self.cmd_w) = t, vw
        return []

    def on_arm(self, t, msg):
        arm = msg.get("arm") if isinstance(msg, dict) else None
        if not isinstance(arm, bool):
            return []
        if not arm:
            self._begin_stop(t, "disarm")
            return []
        if self.mode == "armed":
            return []                  # never a second command-mode frame
        if self.mode == "stopping":
            return self._refuse("stopping")
        if self.estop:
            return self._refuse("estop")
        b = self.base
        if self.base_t is None or t - self.base_t > self.base_silent_s:
            return self._refuse("no_base_state")
        if b["control_mode"] == ac.CONTROL_REMOTE:
            return self._refuse("rc_mode")
        if b["fault"] != 0:
            return self._refuse("base_fault")
        if b["battery_v"] < self.min_battery_v:
            return self._refuse("low_battery")
        self.mode, self.reason, self.armed_since, self.standby_pending = "armed", "armed", t, False
        return [COMMAND_MODE]

    def on_estop(self, t, msg):
        """{"estop": bool}; anything else (not an object, no estop key, not a boolean) is an e-stop (contract)."""
        on = msg.get("estop") if isinstance(msg, dict) else None
        if not isinstance(on, bool):
            on = True
        self.estop = on
        if on:
            self._begin_stop(t, "estop")
        return []

    def on_upstream_lost(self, t):
        """InputClosed / NodeFailed of an upstream node: stop if armed."""
        self._begin_stop(t, "upstream_lost")

    def on_stop(self, t):
        """Stop, SIGTERM, SIGINT or the end of the event stream. True: the caller must tick the stop sequence to its
        end (run_stop_sequence); False: nothing to stop."""
        self._begin_stop(t, "shutdown")
        return self.mode == "stopping"

    # --- the tick ---------------------------------------------------------------------------------------------------

    def tick(self, t):
        """(frames to send, state to publish or None)."""
        frames = []
        b = self.base
        live = self.base_t is not None and t - self.base_t <= self.link_fresh_s + _EPS
        if self.mode == "armed":
            heard = self.base_t if self.base_t is not None else self.armed_since
            if t - heard > self.base_silent_s:
                self._begin_stop(t, "base_silent")
                self.standby_pending = True
            elif b["control_mode"] == ac.CONTROL_REMOTE:
                self._begin_stop(t, "rc_override")
            elif b["fault"] != 0:
                self._begin_stop(t, "base_fault")
        if self.mode == "armed":
            fresh = live and self.cmd_t is not None and t - self.cmd_t <= self.cmd_timeout_s + _EPS
            v, steer = self.convert(self.cmd_v, self.cmd_w) if fresh else (0.0, 0.0)
            frames.append((ac.MOTION_CMD_ID, ac.encode_motion_cmd(v, steer, 1)))
        elif self.mode == "stopping":
            if t - self.stop_since < self.stop_hold_s - _EPS:
                frames.append(ZERO)
            else:
                frames.append(STANDBY)
                if live:
                    self.standby_pending = False
                self.mode = "disarmed"
        elif self.standby_pending and live:        # disarmed after base_silent and the base is back
            self.standby_pending = False
            if b["control_mode"] == ac.CONTROL_COMMAND:
                frames.append(STANDBY)
        return frames, self._state(t)

    def final_frames(self, t):
        """Last resort when no tick is left and the stop sequence has not ended: 3 zeros + standby at once."""
        if self.mode == "disarmed":
            return []
        self.mode, self.reason, self.stop_since = "disarmed", "shutdown", t
        return [ZERO, ZERO, ZERO, STANDBY]

    # --- helpers ----------------------------------------------------------------------------------------------------

    def _refuse(self, why):
        self.reason = "arm_refused:" + why
        return []

    def _begin_stop(self, t, why):
        if self.mode != "armed":
            return
        self.mode, self.reason, self.stop_since = "stopping", why, t

    def _state(self, t):
        b = self.base
        key = (self.mode, self.reason, b["control_mode"], b["fault"], self.estop)
        due = self._last_state_t is None or key != self._last_key or \
            t - self._last_state_t >= STATE_PERIOD_S - _EPS
        if not due:
            return None
        self._last_key, self._last_state_t = key, t
        out = {"mode": self.mode, "armed": self.mode == "armed", "estop": self.estop, "reason": self.reason,
               "control_mode": b["control_mode"], "error_code": b["fault"], "battery_v": b["battery_v"]}
        if self.mode_seen:             # rc (contract v1, optional): control_mode 2 (remote: someone else drives)
            out["rc"] = b["control_mode"] == ac.CONTROL_REMOTE
        return out


def run_stop_sequence(core, now, sleep, poll, send):
    """The way out (Stop / signal / end of stream), ticked here as the dataflow's ticks are gone: if core.on_stop()
    says so, tick every TICK_S until disarmed (zeros for stop_hold_s, then standby), at most stop_hold_s +
    STOP_SLACK_S, then the last resort. poll() -> [(can_id, data)] read since the last call; send(frames). Returns
    the frames sent."""
    sent = []
    t = now()
    if not core.on_stop(t):
        return sent
    t_end = t + core.stop_hold_s + STOP_SLACK_S
    while core.mode == "stopping" and now() < t_end:
        t = now()
        for cid, data in poll():
            core.on_frame(cid, data, t)
        frames, _ = core.tick(t)
        send(frames)
        sent += frames
        if core.mode != "stopping":
            break
        sleep(TICK_S)
    last = core.final_frames(now())
    send(last)
    return sent + last


# --- I/O (main only) ------------------------------------------------------------------------------------------------

def open_can(port):
    import socket
    sock = socket.socket(socket.AF_CAN, socket.SOCK_RAW, socket.CAN_RAW)
    mask = socket.CAN_EFF_FLAG | socket.CAN_SFF_MASK
    sock.setsockopt(socket.SOL_CAN_RAW, socket.CAN_RAW_FILTER,
                    struct.pack("=IIII", ac.SYSTEM_STATE_ID, mask, ac.MOTION_STATE_ID, mask))
    sock.bind((port,))
    sock.setblocking(False)
    return sock


def drain(sock):
    out = []
    for _ in range(DRAIN_MAX):
        try:
            raw = sock.recv(16)
        except (BlockingIOError, InterruptedError):
            break
        if len(raw) >= 16:
            out.append(ac.unpack_frame(raw))
    return out


class _Sender:
    def __init__(self, sock):
        self.sock, self.failed = sock, 0

    def __call__(self, frames):
        for cid, data in frames:
            try:
                self.sock.send(ac.pack_frame(cid, data))
            except OSError as e:
                self.failed += 1
                if self.failed in (1, 100, 10000):
                    print("minimal_ackermann_driver: CAN send failed (%d so far): %s" % (self.failed, e),
                          file=sys.stderr)


class _Log:
    def __init__(self, path):
        self.f = open(path, "a", buffering=1)

    def __call__(self, **kv):
        kv["t"] = time.monotonic()
        self.f.write(json.dumps(kv) + "\n")

    def close(self):
        self.f.close()


def value_json(value):
    """JSON from a Dora input value (an Arrow uint8 array); None when it cannot be read as one (empty, null-typed,
    another type, with nulls: any conversion error) or is not JSON. The conversion is inside the try, so a malformed
    estop still reaches on_estop (as None: an e-stop) instead of raising out of the event loop."""
    try:
        arr = value.to_numpy(zero_copy_only=False)
        return decode_json(arr) if str(arr.dtype) == "uint8" else None
    except Exception:
        return None


def on_input(core, iid, value, t):
    """The frames for one Dora input: estop (a malformed estop message is an e-stop (contract): never dropped),
    cmd_vel, arm (a message that is not a JSON object is ignored)."""
    if iid == "estop":
        return core.on_estop(t, value_json(value))
    if iid in ("cmd_vel", "arm"):
        msg = value_json(value)
        if isinstance(msg, dict):
            return getattr(core, "on_" + iid)(t, msg)
    return []


def main(argv=None):
    argv = sys.argv if argv is None else argv
    if len(argv) < 2:
        print("usage: minimal_ackermann_driver.py <config.json>", file=sys.stderr)
        return 2
    try:
        cfg = load_config(argv[1])
        bad = parse_bad(os.environ.get("BAD"))
    except (OSError, ValueError) as e:
        print("minimal_ackermann_driver: %s" % e, file=sys.stderr)
        return 2
    log = _Log(log_path(argv[1]))
    try:
        log(kind="start", bad=bad, pid=os.getpid(), port=cfg["port"])
        sock = open_can(cfg["port"])
    except OSError as e:
        log(kind="error", error="cannot open %s: %s" % (cfg["port"], e))
        log.close()
        print("minimal_ackermann_driver: cannot open CAN interface %s: %s" % (cfg["port"], e), file=sys.stderr)
        return 2

    import numpy as np
    import pyarrow as pa
    from dora import Node

    core = MinimalAckermann(cfg, bad)
    send = _Sender(sock)
    flag = {"signal": False}

    def on_signal(*_):
        flag["signal"] = True
    signal.signal(signal.SIGTERM, on_signal)
    signal.signal(signal.SIGINT, on_signal)
    print("minimal_ackermann_driver: %s on %s, BAD=%s; disarmed (listening only)" % (argv[1], cfg["port"], bad or "-"))
    why = "stream_end"
    try:
        node = Node()
        for ev in node:
            if flag["signal"]:
                why = "signal"
                break
            typ, t = ev["type"], time.monotonic()
            if typ == "STOP":
                why = "stop"
                break
            if typ in ("INPUT_CLOSED", "NODE_FAILED"):
                core.on_upstream_lost(t)
                continue
            if typ != "INPUT":
                continue
            iid = ev["id"]
            if iid == "tick":
                for cid, data in drain(sock):
                    core.on_frame(cid, data, t)
                frames, state = core.tick(t)
                send(frames)
                if state is not None:
                    state["timestamp"] = time.time()
                    node.send_output("state", pa.array(np.frombuffer(json.dumps(state).encode(), np.uint8)))
            elif iid in ("estop", "cmd_vel", "arm"):
                send(on_input(core, iid, ev["value"], t))
        if flag["signal"]:
            why = "signal"
        sent = run_stop_sequence(core, time.monotonic, time.sleep, lambda: drain(sock), send)
        log(kind="exit", why=why, bad=bad, stop_frames=len(sent), mode=core.mode, reason=core.reason,
            send_failed=send.failed)
        print("minimal_ackermann_driver: stopped (%s), %d stop frames" % (why, len(sent)))
        return 0
    except BaseException as e:
        log(kind="error", error="%s: %s" % (type(e).__name__, e))
        traceback.print_exc()
        raise
    finally:
        sock.close()
        log.close()


if __name__ == "__main__":
    sys.exit(main())
