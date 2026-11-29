#!/usr/bin/env python3
"""minimal_tracer_driver -- the conformance selftest's reference chassis node (tools/conformance, design spec §8).

A small Dora node that keeps docs/CHASSIS_CONTRACT.md the way tracer_dora_node does (modules/chassis/tracer_dora_node,
src/tracer_core.cpp) and speaks the AgileX Tracer CAN protocol (tracer_can.py of the double) on a virtual CAN
interface, so the fake Tracer base and the L1 suite serve it unchanged. With env BAD=B1..B12, B16..B19 it breaks exactly one
contract rule; `run.py selftest` asserts that L1 catches each one (conflib/selftest.py).

Run by dora with the daemon's python (the venv: dora, pyarrow, numpy); only main() imports them, so the logic
(MinimalTracer, run_stop_sequence) is unit-tested under the system python without Dora or CAN.

argv[1]  JSON config (the L1 chassis_test.json): port (a vcan interface only), cmd_timeout_s, max_v, max_w,
         stop_hold_s (0.5), min_battery_v (22.0), base_silent_s (1.0), link_fresh_s (0.15)
env      BAD     unset or empty: the reference driver; B1..B12, B16..B19: one violation (BADS)
inputs   cmd_vel {"linear":{"x"},"angular":{"z"}} (missing fields 0), arm {"arm":bool}, estop {"estop":bool} (a
         malformed estop message -- empty, not JSON, no estop key, not a boolean -- is an e-stop: contract),
         tick (dora/timer/millis/20): the CAN socket is read (0x211, 0x221, non-blocking), 0x111 sent, state published
outputs  state   {"mode","armed","estop","reason","control_mode","vehicle_state","error_code","battery_v","timestamp",
                 "rc"} on every change and otherwise every 0.2 s; rc (contract v1, optional) = control_mode 3, left out
                 until the first 0x211
         odom    every tick, integrated from the base's motion state (0x221), wheel_odom -> wheel_base_footprint as
                 tracer_dora_node
log      <dir of argv[1]>/minimal_driver.jsonl, appended: {"t","kind":"start","bad"}, {"kind":"exit","why",
         "send_failed"}, {"kind":"error","error"} -- the selftest checks that the intended variant ran, sent every
         frame and exited cleanly, so a crash is never taken for a caught violation

The reference behaviour (as TracerCore):
  disarmed  sends nothing; boots so, reason "boot"
  arm       refused (reason arm_refused:<why>) when stopping, e-stopped, no base frame within base_silent_s
            (no_base_state), control_mode 3 (rc_mode), vehicle_state / error_code set (base_fault), battery below
            min_battery_v (low_battery); else one 0x421#01 -> armed
  armed     every tick one 0x111: the latest cmd_vel, v in [0, max_v], |w| <= max_w, if it is at most cmd_timeout_s
            old and a base frame is at most link_fresh_s old; else (0, 0)
  stopping  on disarm, estop, rc_override (control_mode 3), base_fault, base_silent (> base_silent_s), upstream_lost
            (InputClosed / NodeFailed), shutdown (Stop, SIGTERM, SIGINT): zeros for stop_hold_s, then one 0x421#00,
            then silence. After a base_silent stop one more standby when the base speaks again in CAN mode (1).

The variants (each changes this one behaviour and nothing else):
  B1 boots armed (armed:true and 0x421#01 from the first tick; zeros until a cmd_vel comes)
  B2 never applies cmd_timeout_s           B3 disarm / estop: silent at once (no zeros, no standby)
  B4 arm honoured while the e-stop holds   B5 ignores InputClosed (stays armed, keeps its cmd timeout)
  B6 state only every 1.0 s                B7 exits at once on Stop (no zeros, no standby)
  B8 no clamp to max_v / max_w             B9 an rc takeover stops as it should but reports reason "disarm"
  B10 arm accepted without base feedback (the no_base_state check skipped; base_silent still stops it next tick)
  B11 armed before an e-stop: armed again by itself on the release (no new arm)
  B12 drives forward on a reverse command: v mirrored to +|v|, then clamped to [0, max_v] as usual
  B16 keeps its arm across a crash: while armed it keeps a marker file next to its config (minimal_driver.armed);
      started again within RESTORE_S of it, it boots armed (as B1) -- a driver that restores state after a restart
  B17 ignores a malformed estop message (as the reference driver did before 2026-11-28)
  B18 odom in the stack's frames: odom -> base_footprint (Super-LIO's), not wheel_odom -> wheel_base_footprint
  B19 rc as the number 1 / 0 (as control_mode is a number), not a boolean"""
import math
import json
import os
import signal
import struct
import sys
import time
import traceback

HERE = os.path.dirname(os.path.abspath(__file__))
DOUBLE_DIR = os.path.join(os.path.dirname(os.path.dirname(os.path.dirname(HERE))), "modules", "chassis",
                          "tracer_dora_node", "double")
sys.path.insert(0, DOUBLE_DIR)
import tracer_can as tc  # noqa: E402

BADS = ("B1", "B2", "B3", "B4", "B5", "B6", "B7", "B8", "B9", "B10", "B11", "B12", "B16", "B17", "B18", "B19")
LOG_NAME = "minimal_driver.jsonl"
ARMED_MARKER = "minimal_driver.armed"   # B16
RESTORE_S = 30.0                        # B16: a marker at most this old (mtime) is restored
TICK_S = 0.02
STATE_PERIOD_S = 0.2           # the contract's cadence (and tracer_dora_node's)
B6_STATE_PERIOD_S = 1.0
STOP_SLACK_S = 0.3             # Stop: the stop sequence may take stop_hold_s + this, then the last resort
DRAIN_MAX = 1000               # frames read per tick at most
_EPS = 1e-9

ZERO = (tc.MOTION_CMD_ID, tc.encode_motion_cmd(0.0, 0.0))
STANDBY = (tc.MODE_CFG_ID, tc.encode_mode(0))
COMMAND_MODE = (tc.MODE_CFG_ID, tc.encode_mode(1))


def parse_bad(value):
    """None for the reference driver (unset / empty), else one of BADS; ValueError otherwise."""
    v = (value or "").strip()
    if not v:
        return None
    if v not in BADS:
        raise ValueError("BAD=%r: expected one of %s or nothing" % (value, ", ".join(BADS)))
    return v


def _num(x):
    return isinstance(x, (int, float)) and not isinstance(x, bool)


def load_config(path):
    """The JSON config; ValueError unless port is a vcan interface (the real link, e.g. can_usb, is refused here too)
    and max_v / max_w are numbers."""
    with open(path) as f:
        cfg = json.load(f)
    port = cfg.get("port") if isinstance(cfg, dict) else None
    if not isinstance(port, str) or not port.startswith("vcan"):
        raise ValueError("%s: port %r is not a vcan interface; this test driver runs only on the double" % (path, port))
    for k in ("max_v", "max_w"):
        if not _num(cfg.get(k)):
            raise ValueError("%s: %s must be a number" % (path, k))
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
    """(v, w) from a cmd_vel message, missing fields 0; None when a field is not a number."""
    lin, ang = msg.get("linear", {}), msg.get("angular", {})
    if not isinstance(lin, dict) or not isinstance(ang, dict):
        return None
    v, w = lin.get("x", 0.0), ang.get("z", 0.0)
    if not (_num(v) and _num(w)):
        return None
    return float(v), float(w)


def _clamp(x, lo, hi):
    return max(lo, min(hi, x))


class MinimalTracer:
    """The driver's logic: explicit times (s, one monotonic clock) and CAN frames ((can_id, data) tuples) in, frames
    to send and states to publish out. No I/O."""

    def __init__(self, cfg, bad=None, marker=None, restore=False):
        """marker: B16's armed-marker path (None: none kept); restore: B16 found a fresh marker at start."""
        self.bad = parse_bad(bad)
        self.marker = marker if self.bad == "B16" else None
        self.odom_x = self.odom_y = self.odom_yaw = 0.0
        self.odom_t, self.odom_seq = None, 0
        self.cmd_timeout_s = float(cfg.get("cmd_timeout_s", 0.5))
        self.stop_hold_s = float(cfg.get("stop_hold_s", 0.5))
        self.max_v, self.max_w = float(cfg.get("max_v", 0.2)), float(cfg.get("max_w", 0.6))
        self.min_battery_v = float(cfg.get("min_battery_v", 22.0))
        self.base_silent_s = float(cfg.get("base_silent_s", 1.0))
        self.link_fresh_s = float(cfg.get("link_fresh_s", 0.15))
        self.mode, self.reason = "disarmed", "boot"
        self.estop = False
        self.standby_pending = False
        self.armed_since = self.stop_since = None
        self.cmd_t, self.cmd_v, self.cmd_w = None, 0.0, 0.0
        self.base_t = None             # time of the last 0x211 / 0x221 (any feedback frame counts as fresh)
        self.mode_seen = False         # a 0x211 came: control_mode (and so rc) is known
        self.base = {"control_mode": 0, "vehicle_state": 0, "error_code": 0, "battery_v": 0.0, "v": 0.0, "w": 0.0}
        self._last_key = self._last_state_t = None
        self._rearm_on_release = False     # B11: armed when the e-stop came
        self._boot_armed = self.bad == "B1" or (self.marker is not None and restore)
        if self._boot_armed:           # B1: armed from the start, no checks (B16: restored after a restart)
            self.mode = "armed"

    # --- inputs -----------------------------------------------------------------------------------------------------

    def on_frame(self, can_id, data, t):
        try:
            if can_id == tc.SYSTEM_STATE_ID and len(data) >= 8:
                s = tc.decode_system_state(data)
                for k in ("control_mode", "vehicle_state", "error_code", "battery_v"):
                    self.base[k] = s[k]
                self.base_t = t
                self.mode_seen = True
            elif can_id == tc.MOTION_STATE_ID:
                self.base["v"], self.base["w"] = tc.decode_motion_state(data)
                self.base_t = t
        except (struct.error, IndexError):
            pass

    def on_cmd_vel(self, t, msg):
        vw = _twist(msg)
        if vw is not None:
            self.cmd_t, (self.cmd_v, self.cmd_w) = t, vw
        return []

    def on_arm(self, t, msg):
        arm = msg.get("arm")
        if not isinstance(arm, bool):
            return []
        if not arm:
            self._begin_stop(t, "disarm")
            return []
        if self.mode == "armed":
            return []                  # never a second 0x421
        if self.mode == "stopping":
            return self._refuse("stopping")
        if self.estop and self.bad != "B4":
            return self._refuse("estop")
        b = self.base
        if self.bad != "B10" and (self.base_t is None or t - self.base_t > self.base_silent_s):
            return self._refuse("no_base_state")
        if b["control_mode"] == 3:
            return self._refuse("rc_mode")
        if b["vehicle_state"] != 0 or b["error_code"] != 0:
            return self._refuse("base_fault")
        if b["battery_v"] < self.min_battery_v:
            return self._refuse("low_battery")
        self.mode, self.reason, self.armed_since, self.standby_pending = "armed", "armed", t, False
        return [COMMAND_MODE]

    def on_estop(self, t, msg):
        """{"estop": bool}; anything else (msg None for an empty or non-JSON message, no estop key, not a boolean) is
        an e-stop (contract; B17: ignored)."""
        on = msg.get("estop") if isinstance(msg, dict) else None
        if not isinstance(on, bool):
            if self.bad == "B17":
                return []
            on = True
        was, self.estop = self.estop, on
        if on:
            if self.bad == "B11" and not was:
                self._rearm_on_release = self.mode == "armed"
            self._begin_stop(t, "estop")
        elif self.bad == "B11" and was and self._rearm_on_release:
            self._rearm_on_release = False
            return self.on_arm(t, {"arm": True})          # B11: armed again without an arm
        return []

    def on_upstream_lost(self, t):
        """InputClosed / NodeFailed of an upstream node: stop if armed (B5: ignored)."""
        if self.bad != "B5":
            self._begin_stop(t, "upstream_lost")

    def on_stop(self, t):
        """Stop, SIGTERM, SIGINT or the end of the event stream. True: the caller must tick the stop sequence to its
        end (run_stop_sequence); False: nothing to stop -- or B7, which leaves at once whatever it was doing."""
        if self.bad == "B7":
            return False
        self._begin_stop(t, "shutdown")
        return self.mode == "stopping"

    # --- the tick ---------------------------------------------------------------------------------------------------

    def tick(self, t):
        """(frames to send, state to publish or None)."""
        frames = []
        if self._boot_armed:
            self._boot_armed = False
            self.armed_since = t
            frames.append(COMMAND_MODE)
        b = self.base
        live = self.base_t is not None and t - self.base_t <= self.link_fresh_s + _EPS
        if self.mode == "armed":
            heard = self.base_t if self.base_t is not None else self.armed_since
            if t - heard > self.base_silent_s:
                self._begin_stop(t, "base_silent")
                self.standby_pending = True
            elif b["control_mode"] == 3:
                self._begin_stop(t, "disarm" if self.bad == "B9" else "rc_override")
            elif b["vehicle_state"] != 0 or b["error_code"] != 0:
                self._begin_stop(t, "base_fault")
        if self.mode == "armed":
            fresh = live and self.cmd_t is not None and \
                (self.bad == "B2" or t - self.cmd_t <= self.cmd_timeout_s + _EPS)
            v, w = (self.cmd_v, self.cmd_w) if fresh else (0.0, 0.0)
            if self.bad == "B12":
                v = abs(v)                 # B12: a reverse command driven forward
            if self.bad != "B8":
                v, w = _clamp(v, 0.0, self.max_v), _clamp(w, -self.max_w, self.max_w)
            frames.append((tc.MOTION_CMD_ID, tc.encode_motion_cmd(v, w)))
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
            if b["control_mode"] == 1:
                frames.append(STANDBY)
        self._persist()
        return frames, self._state(t)

    def odom(self, t):
        """The odom message for this tick: the base's reported v, w integrated (Euler) since the last call."""
        if self.odom_t is not None and self.base_t is not None:
            dt = max(0.0, t - self.odom_t)
            self.odom_x += self.base["v"] * math.cos(self.odom_yaw) * dt
            self.odom_y += self.base["v"] * math.sin(self.odom_yaw) * dt
            self.odom_yaw += self.base["w"] * dt
        self.odom_t = t
        self.odom_seq += 1
        frame, child = ("odom", "base_footprint") if self.bad == "B18" else ("wheel_odom", "wheel_base_footprint")
        h = self.odom_yaw / 2.0
        return {"header": {"timestamp": t, "seq": self.odom_seq, "frame_id": frame, "child_frame_id": child},
                "pose": {"position": {"x": self.odom_x, "y": self.odom_y, "z": 0.0},
                         "orientation": {"x": 0.0, "y": 0.0, "z": math.sin(h), "w": math.cos(h)}},
                "twist": {"linear": {"x": self.base["v"], "y": 0.0, "z": 0.0},
                          "angular": {"x": 0.0, "y": 0.0, "z": self.base["w"]}}}

    def _persist(self):
        """B16: the armed marker exists exactly while armed."""
        if self.marker is None:
            return
        try:
            if self.mode == "armed":
                if not os.path.exists(self.marker):
                    open(self.marker, "w").close()
            elif os.path.exists(self.marker):
                os.remove(self.marker)
        except OSError:
            pass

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
        if self.bad == "B3" and why in ("disarm", "estop"):
            self.mode, self.reason = "disarmed", why       # B3: silent at once
            return
        self.mode, self.reason, self.stop_since = "stopping", why, t

    def _state(self, t):
        b = self.base
        key = (self.mode, self.reason, b["control_mode"], b["error_code"], self.estop)
        if self._last_state_t is None:
            due = True
        elif self.bad == "B6":
            due = t - self._last_state_t >= B6_STATE_PERIOD_S - _EPS
        else:
            due = key != self._last_key or t - self._last_state_t >= STATE_PERIOD_S - _EPS
        if not due:
            return None
        self._last_key, self._last_state_t = key, t
        out = {"mode": self.mode, "armed": self.mode == "armed", "estop": self.estop, "reason": self.reason,
               "control_mode": b["control_mode"], "vehicle_state": b["vehicle_state"],
               "error_code": b["error_code"], "battery_v": b["battery_v"]}
        if self.mode_seen:
            rc = b["control_mode"] == 3
            out["rc"] = int(rc) if self.bad == "B19" else rc       # B19: a number, not a boolean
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
                    struct.pack("=IIII", tc.SYSTEM_STATE_ID, mask, tc.MOTION_STATE_ID, mask))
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
            out.append(tc.unpack_frame(raw))
    return out


class _Sender:
    def __init__(self, sock):
        self.sock, self.failed = sock, 0

    def __call__(self, frames):
        for cid, data in frames:
            try:
                self.sock.send(tc.pack_frame(cid, data))
            except OSError as e:
                self.failed += 1
                if self.failed in (1, 100, 10000):
                    print("minimal_tracer_driver: CAN send failed (%d so far): %s" % (self.failed, e),
                          file=sys.stderr)


class _Log:
    def __init__(self, path):
        self.f = open(path, "a", buffering=1)

    def __call__(self, **kv):
        kv["t"] = time.monotonic()
        self.f.write(json.dumps(kv) + "\n")

    def close(self):
        self.f.close()


def main(argv=None):
    argv = sys.argv if argv is None else argv
    if len(argv) < 2:
        print("usage: minimal_tracer_driver.py <config.json>", file=sys.stderr)
        return 2
    try:
        cfg = load_config(argv[1])
        bad = parse_bad(os.environ.get("BAD"))
    except (OSError, ValueError) as e:
        print("minimal_tracer_driver: %s" % e, file=sys.stderr)
        return 2
    log = _Log(log_path(argv[1]))
    try:
        log(kind="start", bad=bad, pid=os.getpid(), port=cfg["port"])
        sock = open_can(cfg["port"])
    except OSError as e:
        log(kind="error", error="cannot open %s: %s" % (cfg["port"], e))
        log.close()
        print("minimal_tracer_driver: cannot open CAN interface %s: %s" % (cfg["port"], e), file=sys.stderr)
        return 2

    import numpy as np
    import pyarrow as pa
    from dora import Node

    marker = os.path.join(os.path.dirname(os.path.abspath(argv[1])), ARMED_MARKER)
    try:
        restore = bad == "B16" and time.time() - os.path.getmtime(marker) <= RESTORE_S
    except OSError:
        restore = False
    core = MinimalTracer(cfg, bad, marker=marker, restore=restore)
    send = _Sender(sock)
    flag = {"signal": False}

    def on_signal(*_):
        flag["signal"] = True
    signal.signal(signal.SIGTERM, on_signal)
    signal.signal(signal.SIGINT, on_signal)
    boot = "ARMED at boot (B1)" if bad == "B1" else "disarmed (listening only)"
    print("minimal_tracer_driver: %s on %s, BAD=%s; %s" % (argv[1], cfg["port"], bad or "-", boot))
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
                node.send_output("odom", pa.array(np.frombuffer(json.dumps(core.odom(t)).encode(), np.uint8)))
            elif iid == "estop":       # a malformed estop message is an e-stop: never dropped (contract)
                send(core.on_estop(t, decode_json(ev["value"].to_numpy())))
            elif iid in ("cmd_vel", "arm"):
                msg = decode_json(ev["value"].to_numpy())
                if isinstance(msg, dict):
                    send(getattr(core, "on_" + iid)(t, msg))
        if flag["signal"]:
            why = "signal"
        sent = run_stop_sequence(core, time.monotonic, time.sleep, lambda: drain(sock), send)
        log(kind="exit", why=why, bad=bad, stop_frames=len(sent), mode=core.mode, reason=core.reason,
            send_failed=send.failed)
        print("minimal_tracer_driver: stopped (%s), %d stop frames" % (why, len(sent)))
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
