"""The chassis contract logic of the @DRIVER@ adapter (Dora Nav docs/CHASSIS_CONTRACT.md), scaffolded by Dora Nav
tools/conformance/new_kit.py --package. Complete as scaffolded: it never touches the hardware; the link (link.py)
fills BaseStatus from what the base reports and sends the Outs this core asks for. Standard library only, so it is
unit-tested without dora (tests/test_core.py).

  disarmed  boots so (reason "boot"); sends nothing
  arm       refused (reason arm_refused:<why>) when stopping, e-stopped, no base report within base_silent_s
            (no_base_state), remote control has the base (rc_mode), a fault (base_fault), battery below
            min_battery_v (low_battery; only when the base reports a battery and min_battery_v > 0); else one
            mode(command) -> armed
  armed     every tick one motion: the latest cmd_vel converted (@KINEMATICS@: @CONVERSION@) if it is at most
            cmd_timeout_s old and the base reported within link_fresh_s; else zero
  stopping  on disarm, estop, rc_override, base_fault, base_silent (> base_silent_s), upstream_lost (InputClosed /
            NodeFailed), shutdown (Stop, SIGTERM, SIGINT): zero motion (enable False) for stop_hold_s, then one
            mode(standby), then silence. After a base_silent stop one more standby when the base speaks again in
            command mode. Re-arming is always an explicit arm.
  state     on every change and at least every 0.2 s: {"mode","armed","estop","reason","control_mode","error_code"
            [,"battery_v"][,"rc"]} (the node adds "timestamp")"""
import json
import math
from dataclasses import dataclass
from typing import Optional

ACKERMANN = @ACKERMANN_PY@          # the robot's kinematics.type is @KINEMATICS@
STATE_PERIOD_S = 0.2                # the contract's cadence
MAX_CMD_TIMEOUT_S = 0.5             # contract rule 2
BASE_EVENT_S = 1.0                  # contract rule 3
STANDSTILL_V = 1e-6                 # Ackermann: |v| below this is no speed (no turning in place)
_EPS = 1e-9


@dataclass
class BaseStatus:
    """What the base reported; the link writes it in poll()."""
    heard_t: Optional[float] = None     # time of the last frame from the base (any)
    control_mode: int = -1              # the base's own mode code, -1 until reported (only passed on in state)
    rc: Optional[bool] = None           # remote control has taken over; None: the base does not tell (or not yet)
    command_mode: bool = False          # the base is in the mode that takes motion commands
    fault: int = 0                      # 0 = no fault
    battery_v: Optional[float] = None   # None: not reported


@dataclass(frozen=True)
class Out:
    """What the core asks the link to send: kind "motion" (v m/s; x = Ackermann steer rad (centre angle) or
    differential w rad/s; enable False in a stop sequence) or "mode" (command True = command mode, False = standby)."""
    kind: str
    v: float = 0.0
    x: float = 0.0
    enable: bool = False
    command: bool = False


def motion(v, x, enable):
    return Out("motion", v=v, x=x, enable=enable)


def mode(command):
    return Out("mode", command=command)


def _number(cfg, key, default=None):
    v = cfg.get(key, default)
    if v is None:
        raise ValueError("%s: missing" % key)
    if isinstance(v, bool) or not isinstance(v, (int, float)) or not math.isfinite(v):
        raise ValueError("%s: not a finite number" % key)
    return float(v)


def load_params(cfg):
    """The node's config (gen/chassis.json) checked; ValueError naming the field."""
    if not isinstance(cfg, dict):
        raise ValueError("the config is not a JSON object")
    port = cfg.get("port")
    if not isinstance(port, str) or not port:
        raise ValueError("port: missing (chassis.params.port of the robot profile)")
    p = {"port": port}
    for key, default in (("cmd_timeout_s", 0.5), ("stop_hold_s", 0.5), ("base_silent_s", 1.0),
                         ("link_fresh_s", 0.15), ("min_battery_v", 0.0)):
        p[key] = _number(cfg, key, default)
    p["max_v"] = _number(cfg, "max_v")
    if ACKERMANN:
        for key in ("max_reverse", "wheelbase", "max_steering_angle"):
            p[key] = _number(cfg, key)
        if p["wheelbase"] <= 0 or not 0 < p["max_steering_angle"] < math.pi / 2:
            raise ValueError("want wheelbase > 0 and 0 < max_steering_angle < pi/2")
    else:
        p["max_reverse"] = _number(cfg, "max_reverse", 0.0)
        p["max_w"] = _number(cfg, "max_w")
    if min(p["max_v"], p["max_reverse"], p.get("max_w", 0.0)) < 0:
        raise ValueError("negative speed cap")
    if not 0 < p["cmd_timeout_s"] <= MAX_CMD_TIMEOUT_S:
        raise ValueError("cmd_timeout_s: want 0 < cmd_timeout_s <= 0.5 (contract rule 2)")
    if not 0 < p["base_silent_s"] <= BASE_EVENT_S:
        raise ValueError("base_silent_s: want 0 < base_silent_s <= 1.0 (contract rule 3)")
    return p


def _json(raw):
    try:
        b = bytes(raw)
        return json.loads(b.decode("utf-8")) if b else None
    except (TypeError, ValueError):
        return None


def parse_cmd_vel(raw):
    """(v, w) from a cmd_vel message, missing fields 0; None when it is not an object or a value is not finite."""
    msg = _json(raw)
    if not isinstance(msg, dict):
        return None
    lin, ang = msg.get("linear", {}), msg.get("angular", {})
    if not isinstance(lin, dict) or not isinstance(ang, dict):
        return None
    v, w = lin.get("x", 0.0), ang.get("z", 0.0)
    for x in (v, w):
        if isinstance(x, bool) or not isinstance(x, (int, float)) or not math.isfinite(x):
            return None
    return float(v), float(w)


def parse_arm(raw):
    msg = _json(raw)
    arm = msg.get("arm") if isinstance(msg, dict) else None
    return arm if isinstance(arm, bool) else None


def parse_estop(raw):
    """{"estop": bool} -> that bool; anything else is an e-stop (True): a broken e-stop must stop the robot."""
    msg = _json(raw)
    on = msg.get("estop") if isinstance(msg, dict) else None
    return on if isinstance(on, bool) else True


class Core:
    def __init__(self, params):
        self.p = params
        self.base = BaseStatus()
        self.mode, self.reason = "disarmed", "boot"
        self.estop = False
        self.standby_pending = False
        self.armed_since = self.stop_since = 0.0
        self.cmd_t, self.cmd_v, self.cmd_w = None, 0.0, 0.0
        self._last_key = self._last_state_t = None

    def convert(self, v, w):
        """The motion for a command (contract conversion and caps)."""
        p = self.p
        if ACKERMANN:
            if abs(v) < STANDSTILL_V:
                return motion(0.0, 0.0, True)
            steer = max(-p["max_steering_angle"], min(p["max_steering_angle"], math.atan(p["wheelbase"] * w / v)))
            return motion(max(-p["max_reverse"], min(p["max_v"], v)), steer, True)
        return motion(max(-p["max_reverse"], min(p["max_v"], v)), max(-p["max_w"], min(p["max_w"], w)), True)

    def on_arm(self, t, arm):
        if not arm:
            self._begin_stop(t, "disarm")
            return []
        if self.mode == "armed":
            return []
        if self.mode == "stopping":
            return self._refuse("stopping")
        if self.estop:
            return self._refuse("estop")
        b = self.base
        if b.heard_t is None or t - b.heard_t > self.p["base_silent_s"]:
            return self._refuse("no_base_state")
        if b.rc:
            return self._refuse("rc_mode")
        if b.fault != 0:
            return self._refuse("base_fault")
        if self.p["min_battery_v"] > 0 and b.battery_v is not None and b.battery_v < self.p["min_battery_v"]:
            return self._refuse("low_battery")
        self.mode, self.reason, self.armed_since, self.standby_pending = "armed", "armed", t, False
        return [mode(True)]

    def on_estop(self, t, on):
        self.estop = on
        if on:
            self._begin_stop(t, "estop")

    def on_cmd_vel(self, t, v, w):
        self.cmd_t, self.cmd_v, self.cmd_w = t, v, w

    def on_upstream_lost(self, t):
        self._begin_stop(t, "upstream_lost")

    def on_stop(self, t):
        """Stop / signal / end of stream. True: tick the stop sequence to its end."""
        self._begin_stop(t, "shutdown")
        return self.mode == "stopping"

    def tick(self, t):
        """(Outs to send now, state dict when due else None; without "timestamp")."""
        out, b, p = [], self.base, self.p
        live = b.heard_t is not None and t - b.heard_t <= p["link_fresh_s"] + _EPS
        if self.mode == "armed":
            heard = b.heard_t if b.heard_t is not None else self.armed_since
            if t - heard > p["base_silent_s"]:
                self._begin_stop(t, "base_silent")
                self.standby_pending = True
            elif b.rc:
                self._begin_stop(t, "rc_override")
            elif b.fault != 0:
                self._begin_stop(t, "base_fault")
        if self.mode == "armed":
            fresh = live and self.cmd_t is not None and t - self.cmd_t <= p["cmd_timeout_s"] + _EPS
            out.append(self.convert(self.cmd_v, self.cmd_w) if fresh else motion(0.0, 0.0, True))
        elif self.mode == "stopping":
            if t - self.stop_since < p["stop_hold_s"] - _EPS:
                out.append(motion(0.0, 0.0, False))
            else:
                out.append(mode(False))
                if live:
                    self.standby_pending = False
                self.mode = "disarmed"
        elif self.standby_pending and live:
            self.standby_pending = False
            if b.command_mode:
                out.append(mode(False))
        return out, self._state(t)

    def final_outs(self, t):
        """Last resort when no tick is left and the stop sequence has not ended: zeros + standby at once."""
        if self.mode == "disarmed":
            return []
        self.mode, self.reason, self.stop_since = "disarmed", "shutdown", t
        zero = motion(0.0, 0.0, False)
        return [zero, zero, zero, mode(False)]

    def _refuse(self, why):
        self.reason = "arm_refused:" + why
        return []

    def _begin_stop(self, t, why):
        if self.mode != "armed":
            return
        self.mode, self.reason, self.stop_since = "stopping", why, t

    def _state(self, t):
        b = self.base
        key = (self.mode, self.reason, b.control_mode, b.fault, self.estop, b.rc)
        if self._last_state_t is not None and key == self._last_key and \
                t - self._last_state_t < STATE_PERIOD_S - _EPS:
            return None
        self._last_key, self._last_state_t = key, t
        out = {"mode": self.mode, "armed": self.mode == "armed", "estop": self.estop, "reason": self.reason,
               "control_mode": b.control_mode, "error_code": b.fault}
        if b.battery_v is not None:
            out["battery_v"] = b.battery_v
        if b.rc is not None:
            out["rc"] = bool(b.rc)
        return out
