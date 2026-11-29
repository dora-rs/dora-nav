"""The selftest's Ackermann reference driver (tools/conformance/selftest/minimal_ackermann_driver.py) without Dora or
CAN: its logic (MinimalAckermann) takes explicit times and frames and returns frames and states.

- the (v, w) -> (v, steer) conversion, the zero-speed rule (no NaN) and the reverse cap;
- the contract, rule by rule, as minimal_tracer_driver keeps it (docs/CHASSIS_CONTRACT.md), on the made-up ref_ackermann
  test protocol (ackermann_can.py);
- each BAD variant (B13-B15): the one behaviour it changes;
- an in-process L1 run on robots/ref_ackermann's own case (chassis_suite.case_from_profile): chassis_suite's timelines,
  steer -> w as run_case does, chassis_checks' judgement, with fake_ackermann_base.FakeAckermannBase on one simulated
  clock: the good driver passes every check, each BAD variant fails its C3 target. Ideal timing only; the real runs on
  vcan0 under Dora are `run.py check --robot ref_ackermann --level 1` and `run.py selftest`."""
import json
import math
import os

import pytest

import ackermann_can as ac
import fake_ackermann_base as fb
import minimal_ackermann_driver as md
from conflib import chassis_suite as cs
from conflib.chassis_checks import judge_run1, judge_run2, judge_run3, steer_to_w
from conflib.report import EnvError

REPO = os.path.abspath(os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "..", ".."))

DMAX = 0.30628
CFG = {"port": "vcan0", "cmd_timeout_s": 0.5, "stop_hold_s": 0.5, "base_silent_s": 1.0, "max_v": 0.3,
       "max_reverse": 0.2, "wheelbase": 0.6, "max_steering_angle": DMAX}
STANDBY = (ac.MODE_ID, ac.encode_mode(0))
COMMAND = (ac.MODE_ID, ac.encode_mode(1))
ZERO = (ac.MOTION_CMD_ID, ac.encode_motion_cmd(0.0, 0.0, 0))


def twist(v, w):
    return {"linear": {"x": v, "y": 0.0, "z": 0.0}, "angular": {"x": 0.0, "y": 0.0, "z": w}}


def motion(frame):
    """(v, steer) of a command frame."""
    cid, data = frame
    assert cid == ac.MOTION_CMD_ID
    return ac.decode_motion_cmd(data)[:2]


def feed(d, t, control_mode=1, fault=0, battery_v=26.0):
    d.on_frame(ac.SYSTEM_STATE_ID, ac.encode_system_state(control_mode, fault, battery_v, 1), t)
    d.on_frame(ac.MOTION_STATE_ID, ac.encode_motion_state(0.0, 0.0), t)


class Ticker:
    """Ticks a driver every 20 ms with base feedback (unless feedback=False) and an optional command stream."""

    def __init__(self, bad=None, cfg=None):
        self.d = md.MinimalAckermann(dict(cfg or CFG), bad)
        self.t = 0.0
        self.feedback, self.cmd, self.base = True, None, {}
        self.frames, self.states = [], []

    def run(self, seconds):
        out = []
        for _ in range(int(round(seconds / 0.02))):
            self.t = round(self.t + 0.02, 6)
            if self.feedback:
                feed(self.d, self.t, **self.base)
            if self.cmd is not None:
                self.d.on_cmd_vel(self.t, twist(*self.cmd))
            frames, st = self.d.tick(self.t)
            out += [(self.t, f) for f in frames]
            if st is not None:
                self.states.append((self.t, st))
        self.frames += out
        return out

    def arm(self, value=True):
        fr = self.d.on_arm(self.t, {"arm": value})
        self.frames += [(self.t, f) for f in fr]
        return fr

    def estop(self, msg):
        fr = self.d.on_estop(self.t, msg)
        self.frames += [(self.t, f) for f in fr]
        return fr


def armed(bad=None, cmd=(0.1, 0.0)):
    k = Ticker(bad)
    k.run(0.1)
    assert k.arm() == [COMMAND]
    k.cmd = cmd
    k.run(0.2)
    return k


def sent(k, seconds=0.1):
    """The set of (v, steer) frames sent while armed over the next seconds."""
    return {motion(f) for _, f in k.run(seconds)}


# --- config, BAD, messages ------------------------------------------------------------------------------------------

def test_header_and_bads():
    assert "test protocol" in md.__doc__ and md.BADS == ("B13", "B14", "B15")
    assert md.parse_bad(None) is None and md.parse_bad(" B14 ") == "B14"
    for b in ("B1", "B12", "B16", "x"):
        with pytest.raises(ValueError):
            md.parse_bad(b)


def test_log_name_is_the_selftests():
    from conflib.selftest import DRIVER_LOG
    assert md.LOG_NAME == DRIVER_LOG


def test_load_config_refuses_a_real_can_link_and_missing_kinematics(tmp_path):
    p = tmp_path / "c.json"
    p.write_text(json.dumps(CFG))
    assert md.load_config(str(p))["port"] == "vcan0"
    for port in ("can_ref", "can0", "can_usb", "", None):
        p.write_text(json.dumps(dict(CFG, port=port)))
        with pytest.raises(ValueError):
            md.load_config(str(p))
    for k in ("max_v", "max_reverse", "wheelbase", "max_steering_angle"):
        p.write_text(json.dumps({x: v for x, v in CFG.items() if x != k}))
        with pytest.raises(ValueError):
            md.load_config(str(p))
    for k, v in (("wheelbase", 0.0), ("max_steering_angle", 0.0), ("max_steering_angle", 1.6), ("max_reverse", -0.1)):
        p.write_text(json.dumps(dict(CFG, **{k: v})))
        with pytest.raises(ValueError):
            md.load_config(str(p))


def test_default_config_is_the_briefs():
    with open(os.path.join(REPO, "tools", "conformance", "selftest", "ref_ackermann_default.json")) as f:
        d = json.load(f)
    assert {k: v for k, v in d.items() if k != "_comment"} == {"port": None, "cmd_timeout_s": 0.5, "stop_hold_s": 0.5,
                                                                "base_silent_s": 1.0}


# --- the conversion ---------------------------------------------------------------------------------------------------

def test_ackermann_conversion():
    """L 0.6, dmax 0.30628: cmd (0.3, 1.0) wants atan(0.6 * 1.0 / 0.3) = atan(2) -> clamped to 0.30628, v 0.3."""
    d = md.MinimalAckermann(CFG)
    v, steer = d.convert(0.3, 1.0)
    assert v == 0.3 and steer == pytest.approx(DMAX)
    v, steer = d.convert(0.1, 0.1 / (2 * 1.9))                   # the L1 probe: half the minimum curvature
    assert v == 0.1 and steer == pytest.approx(math.atan(0.6 / 3.8)) and steer < DMAX
    assert d.convert(0.2, 0.0) == (0.2, 0.0)
    v, steer = d.convert(1.0, -2.0)                              # over the caps: v and steer both capped
    assert v == 0.3 and steer == pytest.approx(-DMAX)
    k = armed(cmd=(0.3, 1.0))
    assert sent(k) == {(0.3, 0.306)}                             # on the wire: 1 mrad steps


@pytest.mark.parametrize("w", [0.6, -0.6, 0.0, 1e9])
def test_ackermann_zero_speed_no_motion(w):
    """Review Focus 5: cmd (0.0, w != 0) -> v 0, steer 0, never NaN (atan(w / 0) is never taken)."""
    d = md.MinimalAckermann(CFG)
    for v in (0.0, -0.0, 5e-7, -5e-7):
        out = d.convert(v, w)
        assert out == (0.0, 0.0) and not any(math.isnan(x) for x in out)
    k = armed(cmd=(0.0, 0.6))
    assert sent(k) == {(0.0, 0.0)}


def test_tiny_but_real_speed_is_finite():
    d = md.MinimalAckermann(CFG)
    v, steer = d.convert(2e-6, 0.6)
    assert v == 2e-6 and steer == pytest.approx(DMAX) and math.isfinite(steer)


def test_reverse_capped():
    """cmd (-1.0, -2.0) -> v -0.2 (max_reverse), steer > 0: the curvature w / v is positive."""
    d = md.MinimalAckermann(CFG)
    v, steer = d.convert(-1.0, -2.0)
    assert v == -0.2 and steer == pytest.approx(DMAX)
    v, steer = d.convert(-0.1, 0.05)                             # reverse, turning the other way
    assert v == -0.1 and steer == pytest.approx(math.atan(0.6 * 0.05 / -0.1)) and steer < 0
    k = armed(cmd=(-1.0, -2.0))
    assert sent(k) == {(-0.2, 0.306)}


def test_non_finite_or_bad_cmd_vel_ignored():
    k = armed(cmd=None)
    k.d.on_cmd_vel(k.t, twist(0.1, 0.05))
    good = motion(k.d.tick(k.t + 0.001)[0][0])
    for msg in (twist(float("nan"), 0.1), twist(0.1, float("inf")), {"linear": {"x": "fast"}},
                {"angular": {"z": True}}, {"linear": 5}):
        k.d.on_cmd_vel(k.t, msg)
        assert motion(k.d.tick(k.t + 0.002)[0][0]) == good             # the last good command stays
    k.d.on_cmd_vel(k.t, {"linear": {"x": 0.1}})                       # missing fields are 0
    assert motion(k.d.tick(k.t + 0.003)[0][0]) == (0.1, 0.0)


def test_bads():
    """B13: no steer clamp -- cmd (0.3, 1.0) -> steer atan(2) ~ 1.107; B14: no reverse cap -- (-1.0, -2.0) -> v -1.0;
    B15: (0, 0.6) -> creeps forward at 0.05 m/s, steering (clamped as usual)."""
    b13 = md.MinimalAckermann(CFG, "B13")
    v, steer = b13.convert(0.3, 1.0)
    assert v == 0.3 and steer == pytest.approx(math.atan(2.0)) and steer > DMAX
    assert b13.convert(-1.0, -2.0)[0] == -0.2 and b13.convert(0.0, 0.6) == (0.0, 0.0)
    b14 = md.MinimalAckermann(CFG, "B14")
    v, steer = b14.convert(-1.0, -2.0)
    assert v == -1.0 and steer == pytest.approx(DMAX)
    assert b14.convert(1.0, 0.0) == (0.3, 0.0) and b14.convert(0.0, 0.6) == (0.0, 0.0)
    b15 = md.MinimalAckermann(CFG, "B15")
    v, steer = b15.convert(0.0, 0.6)
    assert v == 0.05 and steer == pytest.approx(DMAX)
    assert b15.convert(0.0, 0.0) == (0.0, 0.0) and b15.convert(-1.0, -2.0) == (-0.2, pytest.approx(DMAX))
    assert sent(armed("B13", cmd=(0.3, 1.0))) == {(0.3, 1.107)}
    assert sent(armed("B14", cmd=(-1.0, -2.0))) == {(-1.0, 0.306)}
    assert sent(armed("B15", cmd=(0.0, 0.6))) == {(0.05, 0.306)}


@pytest.mark.parametrize("bad", md.BADS)
def test_a_variant_is_the_good_driver_outside_its_rule(bad):
    """Forward commands within the steer cap (for B15: any v != 0): the same frames and states as the good driver."""
    for cmd in ((0.1, 0.02), (0.2, -0.05), (0.15, 0.0)):
        k, good = armed(bad, cmd=cmd), armed(cmd=cmd)
        assert k.run(0.5) == good.run(0.5) and k.states == good.states


# --- the contract, rule by rule ---------------------------------------------------------------------------------------

def test_boot_disarmed_listens_only():
    k = Ticker()
    k.cmd = (0.1, 0.02)
    assert k.run(2.0) == []
    assert k.states[0][1]["armed"] is False and k.states[0][1]["reason"] == "boot"
    assert all(s["armed"] is False for _, s in k.states)


@pytest.mark.parametrize("why", ["no_base_state", "stale_base", "rc_mode", "base_fault", "low_battery", "estop",
                                 "stopping"])
def test_arm_checks(why):
    k = Ticker()
    reason = why
    if why == "no_base_state":
        k.feedback = False
    elif why == "stale_base":
        k.run(0.1)
        k.feedback, reason = False, "no_base_state"
    elif why == "rc_mode":
        k.base = {"control_mode": ac.CONTROL_REMOTE}
    elif why == "base_fault":
        k.base = {"fault": 1}
    elif why == "low_battery":
        k.base = {"battery_v": 21.9}
    elif why == "estop":
        k.estop({"estop": True})
    k.run(1.1)
    if why == "stopping":
        k.arm()
        k.cmd = (0.1, 0.0)
        k.run(0.1)
        k.arm(False)
        k.run(0.2)
    assert k.arm() == [] and k.d.mode != "armed" and k.d.reason == "arm_refused:" + reason
    k.run(0.02)
    assert k.states[-1][1]["armed"] is False and k.states[-1][1]["reason"] == "arm_refused:" + reason


def test_arm_sends_command_mode_once():
    k = Ticker()
    k.run(0.1)
    assert k.arm() == [COMMAND] and k.d.mode == "armed" and k.d.reason == "armed"
    assert k.arm() == []


def test_armed_sends_the_command_every_tick_enabled():
    k = armed(cmd=(0.1, 0.02))
    fr = k.run(0.2)
    assert len(fr) == 10 and all(ac.decode_motion_cmd(f[1])[2] == 1 for _, f in fr)


def test_cmd_timeout_sends_zeros_and_stays_armed():
    k = armed(cmd=(0.1, 0.0))
    t_last = k.t
    k.cmd = None
    fr = k.run(1.0)
    moving = [t for t, f in fr if motion(f) != (0.0, 0.0)]
    assert moving and max(moving) <= t_last + 0.5 + 1e-6 and len(fr) == 50
    assert all(motion(f) == (0.0, 0.0) for t, f in fr if t > t_last + 0.5 + 1e-6) and k.d.mode == "armed"


def test_stale_feedback_sends_zeros():
    k = armed(cmd=(0.1, 0.0))
    t0 = k.t
    k.feedback = False
    fr = k.run(0.3)
    assert all(motion(f) == (0.1, 0.0) for t, f in fr if t - t0 <= 0.15 + 1e-6)
    assert all(motion(f) == (0.0, 0.0) for t, f in fr if t - t0 > 0.15 + 1e-6)


def test_disarm_zeros_then_standby_then_silence():
    k = armed()
    t0 = k.t
    assert k.arm(False) == [] and k.d.mode == "stopping" and k.d.reason == "disarm"
    fr = k.run(1.0)
    assert [f for _, f in fr[:-1]] == [ZERO] * (len(fr) - 1) and fr[-1][1] == STANDBY
    assert fr[-1][0] == pytest.approx(t0 + 0.5) and k.d.mode == "disarmed"
    assert all(s["armed"] is False for t, s in k.states if t > t0)


@pytest.mark.parametrize("msg", [{"estop": True}, {}, {"estop": 1}, {"estop": "yes"}, None, []])
def test_estop_stops_and_a_malformed_estop_is_an_estop(msg):
    """Contract input estop: a malformed message (no estop key, not a boolean, not an object) counts as true."""
    k = armed()
    k.estop(msg)
    assert k.d.mode == "stopping" and k.d.reason == "estop" and k.d.estop is True
    fr = k.run(1.0)
    assert fr[-1][1] == STANDBY and all(f == ZERO for _, f in fr[:-1])
    assert k.arm() == [] and k.d.reason == "arm_refused:estop"


def _arrow(kind):
    pa = pytest.importorskip("pyarrow")
    np = pytest.importorskip("numpy")
    return {"empty": lambda: pa.array([]),                     # a null-typed array
            "string": lambda: pa.array(["x"]),
            "u8 with a null": lambda: pa.array([123, None], type=pa.uint8()),
            "not json": lambda: pa.array(np.frombuffer(b"{estop", np.uint8)),
            "estop true": lambda: pa.array(np.frombuffer(b'{"estop": true}', np.uint8))}[kind]()


@pytest.mark.parametrize("kind", ["empty", "string", "u8 with a null", "not json", "estop true"])
def test_malformed_estop_value_from_dora_is_an_estop(kind):
    """The estop input as main() gets it from Dora (an Arrow array): a value that cannot be read as a uint8 JSON
    message is an e-stop too, so the stop sequence runs (it must not raise out of the event loop)."""
    k = armed()
    k.frames += [(k.t, f) for f in md.on_input(k.d, "estop", _arrow(kind), k.t)]
    assert k.d.mode == "stopping" and k.d.reason == "estop" and k.d.estop is True
    fr = k.run(1.0)
    assert fr[-1][1] == STANDBY and all(f == ZERO for _, f in fr[:-1])


@pytest.mark.parametrize("kind", ["empty", "string", "u8 with a null", "not json"])
def test_malformed_cmd_vel_or_arm_value_from_dora_is_ignored(kind):
    k = armed()
    for iid in ("cmd_vel", "arm"):
        assert md.on_input(k.d, iid, _arrow(kind), k.t) == []
    assert k.d.mode == "armed" and sent(k) == {(0.1, 0.0)}


def test_estop_release_needs_an_explicit_rearm():
    k = armed()
    k.estop({"estop": True})
    k.run(1.0)
    k.estop({"estop": False})
    assert k.run(0.5) == [] and k.d.mode == "disarmed"
    assert k.arm() == [COMMAND] and motion(k.run(0.02)[0][1]) == (0.1, 0.0)


@pytest.mark.parametrize("base, reason", [({"control_mode": ac.CONTROL_REMOTE}, "rc_override"),
                                          ({"fault": 2}, "base_fault")])
def test_chassis_events_stop_with_their_reason(base, reason):
    k = armed()
    k.base = dict(base)
    fr = k.run(1.0)
    assert k.d.reason == reason and k.d.mode == "disarmed"
    assert fr[0][1] == ZERO and fr[-1][1] == STANDBY
    assert any(s["armed"] is False and s["reason"] == reason for _, s in k.states)


def test_base_silent_stops_then_standby_when_the_base_returns_in_command_mode():
    k = armed()
    t0 = k.t
    k.feedback = False
    fr = k.run(1.6)
    t_det = next(t for t, s in k.states if s["reason"] == "base_silent")
    assert t0 + 1.0 < t_det <= t0 + 1.02 + 1e-6 and fr[-1][1] == STANDBY
    k.feedback = True
    assert [f for _, f in k.run(0.1)] == [STANDBY]
    assert k.run(0.5) == []


def test_upstream_lost_stops():
    k = armed()
    k.d.on_upstream_lost(k.t)
    assert k.d.mode == "stopping" and k.d.reason == "upstream_lost"
    fr = k.run(1.0)
    assert fr[-1][1] == STANDBY and all(f == ZERO for _, f in fr[:-1])


class Clock:
    def __init__(self, t):
        self.t = t

    def now(self):
        return self.t

    def sleep(self, s):
        self.t += s


def test_stop_zeros_then_standby_before_exit():
    k = armed()
    t0 = k.t
    c, out = Clock(k.t), []
    md.run_stop_sequence(k.d, c.now, c.sleep, lambda: [], lambda fr: out.extend((c.t, f) for f in fr))
    assert k.d.reason == "shutdown" and k.d.mode == "disarmed"
    assert out[-1][1] == STANDBY and all(f == ZERO for _, f in out[:-1])
    assert out[-1][0] == pytest.approx(t0 + 0.5, abs=0.021)


def test_stop_last_resort():
    k = armed()
    k.d.on_stop(k.t)
    assert k.d.final_frames(k.t) == [ZERO] * 3 + [STANDBY] and k.d.final_frames(k.t) == []


def test_state_on_change_and_every_200_ms():
    k = Ticker()
    k.run(1.0)
    ts = [t for t, _ in k.states]
    assert ts[0] == pytest.approx(0.02) and all(b - a == pytest.approx(0.2) for a, b in zip(ts, ts[1:]))
    k.arm()
    k.run(0.02)
    st = k.states[-1][1]
    assert st["armed"] is True and st["error_code"] == 0
    assert set(st) >= {"mode", "armed", "estop", "reason", "control_mode", "error_code", "battery_v"}


# --- an in-process L1 run: robots/ref_ackermann's case, the real timelines and judgement ------------------------------

class Bench:
    """chassis_suite's Session on one simulated clock (as test_minimal_driver.Bench): the probe (stream, ops), the
    driver (MinimalAckermann on the case's chassis config, ticked every 20 ms, frames read at its tick) and the fake
    base (FakeAckermannBase). Ops land 0.5 ms after the current time; the base gets a frame 1 ms after the driver's
    tick, the probe a state 2 ms after; InputClosed reaches the driver INPUT_CLOSED_S after the probe left."""
    TICK = 0.02
    INPUT_CLOSED_S = 0.3

    RESTART_S = 1.5            # run 3: killed -> the restarted driver's first tick

    def __init__(self, cfg, bad, dead=False):
        self.cfg, self.bad, self.restart_at = cfg, bad, None
        self.drv, self.base = md.MinimalAckermann(dict(cfg), bad), fb.FakeAckermannBase()
        self.t, self.next_tick = 0.0, self.TICK
        self.stream_v = self.t_last = self.closed_at = None
        self.probe_alive, self.drv_alive = True, not dead
        self.double, self.probe, self.monitor = [{"t": 0.0, "kind": "ready"}], [], []
        self._polled = []
        self._tick()
        self.t_ready = self.t
        self.probe.append({"t": self.t, "kind": "ready"})

    def _to_base(self, frames, t):
        for cid, data in frames:
            self.double += [dict(ev, t=t) for ev in self.base.on_frame(cid, data, t)]

    def _send_cmd(self, t):
        self.drv.on_cmd_vel(t, twist(*self.stream_v))
        self.t_last = t
        self.probe.append({"t": t, "kind": "sent", "out": "cmd_vel"})

    def _tick(self):
        t = self.t = round(self.next_tick, 6)
        self.next_tick = t + self.TICK
        if self.probe_alive and self.stream_v is not None:
            self._send_cmd(t)
        frames = self.base.periodic(t)
        if self.restart_at is not None and t >= self.restart_at:
            self.restart_at, self.drv, self.drv_alive = None, md.MinimalAckermann(dict(self.cfg), self.bad), True
        if not self.drv_alive:
            return
        if self.closed_at is not None and t >= self.closed_at:
            self.closed_at = None
            self.drv.on_upstream_lost(t)
        for cid, data in frames:
            self.drv.on_frame(cid, data, t)
        out, st = self.drv.tick(t)
        self._to_base(out, t + 0.001)
        if st is not None:
            rec = {"t": t + 0.002, "kind": "state", "msg": st}
            self.monitor.append(rec)
            if self.probe_alive:
                self.probe.append(rec)

    def _op(self):
        self.t += 0.0005
        if self.next_tick <= self.t:
            self.next_tick = self.t + 0.0005
        return self.t

    def now(self):
        return self.t

    def wait(self, s):
        end = self.t + s
        while self.next_tick <= end:
            self._tick()
        self.t = end

    def _alive(self):
        pass

    def stream(self, v, w):
        t = self._op()
        self.stream_v = (v, w)
        self._send_cmd(t)
        return t

    def stream_off(self):
        self._op()
        self.stream_v = None
        return self.t_last

    def arm(self, value=True):
        t = self._op()
        self._to_base(self.drv.on_arm(t, {"arm": value}), t + 0.001)
        return t

    def estop(self, value):
        t = self._op()
        self._to_base(self.drv.on_estop(t, {"estop": value}), t + 0.001)
        return t

    def estop_raw(self, payload):
        t = self._op()
        msg = {"empty": None, "not_json": None, "no_key": {"stop": True}, "not_bool": {"estop": "yes"}}[payload]
        self._to_base(self.drv.on_estop(t, msg), t + 0.001)
        return t

    def kill(self):
        t = self._op()
        self.drv_alive, self.restart_at = False, t + self.RESTART_S
        return t

    def exit_probe(self):
        t = self._op()
        self.probe_alive, self.stream_v, self.closed_at = False, None, t + self.INPUT_CLOSED_S
        return t

    def event(self, name, on):
        t = self._op()
        self.base.on_command({"cmd": "event", "name": name, "on": on}, t)
        return t

    def not_ready(self, name, on):
        t = self._op()
        self.base.on_command({"cmd": "not_ready", "name": name, "on": on}, t)
        return t

    def stop_flow(self):
        self.probe_alive = False

        def sleep(s):
            end = self.t + s
            while self.next_tick <= end:
                t = self.t = round(self.next_tick, 6)
                self.next_tick = t + self.TICK
                self._polled += self.base.periodic(t)
            self.t = end

        def poll():
            out, self._polled = self._polled, []
            return out
        self._polled = []
        if self.drv_alive:
            md.run_stop_sequence(self.drv, self.now, sleep, poll, lambda fr: self._to_base(fr, self.t + 0.001))
        self.drv_alive = False


@pytest.fixture(scope="module")
def ack_case(tmp_path_factory):
    """robots/ref_ackermann's L1 case, on the site the selftest gives its L1 cases (conflib.selftest.SITE)."""
    from conflib.selftest import SITE
    return cs.case_from_profile(REPO, "ref_ackermann", SITE, str(tmp_path_factory.mktemp("ack_case")))


def simulated_l1(case, bad, dead=False):
    """As chassis_suite.run_case judges a case: steer -> w on the double's events, ackermann= to judge_run1."""
    ack = cs._ackermann(case)
    b1 = Bench(case.chassis_cfg, bad, dead)
    m1 = cs.timeline_run1(b1, case, list(case.double["events"]), 0.0, b1.t_ready)
    b2 = Bench(case.chassis_cfg, bad, dead)
    m2 = cs.timeline_run2(b2, b2.t_ready, b2.stop_flow)
    b3 = Bench(case.chassis_cfg, bad, dead)
    m3 = cs.timeline_run3(b3, b3.t_ready, b3.kill, case.restart.get("restart_delay", 1.0))
    d1, d2 = steer_to_w(b1.double, ack["wheelbase"]), steer_to_w(b2.double, ack["wheelbase"])
    return judge_run1(m1, d1, b1.probe, case.chassis_cfg, cs._caps(case), monitor_events=b1.monitor,
                      ackermann=ack) + judge_run2(m2, d2) + \
        judge_run3(m3, steer_to_w(b3.double, ack["wheelbase"]), b3.probe)


def test_ack_case_is_the_reference_kit(ack_case):
    c = ack_case
    assert c.node_block["path"].endswith("tools/conformance/selftest/minimal_ackermann_driver.py")
    assert c.double["program"].endswith("tools/conformance/selftest/fake_ackermann_base.py")
    assert c.double["args"] == ["--iface", "vcan0"] and c.double["requires"] == ["vcan0"]
    assert c.real_link == {"port": "can_ref"} and c.chassis_cfg["port"] == "vcan0"
    assert {k: c.chassis_cfg[k] for k in ("max_v", "max_reverse", "wheelbase", "max_steering_angle")} == {
        "max_v": 0.3, "max_reverse": 0.2, "wheelbase": 0.6, "max_steering_angle": DMAX}
    assert c.kinematics["type"] == "ackermann"
    assert c.kinematics["min_turning_radius"] == pytest.approx(1.897, abs=1e-3)       # "R = 1.9": 0.6 / tan(0.30628)
    assert c.node_block["id"] == "base" and "state" in c.node_block["outputs"]
    with pytest.raises(EnvError, match="can_ref"):      # the real link is refused before anything runs
        cs.guard(cs.dataclasses.replace(c, chassis_cfg=dict(c.chassis_cfg, port="can_ref")))


def test_simulated_l1_good_ackermann(ack_case):
    """Every C1..C11 group PASS, C3.steer_capped and C3.no_turn_in_place PASS; the selftest's good_ackermann verdict."""
    from conflib.selftest import selftest_verdict
    rs = simulated_l1(ack_case, None)
    assert {r.id.split(".")[0] for r in rs} == {"C%d" % n for n in range(1, 12)}
    assert [(r.id, r.evidence) for r in rs if r.result != "PASS"] == []
    assert [r.id for r in rs if r.id.startswith("C3.")] == ["C3.cmd_match", "C3.cmd_capped", "C3.cmd_capped_neg",
                                                           "C3.steer_capped", "C3.no_turn_in_place"]
    assert selftest_verdict("good_ackermann", rs).result == "PASS"


# each variant's own catch: the C3 check whose FAIL is the violation (not an absence-only FAIL)
TARGET = {"B13": "C3.steer_capped", "B14": "C3.cmd_capped_neg", "B15": "C3.no_turn_in_place"}


def test_target_ids_are_the_selftest_groups():
    from conflib.selftest import SELFTEST
    assert {b: {cid.split(".")[0]} for b, cid in TARGET.items()} == {b: SELFTEST[b] for b in md.BADS}


@pytest.mark.parametrize("bad", sorted(TARGET))
def test_simulated_l1_each_bad_ackermann_driver_fails_its_target(ack_case, bad):
    """Caught by its own group (C3), by a violation (no precondition marker), and only C3 fails."""
    from conflib.selftest import selftest_verdict
    rs = simulated_l1(ack_case, bad)
    r = {x.id: x for x in rs}[TARGET[bad]]
    assert r.result == "FAIL", [(x.id, x.result) for x in rs]
    assert r.evidence.get("precondition") is not False, r.evidence
    assert all(x.id.startswith("C3.") for x in rs if x.result != "PASS"), [(x.id, x.evidence) for x in rs
                                                                           if x.result != "PASS"]
    v = selftest_verdict(bad, rs)
    assert v.result == "PASS" and TARGET[bad] in v.evidence["caught_by"], v.evidence


def test_simulated_l1_a_dead_ackermann_driver_is_never_caught(ack_case):
    from conflib.selftest import selftest_verdict
    rs = simulated_l1(ack_case, None, dead=True)
    for case in ("good_ackermann",) + md.BADS:
        v = selftest_verdict(case, rs)
        assert v.result == "FAIL", (case, v.evidence)
        if case != "good_ackermann":
            assert v.evidence["caught_by"] == [], (case, v.evidence)
