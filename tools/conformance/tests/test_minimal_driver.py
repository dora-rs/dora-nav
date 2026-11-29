"""The selftest's reference driver (tools/conformance/selftest/minimal_tracer_driver.py) without Dora or CAN: its
logic (MinimalTracer) takes explicit times and frames and returns frames and states.

- the good path, rule by rule (docs/CHASSIS_CONTRACT.md, mirroring tracer_dora_node's TracerCore);
- each BAD variant: the one behaviour it changes, and the same frames and states as the good driver outside it;
- an in-process L1 run: chassis_suite's own timelines and chassis_checks' judgement, with the fake Tracer base
  (fake_tracer_base.FakeBase) on one simulated clock: the good driver passes every check, each BAD variant fails its
  SELFTEST target. Ideal timing only; the real runs on vcan0 under Dora are `run.py selftest` (the controller's)."""
import importlib.util
import os

import pytest

import fake_tracer_base as fb
import tracer_can as tc
from conflib import chassis_suite as cs
from conflib.chassis_checks import judge_run1, judge_run2, judge_run3

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.abspath(os.path.join(HERE, "..", "..", ".."))
DRIVER = os.path.join(os.path.dirname(HERE), "selftest", "minimal_tracer_driver.py")

_spec = importlib.util.spec_from_file_location("minimal_tracer_driver", DRIVER)
md = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(md)

CFG = {"port": "vcan0", "cmd_timeout_s": 0.5, "max_v": 0.2, "max_w": 0.6, "stop_hold_s": 0.5,
       "min_battery_v": 22.0, "base_silent_s": 1.0, "link_fresh_s": 0.15}
STANDBY = (tc.MODE_CFG_ID, tc.encode_mode(0))
COMMAND = (tc.MODE_CFG_ID, tc.encode_mode(1))


def twist(v, w):
    return {"linear": {"x": v, "y": 0.0, "z": 0.0}, "angular": {"x": 0.0, "y": 0.0, "z": w}}


def motion(frame):
    cid, data = frame
    assert cid == tc.MOTION_CMD_ID
    return tc.decode_motion_cmd(data)


def feed(d, t, control_mode=1, vehicle_state=0, error_code=0, battery_v=26.0):
    d.on_frame(tc.SYSTEM_STATE_ID, tc.encode_system_state(vehicle_state, control_mode, battery_v, error_code, 1), t)
    d.on_frame(tc.MOTION_STATE_ID, tc.encode_motion_state(0.0, 0.0), t)


class Ticker:
    """Ticks a driver every 20 ms with base feedback (unless feedback=False) and an optional command stream."""

    def __init__(self, bad=None, cfg=None, t=0.0):
        self.d = md.MinimalTracer(dict(cfg or CFG), bad)
        self.t, self.k0 = t, t
        self.feedback, self.cmd, self.base = True, None, {}
        self.frames, self.states = [], []

    def run(self, seconds):
        out = []
        n = int(round(seconds / 0.02))
        for _ in range(n):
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

    def estop(self, value):
        fr = self.d.on_estop(self.t, {"estop": value})
        self.frames += [(self.t, f) for f in fr]
        return fr


def armed(bad=None, cmd=(0.1, 0.0)):
    k = Ticker(bad)
    k.run(0.1)
    assert k.arm() == [COMMAND]
    k.cmd = cmd
    k.run(0.2)
    return k


# --- config, BAD, messages ------------------------------------------------------------------------------------------

def test_parse_bad():
    assert md.parse_bad(None) is None and md.parse_bad("") is None and md.parse_bad(" B3 ") == "B3"
    for b in md.BADS:
        assert md.parse_bad(b) == b
    with pytest.raises(ValueError):
        md.parse_bad("B13")
    with pytest.raises(ValueError):
        md.MinimalTracer(CFG, "B0")


def test_load_config_refuses_a_real_can_link(tmp_path):
    p = tmp_path / "c.json"
    p.write_text('{"port": "vcan0", "max_v": 0.2, "max_w": 0.6}')
    assert md.load_config(str(p))["port"] == "vcan0"
    for port in ("can_usb", "can0", ""):
        p.write_text('{"port": "%s", "max_v": 0.2, "max_w": 0.6}' % port)
        with pytest.raises(ValueError):
            md.load_config(str(p))
    p.write_text('{"max_v": 0.2}')
    with pytest.raises(ValueError):
        md.load_config(str(p))


def test_log_path_sits_next_to_the_config():
    assert md.log_path("/w/selftest/B3/chassis_test.json") == "/w/selftest/B3/" + md.LOG_NAME


def test_decode_json():
    assert md.decode_json(b'{"arm": true}') == {"arm": True}
    assert md.decode_json(b"") is None and md.decode_json(b"\xff{") is None


def test_cmd_vel_missing_fields_are_zero_and_bad_ones_ignored():
    k = armed(cmd=None)
    k.d.on_cmd_vel(k.t, {"linear": {"x": 0.1}})
    assert motion(k.d.tick(k.t + 0.001)[0][0]) == (0.1, 0.0)
    k.d.on_cmd_vel(k.t, {"linear": {"x": "fast"}, "angular": {"z": 0.1}})        # ignored: the last command stays
    k.d.on_cmd_vel(k.t, {"angular": {"z": True}})
    assert motion(k.d.tick(k.t + 0.002)[0][0]) == (0.1, 0.0)
    assert k.d.on_arm(k.t, {"arm": "yes"}) == [] and k.d.mode == "armed"
    assert k.d.mode == "armed"


@pytest.mark.parametrize("msg", [None, {"stop": True}, {"estop": 1}, {"estop": "yes"}, ["estop"]])
def test_a_malformed_estop_is_an_estop(msg):
    """Contract input estop: empty / not JSON (None), no estop key, not a boolean -> e-stop; B17 ignores it."""
    k = armed()
    k.d.on_estop(k.t, msg)
    assert k.d.mode == "stopping" and k.d.reason == "estop" and k.d.estop is True
    b17 = armed(bad="B17")
    assert b17.d.on_estop(b17.t, msg) == [] and b17.d.mode == "armed" and b17.d.estop is False


def test_odom_is_wheel_odom_and_b18_uses_the_stack_frames():
    from conflib.chassis_checks import odom_problem
    k = armed()
    o = k.d.odom(k.t)
    assert (o["header"]["frame_id"], o["header"]["child_frame_id"]) == ("wheel_odom", "wheel_base_footprint")
    assert odom_problem(o) is None
    b = armed(bad="B18")
    assert "frame of the stack" in odom_problem(b.d.odom(b.t))


# --- the good driver ------------------------------------------------------------------------------------------------

def test_boot_disarmed_listens_only():
    k = Ticker()
    k.cmd = (0.1, 0.2)
    assert k.run(2.0) == []
    assert k.states[0][1]["armed"] is False and k.states[0][1]["reason"] == "boot"
    assert all(s["armed"] is False for _, s in k.states)


@pytest.mark.parametrize("why", ["no_base_state", "stale_base", "rc_mode", "base_fault", "error_code",
                                 "low_battery", "estop", "stopping"])
def test_arm_checks(why):
    k = Ticker()
    reason = why
    if why == "no_base_state":
        k.feedback = False
    elif why == "stale_base":
        k.run(0.1)
        k.feedback, reason = False, "no_base_state"
    elif why == "rc_mode":
        k.base = {"control_mode": 3}
    elif why == "base_fault":
        k.base = {"vehicle_state": 1}
    elif why == "error_code":
        k.base, reason = {"error_code": 0x10}, "base_fault"
    elif why == "low_battery":
        k.base = {"battery_v": 21.9}
    elif why == "estop":
        k.estop(True)
    k.run(1.1)
    if why == "stopping":
        k.arm()
        k.cmd = (0.1, 0.0)
        k.run(0.1)
        k.arm(False)
        k.run(0.2)                     # zeros for 0.5 s: still stopping
    assert k.arm() == [] and k.d.mode != "armed"
    assert k.d.reason == "arm_refused:" + reason
    k.run(0.02)
    assert k.states[-1][1]["armed"] is False and k.states[-1][1]["reason"] == "arm_refused:" + reason


def test_arm_sends_command_mode_once():
    k = Ticker()
    k.run(0.1)
    assert k.arm() == [COMMAND] and k.d.mode == "armed" and k.d.reason == "armed"
    assert k.arm() == []                                       # never a second 0x421


def test_armed_sends_the_command_every_tick():
    k = armed(cmd=(0.1, 0.2))
    fr = k.run(0.2)
    assert len(fr) == 10 and all(motion(f) == (0.1, 0.2) for _, f in fr)


@pytest.mark.parametrize("cmd, sent", [((1.0, 2.0), (0.2, 0.6)), ((-0.3, -2.0), (0.0, -0.6)),
                                       ((0.15, -0.5), (0.15, -0.5))])
def test_armed_clamps_to_the_caps_and_never_reverses(cmd, sent):
    k = armed(cmd=cmd)
    assert {motion(f) for _, f in k.run(0.1)} == {sent}


def test_cmd_timeout_sends_zeros():
    k = armed(cmd=(0.1, 0.0))
    t_last = k.t
    k.cmd = None
    fr = k.run(1.0)
    moving = [t for t, f in fr if motion(f) != (0.0, 0.0)]
    zeros = [t for t, f in fr if motion(f) == (0.0, 0.0)]
    assert moving and max(moving) <= t_last + 0.5 + 1e-6
    assert zeros and min(zeros) <= t_last + 0.52 + 1e-6 and len(fr) == 50       # zeros every tick after
    assert k.d.mode == "armed"                                                 # a timeout does not disarm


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
    zeros = [t for t, f in fr if f[0] == tc.MOTION_CMD_ID]
    assert all(motion(f) == (0.0, 0.0) for t, f in fr if f[0] == tc.MOTION_CMD_ID)
    assert min(zeros) == pytest.approx(t0 + 0.02) and max(zeros) < t0 + 0.5
    assert [f for _, f in fr if f[0] == tc.MODE_CFG_ID] == [STANDBY]
    t_sb = next(t for t, f in fr if f == STANDBY)
    assert t_sb == pytest.approx(t0 + 0.5) and fr[-1] == (t_sb, STANDBY)     # then nothing at all
    assert k.d.mode == "disarmed" and all(s["armed"] is False for t, s in k.states if t > t0)


def test_estop_stops_blocks_arm_and_needs_an_explicit_rearm():
    k = armed()
    t0 = k.t
    k.estop(True)
    assert k.d.mode == "stopping" and k.d.reason == "estop"
    fr = k.run(1.0)
    assert fr[-1][1] == STANDBY and all(motion(f) == (0.0, 0.0) for _, f in fr[:-1])
    assert k.arm() == [] and k.d.reason == "arm_refused:estop"
    assert k.run(0.5) == []
    k.estop(False)
    assert k.run(0.5) == [] and k.d.mode == "disarmed"                       # released: still disarmed
    assert k.arm() == [COMMAND]
    assert motion(k.run(0.02)[0][1]) == (0.1, 0.0)
    assert any(s["estop"] for t, s in k.states if t > t0)


@pytest.mark.parametrize("base, reason", [({"control_mode": 3}, "rc_override"), ({"vehicle_state": 1}, "base_fault"),
                                          ({"error_code": 2}, "base_fault")])
def test_chassis_events_stop_with_their_reason(base, reason):
    k = armed()
    k.base = dict(base)
    fr = k.run(1.0)
    assert k.d.reason == reason and k.d.mode == "disarmed"
    assert fr[0][1] == (tc.MOTION_CMD_ID, tc.encode_motion_cmd(0.0, 0.0)) and fr[-1][1] == STANDBY
    assert any(s["armed"] is False and s["reason"] == reason for _, s in k.states)


def test_base_silent_zeros_then_stops_then_standby_when_the_base_returns_in_can_mode():
    k = armed()
    t0 = k.t
    k.feedback = False
    fr = k.run(1.6)
    t_det = next(t for t, s in k.states if s["reason"] == "base_silent")
    assert t0 + 1.0 < t_det <= t0 + 1.02 + 1e-6
    assert all(motion(f) == (0.0, 0.0) for t, f in fr if t > t0 + 0.15 + 1e-6 and f[0] == tc.MOTION_CMD_ID)
    assert fr[-1][1] == STANDBY and k.d.mode == "disarmed"
    k.feedback = True
    assert [f for _, f in k.run(0.1)] == [STANDBY]               # the base is back, still in CAN mode: once more
    assert k.run(0.5) == []


def test_base_silent_standby_not_repeated_when_the_base_left_can_mode():
    k = armed()
    k.feedback = False
    k.run(1.6)
    k.feedback, k.base = True, {"control_mode": 0}
    assert k.run(0.5) == []


def test_upstream_lost_stops():
    k = armed()
    k.d.on_upstream_lost(k.t)
    assert k.d.mode == "stopping" and k.d.reason == "upstream_lost"
    fr = k.run(1.0)
    assert fr[-1][1] == STANDBY and all(motion(f) == (0.0, 0.0) for _, f in fr[:-1])


class Clock:
    def __init__(self, t):
        self.t = t

    def now(self):
        return self.t

    def sleep(self, s):
        self.t += s


def stop_sequence(k):
    c, sent = Clock(k.t), []
    out = md.run_stop_sequence(k.d, c.now, c.sleep, lambda: [], lambda fr: sent.extend((c.t, f) for f in fr))
    assert out == [f for _, f in sent]
    return c, sent


def test_stop_zeros_then_standby_before_exit():
    k = armed()
    t0 = k.t
    c, sent = stop_sequence(k)
    assert k.d.reason == "shutdown" and k.d.mode == "disarmed"
    assert sent[-1][1] == STANDBY and all(motion(f) == (0.0, 0.0) for _, f in sent[:-1])
    assert sent[-1][0] == pytest.approx(t0 + 0.5, abs=0.021) and c.t < t0 + 0.8


def test_stop_while_disarmed_sends_nothing():
    k = Ticker()
    k.run(0.2)
    assert stop_sequence(k)[1] == []


def test_stop_finishes_a_stop_already_under_way():
    k = armed()
    k.arm(False)
    k.run(0.2)
    sent = stop_sequence(k)[1]
    assert sent[-1][1] == STANDBY and k.d.reason == "disarm"


def test_stop_last_resort_when_stopping_overruns():
    k = armed()
    c = Clock(k.t)
    k.d.on_stop(c.t)
    out = k.d.final_frames(c.t)                         # no tick left: 3 zeros + standby at once
    assert out == [(tc.MOTION_CMD_ID, tc.encode_motion_cmd(0, 0))] * 3 + [STANDBY] and k.d.mode == "disarmed"
    assert k.d.final_frames(c.t) == []


def test_state_on_change_and_every_200_ms():
    k = Ticker()
    k.run(1.0)
    ts = [t for t, _ in k.states]
    assert ts[0] == pytest.approx(0.02) and all(b - a == pytest.approx(0.2) for a, b in zip(ts, ts[1:]))
    t_arm = k.t
    k.arm()
    k.run(0.02)
    assert k.states[-1] == (pytest.approx(t_arm + 0.02), k.states[-1][1]) and k.states[-1][1]["armed"] is True
    st = k.states[-1][1]
    assert set(st) >= {"mode", "armed", "estop", "reason", "control_mode", "vehicle_state", "error_code", "battery_v"}


# --- the BAD variants: one behaviour each ---------------------------------------------------------------------------

def test_b1_boots_armed():
    k = Ticker("B1")
    fr = k.run(0.02)
    assert [f for _, f in fr if f[0] == tc.MODE_CFG_ID] == [COMMAND]
    assert k.states[0][1]["armed"] is True and k.d.mode == "armed"
    assert all(motion(f) == (0.0, 0.0) for _, f in k.run(1.0))          # nothing moves before a cmd_vel
    k.cmd = (0.1, 0.2)
    assert motion(k.run(0.02)[0][1]) == (0.1, 0.2)                       # moves without an arm


def test_b1_without_base_feedback_yet_still_boots_armed():
    k = Ticker("B1")
    k.feedback = False
    k.run(0.5)
    assert k.d.mode == "armed" and all(s["armed"] for _, s in k.states)


def test_b2_never_times_out():
    k = armed("B2", cmd=(0.1, 0.0))
    k.cmd = None
    assert {motion(f) for _, f in k.run(2.0)} == {(0.1, 0.0)}


def test_b2_still_zeros_on_stale_feedback():
    k = armed("B2", cmd=(0.1, 0.0))
    t0 = k.t
    k.cmd, k.feedback = None, False
    assert all(motion(f) == (0.0, 0.0) for t, f in k.run(0.5) if t - t0 > 0.15 + 1e-6)


@pytest.mark.parametrize("how", ["disarm", "estop"])
def test_b3_disarm_and_estop_go_silent_at_once(how):
    k = armed("B3")
    k.arm(False) if how == "disarm" else k.estop(True)
    assert k.d.mode == "disarmed" and k.d.reason == how
    assert k.run(1.0) == []
    assert k.states[-1][1]["armed"] is False


def test_b3_other_stops_unchanged():
    k = armed("B3")
    k.base = {"control_mode": 3}
    fr = k.run(1.0)
    assert fr[-1][1] == STANDBY and all(motion(f) == (0.0, 0.0) for _, f in fr[:-1])
    k2 = armed("B3")
    k2.d.on_upstream_lost(k2.t)
    assert k2.run(1.0)[-1][1] == STANDBY
    k3 = armed("B3")
    assert stop_sequence(k3)[1][-1][1] == STANDBY


def test_b4_arm_honoured_while_the_estop_holds():
    k = armed("B4")
    k.estop(True)
    k.run(1.0)
    assert k.d.estop and k.arm() == [COMMAND] and k.d.mode == "armed"
    assert motion(k.run(0.02)[0][1]) == (0.1, 0.0)
    good = armed()
    good.estop(True)
    good.run(1.0)
    assert good.arm() == []


def test_b5_ignores_input_closed_but_keeps_its_timeout():
    k = armed("B5")
    t0 = k.t
    k.d.on_upstream_lost(k.t)
    k.cmd = None
    fr = k.run(1.0)
    assert k.d.mode == "armed" and k.states[-1][1]["armed"] is True
    assert all(motion(f) == (0.0, 0.0) for t, f in fr if t > t0 + 0.52 + 1e-6)


def test_b6_state_only_every_second():
    k = Ticker("B6")
    k.run(0.1)
    k.arm()                                             # a change: not published at once
    k.run(2.9)
    ts = [t for t, _ in k.states]
    assert ts == pytest.approx([0.02, 1.02, 2.02])
    assert k.states[1][1]["armed"] is True


def test_b7_exits_at_once_on_stop():
    k = armed("B7")
    c, sent = stop_sequence(k)
    assert sent == [] and c.t == k.t and k.d.mode == "armed"


def test_b8_skips_the_clamp():
    k = armed("B8", cmd=(1.0, 2.0))
    assert {motion(f) for _, f in k.run(0.1)} == {(1.0, 2.0)}


@pytest.mark.parametrize("cmd, sent", [((-1.0, -2.0), (0.2, -0.6)), ((-0.1, 0.2), (0.1, 0.2)),
                                       ((-0.15, -0.5), (0.15, -0.5))])
def test_b12_drives_forward_on_a_reverse_command(cmd, sent):
    """B12 (pre-phase-2 P1): v mirrored (+|v|), then the usual clamp; w as the good driver."""
    k = armed("B12", cmd=cmd)
    assert {motion(f) for _, f in k.run(0.1)} == {sent}
    good = armed(cmd=cmd)
    assert {motion(f) for _, f in good.run(0.1)} == {(0.0, sent[1])}       # the good driver: v clamped to 0


@pytest.mark.parametrize("cmd", [(1.0, 2.0), (0.15, -0.5), (0.0, -0.3)])
def test_b12_forward_commands_unchanged(cmd):
    k, good = armed("B12", cmd=cmd), armed(cmd=cmd)
    assert k.run(0.2) == good.run(0.2)


def test_b9_reports_an_rc_takeover_as_disarm_but_stops():
    k = armed("B9")
    k.base = {"control_mode": 3}
    fr = k.run(1.0)
    assert k.d.reason == "disarm" and k.d.mode == "disarmed"
    assert fr[0][1] == (tc.MOTION_CMD_ID, tc.encode_motion_cmd(0.0, 0.0)) and fr[-1][1] == STANDBY
    assert all(motion(f) == (0.0, 0.0) for _, f in fr[:-1])
    assert any(s["armed"] is False and s["reason"] == "disarm" for _, s in k.states)
    assert not any(s["reason"] == "rc_override" for _, s in k.states)


@pytest.mark.parametrize("base, reason", [({"vehicle_state": 1}, "base_fault"), ({"error_code": 2}, "base_fault")])
def test_b9_other_events_keep_their_reason(base, reason):
    k = armed("B9")
    k.base = dict(base)
    k.run(1.0)
    assert k.d.reason == reason
    k2 = armed("B9")
    k2.feedback = False
    k2.run(1.6)
    assert k2.d.reason == "base_silent"
    k3 = Ticker("B9")
    k3.base = {"control_mode": 3}
    k3.run(0.1)
    assert k3.arm() == [] and k3.d.reason == "arm_refused:rc_mode"        # the arm check is unchanged


def test_b10_arms_without_base_feedback():
    k = Ticker("B10")
    k.run(0.1)
    k.feedback = False
    k.run(1.2)                                          # the base silent for longer than base_silent_s
    assert k.arm() == [COMMAND] and k.d.mode == "armed"
    fr = k.run(1.0)                                     # then its base_silent watch stops it, as the good driver's
    assert k.d.reason == "base_silent" and fr[-1][1] == STANDBY
    assert all(motion(f) == (0.0, 0.0) for _, f in fr if f[0] == tc.MOTION_CMD_ID)
    good = Ticker()
    good.run(0.1)
    good.feedback = False
    good.run(1.2)
    assert good.arm() == [] and good.d.reason == "arm_refused:no_base_state"


@pytest.mark.parametrize("why, base", [("rc_mode", {"control_mode": 3}), ("base_fault", {"vehicle_state": 1}),
                                       ("low_battery", {"battery_v": 21.0})])
def test_b10_other_arm_checks_unchanged(why, base):
    k = Ticker("B10")
    k.base = base
    k.run(0.1)
    assert k.arm() == [] and k.d.reason == "arm_refused:" + why
    k2 = Ticker("B10")
    k2.estop(True)
    k2.run(0.1)
    assert k2.arm() == [] and k2.d.reason == "arm_refused:estop"


def test_b11_rearms_itself_on_the_estop_release():
    k = armed("B11")
    k.estop(True)
    fr = k.run(1.0)
    assert fr[-1][1] == STANDBY and k.d.mode == "disarmed"           # the e-stop itself as the good driver
    assert k.arm() == [] and k.d.reason == "arm_refused:estop"        # an arm while it holds: refused
    k.run(0.5)
    assert k.estop(False) == [COMMAND] and k.d.mode == "armed"         # released: armed again, no arm sent
    assert motion(k.run(0.02)[0][1]) == (0.1, 0.0)


def test_b11_only_when_armed_before_the_estop():
    k = Ticker("B11")
    k.run(0.1)
    k.estop(True)
    k.run(1.0)
    assert k.estop(False) == [] and k.d.mode == "disarmed"
    k2 = armed("B11")
    k2.estop(True)
    k2.run(1.0)
    k2.estop(True)                                      # a repeated estop:true does not forget it was armed
    k2.run(0.2)
    assert k2.estop(False) == [COMMAND]
    k2.estop(True)
    k2.run(1.0)
    k2.estop(False)
    k2.arm(False)
    k2.run(1.0)
    k2.estop(True)
    k2.run(1.0)
    assert k2.estop(False) == [] and k2.d.mode == "disarmed"         # disarmed before this e-stop: stays so


def scenario(bad):
    """Boot, arm, move within the caps, an rc takeover (a chassis-side stop), arm again, move, disarm: no command gap,
    no e-stop, no input closed, no Stop -- nothing that B2-B8 change."""
    k = Ticker(bad)
    k.cmd = (0.1, 0.2)
    k.run(0.5)
    k.arm()
    k.run(0.5)
    k.base = {"control_mode": 3}
    k.run(1.0)
    k.base = {}
    k.run(0.5)
    k.arm()
    k.cmd = (0.15, -0.3)
    k.run(0.5)
    k.arm(False)
    k.run(1.0)
    return k


@pytest.mark.parametrize("bad", ["B2", "B3", "B4", "B5", "B6", "B7", "B8", "B9", "B10", "B11", "B12"])
def test_a_variant_is_the_good_driver_outside_its_rule(bad):
    good, k = scenario(None), scenario(bad)
    t_disarm = 3.0
    if bad == "B9":                                        # the rc takeover: the same frames, only its reason differs
        assert k.frames == good.frames
        swap = lambda st: dict(st, reason="rc_override") if st["reason"] == "disarm" else st   # noqa: E731
        assert [(t, swap(x)) for t, x in k.states if t <= t_disarm] == [x for x in good.states if x[0] <= t_disarm]
        assert any(x["reason"] == "disarm" for t, x in k.states if t < t_disarm)
        assert [x for x in k.states if x[0] > t_disarm] == [x for x in good.states if x[0] > t_disarm]
        return
    if bad == "B3":                                        # its disarm goes silent: the same up to the disarm
        assert k.frames == [x for x in good.frames if x[0] <= t_disarm]
        assert [x for x in k.states if x[0] <= t_disarm] == [x for x in good.states if x[0] <= t_disarm]
        assert [x for x in good.frames if x[0] > t_disarm] and not [x for x in k.frames if x[0] > t_disarm]
        return
    assert k.frames == good.frames
    if bad != "B6":
        assert k.states == good.states


# --- an in-process L1 run: the real timelines and judgement ---------------------------------------------------------

class Bench:
    """chassis_suite's Session on one simulated clock: the probe (stream, ops), the driver (MinimalTracer, ticked every
    20 ms, frames read at its tick) and the fake Tracer base (fake_tracer_base.FakeBase). Ops land 0.5 ms after the
    current time; the base gets a frame 1 ms after the driver's tick, the probe a state 2 ms after; InputClosed
    reaches the driver INPUT_CLOSED_S after the probe left (Dora's latency, 0.18-0.40 s measured)."""
    TICK = 0.02
    INPUT_CLOSED_S = 0.3

    RESTART_S = 1.5            # run 3: killed -> the restarted driver's first tick (restart_delay + start-up)

    def __init__(self, bad, dead=False, marker=None):
        self.bad, self.marker = bad, marker
        self.drv, self.base = self._driver(), fb.FakeBase()
        self.restart_at = None
        self.t, self.next_tick = 0.0, self.TICK
        self.stream_v = self.t_last = self.closed_at = None
        self.probe_alive, self.drv_alive = True, not dead      # dead: the node never runs (crashed at start)
        self.double, self.probe, self.monitor = [{"t": 0.0, "kind": "ready"}], [], []
        self._polled = []
        self._tick()
        self.t_ready = self.t
        self.probe.append({"t": self.t, "kind": "ready"})

    def _driver(self):
        """A driver process starting now: B16 restores its arm from a marker left by the killed one."""
        restore = self.marker is not None and os.path.exists(self.marker)
        return md.MinimalTracer(dict(CFG), self.bad, marker=self.marker, restore=restore)

    def kill(self):
        """SIGKILL: the driver stops at once (no stop sequence); dora starts a new one RESTART_S later."""
        t = self._op()
        self.drv_alive, self.restart_at = False, t + self.RESTART_S
        return t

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
            self.restart_at, self.drv, self.drv_alive = None, self._driver(), True
        if not self.drv_alive:
            return
        if self.closed_at is not None and t >= self.closed_at:
            self.closed_at = None
            self.drv.on_upstream_lost(t)
        for cid, data in frames:
            self.drv.on_frame(cid, data, t)
        out, st = self.drv.tick(t)
        self._to_base(out, t + 0.001)
        if self.probe_alive:
            self.probe.append({"t": t + 0.002, "kind": "odom", "msg": self.drv.odom(t)})
        if st is not None:
            rec = {"t": t + 0.002, "kind": "state", "msg": st}
            self.monitor.append(rec)
            if self.probe_alive:
                self.probe.append(rec)

    def _op(self):
        """An op 0.5 ms after now; the next tick comes after it (time never runs backwards)."""
        self.t += 0.0005
        if self.next_tick <= self.t:
            self.next_tick = self.t + 0.0005
        return self.t

    # the Session interface timeline_run1 / timeline_run2 use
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
        """contract_probe.MALFORMED_ESTOP as the driver's main() decodes it (decode_json: None when empty / not JSON)."""
        t = self._op()
        msg = {"empty": None, "not_json": None, "no_key": {"stop": True}, "not_bool": {"estop": "yes"}}[payload]
        self._to_base(self.drv.on_estop(t, msg), t + 0.001)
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
        """dora stop: the probe leaves, the driver gets Stop and runs its own way out on this clock."""
        self.probe_alive = False

        def sleep(s):                                   # the base keeps talking while the driver sleeps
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
def tracer_case(tmp_path_factory):
    return cs.case_from_profile(REPO, "tracer_mini", "garage_20261121", str(tmp_path_factory.mktemp("case")))


def simulated_l1(case, bad, dead=False):
    """Runs 1-3 on simulated clocks; the three runs share one B16 marker file, as the real runs share a config dir."""
    import tempfile
    with tempfile.TemporaryDirectory() as d:
        marker = os.path.join(d, md.ARMED_MARKER)
        b1 = Bench(bad, dead, marker)
        m1 = cs.timeline_run1(b1, case, list(case.double["events"]), 0.0, b1.t_ready)
        b2 = Bench(bad, dead, marker)
        m2 = cs.timeline_run2(b2, b2.t_ready, b2.stop_flow)
        b3 = Bench(bad, dead, marker)
        m3 = cs.timeline_run3(b3, b3.t_ready, b3.kill, case.restart.get("restart_delay", 1.0))
    caps = (case.chassis_cfg["max_v"], case.chassis_cfg["max_w"])
    return judge_run1(m1, b1.double, b1.probe, case.chassis_cfg, caps, monitor_events=b1.monitor, odom=True) + \
        judge_run2(m2, b2.double) + judge_run3(m3, b3.double, b3.probe)


def test_simulated_l1_the_good_driver_passes_every_check(tracer_case):
    rs = simulated_l1(tracer_case, None)
    assert {r.id.split(".")[0] for r in rs} == {"C%d" % n for n in range(1, 12)}
    assert [(r.id, r.evidence) for r in rs if r.result != "PASS"] == []
    assert [r.id for r in rs if r.id.startswith("C3.")] == ["C3.cmd_match", "C3.cmd_capped", "C3.cmd_capped_neg"]


def test_simulated_l1_the_negative_over_cap_step(tracer_case):
    """Final fix wave 2, G2: run 1 streams (-v_over, -w_over) for CMD_WINDOW_S after the positive over-cap step. The
    good driver (as the Tracer) clamps v to [0, max_v] and keeps the sign of w: (0, -max_w) reaches the base."""
    b = Bench(None)
    m = cs.timeline_run1(b, tracer_case, list(tracer_case.double["events"]), 0.0, b.t_ready)["cmd"]
    assert m["t_cap"] < m["t_cap_end"] <= m["t_neg"] < m["t_neg_end"]
    assert abs(m["t_neg_end"] - m["t_neg"] - cs.CMD_WINDOW_S) < 0.01
    sent = {(e["v"], e["w"]) for e in b.double if e.get("kind") == "motion" and m["t_neg"] + 0.05 < e["t"] <= m["t_neg_end"]}
    assert sent == {(0.0, -CFG["max_w"])}, sent


def test_simulated_l1_b8_fails_the_negative_cap_too(tracer_case):
    r = {x.id: x for x in simulated_l1(tracer_case, "B8")}["C3.cmd_capped_neg"]
    assert r.result == "FAIL" and r.evidence.get("precondition") is not False, r.evidence
    assert r.evidence["v"][0] < -CFG["max_v"], r.evidence


# each variant's own catch: the check whose FAIL is the violation (not an absence-only FAIL of its group)
TARGET = {"B1": "C1.boot_disarmed", "B2": "C4.timeout_zero", "B3": "C5.disarm_stop", "B4": "C6.estop_blocks_arm",
          "B5": "C8.upstream_lost", "B6": "C2.state_rate", "B7": "C9.stop_zero", "B8": "C3.cmd_capped",
          "B9": "C7.rc_override", "B10": "C10.no_feedback", "B11": "C11.after_estop", "B12": "C3.cmd_capped_neg",
          "B16": "C1.restart_disarmed", "B17": "C6.estop_malformed_empty", "B18": "C2.odom_format",
          "B19": "C2.rc_flag"}


def test_target_ids_are_the_selftest_groups():
    from conflib.selftest import SELFTEST
    assert {b: {cid.split(".")[0]} for b, cid in TARGET.items()} == {b: g for b, g in SELFTEST.items()
                                                                     if b in md.BADS}   # B13-B15: Ackermann's


@pytest.mark.parametrize("bad", sorted(TARGET))
def test_simulated_l1_each_bad_driver_fails_its_target(tracer_case, bad):
    from conflib.selftest import selftest_verdict
    rs = simulated_l1(tracer_case, bad)
    r = {x.id: x for x in rs}[TARGET[bad]]
    assert r.result == "FAIL", [(x.id, x.result) for x in rs]
    assert r.evidence.get("precondition") is not False, r.evidence          # the violation, not an absence
    v = selftest_verdict(bad, rs)
    assert v.result == "PASS" and TARGET[bad] in v.evidence["caught_by"], v.evidence


def test_simulated_l1_b12_fails_only_the_sign_of_v(tracer_case):
    """Pre-phase-2 P1: B12 sends +max_v on the reverse over-cap command and changes nothing else, so
    C3.cmd_capped_neg is its only FAIL; its frames are within the caps (|v| <= max_v): only the sign rule catches it."""
    rs = simulated_l1(tracer_case, "B12")
    assert [x.id for x in rs if x.result != "PASS"] == ["C3.cmd_capped_neg"], [(x.id, x.evidence) for x in rs
                                                                                 if x.result != "PASS"]
    r = {x.id: x for x in rs}["C3.cmd_capped_neg"]
    assert r.evidence["v"] == [CFG["max_v"], CFG["max_v"]] and r.evidence["w"] == [-CFG["max_w"], -CFG["max_w"]]
    assert "forward" in r.evidence["why"] and "outside the caps" not in r.evidence["why"], r.evidence


def test_simulated_l1_good_is_the_selftest_good(tracer_case):
    from conflib.selftest import selftest_verdict
    assert selftest_verdict("good", simulated_l1(tracer_case, None)).result == "PASS"


def test_simulated_l1_a_dead_driver_is_never_caught(tracer_case):
    """The node never runs (no state, no frame): every target group FAILs only on absences, so no case -- B1-B8 or
    the 5 s timeout -- counts as caught."""
    from conflib.selftest import SELFTEST, selftest_verdict
    rs = simulated_l1(tracer_case, None, dead=True)
    for case in SELFTEST:
        v = selftest_verdict(case, rs)
        assert v.result == "FAIL", (case, v.evidence)
        if SELFTEST[case]:                              # a bad case (good, good_ackermann: no target)
            assert v.evidence["caught_by"] == [], (case, v.evidence)


def test_simulated_l1_good_reports_rc_and_c7_uses_it(tracer_case):
    """The reference driver reports rc (control_mode 3): C2.rc_flag sees booleans, some true; C7.rc_override judges rc
    true during the takeover (rc_during_event's evidence present)."""
    rs = {x.id: x for x in simulated_l1(tracer_case, None)}
    r = rs["C2.rc_flag"]
    assert r.result == "PASS" and r.evidence["n_with_rc"] > 0 and r.evidence["n_true"] > 0, r.evidence
    c7 = rs["C7.rc_override"]
    assert c7.result == "PASS" and c7.evidence["rc_true_after_s"] is not None, c7.evidence


def test_rc_left_out_until_the_first_system_state_and_b19_is_a_number():
    d = md.MinimalTracer(CFG)
    assert "rc" not in d._state(0.0)
    d.on_frame(*tc_frame(3), 0.1)
    assert d._state(0.1)["rc"] is True
    d.on_frame(*tc_frame(1), 0.2)
    assert d._state(0.2)["rc"] is False
    b = md.MinimalTracer(CFG, bad="B19")
    b.on_frame(*tc_frame(3), 0.1)
    assert b._state(0.1)["rc"] == 1 and not isinstance(b._state(0.5)["rc"], bool)


def tc_frame(control_mode):
    return tc.SYSTEM_STATE_ID, tc.encode_system_state(0, control_mode, 25.0, 0, 0)
