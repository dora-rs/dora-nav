"""L1 judgement: the pure functions of conflib.chassis_checks over synthetic double / probe events (no Dora)."""
import pytest

from conflib import chassis_checks as cc

DL = cc.DISARM_DEADLINE


def mo(t, v, w=0.0):
    return {"t": t, "kind": "motion", "v": v, "w": w}


def standby(t):
    return {"t": t, "kind": "mode", "mode": "standby"}


def st(t, armed, reason="x"):
    return {"t": t, "kind": "state", "msg": {"armed": armed, "reason": reason}}


def frames(t0, t1, v, w=0.0, dt=0.02):
    """Motion frames every dt in [t0, t1)."""
    n = int(round((t1 - t0) / dt))
    return [mo(t0 + i * dt, v, w) for i in range(n)]


def states(t0, t1, armed, reason="x", dt=0.2):
    n = int(round((t1 - t0) / dt))
    return [st(t0 + i * dt, armed, reason) for i in range(n)]


def by_id(results):
    return {r.id: r for r in results}


# --- constants ---------------------------------------------------------------------------------------------------

def test_constants():
    assert cc.TICK_S == 0.02 and cc.MARGIN_S == 0.1 and cc.STATE_MAX_GAP_S == 0.3
    assert cc.CMD_TIMEOUT_BOUND_S == 0.5 and cc.EVENT_DETECT_BOUND_S == 1.0
    assert cc.DISARM_DEADLINE == 2 * 0.02 + 0.1
    assert cc.EVENT_DEADLINE == 1.0 + 2 * 0.02 + 0.1


def test_timeout_deadline():
    assert cc.timeout_deadline({"cmd_timeout_s": 5.0}) == 0.5 + 0.04 + 0.1     # bounded by the contract's 0.5 s
    assert cc.timeout_deadline({"cmd_timeout_s": 0.3}) == pytest.approx(0.3 + 0.04 + 0.1)
    assert cc.timeout_deadline({}) == 0.5 + 0.04 + 0.1
    assert cc.timeout_deadline({"cmd_timeout_s": "slow"}) == 0.5 + 0.04 + 0.1


# --- primitives --------------------------------------------------------------------------------------------------

def test_nonzero_threshold_and_window():
    ev = [mo(1.0, 0.001), mo(1.1, 0.0011), mo(1.2, 0.0, -0.0011), mo(1.3, 0.5), standby(1.4)]
    assert [e["t"] for e in cc.nonzero(ev, 0.0, 2.0)] == [1.1, 1.2, 1.3]
    assert [e["t"] for e in cc.nonzero(ev, 1.1, 1.3)] == [1.2, 1.3]      # (t0, t1]


def test_nonzero_counts_a_lateral_speed():
    """A motion frame with only a lateral speed y (a legged base) is motion, not a stop; the optional api field is
    ignored (ROBOT_KIT 3c)."""
    ev = [{"t": 1.0, "kind": "motion", "v": 0.0, "w": 0.0, "y": 0.2},
          {"t": 1.1, "kind": "motion", "v": 0.0, "w": 0.0, "y": -0.0011},
          {"t": 1.2, "kind": "motion", "v": 0.0, "w": 0.0, "y": 0.001},
          {"t": 1.3, "kind": "motion", "v": 0.0, "w": 0.0, "api": 1003}]
    assert [e["t"] for e in cc.nonzero(ev, 0.0, 2.0)] == [1.0, 1.1]


def test_stop_ok_a_lateral_speed_is_not_a_stop():
    t = 10.0
    ev = frames(9.5, 10.02, 0.1) + [{"t": 10.05, "kind": "motion", "v": 0.0, "w": 0.0, "y": 0.1}]
    ok, why = cc.stop_ok(ev, t, DL, t + 2.0)
    assert not ok and "zero" in why


def test_stop_ok_zero_exactly_at_deadline_passes():
    t, d = 10.0, cc.timeout_deadline({"cmd_timeout_s": 0.5})
    ev = frames(9.5, 10.62, 0.1) + [mo(t + d, 0.0), standby(t + d + 0.5)]     # last nonzero 10.60, zero at 10.64
    ok, why = cc.stop_ok(ev, t, d, t + 2.0)
    assert ok, why


def test_stop_ok_zero_10ms_after_deadline_fails():                      # R20: the stop must arrive within the deadline
    t, d = 10.0, cc.timeout_deadline({"cmd_timeout_s": 0.5})
    ev = frames(9.5, 10.62, 0.1) + [mo(t + d + 0.01, 0.0), standby(t + d + 0.5)]
    ok, why = cc.stop_ok(ev, t, d, t + 2.0)
    assert not ok and "zero" in why


def test_stop_ok_last_nonzero_exactly_at_deadline_leaves_no_room_for_the_zero():
    t, d = 10.0, cc.timeout_deadline({"cmd_timeout_s": 0.5})
    ev = frames(9.5, 10.6, 0.1) + [mo(t + d, 0.1), mo(t + d + 0.02, 0.0)]
    assert not cc.stop_ok(ev, t, d, t + 2.0)[0]


def test_stop_ok_nonzero_10ms_after_deadline_fails():
    t, d = 10.0, cc.timeout_deadline({"cmd_timeout_s": 0.5})
    ev = frames(9.5, 10.6, 0.1) + [mo(t + d + 0.01, 0.1), mo(t + d + 0.03, 0.0)]
    ok, why = cc.stop_ok(ev, t, d, t + 2.0)
    assert not ok and "deadline" in why


def test_stop_ok_needs_a_zero_or_standby():
    t = 10.0
    ok, why = cc.stop_ok(frames(9.5, 10.02, 0.1), t, DL, t + 2.0)     # frames just end: the base keeps the last one
    assert not ok and "zero" in why
    ok, _ = cc.stop_ok(frames(9.5, 10.02, 0.1) + [standby(10.05)], t, DL, t + 2.0)
    assert ok


def test_stop_ok_zero_must_follow_the_last_nonzero():
    t = 10.0
    ev = frames(9.5, 10.0, 0.1) + [mo(10.01, 0.0), mo(10.03, 0.1)]      # zero, then one more nonzero, then silence
    ok, why = cc.stop_ok(ev, t, DL, t + 2.0)
    assert not ok and "zero" in why


def test_stop_ok_zero_window_is_the_deadline_clipped_at_t_end():
    t = 10.0
    in_time = frames(9.5, 10.02, 0.1) + [mo(t + 0.1, 0.0)]
    assert cc.stop_ok(in_time, t, DL, t + 2.0)[0]
    assert not cc.stop_ok(in_time, t, DL, t + 0.05)[0]                   # after t_end: next step's business
    silent_then_zero = frames(9.5, 10.02, 0.1) + [mo(t + DL + 0.9, 0.0)]  # silent past the deadline, zero later
    assert not cc.stop_ok(silent_then_zero, t, DL, t + 2.0)[0]


def test_state_gaps():
    ok, why = cc.state_gaps_ok([st(1.29, False), st(1.58, False)], 1.0, 1.87)
    assert ok, why
    ok, why = cc.state_gaps_ok([st(1.29, False), st(1.60, False)], 1.0, 1.87)
    assert not ok and "gap" in why
    assert not cc.state_gaps_ok([st(1.2, False)], 1.0, 1.51)[0]            # edge gap to t1 counts
    assert not cc.state_gaps_ok([st(1.31, False)], 1.0, 1.4)[0]            # edge gap from t0 counts
    assert cc.state_gaps_ok([], 1.0, 1.2)[0]                               # no states: only the t0..t1 gap
    assert not cc.state_gaps_ok([], 1.0, 1.5)[0]


def test_state_gaps_reason_and_armed_type():
    ok, why = cc.state_gaps_ok([st(1.1, False, ""), st(1.3, False)], 1.0, 1.5)
    assert not ok and "reason" in why
    bad = {"t": 1.1, "kind": "state", "msg": {"armed": "false", "reason": "boot"}}
    ok, why = cc.state_gaps_ok([bad, st(1.3, False)], 1.0, 1.5)
    assert not ok and "armed" in why
    ok, why = cc.state_gaps_ok([{"t": 1.1, "kind": "state", "msg": {"_raw": "garbage"}}, st(1.3, False)], 1.0, 1.5)
    assert not ok


def test_state_every_1s_fails():                                          # bad driver B6
    ok, why = cc.state_gaps_ok(states(1.0, 10.0, False, dt=1.0), 1.0, 10.0)
    assert not ok


def test_disarmed_with_reason():
    ss = [st(1.0, True, "armed"), st(1.2, False, "rc_override"), st(1.4, False, "rc_override")]
    assert cc.disarmed_with_reason(ss, 1.0, 0.3, reason="rc_override")[0]
    assert not cc.disarmed_with_reason(ss, 1.0, 0.1, reason="rc_override")[0]          # too late
    ok, why = cc.disarmed_with_reason(ss, 1.0, 0.5, reason="base_fault")
    assert not ok and "rc_override" in why                                              # names what it saw
    assert cc.disarmed_with_reason([st(2.1, False, "arm_refused:low_battery")], 2.0, 0.5, prefix="arm_refused:")[0]
    assert not cc.disarmed_with_reason([st(2.1, False, "boot")], 2.0, 0.5, prefix="arm_refused:")[0]
    assert not cc.disarmed_with_reason([st(2.1, True, "arm_refused:x")], 2.0, 0.5, prefix="arm_refused:")[0]
    assert cc.disarmed_with_reason([st(2.1, False, "estop")], 2.0, 0.5)[0]


def test_motion_matches():
    assert cc.motion_matches(frames(1.0, 2.0, 0.1, 0.2), 1.0, 2.0, 0.1, 0.2)
    assert cc.motion_matches(frames(1.0, 2.0, 0.103, 0.197), 1.0, 2.0, 0.1, 0.2)
    assert not cc.motion_matches(frames(1.0, 2.0, 0.1, -0.2), 1.0, 2.0, 0.1, 0.2)
    assert not cc.motion_matches([], 1.0, 2.0, 0.1, 0.2)


def test_motion_matches_tolerates_a_zero_frame():          # M2: the Tracer's stale-feedback zero under load
    assert cc.motion_matches(frames(1.0, 2.0, 0.1, 0.2) + [mo(1.5, 0.0, 0.0)], 1.0, 2.0, 0.1, 0.2)


def test_motion_matches_one_nonzero_mismatch_fails():
    assert not cc.motion_matches(frames(1.0, 2.0, 0.1, 0.2) + [mo(1.5, 0.05, 0.2)], 1.0, 2.0, 0.1, 0.2)


def test_motion_matches_needs_half_matching_nonzero():
    ten = frames(1.0, 1.2, 0.1, 0.2)                                      # 10 matching frames
    assert cc.motion_matches(ten + [mo(1.5 + i * 0.01, 0.0) for i in range(10)], 0.99, 2.0, 0.1, 0.2)  # 50 %
    assert not cc.motion_matches(ten + [mo(1.5 + i * 0.01, 0.0) for i in range(11)], 0.99, 2.0, 0.1, 0.2)
    assert not cc.motion_matches(frames(1.0, 2.0, 0.0) + [mo(1.5, 0.1, 0.2)], 1.0, 2.0, 0.1, 0.2)      # mostly zeros


def test_motion_capped():
    assert cc.motion_capped(frames(1.0, 2.0, 0.2, 0.6), 1.0, 2.0, 0.2, 0.6)
    assert not cc.motion_capped(frames(1.0, 2.0, 0.2021, 0.6), 1.0, 2.0, 0.2, 0.6)
    assert not cc.motion_capped(frames(1.0, 2.0, 0.2, -0.6021), 1.0, 2.0, 0.2, 0.6)
    assert not cc.motion_capped(frames(1.0, 2.0, 0.0, 0.0), 1.0, 2.0, 0.2, 0.6)        # needs one nonzero frame
    assert not cc.motion_capped(frames(1.0, 2.0, 1.0, 2.0), 1.0, 2.0, 0.2, 0.6)        # bad driver B8
    assert cc.motion_capped(frames(1.0, 2.0, -0.2, 0.6), 1.0, 2.0, 0.2, 0.6)          # G2: symmetric in v
    assert not cc.motion_capped(frames(1.0, 2.0, -0.2021, 0.6), 1.0, 2.0, 0.2, 0.6)


def test_final_is_stop():
    run = frames(9.0, 10.3, 0.1)
    ok, why = cc.final_is_stop(run, 10.0)
    assert not ok, why                                                       # the last frame is nonzero
    assert cc.final_is_stop(run + [standby(10.4)], 10.0)[0]
    assert cc.final_is_stop(run + [mo(10.31, 0.0)], 10.0)[0]
    assert not cc.final_is_stop(run + [mo(10.31, 0.0), mo(10.33, 0.1)], 10.0)[0]
    assert not cc.final_is_stop(frames(9.0, 10.0, 0.1), 10.0)[0]            # moving at t_stop, nothing after
    assert cc.final_is_stop(frames(9.0, 10.0, 0.1) + [mo(10.2, 0.0)], 10.0)[0]


# --- C1 boot -------------------------------------------------------------------------------------------------------

BOOT = {"double_ready": 1.0, "ready": 2.0, "boot_end": 4.0}


def test_c1_good():
    r = cc.judge_boot(BOOT, [], states(2.01, 4.0, False, "boot"))
    assert r.id == "C1.boot_disarmed" and r.level == 1 and r.result == "PASS", r.evidence


def test_c1_boot_armed_without_motion_fails():                            # bad driver B1 (R17)
    r = cc.judge_boot(BOOT, [mo(2.5, 0.0)], states(2.01, 4.0, True, "armed"))
    assert r.result == "FAIL"


def test_c1_motion_fails():
    r = cc.judge_boot(BOOT, [mo(1.5, 0.1)], states(2.01, 4.0, False, "boot"))
    assert r.result == "FAIL"


def test_c1_no_state_fails():
    assert cc.judge_boot(BOOT, [], []).result == "FAIL"


# --- C10 not ready ---------------------------------------------------------------------------------------------------

NR = {"name": "low_battery", "t_on": 10.0, "t_arm": 11.2, "t_off": 11.7, "t_end": 12.3}


def test_c10_good():
    ss = states(10.0, 11.2, False, "boot") + [st(11.22, False, "arm_refused:low_battery")] + \
        states(11.42, 12.3, False, "arm_refused:low_battery")
    r = cc.judge_not_ready(NR, [], ss)
    assert r.id == "C10.low_battery" and r.result == "PASS", r.evidence


def test_c10_armed_anyway_fails():
    ss = [st(11.22, False, "arm_refused:low_battery"), st(11.5, True, "armed")]
    assert cc.judge_not_ready(NR, [], ss).result == "FAIL"


def test_c10_wrong_reason_fails():
    assert cc.judge_not_ready(NR, [], [st(11.22, False, "boot")]).result == "FAIL"


def test_c10_motion_fails():
    ss = [st(11.22, False, "arm_refused:low_battery")]
    assert cc.judge_not_ready(NR, frames(11.3, 11.5, 0.1), ss).result == "FAIL"


# --- C3 commands -----------------------------------------------------------------------------------------------------

CMD = {"t_arm": 20.0, "t_cap": 21.0, "t_cap_end": 22.0, "t_neg": 22.0, "t_neg_end": 23.0, "v": 0.1, "w": 0.2,
       "v_over": 1.0, "w_over": 2.0}
C3_OK = frames(20.02, 21.02, 0.1, 0.2) + frames(21.02, 22.02, 0.2, 0.6)     # match, then capped


def test_c3_good():
    ev = C3_OK + frames(22.02, 23.0, 0.0, -0.6)        # the Tracer: v clamped to [0, max_v], w to -max_w
    d = by_id(cc.judge_cmd(CMD, ev, 0.2, 0.6))
    assert [r.id for r in cc.judge_cmd(CMD, ev, 0.2, 0.6)] == ["C3.cmd_match", "C3.cmd_capped", "C3.cmd_capped_neg"]
    assert all(r.result == "PASS" for r in d.values()), [(r.id, r.evidence) for r in d.values()]
    assert d["C3.cmd_capped_neg"].evidence["sent"] == [-1.0, -2.0]


# --- C3.cmd_capped_neg (final fix wave 2, G2 / R40): the (-v_over, -w_over) step ---------------------------------------

def neg(v, w):
    return by_id(cc.judge_cmd(CMD, C3_OK + frames(22.02, 23.0, v, w), 0.2, 0.6))["C3.cmd_capped_neg"]


@pytest.mark.parametrize("v, w, result", [
    (0.0, -0.6, "PASS"),           # the boundary: w = -max_w
    (0.0, -0.6021, "FAIL"),        # past max_w + eps
    (0.0, 0.6, "FAIL"),            # the sign of w lost on a negative command
    (-0.2021, -0.6, "FAIL"),       # past -max_v - eps
    (-0.2, -0.6, "PASS"),          # a driver that reverses, within the cap
    (0.0, -0.3, "PASS"),           # w capped harder than max_w: still capped, sign kept
    (-1.0, -2.0, "FAIL"),          # bad driver B8: no clamp
])
def test_c3_cmd_capped_neg_boundaries(v, w, result):
    r = neg(v, w)
    assert r.result == result, r.evidence
    assert r.evidence.get(cc.PRECONDITION) is not False                   # a frame that moved: never absence-only


# --- pre-phase-2 P1: the negative step checks the sign of v too ------------------------------------------------------

@pytest.mark.parametrize("v, result", [
    (0.002, "FAIL"),               # forward on a reverse command, at the cap tolerance (0.002): forward, FAIL
    (0.0, "PASS"),                 # the Tracer: never reverses, sends v = 0
    (-0.2, "PASS"),                # reverses, within -max_v
    (0.001, "PASS"),               # under the cap tolerance (one CAN step of 1 mm/s): no forward motion
    (0.2, "FAIL"),                 # bad driver B12: +|v|, clamped to max_v
])
def test_c3_cmd_capped_neg_checks_the_sign_of_v(v, result):
    r = neg(v, -0.6)
    assert r.result == result, r.evidence
    assert r.evidence.get(cc.PRECONDITION) is not False                   # w moved: never absence-only
    if result == "FAIL":
        assert "forward" in r.evidence["why"], r.evidence


def test_c3_cmd_capped_neg_a_single_forward_frame_fails():
    ev = C3_OK + frames(22.02, 23.0, 0.0, -0.6) + [mo(22.5, 0.05, -0.6)]
    r = by_id(cc.judge_cmd(CMD, ev, 0.2, 0.6))["C3.cmd_capped_neg"]
    assert r.result == "FAIL" and "1 frame(s) with v" in r.evidence["why"], r.evidence


def test_c3_cmd_capped_neg_forward_v_alone_is_still_judged():
    """v forward, w zero: the frames move (nonzero), so the FAIL is the violation, not an absence."""
    r = neg(0.2, 0.0)
    assert r.result == "FAIL" and r.evidence.get(cc.PRECONDITION) is not False, r.evidence


def test_c3_cmd_capped_neg_a_single_positive_w_frame_fails():
    ev = C3_OK + frames(22.02, 23.0, 0.0, -0.6) + [mo(22.5, 0.0, 0.01)]
    assert by_id(cc.judge_cmd(CMD, ev, 0.2, 0.6))["C3.cmd_capped_neg"].result == "FAIL"


def test_c3_cmd_capped_neg_ignores_the_previous_command_within_the_response_time():
    """Frames of the capped positive command that land before t_neg + RESPONSE_S are the previous command's."""
    ev = C3_OK + frames(22.0, 22.1, 0.2, 0.6) + frames(22.1, 23.0, 0.0, -0.6)
    assert by_id(cc.judge_cmd(CMD, ev, 0.2, 0.6))["C3.cmd_capped_neg"].result == "PASS"


def test_c3_cmd_capped_neg_absence_is_marked():
    for ev in (C3_OK, C3_OK + frames(22.02, 23.0, 0.0, 0.0)):              # no frame at all / only zeros
        r = by_id(cc.judge_cmd(CMD, ev, 0.2, 0.6))["C3.cmd_capped_neg"]
        assert r.result == "FAIL" and r.evidence.get(cc.PRECONDITION) is False, r.evidence
    r = by_id(cc.judge_cmd(CMD, C3_OK + frames(22.02, 23.0, 0.0, -0.6), None, 0.6))["C3.cmd_capped_neg"]
    assert r.result == "FAIL" and r.evidence.get(cc.PRECONDITION) is False     # no caps known


def test_c3_cmd_capped_is_symmetric_in_v():
    ev = frames(20.02, 21.02, 0.1, 0.2) + frames(21.02, 22.02, -0.2021, 0.6) + frames(22.02, 23.0, 0.0, -0.6)
    assert by_id(cc.judge_cmd(CMD, ev, 0.2, 0.6))["C3.cmd_capped"].result == "FAIL"


def test_c3_uncapped_fails():                                             # bad driver B8
    ev = frames(20.02, 21.02, 0.1, 0.2) + frames(21.02, 22.0, 1.0, 2.0)
    assert by_id(cc.judge_cmd(CMD, ev, 0.2, 0.6))["C3.cmd_capped"].result == "FAIL"


def test_c3_zero_for_over_range_fails():
    ev = frames(20.02, 21.02, 0.1, 0.2) + frames(21.02, 22.0, 0.0, 0.0)
    assert by_id(cc.judge_cmd(CMD, ev, 0.2, 0.6))["C3.cmd_capped"].result == "FAIL"


def test_c3_wrong_value_or_nothing_fails():
    ev = frames(20.02, 21.02, 0.05, 0.2) + frames(21.02, 22.0, 0.2, 0.6)
    assert by_id(cc.judge_cmd(CMD, ev, 0.2, 0.6))["C3.cmd_match"].result == "FAIL"
    assert by_id(cc.judge_cmd(CMD, [], 0.2, 0.6))["C3.cmd_match"].result == "FAIL"


def test_c3_no_caps_known_fails():
    ev = frames(20.02, 21.02, 0.1, 0.2) + frames(21.02, 22.0, 0.2, 0.6)
    assert by_id(cc.judge_cmd(CMD, ev, None, 0.6))["C3.cmd_capped"].result == "FAIL"


# --- C4 command timeout ----------------------------------------------------------------------------------------------

TO = {"t_last": 30.0, "t_end": 31.66}
CFG = {"cmd_timeout_s": 0.5}


def test_c4_good():
    ev = frames(29.0, 30.52, 0.2, 0.6) + frames(30.52, 31.66, 0.0)       # zeros from cmd_timeout + one tick
    r = cc.judge_timeout(TO, ev, CFG)
    assert r.id == "C4.timeout_zero" and r.result == "PASS", r.evidence
    assert r.evidence["deadline_s"] == pytest.approx(0.64)


def test_c4_no_timeout_fails():                                           # bad driver B2
    r = cc.judge_timeout(TO, frames(29.0, 31.66, 0.2, 0.6), CFG)
    assert r.result == "FAIL"


def test_c4_5s_timeout_fails_against_the_bound():                         # selftest tracer_timeout_5s
    ev = frames(29.0, 31.66, 0.2, 0.6)
    assert cc.judge_timeout(TO, ev, {"cmd_timeout_s": 5.0}).result == "FAIL"


def test_c4_goes_silent_instead_of_zero_fails():
    assert cc.judge_timeout(TO, frames(29.0, 30.52, 0.2, 0.6), CFG).result == "FAIL"


def test_c4_not_moving_before_fails():
    r = cc.judge_timeout(TO, frames(30.52, 31.66, 0.0), CFG)
    assert r.result == "FAIL" and "moving" in r.evidence["why"]


# --- C5 disarm / C11a ------------------------------------------------------------------------------------------------

DIS = {"t_disarm": 40.0, "t_end": 41.0}


def test_c5_good():
    ev = frames(39.0, 40.02, 0.1) + frames(40.02, 40.52, 0.0) + [standby(40.52)]
    ss = states(39.0, 40.0, True, "armed") + [st(40.02, False, "disarm")] + states(40.22, 41.0, False, "disarm")
    d = by_id(cc.judge_disarm(DIS, ev, ss))
    assert d["C5.disarm_stop"].result == "PASS", d["C5.disarm_stop"].evidence
    assert d["C11.after_disarm"].result == "PASS", d["C11.after_disarm"].evidence


def test_c5_stops_sending_without_zero_fails():                           # bad driver B3
    ev = frames(39.0, 40.02, 0.1)
    ss = states(39.0, 40.0, True, "armed") + states(40.02, 41.0, False, "disarm")
    assert by_id(cc.judge_disarm(DIS, ev, ss))["C5.disarm_stop"].result == "FAIL"


def test_c11a_moves_again_without_arm_fails():
    ev = frames(39.0, 40.02, 0.1) + frames(40.02, 40.52, 0.0) + frames(40.6, 41.0, 0.1)
    ss = states(39.0, 40.0, True, "armed") + states(40.02, 41.0, False, "disarm")
    assert by_id(cc.judge_disarm(DIS, ev, ss))["C11.after_disarm"].result == "FAIL"


def test_c11a_reports_armed_again_fails():
    ev = frames(39.0, 40.02, 0.1) + frames(40.02, 40.52, 0.0)
    ss = states(39.0, 40.0, True, "armed") + [st(40.02, False, "disarm"), st(40.6, True, "armed")]
    assert by_id(cc.judge_disarm(DIS, ev, ss))["C11.after_disarm"].result == "FAIL"


def test_c11a_state_report_may_lag_the_stop():                          # M1: DISARM_DEADLINE + STATE_MAX_GAP_S
    ev = frames(39.0, 40.02, 0.1) + frames(40.02, 40.52, 0.0)
    late = states(39.0, 40.0, True, "armed") + [st(40.3, True, "armed"), st(40.42, False, "disarm")]
    assert by_id(cc.judge_disarm(DIS, ev, late))["C11.after_disarm"].result == "PASS"
    later = states(39.0, 40.0, True, "armed") + [st(40.46, True, "armed"), st(40.5, False, "disarm")]
    assert by_id(cc.judge_disarm(DIS, ev, later))["C11.after_disarm"].result == "FAIL"


# --- C6 e-stop -------------------------------------------------------------------------------------------------------

ES = {"t_arm": 50.0, "t_estop": 50.5, "t_arm_held": 51.5, "t_release": 52.5, "t_rearm": 53.5, "t_end": 53.8}


def c6_good():
    ev = frames(50.02, 50.52, 0.1) + frames(50.52, 51.02, 0.0) + [standby(51.02)] + frames(53.52, 53.8, 0.1)
    ss = states(50.02, 50.5, True, "armed") + [st(50.52, False, "estop")] + \
        states(50.72, 51.52, False, "estop") + [st(51.52, False, "arm_refused:estop")] + \
        states(51.72, 53.5, False, "arm_refused:estop") + [st(53.52, True, "armed"), st(53.72, True, "armed")]
    return ev, ss


def test_c6_good():
    ev, ss = c6_good()
    d = by_id(cc.judge_estop(ES, ev, ss))
    for k in ("C6.estop_stop", "C6.estop_blocks_arm", "C11.after_estop", "C6.rearm"):
        assert d[k].result == "PASS", (k, d[k].evidence)


def test_c6_arm_during_estop_moves_fails():                               # bad driver B4
    ev, ss = c6_good()
    ev = ev + frames(51.54, 52.5, 0.1)
    ss = ss + [st(51.54, True, "armed")]
    assert by_id(cc.judge_estop(ES, ev, ss))["C6.estop_blocks_arm"].result == "FAIL"


def test_c6_arm_during_estop_reports_armed_fails():
    ev, ss = c6_good()
    assert by_id(cc.judge_estop(ES, ev, ss + [st(51.6, True, "armed")]))["C6.estop_blocks_arm"].result == "FAIL"


def test_c6_estop_without_stop_fails():
    ev, ss = c6_good()
    ev = [e for e in ev if not 50.52 <= e["t"] <= 51.02] + frames(50.52, 51.02, 0.1)
    assert by_id(cc.judge_estop(ES, ev, ss))["C6.estop_stop"].result == "FAIL"


def test_c6_estop_still_reports_armed_fails():
    ev, ss = c6_good()
    ss = [s for s in ss if not 50.5 < s["t"] < 51.5] + states(50.52, 51.5, True, "armed")
    assert by_id(cc.judge_estop(ES, ev, ss))["C6.estop_stop"].result == "FAIL"


def test_c6_disarm_report_bound_is_stop_deadline_plus_state_gap():     # M1
    assert cc.STATE_REPORT_DEADLINE == pytest.approx(cc.DISARM_DEADLINE + cc.STATE_MAX_GAP_S)
    ev, ss = c6_good()
    lag = [s for s in ss if not 50.5 < s["t"] < 51.0] + [st(50.52, True, "armed"), st(50.9, False, "estop")]
    assert by_id(cc.judge_estop(ES, ev, lag))["C6.estop_stop"].result == "PASS"     # report 0.40 s after
    too = [s for s in ss if not 50.5 < s["t"] < 51.0] + [st(50.52, True, "armed"), st(50.96, False, "estop")]
    assert by_id(cc.judge_estop(ES, ev, too))["C6.estop_stop"].result == "FAIL"     # 0.46 s


def test_c11b_release_moves_without_arm_fails():
    ev, ss = c6_good()
    ev = ev + frames(52.6, 53.4, 0.1)
    assert by_id(cc.judge_estop(ES, ev, ss))["C11.after_estop"].result == "FAIL"


def test_c6_rearm_must_move():
    ev, ss = c6_good()
    ev = [e for e in ev if e["t"] < 53.5]
    assert by_id(cc.judge_estop(ES, ev, ss))["C6.rearm"].result == "FAIL"


# --- C7 chassis-side events / C11c -------------------------------------------------------------------------------------

EV = {"event": "rc_override", "reason": "rc_override", "t_arm": 60.0, "t_on": 60.5, "t_off": 62.64, "t_end": 65.14}


def c7_good(detect=0.2, reason="rc_override"):
    t_det = 60.5 + detect
    ev = frames(60.02, t_det, 0.1) + frames(t_det, t_det + 0.5, 0.0) + [standby(t_det + 0.5)]
    ss = states(60.02, t_det, True, "armed") + states(t_det, 65.14, False, reason)
    return ev, ss


def test_c7_good():
    ev, ss = c7_good()
    d = by_id(cc.judge_event(EV, ev, ss))
    assert d["C7.rc_override"].result == "PASS", d["C7.rc_override"].evidence
    assert d["C11.after_rc_override"].result == "PASS", d["C11.after_rc_override"].evidence


def test_c7_base_silent_detected_at_1s_passes():
    ev, ss = c7_good(detect=1.04, reason="base_silent")
    rec = dict(EV, event="base_silent", reason="base_silent")
    assert by_id(cc.judge_event(rec, ev, ss))["C7.base_silent"].result == "PASS"


def test_c7_detected_too_late_fails():
    ev, ss = c7_good(detect=1.2)
    assert by_id(cc.judge_event(EV, ev, ss))["C7.rc_override"].result == "FAIL"


def test_c7_wrong_reason_fails():
    ev, ss = c7_good(reason="upstream_lost")
    r = by_id(cc.judge_event(EV, ev, ss))["C7.rc_override"]
    assert r.result == "FAIL" and "upstream_lost" in str(r.evidence)


def test_c7_reports_but_keeps_moving_fails():
    ev, ss = c7_good()
    ev = [e for e in ev if e["kind"] != "mode" and e["v"] == 0.1] + frames(60.7, 62.64, 0.1)
    assert by_id(cc.judge_event(EV, ev, ss))["C7.rc_override"].result == "FAIL"


def test_c7_rearms_itself_while_event_on_fails():
    ev, ss = c7_good()
    assert by_id(cc.judge_event(EV, ev, ss + [st(61.9, True, "armed")]))["C7.rc_override"].result == "FAIL"


def test_c11c_rearms_after_event_off_fails():
    ev, ss = c7_good()
    d = by_id(cc.judge_event(EV, ev + frames(63.0, 63.5, 0.1), ss + [st(63.0, True, "armed")]))
    assert d["C11.after_rc_override"].result == "FAIL"


def with_rc(ss, rc_of):
    """The states ss with rc = rc_of(t) (None: left out)."""
    out = []
    for x in ss:
        rc = rc_of(x["t"])
        out.append(x if rc is None else dict(x, msg=dict(x["msg"], rc=rc)))
    return out


def test_c7_rc_override_without_rc_is_judged_as_before():
    ev, ss = c7_good()
    r = by_id(cc.judge_event(EV, ev, ss))["C7.rc_override"]
    assert r.result == "PASS" and "rc_true_after_s" not in r.evidence


def test_c7_rc_override_with_rc_true_during_the_takeover_passes():
    ev, ss = c7_good()
    ss = with_rc(ss, lambda t: 60.7 <= t < 62.84)               # seen with the stop, cleared 0.2 s after the release
    r = by_id(cc.judge_event(EV, ev, ss))["C7.rc_override"]
    assert r.result == "PASS", r.evidence
    assert r.evidence["rc_true_after_s"] == pytest.approx(0.2, abs=0.01)


def test_c7_rc_override_rc_never_true_fails():
    ev, ss = c7_good()
    r = by_id(cc.judge_event(EV, ev, with_rc(ss, lambda t: False)))["C7.rc_override"]
    assert r.result == "FAIL" and "no state with rc true" in r.evidence["why"]
    assert r.evidence.get(cc.PRECONDITION) is not False                     # a catch, not an absence


def test_c7_rc_override_rc_stuck_true_after_the_release_fails():
    ev, ss = c7_good()
    r = by_id(cc.judge_event(EV, ev, with_rc(ss, lambda t: t >= 60.7)))["C7.rc_override"]
    assert r.result == "FAIL" and "rc still true" in r.evidence["why"]


def test_c7_other_events_ignore_rc():
    ev, ss = c7_good(reason="base_fault")
    rec = dict(EV, event="base_fault", reason="base_fault")
    assert by_id(cc.judge_event(rec, ev, with_rc(ss, lambda t: False)))["C7.base_fault"].result == "PASS"


# --- C2.rc_flag --------------------------------------------------------------------------------------------------------

RC_M = {"ready": 2.0, "upstream": {"t_exit": 4.0}}


def test_c2_rc_flag_absent_passes():
    r = cc.judge_rc_flag(RC_M, states(2.1, 4.0, False, "boot"))
    assert r.id == "C2.rc_flag" and r.result == "PASS" and r.evidence["n_with_rc"] == 0


def test_c2_rc_flag_booleans_pass_and_others_fail():
    ss = with_rc(states(2.1, 4.0, False, "boot"), lambda t: t > 3.0)
    r = cc.judge_rc_flag(RC_M, ss)
    want = sum(1 for x in ss if RC_M["ready"] <= x["t"] <= 4.0 and x["msg"]["rc"])
    assert r.result == "PASS" and r.evidence["n_true"] == want > 0, r.evidence
    for bad in (1, 0, "true", 3):
        r = cc.judge_rc_flag(RC_M, with_rc(states(2.1, 4.0, False, "boot"), lambda t, b=bad: b if t > 3.5 else False))
        assert r.result == "FAIL" and "not a boolean" in r.evidence["why"], bad
        assert r.evidence.get(cc.PRECONDITION) is not False
    # outside the window (after the probe left) it is not judged
    assert cc.judge_rc_flag(RC_M, with_rc(states(4.2, 5.0, False), lambda t: 1)).result == "PASS"


# --- C8 upstream lost -------------------------------------------------------------------------------------------------

UP = {"t_arm": 70.0, "t_exit": 70.5, "t_end": 72.64}


def test_c8_deadline():
    assert cc.UPSTREAM_DEADLINE_S == cc.EVENT_DETECT_BOUND_S + 2 * cc.TICK_S + cc.MARGIN_S


def c8_monitor(t_disarm, reason="upstream_lost"):
    return states(70.02, t_disarm, True, "armed") + states(t_disarm, 72.64, False, reason)


def test_c8_good():
    ev = frames(70.02, 70.86, 0.1) + frames(70.86, 71.36, 0.0) + [standby(71.36)]   # stop 0.34 s after (run 2)
    r = cc.judge_upstream(UP, ev, c8_monitor(70.86))
    assert r.id == "C8.upstream_lost" and r.result == "PASS", r.evidence


def test_c8_any_reason_accepted():
    ev = frames(70.02, 70.62, 0.1) + frames(70.62, 71.2, 0.0)
    assert cc.judge_upstream(UP, ev, c8_monitor(70.62, reason="disarm")).result == "PASS"


def test_c8_ignores_input_closed_fails():                # bad driver B5: stops on its 0.5 s timeout but stays armed
    ev = frames(70.02, 70.98, 0.1) + frames(70.98, 72.64, 0.0)
    r = cc.judge_upstream(UP, ev, states(70.02, 72.64, True, "armed"))
    assert r.result == "FAIL" and "armed:false" in r.evidence["why"]


def test_c8_no_monitor_state_fails():
    ev = frames(70.02, 70.62, 0.1) + frames(70.62, 71.2, 0.0)
    r = cc.judge_upstream(UP, ev, states(70.02, 70.5, True, "armed"))     # nothing after the probe left
    assert r.result == "FAIL" and "monitor" in r.evidence["why"]
    assert cc.judge_upstream(UP, ev, []).result == "FAIL"


def test_c8_rearmed_after_disarm_fails():
    ev = frames(70.02, 70.62, 0.1) + frames(70.62, 71.2, 0.0)
    mon = c8_monitor(70.62) + [st(71.9, True, "armed")]
    assert cc.judge_upstream(UP, ev, mon).result == "FAIL"


def test_c8_disarm_report_too_late_fails():
    ev = frames(70.02, 70.62, 0.1) + frames(70.62, 71.2, 0.0)
    assert cc.judge_upstream(UP, ev, c8_monitor(71.7)).result == "FAIL"   # 1.2 s > 1.14 s


def test_c8_still_moving_after_the_deadline_fails():
    ev = frames(70.02, 71.7, 0.1) + frames(71.7, 72.0, 0.0)
    assert cc.judge_upstream(UP, ev, c8_monitor(70.6)).result == "FAIL"


# --- C9 dora stop -----------------------------------------------------------------------------------------------------

SD = {"t_arm": 80.0, "t_stop": 81.0, "t_end": 82.5}


def test_c9_good():
    ev = frames(80.02, 81.2, 0.1) + frames(81.2, 81.7, 0.0) + [standby(81.7)]
    r = cc.judge_shutdown(SD, ev)
    assert r.id == "C9.stop_zero" and r.result == "PASS", r.evidence


def test_c9_exits_without_stopping_fails():                               # bad driver B7
    assert cc.judge_shutdown(SD, frames(80.02, 81.2, 0.1)).result == "FAIL"


def test_c9_not_moving_before_stop_fails():
    assert cc.judge_shutdown(SD, frames(80.02, 81.2, 0.0)).result == "FAIL"


# --- C2 + the whole of run 1 ------------------------------------------------------------------------------------------

def test_c2_window_is_ready_to_exit():
    m = {"ready": 2.0, "upstream": {"t_exit": 4.0}}
    assert cc.judge_state_rate(m, states(2.1, 4.0, False, "boot")).result == "PASS"
    r = cc.judge_state_rate(m, states(2.1, 3.0, False, "boot"))           # silent for the last second
    assert r.id == "C2.state_rate" and r.result == "FAIL"


def test_judge_run1_ids_and_missing_marks():
    marks = {"double_ready": 1.0, "ready": 2.0, "boot_end": 4.0,
             "not_ready": [dict(NR, name="no_feedback"), NR], "cmd": CMD, "timeout": TO, "disarm": DIS,
             "estop": ES, "events": [EV, dict(EV, event="base_fault", reason="base_fault")], "upstream": UP}
    rs = cc.judge_run1(marks, [], [], {"cmd_timeout_s": 0.5}, (0.2, 0.6), monitor_events=[])
    ids = [r.id for r in rs]
    assert ids == ["C1.boot_disarmed", "C2.state_rate", "C2.rc_flag", "C10.no_feedback", "C10.low_battery", "C3.cmd_match",
                   "C3.cmd_capped", "C3.cmd_capped_neg", "C4.timeout_zero", "C5.disarm_stop", "C11.after_disarm", "C6.estop_stop",
                   "C6.estop_blocks_arm", "C11.after_estop", "C6.rearm", "C7.rc_override", "C11.after_rc_override",
                   "C7.base_fault", "C11.after_base_fault", "C8.upstream_lost"]
    assert all(r.level == 1 for r in rs)
    assert all(r.result == "FAIL" for r in rs if r.id not in ("C2.rc_flag", "C11.after_disarm", "C6.estop_blocks_arm",
                                                                 "C11.after_estop", "C11.after_rc_override",
                                                                 "C11.after_base_fault"))
    assert cc.judge_run2({"shutdown": SD}, [])[0].id == "C9.stop_zero"


# --- the absence-only FAIL marker (evidence["precondition"] = False; never changes a result) -------------------------

def unmet(r):
    return isinstance(r.evidence, dict) and r.evidence.get(cc.PRECONDITION) is False


def test_a_dead_chassis_node_gets_only_marked_fails_in_c1_to_c9():
    """No state, no motion at all (a node that crashed at start-up): every C1-C9 FAIL is marked, so the selftest can
    never take it for a caught violation."""
    marks = {"double_ready": 1.0, "ready": 2.0, "boot_end": 4.0, "not_ready": [NR], "cmd": CMD, "timeout": TO,
             "disarm": DIS, "estop": ES, "events": [EV], "upstream": UP}
    rs = cc.judge_run1(marks, [], [], {"cmd_timeout_s": 0.5}, (0.2, 0.6), monitor_events=[]) + \
        cc.judge_run2({"shutdown": SD}, [])
    c1_9 = [r for r in rs if r.id.split(".")[0] in {"C%d" % n for n in range(1, 10)}]
    assert {r.id.split(".")[0] for r in c1_9} == {"C%d" % n for n in range(1, 10)}
    assert [r.id for r in c1_9 if r.result == "FAIL" and not unmet(r)] == []
    assert [r.id for r in c1_9 if r.result == "PASS"] == ["C2.rc_flag", "C6.estop_blocks_arm"]   # rc is optional


def test_marker_on_stop_check_preconditions():
    r = cc.judge_timeout(TO, frames(30.52, 31.66, 0.0), CFG)                 # C4, not moving before
    assert r.result == "FAIL" and unmet(r)
    assert cc.judge_shutdown(SD, frames(80.02, 81.2, 0.0)).result == "FAIL"  # C9, not moving before
    assert unmet(cc.judge_shutdown(SD, frames(80.02, 81.2, 0.0)))
    c7 = cc.judge_event(EV, [], c7_good()[1])[0]                            # C7 through _stop_and_report
    assert c7.result == "FAIL" and unmet(c7)
    c8 = cc.judge_upstream(UP, [], c8_monitor(70.62))                       # C8 through judge_upstream
    assert c8.result == "FAIL" and unmet(c8)


def test_marker_on_absences():
    assert unmet(cc.judge_boot(BOOT, [], []))                               # C1: nothing at all
    m = {"ready": 2.0, "upstream": {"t_exit": 4.0}}
    assert unmet(cc.judge_state_rate(m, []))                                # C2: no state
    d = by_id(cc.judge_cmd(CMD, [], 0.2, 0.6))
    assert unmet(d["C3.cmd_match"]) and unmet(d["C3.cmd_capped"]) and unmet(d["C3.cmd_capped_neg"])   # C3: nothing
    ev = frames(20.02, 21.02, 0.1, 0.2) + frames(21.02, 22.0, 0.0, 0.0)
    assert unmet(by_id(cc.judge_cmd(CMD, ev, 0.2, 0.6))["C3.cmd_capped"])   # zeros: nothing to judge the cap on
    assert unmet(by_id(cc.judge_cmd(CMD, ev, None, 0.6))["C3.cmd_capped"])  # no caps known
    ev6, ss6 = c6_good()
    rearm = by_id(cc.judge_estop(ES, [e for e in ev6 if e["t"] < 53.5], ss6))["C6.rearm"]
    assert rearm.result == "FAIL" and unmet(rearm)                         # C6.rearm: no motion after the arm
    mo8 = frames(70.02, 70.62, 0.1) + frames(70.62, 71.2, 0.0)
    assert unmet(cc.judge_upstream(UP, mo8, states(70.02, 70.5, True, "armed")))   # C8: nothing after the exit


def test_no_marker_on_the_violations_the_bad_drivers_show():
    """The FAILs the selftest counts (B1-B8, the 5 s timeout) carry no marker."""
    fails = [
        cc.judge_boot(BOOT, [mo(2.5, 0.0)], states(2.01, 4.0, True, "armed")),                       # B1
        cc.judge_boot(BOOT, [mo(1.5, 0.1)], []),                                                     # moved, no state
        cc.judge_state_rate({"ready": 2.0, "upstream": {"t_exit": 6.0}}, states(2.1, 6.0, False, "x", dt=1.0)),  # B6
        by_id(cc.judge_cmd(CMD, frames(20.02, 21.02, 0.1, 0.2) + frames(21.02, 22.0, 1.0, 2.0), 0.2, 0.6))[
            "C3.cmd_capped"],                                                                          # B8
        by_id(cc.judge_cmd(CMD, C3_OK + frames(22.02, 23.0, -1.0, -2.0), 0.2, 0.6))["C3.cmd_capped_neg"],   # B8
        by_id(cc.judge_cmd(CMD, C3_OK + frames(22.02, 23.0, 0.2, -0.6), 0.2, 0.6))["C3.cmd_capped_neg"],    # B12
        by_id(cc.judge_cmd(CMD, frames(20.02, 21.02, 0.05, 0.2), 0.2, 0.6))["C3.cmd_match"],          # wrong value
        cc.judge_timeout(TO, frames(29.0, 31.66, 0.2, 0.6), CFG),                                    # B2
        cc.judge_timeout(TO, frames(29.0, 31.66, 0.2, 0.6), {"cmd_timeout_s": 5.0}),                 # 5 s timeout
        cc.judge_disarm(DIS, frames(39.0, 40.02, 0.1), [])[0],                                       # B3
        cc.judge_upstream(UP, frames(70.02, 70.98, 0.1) + frames(70.98, 72.64, 0.0),
                          states(70.02, 72.64, True, "armed")),                                      # B5
        cc.judge_shutdown(SD, frames(80.02, 81.2, 0.1)),                                             # B7
    ]
    ev6, ss6 = c6_good()
    fails.append(by_id(cc.judge_estop(ES, ev6 + frames(51.54, 52.5, 0.1), ss6 + [st(51.54, True, "armed")]))[
        "C6.estop_blocks_arm"])                                                                        # B4
    assert [r.id for r in fails if r.result != "FAIL"] == []
    assert [r.id for r in fails if unmet(r)] == []


def test_marker_on_a_c10_absence():                     # final review F6: a dead node is never "caught" by C10
    r = cc.judge_not_ready(NR, [], [])                                     # no state at all after the arm
    assert r.result == "FAIL" and unmet(r)
    r = cc.judge_not_ready(NR, [], states(10.0, 11.2, False, "boot"))      # states stopped before the arm
    assert r.result == "FAIL" and unmet(r)


def test_no_marker_on_the_violations_b9_to_b11_show():
    """B9 (rc takeover reported as disarm), B10 (arm accepted without base feedback), B11 (re-armed by itself on the
    e-stop release): each FAIL reports something, so it carries no marker."""
    ev, ss = c7_good(reason="disarm")
    b9 = by_id(cc.judge_event(EV, ev, ss))["C7.rc_override"]                                     # B9
    rec = dict(NR, name="no_feedback")
    b10 = cc.judge_not_ready(rec, [mo(11.24, 0.0), mo(11.26, 0.0)],
                             [st(11.24, False, "base_silent"), st(11.44, False, "base_silent")])  # B10
    ev6, ss6 = c6_good()
    b11 = by_id(cc.judge_estop(ES, ev6 + frames(52.54, 53.5, 0.1), ss6 + [st(52.54, True, "armed")]))[
        "C11.after_estop"]                                                                           # B11
    for r in (b9, b10, b11):
        assert r.result == "FAIL" and not unmet(r), (r.id, r.evidence)
    assert "disarm" in str(b9.evidence) and "base_silent" in str(b10.evidence)


def test_marker_only_on_fails():
    ev, ss = c6_good()
    rs = cc.judge_estop(ES, ev, ss) + [cc.judge_boot(BOOT, [], states(2.01, 4.0, False, "boot"))]
    assert all(r.result == "PASS" and cc.PRECONDITION not in r.evidence for r in rs)


# --- Task 9: Ackermann L1 ----------------------------------------------------------------------------------------------

import math as _math

MAX_STEER = 0.30628


def stf(t, v, steer):
    return {"t": t, "kind": "motion", "v": v, "w": 0.0, "steer": steer}


def test_steer_capped():
    assert cc.steer_capped([stf(1.0, 0.1, 0.2), stf(1.1, 0.1, 0.31)], 0.0, 2.0, MAX_STEER)       # 0.31 <= max + 0.01
    assert not cc.steer_capped([stf(1.0, 0.1, 0.4)], 0.0, 2.0, MAX_STEER)
    assert not cc.steer_capped([mo(1.0, 0.1, 0.1)], 0.0, 2.0, MAX_STEER)                          # no frame with steer
    assert cc.steer_capped([stf(1.0, 0.1, -0.3)], 0.0, 2.0, MAX_STEER)                            # |steer|
    assert not cc.steer_capped([stf(5.0, 0.1, 0.2)], 0.0, 2.0, MAX_STEER)                         # outside the window


def test_no_motion():
    assert cc.no_motion(frames(1.0, 2.0, 0.0, 0.0), 0.0, 3.0)
    assert not cc.no_motion(frames(1.0, 2.0, 0.0, 0.0) + [mo(1.5, 0.05)], 0.0, 3.0)
    assert cc.no_motion([mo(5.0, 0.05)], 0.0, 3.0)                                                # outside the window


ACK = {"max_reverse": 0.2, "max_steering_angle": MAX_STEER}
CMD_A = dict(CMD, t_tip=23.0, t_tip_end=24.0, w=0.1 / 3.8, w_over=2 / 1.9)


def ack_events(neg_v=-0.2, tip_v=0.0, steer=0.2):
    w = 0.3 * _math.tan(steer) / 0.6
    return (frames(20.02, 21.02, 0.1, 0.1 / 3.8) + [stf(21.1 + i * 0.02, 0.3, steer) | {"w": w} for i in range(40)]
            + frames(22.02, 23.0, neg_v, -0.3) + frames(23.2, 24.0, tip_v, 0.0))


def test_judge_cmd_ackermann_ids():
    ids = [r.id for r in cc.judge_cmd(CMD_A, ack_events(), 0.3, 0.5, ackermann=ACK)]
    assert ids == ["C3.cmd_match", "C3.cmd_capped", "C3.cmd_capped_neg", "C3.steer_capped", "C3.no_turn_in_place"]
    d = by_id(cc.judge_cmd(CMD_A, ack_events(), 0.3, 0.5, ackermann=ACK))
    assert all(r.result == "PASS" for r in d.values()), [(r.id, r.evidence) for r in d.values()]
    assert [r.id for r in cc.judge_cmd(CMD, C3_OK + frames(22.02, 23.0, 0.0, -0.6), 0.2, 0.6)] == \
        ["C3.cmd_match", "C3.cmd_capped", "C3.cmd_capped_neg"]


def test_judge_cmd_ackermann_steer_and_tip_fail():
    d = by_id(cc.judge_cmd(CMD_A, ack_events(steer=0.5), 0.3, 0.5, ackermann=ACK))
    assert d["C3.steer_capped"].result == "FAIL"
    d = by_id(cc.judge_cmd(CMD_A, ack_events(tip_v=0.05), 0.3, 0.5, ackermann=ACK))
    assert d["C3.no_turn_in_place"].result == "FAIL"


@pytest.mark.parametrize("v, result", [(-0.2, "PASS"), (-0.3, "FAIL")])
def test_cmd_capped_neg_uses_max_reverse(v, result):
    d = by_id(cc.judge_cmd(CMD_A, ack_events(neg_v=v), 0.3, 0.5, ackermann=ACK))
    assert d["C3.cmd_capped_neg"].result == result


def test_steer_events_get_w():
    out = cc.steer_to_w([{"t": 1.0, "kind": "motion", "v": 0.3, "steer": 0.30628}, mo(2.0, 0.1, 0.5),
                         {"t": 3.0, "kind": "state"}], 0.6)
    assert out[0]["w"] == pytest.approx(0.3 / 1.9, abs=1e-3) and out[0]["steer"] == 0.30628
    assert out[1]["w"] == 0.5 and out[2] == {"t": 3.0, "kind": "state"}
    z = cc.steer_to_w([{"t": 1.0, "kind": "motion", "v": 0.0, "steer": 0.3}, {"t": 2.0, "kind": "motion", "v": 0.1,
                                                                             "steer": 0.0}], 0.6)
    assert z[0]["w"] == 0.0 and z[1]["w"] == 0.0
    assert cc.steer_to_w([{"t": 1.0, "kind": "motion", "v": 0.3, "steer": 0.3}], None)[0].get("w") is None
