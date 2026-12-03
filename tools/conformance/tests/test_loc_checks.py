"""Pure localization judgements shared by L2 (S.loc_*) and L1-loc (loc.*): conflib/loc_checks.py (nav modules P2)."""
import math

import pytest

from conflib.loc_checks import judge_loc_accuracy, judge_loc_in_loop, pose_errors

TRUTH = [(0.0, 0.0, 0.0, 0.0), (1.0, 1.0, 0.0, 0.0)]


def test_pose_errors_interpolate_the_truth():
    e = pose_errors([(0.5, 0.55, 0.0, 0.0), (1.5, 9.0, 9.0, 0.0), (-0.1, 0.0, 0.0, 0.0)], TRUTH)
    assert len(e) == 1                                   # outside the truth's time range: not counted
    t, exy, eyaw = e[0]
    assert t == 0.5 and exy == pytest.approx(0.05) and eyaw == pytest.approx(0.0)


def test_pose_errors_wrap_the_yaw():
    truth = [(0.0, 0.0, 0.0, 3.1), (1.0, 0.0, 0.0, 3.1)]
    [(_, _, eyaw)] = pose_errors([(0.5, 0.0, 0.0, -3.1)], truth)
    assert eyaw == pytest.approx(2 * math.pi - 6.2)


def test_accuracy_p95_and_empty_is_fail():        # Review Focus 4
    good = [(i * 0.1, 0.02, 0.01) for i in range(100)]
    r = judge_loc_accuracy(good, check_id="S.loc_accuracy", level=2)
    assert (r.id, r.level, r.result) == ("S.loc_accuracy", 2, "PASS") and "p95" in r.evidence
    bad = good[:90] + [(i * 0.1, 0.5, 0.0) for i in range(10)]
    assert judge_loc_accuracy(bad, check_id="S.loc_accuracy", level=2).result == "FAIL"
    yaw = good[:90] + [(i * 0.1, 0.0, math.radians(10)) for i in range(10)]
    assert judge_loc_accuracy(yaw, check_id="S.loc_accuracy", level=2).result == "FAIL"
    empty = judge_loc_accuracy([], check_id="S.loc_accuracy", level=2)
    assert empty.result == "FAIL" and "no localization.pose" in empty.evidence


def test_loc_in_loop_needs_every_goal_and_a_trusted_moment():
    goals = {"S2.goal.P": "PASS", "S2.goal.P5": "PASS"}
    assert judge_loc_in_loop(goals, [2, 2, 0, 0]).result == "PASS"
    assert judge_loc_in_loop(dict(goals, **{"S2.goal.P5": "FAIL"}), [0]).result == "FAIL"
    never = judge_loc_in_loop(goals, [2, 2, 2])
    assert never.result == "FAIL" and "trust" in never.evidence
    none = judge_loc_in_loop({}, [0])
    assert none.result == "FAIL" and "test_goals" in none.evidence


# --- L1-loc (loc.*): judge_loc over a recording of the module's outputs ---

import json  # noqa: E402

from conflib.loc_checks import judge_loc  # noqa: E402


def _pose(x):
    return json.dumps({"header": {"timestamp": 0.0}, "pose": {"position": {"x": x, "y": 0.0, "z": 0.0},
                                                              "orientation": {"x": 0, "y": 0, "z": 0, "w": 1}}}).encode()


def _rec(t, name, msg):
    return (round(t, 6), name, msg if isinstance(msg, bytes) else json.dumps(msg).encode())


def _healthy(t0=0.0, t1=20.0, hz=10.0, gap_at=None, track_at=2.0, reloc_at=None):
    """A module answering at hz from t0 to t1: TRACKING (trust 0) from track_at, RELOCALIZING again at reloc_at for 1 s."""
    out, t = [], t0
    while t <= t1 + 1e-9:
        if gap_at is None or not gap_at <= t < gap_at + 0.4:
            st = "TRACKING" if t >= track_at else "CONVERGING"
            if reloc_at is not None and reloc_at <= t < reloc_at + 1.0:
                st = "RELOCALIZING"
            out += [_rec(t, "pose", _pose(0.1 * t)), _rec(t, "trust", {"timestamp": t, "status": 0 if st == "TRACKING" else 2,
                                                                        "reason": "r"}),
                    _rec(t, "state", {"timestamp": t, "state": st, "reason": "r"})]
        t = round(t + 1.0 / hz, 6)
    return out


TRUTH20 = [(0.1 * i, 0.01 * i, 0.0, 0.0) for i in range(0, 201)]    # x = 0.1 t
PLAN = [1.0, 10.0]                                                     # the two initialposes


def _by(results):
    return {r.id: r.result for r in results}


def test_l1loc_all_pass_on_a_healthy_module():
    r = _by(judge_loc(_reloc(), TRUTH20, PLAN3, (0.0, 20.0)))      # three initial poses (spec 12.1; final review)
    assert r == {k: "PASS" for k in ("loc.pose_rate", "loc.trust_rate", "loc.state_rate", "loc.formats", "loc.converges",
                                     "loc.accuracy", "loc.initialpose", "loc.reconverges", "loc.lost")}


def test_rates_pass_at_10hz_and_fail_with_a_0_4s_gap():
    r = _by(judge_loc(_healthy(gap_at=5.0, reloc_at=10.5), TRUTH20, PLAN, (0.0, 20.0)))
    assert r["loc.pose_rate"] == r["loc.trust_rate"] == "FAIL" and r["loc.state_rate"] == "PASS"


def test_formats_fail_on_a_bad_message():
    recs = _healthy(reloc_at=10.5) + [_rec(3.05, "trust", b"not json"), _rec(3.06, "state", {"timestamp": 1, "state": "LOST",
                                                                                              "reason": "x"})]
    res = {x.id: x for x in judge_loc(recs, TRUTH20, PLAN, (0.0, 20.0))}
    assert res["loc.formats"].result == "FAIL" and "LOST" in res["loc.formats"].evidence


def test_converges_within_10s_and_fails_after():
    assert _by(judge_loc(_healthy(track_at=10.9, reloc_at=12.0), TRUTH20, PLAN, (0.0, 20.0)))["loc.converges"] == "PASS"
    assert _by(judge_loc(_healthy(track_at=11.5, reloc_at=12.0), TRUTH20, PLAN, (0.0, 20.0)))["loc.converges"] == "FAIL"


def test_initialpose_needs_relocalizing_or_converging_within_5s():
    assert _by(judge_loc(_reloc(react=4.9, back=5.5), TRUTH20, PLAN3, (0.0, 20.0)))["loc.initialpose"] == "PASS"
    assert _by(judge_loc(_reloc(react=5.5, back=6.0), TRUTH20, PLAN3, (0.0, 20.0)))["loc.initialpose"] == "FAIL"


def test_lost_trust_0_after_the_scans_stop_is_fail_silence_is_pass():
    assert _by(judge_loc(_healthy(t1=17.0, reloc_at=10.5), TRUTH20, PLAN, (0.0, 17.0)))["loc.lost"] == "PASS"   # silent
    assert _by(judge_loc(_healthy(reloc_at=10.5), TRUTH20, PLAN, (0.0, 17.0)))["loc.lost"] == "FAIL"   # trusted 3 s on


def test_accuracy_only_while_tracking():
    recs = _healthy(reloc_at=10.5)
    recs += [_rec(10.55, "pose", _pose(9.0))]              # way off, but while RELOCALIZING: not judged
    assert _by(judge_loc(recs, TRUTH20, PLAN, (0.0, 20.0)))["loc.accuracy"] == "PASS"


def test_accuracy_without_truth_is_skip():
    res = {x.id: x for x in judge_loc(_healthy(reloc_at=10.5), [], PLAN, (0.0, 20.0))}
    assert res["loc.accuracy"].result == "SKIP" and "truth" in res["loc.accuracy"].evidence


# --- final review fix 1: the contract allows up to 0.2 s from sensor data to output; that latency is no error ---

def _turning_truth():
    from conflib.loc_checks import wrap
    return [(0.05 * i, 0.0, 0.0, wrap(0.6 * 0.05 * i)) for i in range(200)]      # in place at 0.6 rad/s, 20 Hz


def test_a_lagged_perfect_localizer_is_not_an_accuracy_error():
    truth = _turning_truth()
    late = [(t + 0.1, x, y, a) for t, x, y, a in truth[:-4]]                    # the truth, 0.1 s late
    assert judge_loc_accuracy(pose_errors(late, truth), check_id="S.loc_accuracy", level=2).result == "PASS"


def test_latency_beyond_the_contract_still_counts():
    truth = _turning_truth()
    late = [(t + 0.3, x, y, a) for t, x, y, a in truth[:-8]]                    # 0.3 s late: 0.06 rad = 3.4 deg off
    assert judge_loc_accuracy(pose_errors(late, truth), check_id="S.loc_accuracy", level=2).result == "FAIL"


# --- nav modules P3: relocalization (spec 12.1: three initial poses, a near and a far one, each back to the truth) ---

from collections import namedtuple  # noqa: E402

from conflib.loc_checks import LIMITS  # noqa: E402

PLAN3 = [1.0, 7.0, 14.0]


def _reloc(plan=PLAN3, react=0.3, back=1.5, lost_after=None, stale=0.0, t1=20.0, no_react=()):
    """A module at 10 Hz on TRUTH20: TRACKING from 2.0; after each later initial pose p: still TRACKING (correct) until
    p + react, RELOCALIZING until p + back, then TRACKING with the right pose -- except after lost_after, where it
    goes on TRACKING 1 m off; and no RELOCALIZING at all after the poses in no_react."""
    out, t = [], 0.0
    while t <= t1 + 1e-9:
        st, x = ("TRACKING" if t >= 2.0 else "CONVERGING"), 0.1 * t
        for p in plan[1:]:
            if p in no_react:
                continue
            if p + react <= t < p + back:
                st = "RELOCALIZING"
            if lost_after is not None and p == lost_after and t >= p + back:
                x += 1.0
        out += [_rec(t, "pose", _pose(x)), _rec(t, "trust", {"timestamp": t, "status": 0 if st == "TRACKING" else 2,
                                                             "reason": "r"}),
                _rec(t, "state", {"timestamp": t, "state": st, "reason": "r"})]
        t = round(t + 0.1, 6)
    return out


def test_reconverges_after_each_later_initial_pose():
    res = {x.id: x for x in judge_loc(_reloc(), TRUTH20, PLAN3, (0.0, 20.0))}
    assert res["loc.reconverges"].result == "PASS", res["loc.reconverges"].evidence
    assert "2 at 7.00 s" in res["loc.reconverges"].evidence and "3 at 14.00 s" in res["loc.reconverges"].evidence


def test_a_module_lost_after_the_far_pose_fails_reconverges():   # Review Focus 4
    res = {x.id: x for x in judge_loc(_reloc(lost_after=14.0), TRUTH20, PLAN3, (0.0, 20.0))}
    ev = res["loc.reconverges"].evidence
    assert res["loc.reconverges"].result == "FAIL" and "3 at 14.00 s" in ev and "not back" in ev, ev
    assert res["loc.pose_rate"].result == "PASS"                   # the other checks are still computed


def test_tracking_before_the_module_reacts_does_not_count():
    res = {x.id: x for x in judge_loc(_reloc(react=0.3, back=2.0), TRUTH20, PLAN3, (0.0, 20.0))}
    assert "back in 2.00 s" in res["loc.reconverges"].evidence, res["loc.reconverges"].evidence


def test_initialpose_checks_every_later_pose():
    assert _by(judge_loc(_reloc(no_react=(14.0,)), TRUTH20, PLAN3, (0.0, 20.0)))["loc.initialpose"] == "FAIL"
    assert _by(judge_loc(_reloc(), TRUTH20, PLAN3, (0.0, 20.0)))["loc.initialpose"] == "PASS"


def test_a_recovery_after_the_far_pose_is_not_credited_to_the_near_one():
    # final review M4: a 16 s dataset (initial poses at 1/3 and 2/3); the module stays 0.21 m off after the NEAR pose
    # and is right again only after the FAR one -- the near pose's window ends where the far pose is sent
    truth = [(0.1 * i, 0.01 * i, 0.0, 0.0) for i in range(0, 161)]
    plan, out, t = [1.0, 5.3, 10.6], [], 0.0
    while t <= 16.0 + 1e-9:
        x, st = 0.1 * t, ("TRACKING" if t >= 2.0 else "CONVERGING")
        if 5.6 <= t < 6.0 or 10.9 <= t < 11.5:
            st = "RELOCALIZING"
        if 6.0 <= t < 10.9:
            x += 0.21
        out += [_rec(t, "pose", _pose(x)), _rec(t, "trust", {"timestamp": t, "status": 0 if st == "TRACKING" else 2,
                                                             "reason": "r"}),
                _rec(t, "state", {"timestamp": t, "state": st, "reason": "r"})]
        t = round(t + 0.1, 6)
    res = {x.id: x for x in judge_loc(out, truth, plan, (0.0, 16.0))}
    ev = res["loc.reconverges"].evidence
    assert res["loc.reconverges"].result == "FAIL" and "2 at 5.30 s: not back" in ev, ev
    assert "3 at 10.60 s: back in" in ev, ev


def test_two_initial_poses_fail_initialpose_and_reconverges():
    # spec 12.1: three initial poses (the start, a near and a far one); a recording with two is not enough (final review M6)
    res = {x.id: x for x in judge_loc(_reloc(plan=[1.0, 7.0]), TRUTH20, [1.0, 7.0], (0.0, 20.0))}
    assert res["loc.initialpose"].result == "FAIL" and "2 initial poses" in res["loc.initialpose"].evidence, \
        res["loc.initialpose"].evidence
    assert res["loc.reconverges"].result == "FAIL" and "2 initial poses" in res["loc.reconverges"].evidence


def test_no_truth_skips_reconverges():
    assert _by(judge_loc(_reloc(), [], PLAN3, (0.0, 20.0)))["loc.reconverges"] == "SKIP"


def test_judge_loc_gives_nine_results():
    assert [x.id for x in judge_loc(_reloc(), TRUTH20, PLAN3, (0.0, 20.0))] == [
        "loc.pose_rate", "loc.trust_rate", "loc.state_rate", "loc.formats", "loc.converges", "loc.accuracy",
        "loc.initialpose", "loc.reconverges", "loc.lost"]


Rec = namedtuple("Rec", "t name data")


def _truth_rec(t, x, y, yaw):
    q = {"x": 0.0, "y": 0.0, "z": math.sin(yaw / 2), "w": math.cos(yaw / 2)}
    return Rec(t, "truth", json.dumps({"header": {"timestamp": t}, "pose": {"position": {"x": x, "y": y, "z": 0.0},
                                                                             "orientation": q}}).encode())


def test_driver_plan_has_the_start_a_near_and_a_far_pose():
    from conflib.loc_suite import DELAY_S, driver_plan
    recs = [_truth_rec(100.0 + 0.5 * i, 0.1 * i, 0.0, 0.0) for i in range(0, 61)]     # 30 s of data
    plan = driver_plan(recs, {"start_pose": {"x": 0.0, "y": 0.0, "yaw_deg": 0.0}})
    assert [p["kind"] for p in plan] == ["start", "near", "far"]
    assert [round(p["t"], 3) for p in plan] == [DELAY_S + 0.5, DELAY_S + 10.0, DELAY_S + 20.0]
    nx, ny, nyaw = LIMITS["reloc_near"]
    fx, fy, fyaw = LIMITS["reloc_far"]
    assert plan[1]["pose"] == pytest.approx([2.0 + nx, 0.0 + ny, math.radians(nyaw)])
    assert plan[2]["pose"] == pytest.approx([4.0 + fx, 0.0 + fy, math.radians(fyaw)])
    assert LIMITS["reloc_near"] == (0.15, -0.15, 5.0) and LIMITS["reloc_far"] == (0.7, 0.7, -15.0)
