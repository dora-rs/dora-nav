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

