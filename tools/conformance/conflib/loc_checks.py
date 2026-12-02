"""Localization judgements without Dora (nav modules P2): shared by L2's S.loc_in_loop / S.loc_accuracy
(conflib/sim_suite.py) and L1-loc's loc.* (conflib/loc_suite.py). Poses are (t, x, y, yaw) with t one receive clock
(the recorder's), yaw in rad. The limits are the suite's (spec 11.2: written in the suite, per module and data;
docs/LOCALIZATION_CONTRACT.md); these are the defaults."""
import bisect
import math

from conflib.report import CheckResult

XY_M = 0.10                 # p95 position error while TRACKING
YAW_DEG = 3.0               # p95 heading error


def wrap(a):
    """a in (-pi, pi]."""
    return math.atan2(math.sin(a), math.cos(a))


def pose_errors(poses, truth):
    """[(t, position error m, |heading error| rad)] of each pose inside the truth's time range, the truth linearly
    interpolated (the heading along the shorter way); poses outside it are left out."""
    truth = sorted(truth)
    ts = [x[0] for x in truth]
    out = []
    for t, x, y, yaw in poses:
        i = bisect.bisect_left(ts, t)
        if i < len(ts) and ts[i] == t:
            tx, ty, tyaw = truth[i][1:]
        elif 0 < i < len(ts):
            (t0, x0, y0, a0), (t1, x1, y1, a1) = truth[i - 1], truth[i]
            f = (t - t0) / (t1 - t0)
            tx, ty, tyaw = x0 + f * (x1 - x0), y0 + f * (y1 - y0), a0 + f * wrap(a1 - a0)
        else:
            continue
        out.append((t, math.hypot(x - tx, y - ty), abs(wrap(yaw - tyaw))))
    return out


def _p95(values):
    v = sorted(values)
    return v[max(0, math.ceil(0.95 * len(v)) - 1)]


def judge_loc_accuracy(errors, xy_m=XY_M, yaw_deg=YAW_DEG, check_id="loc.accuracy", level=1):
    """PASS when the p95 of the position and of the heading errors are within xy_m / yaw_deg; no error at all is a FAIL
    (no localization.pose to judge)."""
    clause = "accuracy: p95 <= %.2f m and %.1f deg" % (xy_m, yaw_deg)
    if not errors:
        return CheckResult(check_id, level, clause, "FAIL", "no localization.pose (with truth to compare) to judge")
    pxy, pyaw = _p95([e[1] for e in errors]), math.degrees(_p95([e[2] for e in errors]))
    ok = pxy <= xy_m and pyaw <= yaw_deg
    return CheckResult(check_id, level, clause, "PASS" if ok else "FAIL",
                       "p95 %.3f m, %.2f deg over %d poses (max %.3f m, %.2f deg)"
                       % (pxy, pyaw, len(errors), max(e[1] for e in errors), math.degrees(max(e[2] for e in errors))))


def judge_loc_in_loop(goal_results, trust_statuses, level=2):
    """S.loc_in_loop: with the real localization module in the loop, every S2 goal of the site succeeded (goal_results:
    {S2.goal.<id>: result}) and the module's trust reached 0 at least once (trust_statuses: the recorded statuses)."""
    clause = "the test goals reached with the localization module in the loop"
    if not goal_results:
        return CheckResult("S.loc_in_loop", level, clause, "FAIL", "the site has no test_goals to drive to")
    bad = sorted(k for k, r in goal_results.items() if r != "PASS")
    if bad:
        return CheckResult("S.loc_in_loop", level, clause, "FAIL", "goals not reached: %s" % ", ".join(bad))
    if 0 not in trust_statuses:
        return CheckResult("S.loc_in_loop", level, clause, "FAIL",
                           "the module's trust never reached 0 (%d trust messages recorded)" % len(trust_statuses))
    return CheckResult("S.loc_in_loop", level, clause, "PASS",
                       "%d goals SUCCEEDED; trust 0 in %d of %d messages"
                       % (len(goal_results), trust_statuses.count(0), len(trust_statuses)))

