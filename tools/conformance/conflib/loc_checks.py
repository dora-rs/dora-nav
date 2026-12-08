"""Localization judgements without Dora (nav modules P2): shared by L2's S.loc_in_loop / S.loc_accuracy
(conflib/sim_suite.py) and L1-loc's loc.* (conflib/loc_suite.py). Poses are (t, x, y, yaw) with t one receive clock
(the recorder's), yaw in rad. The limits are the suite's (spec 11.2: written in the suite, per module and data;
docs/LOCALIZATION_CONTRACT.md); these are the defaults."""
import bisect
import json
import math

from conflib.report import CheckResult

XY_M = 0.10                 # p95 position error while TRACKING
YAW_DEG = 3.0               # p95 heading error


def wrap(a):
    """a in (-pi, pi]."""
    return math.atan2(math.sin(a), math.cos(a))


LATENCY_S = 0.2            # the contract: at most 0.2 s from the sensor data to the output (spec 6.2)
LOC_READY_S = 30.0         # L2 in the loop: the module's trust must reach 0 this soon after the start pose (P3)
_UNSET = object()


def _truth_at(truth, ts, t):
    """The truth linearly interpolated at t (the heading along the shorter way); None outside its time range."""
    i = bisect.bisect_left(ts, t)
    if i < len(ts) and ts[i] == t:
        return truth[i][1:]
    if 0 < i < len(ts):
        (t0, x0, y0, a0), (t1, x1, y1, a1) = truth[i - 1], truth[i]
        f = (t - t0) / (t1 - t0)
        return x0 + f * (x1 - x0), y0 + f * (y1 - y0), a0 + f * wrap(a1 - a0)
    return None


def pose_errors(poses, truth, latency_s=LATENCY_S):
    """[(t, position error m, |heading error| rad)] of each pose received at t inside the truth's time range: the
    smallest errors against the truth over [t - latency_s, t] (the contract's latency is no error; position and
    heading each at their best moment), the truth linearly interpolated; poses outside the range are left out."""
    truth = sorted(truth)
    ts = [x[0] for x in truth]
    out = []
    for t, x, y, yaw in poses:
        if _truth_at(truth, ts, t) is None:
            continue
        lo = max(t - latency_s, ts[0])
        cands = [t, lo] + ts[bisect.bisect_right(ts, lo):bisect.bisect_left(ts, t)]
        errs = [(math.hypot(x - p[0], y - p[1]), abs(wrap(yaw - p[2]))) for p in (_truth_at(truth, ts, c) for c in cands)
                if p is not None]
        out.append((t, min(e[0] for e in errs), min(e[1] for e in errs)))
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


def judge_loc_in_loop(goal_results, trust_statuses, level=2, pose_count=None, ready_s=_UNSET):
    """S.loc_in_loop: with the real localization module in the loop, every S2 goal of the site succeeded (goal_results:
    {S2.goal.<id>: result}) and the module's trust reached 0 at least once (trust_statuses: the recorded statuses).
    The first cause is the reason (P2 minor 7): no pose recorded at all (pose_count 0), then no trust 0 within
    LOC_READY_S of the start pose (ready_s None; not given: L2 sent no start pose), then the goals, then the trust."""
    clause = "the test goals reached with the localization module in the loop"
    if pose_count == 0:
        return CheckResult("S.loc_in_loop", level, clause, "FAIL",
                           "no localization.pose recorded (the module did not run or did not publish)")
    if ready_s is None:
        return CheckResult("S.loc_in_loop", level, clause, "FAIL", "the module's trust did not reach 0 within %g s of "
                           "the start pose (nav_ctl initialpose)" % LOC_READY_S)
    if not goal_results:
        return CheckResult("S.loc_in_loop", level, clause, "FAIL", "the site has no test_goals to drive to")
    bad = sorted(k for k, r in goal_results.items() if r != "PASS")
    if bad:
        return CheckResult("S.loc_in_loop", level, clause, "FAIL", "goals not reached: %s" % ", ".join(bad))
    if 0 not in trust_statuses:
        return CheckResult("S.loc_in_loop", level, clause, "FAIL",
                           "the module's trust never reached 0 (%d trust messages recorded)" % len(trust_statuses))
    return CheckResult("S.loc_in_loop", level, clause, "PASS",
                       "%d goals SUCCEEDED; trust 0 in %d of %d messages%s"
                       % (len(goal_results), trust_statuses.count(0), len(trust_statuses),
                          "" if ready_s is _UNSET else "; trust 0 %.2f s after the start pose" % ready_s))


# --- L1-loc (spec 11.2, docs/LOCALIZATION_CONTRACT.md): the module's recorded outputs against the contract ---

STATES = ("WAIT_DATA", "RELOCALIZING", "CONVERGING", "TRACKING", "FAILED")
LIMITS = {"pose_hz": 5.0, "pose_gap_s": 0.3, "trust_hz": 5.0, "trust_gap_s": 0.3, "state_hz": 1.0, "state_gap_s": 1.0,
          "converge_s": 10.0, "initialpose_s": 5.0, "lost_s": 1.0, "xy_m": XY_M, "yaw_deg": YAW_DEG,
          # the later initial poses of L1-loc (nav modules P3, spec 12.1): (dx m, dy m, dyaw deg) added to the truth
          # in the site's frame -- the module must relocalize from a wrong guess back to the truth
          "reloc_near": (0.15, -0.15, 5.0), "reloc_far": (0.7, 0.7, -15.0)}


def _num(v):
    return isinstance(v, (int, float)) and not isinstance(v, bool) and math.isfinite(v)


def format_error(name, m):
    """None when message m is a valid pose.map_base/v1 (pose), loc.trust/v1 (trust) or loc.state/v1 (state) by the
    contract's fields, else what is wrong."""
    if not isinstance(m, dict):
        return "not a JSON object"
    if name == "pose":
        try:
            p, q = m["pose"]["position"], m["pose"]["orientation"]
            ok = _num(m["header"]["timestamp"]) and all(_num(p[k]) for k in "xyz") and all(_num(q[k]) for k in "xyzw")
        except (KeyError, TypeError):
            ok = False
        return None if ok else "pose.map_base/v1 needs header.timestamp, pose.position.x/y/z, pose.orientation.x/y/z/w"
    if name == "trust":
        if not (_num(m.get("timestamp")) and m.get("status") in (0, 2) and isinstance(m.get("reason"), str)):
            return "loc.trust/v1 needs timestamp, status 0|2, reason (got %s)" % json.dumps(m)[:80]
        return None
    if not (_num(m.get("timestamp")) and m.get("state") in STATES and isinstance(m.get("reason"), str)):
        return "loc.state/v1 needs timestamp, state one of %s, reason (got %s)" % ("/".join(STATES), json.dumps(m)[:80])
    return None


def _rate(cid, times, first, last, hz, max_gap, what, level):
    clause = "%s >= %g Hz, gaps <= %g s while the scans flow" % (what, hz, max_gap)
    times = [t for t in times if first - 1e-9 <= t <= last + 1e-9]
    if len(times) < 2:
        return CheckResult(cid, level, clause, "FAIL", "%d %s message(s) while the scans flowed" % (len(times), what))
    gaps = [b - a for a, b in zip(times, times[1:])] + [max(0.0, last - times[-1])]
    rate = (len(times) - 1) / (times[-1] - times[0])
    ok = rate >= hz - 1e-9 and max(gaps) <= max_gap + 1e-6
    return CheckResult(cid, level, clause, "PASS" if ok else "FAIL",
                       "%.2f Hz over %.1f s, largest gap %.3f s" % (rate, times[-1] - times[0], max(gaps)))


def _yaw(m):
    return 2 * math.atan2(m["pose"]["orientation"]["z"], m["pose"]["orientation"]["w"])


LOC_IDS = ("loc.pose_rate", "loc.trust_rate", "loc.state_rate", "loc.formats", "loc.converges", "loc.accuracy",
           "loc.initialpose", "loc.reconverges", "loc.lost")     # judge_loc's results, in order


def judge_loc(recs, truth, plan, scans, limits=None, level=1):
    """The nine loc.* results of an L1-loc run. recs: [(t, output, raw bytes)] of the module's pose / trust / state
    (the recorder's receive clock); truth: [(t, x, y, yaw)] on the same clock ([] when the data has none: loc.accuracy
    and loc.reconverges SKIP); plan: the initialpose send times (the first starts loc.converges, each later one is
    judged by loc.initialpose and loc.reconverges); scans: (first, last) receive time of the replayed scans."""
    lim = dict(LIMITS, **(limits or {}))
    first, last = scans
    msgs, bad = {"pose": [], "trust": [], "state": []}, []
    for t, name, raw in sorted(recs, key=lambda r: r[0]):
        try:
            m = json.loads(bytes(raw).decode())
        except (ValueError, UnicodeDecodeError):
            bad.append("%s at %.2f s: not JSON" % (name, t))
            continue
        why = format_error(name, m)
        if why:
            bad.append("%s at %.2f s: %s" % (name, t, why))
        else:
            msgs[name].append((t, m))
    out = [_rate("loc.%s_rate" % n, [t for t, _ in msgs[n]], first, last, lim[n + "_hz"], lim[n + "_gap_s"], n, level)
           for n in ("pose", "trust", "state")]
    out.append(CheckResult("loc.formats", level, "every message parses by the registry's type", "FAIL" if bad else "PASS",
                           "; ".join(bad[:3]) + (" (+%d more)" % (len(bad) - 3) if len(bad) > 3 else "")
                           if bad else "%d messages" % sum(len(v) for v in msgs.values())))
    states = [(t, m["state"]) for t, m in msgs["state"]]

    def state_at(t):
        i = bisect.bisect_right([s[0] for s in states], t + 1e-9)
        return states[i - 1][1] if i else None

    p1 = plan[0] if plan else first
    ok_t = next((t for t, m in msgs["trust"] if t >= p1 and m["status"] == 0 and state_at(t) == "TRACKING"), None)
    out.append(CheckResult("loc.converges", level, "trust 0 and TRACKING within %g s of the initial pose" % lim["converge_s"],
                           "PASS" if ok_t is not None and ok_t - p1 <= lim["converge_s"] else "FAIL",
                           "after %.2f s" % (ok_t - p1) if ok_t is not None else "never trusted and TRACKING"))
    if truth:
        tracked = [(t, m) for t, m in msgs["pose"] if state_at(t) == "TRACKING"]
        poses = [(t, m["pose"]["position"]["x"], m["pose"]["position"]["y"], _yaw(m)) for t, m in tracked]
        out.append(judge_loc_accuracy(pose_errors(poses, truth), lim["xy_m"], lim["yaw_deg"], "loc.accuracy", level))
    else:
        out.append(CheckResult("loc.accuracy", level, "accuracy against the truth", "SKIP",
                               "the dataset has no truth (a recording from a real robot)"))
    # each later initial pose k at p: its windows end at the next initial pose (or the last scan) -- a reaction or a
    # recovery after the next pose belongs to that one (final review M4: on a short dataset they overlapped)
    later = [(k, p, min(plan[k] if k < len(plan) else math.inf, last)) for k, p in enumerate(plan, 1)][1:]
    react_end = {p: min(p + lim["initialpose_s"], nxt) for _, p, nxt in later}

    def reacts(p):      # the first RELOCALIZING / CONVERGING within initialpose_s of the initial pose sent at p
        return next((t for t, s in states if p <= t <= react_end[p] and s in ("RELOCALIZING", "CONVERGING")), None)

    def label(k, p):    # initial pose k (1-based) at its time after the first scan
        return "%d at %.2f s" % (k, p - first)

    clause = "RELOCALIZING or CONVERGING within %g s of each later initial pose" % lim["initialpose_s"]
    few = None if len(plan) >= 3 else (
        "%d initial poses recorded; L1-loc needs 3 (the start, a near and a far one; spec 12.1)" % len(plan))
    if few:
        out.append(CheckResult("loc.initialpose", level, clause, "FAIL", few))
    else:
        hits = [(k, p, reacts(p)) for k, p, _ in later]
        miss = [(k, p) for k, p, h in hits if h is None]
        out.append(CheckResult("loc.initialpose", level, clause, "FAIL" if miss else "PASS",
                               "; ".join("initial pose %s: no such state within %g s" % (label(k, p), lim["initialpose_s"])
                                         for k, p in miss) if miss else
                               "; ".join("initial pose %s: after %.2f s" % (label(k, p), h - p) for k, p, h in hits)))
    out.append(_reconverges(msgs, truth, later, few, reacts, label, state_at, lim, level))
    late = [t for t, m in msgs["trust"] if t > last + lim["lost_s"] and m["status"] == 0]
    out.append(CheckResult("loc.lost", level, "no trust 0 later than %g s after the scans stop" % lim["lost_s"],
                           "FAIL" if late else "PASS",
                           "trust 0 at %.2f s, %.2f s after the last scan" % (late[0], late[0] - last) if late else
                           "%d trust message(s) after the last scan, none 0 after %g s"
                           % (sum(t > last for t, _ in msgs["trust"]), lim["lost_s"])))
    return out


def _reconverges(msgs, truth, later, few, reacts, label, state_at, lim, level):
    """loc.reconverges: after each later initial pose p (a wrong guess, LIMITS reloc_near / reloc_far), from the module's
    first RELOCALIZING / CONVERGING (else p) to p + converge_s -- or the next initial pose, or the last scan, if
    sooner -- a pose while TRACKING, with the latest trust 0, within xy_m and yaw_deg of the truth (pose_errors). A
    TRACKING pose before the module reacted does not count: it may be the old estimate. later: [(k, p, next)]; few:
    the reason when fewer than three initial poses were recorded."""
    clause = ("back to the truth (<= %.2f m, %.1f deg), TRACKING with trust 0, within %g s of each later initial pose"
              % (lim["xy_m"], lim["yaw_deg"], lim["converge_s"]))
    if not truth:
        return CheckResult("loc.reconverges", level, clause, "SKIP",
                           "the dataset has no truth (a recording from a real robot)")
    if few:
        return CheckResult("loc.reconverges", level, clause, "FAIL", few)
    trust_t = [t for t, _ in msgs["trust"]]

    def trusted(t):
        i = bisect.bisect_right(trust_t, t + 1e-9)
        return i > 0 and msgs["trust"][i - 1][1]["status"] == 0

    parts, ok = [], True
    for k, p, nxt in later:
        s = reacts(p)
        s = p if s is None else s
        end = min(p + lim["converge_s"], nxt)
        cands = [(t, m["pose"]["position"]["x"], m["pose"]["position"]["y"], _yaw(m)) for t, m in msgs["pose"]
                 if s <= t <= end and state_at(t) == "TRACKING" and trusted(t)]
        back = next((t for t, exy, eyaw in pose_errors(cands, truth)
                     if exy <= lim["xy_m"] and math.degrees(eyaw) <= lim["yaw_deg"]), None)
        if back is None:
            ok = False
            parts.append("initial pose %s: not back within %g s" % (label(k, p), lim["converge_s"])
                         if end == p + lim["converge_s"] else
                         "initial pose %s: not back within %.2f s (the next initial pose or the end of the data)"
                         % (label(k, p), end - p))
        else:
            parts.append("initial pose %s: back in %.2f s" % (label(k, p), back - p))
    return CheckResult("loc.reconverges", level, clause, "PASS" if ok else "FAIL", "; ".join(parts))
