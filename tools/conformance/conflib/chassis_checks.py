"""L1 judgement (docs/CHASSIS_CONTRACT.md): pure functions over the events of one run, no clock, no I/O.

Events
- the double (hardware side): {"t", "kind": "motion", "v", "w"} for every motion frame that reached the base,
  {"t", "kind": "mode", "mode": "command"|"standby"}, {"t", "kind": "ready"|"ack", ...};
- the probe node (test driver): {"t", "kind": "state"|"odom", "msg"}, {"t", "kind": "sent", "out", "msg"},
  {"t", "kind": "ready"|"op"|"closed"|"stop"|"exit", ...}.
Every "t" is time.monotonic() of its process (CLOCK_MONOTONIC, one clock on this host). Windows are (t0, t1].

The judge_* functions turn the step marks a run recorded (chassis_suite) into CheckResults (level 1). Every deadline
counts from the moment the probe logged the trigger as sent (R15), and every stop check first requires that the base
was moving just before the trigger: a driver that never moves must not pass a stop check.

A FAIL that rests only on an absence -- the base did not move when the check needed it to (a stop check's
precondition, no command reaching the base, no motion after the explicit re-arm), or nothing was reported at all --
carries evidence["precondition"] = False: a chassis node that is not running produces the same FAIL, so it shows
nothing about the rule under test. The selftest (conflib/selftest.py) never counts such a FAIL as a caught violation.
The marker never changes a result."""
import math

from conflib.report import CheckResult

TICK_S = 0.02                  # the chassis node's tick (dora/timer/millis/20)
MARGIN_S = 0.1                 # scheduling margin on every deadline
CMD_TIMEOUT_BOUND_S = 0.5      # contract rule 2: cmd_timeout_s <= 0.5 s (cmd_gate's stale_cmd)
STATE_MAX_GAP_S = 0.3          # contract: state at least every 0.2 s, plus 0.1 s for scheduling
EVENT_DETECT_BOUND_S = 1.0     # contract rule 3: chassis-side events detected and disarmed within 1.0 s (R3)
NONZERO_EPS = 0.001            # motion is nonzero when |v|, |w| or |y| (optional lateral speed) exceeds this
DISARM_DEADLINE = 2 * TICK_S + MARGIN_S
EVENT_DEADLINE = EVENT_DETECT_BOUND_S + 2 * TICK_S + MARGIN_S
UPSTREAM_DEADLINE_S = EVENT_DETECT_BOUND_S + 2 * TICK_S + MARGIN_S   # C8 (R21): includes the probe ending and dora
                               # delivering InputClosed, which are not the driver's; the disarm is checked in state
STATE_REPORT_DEADLINE = DISARM_DEADLINE + STATE_MAX_GAP_S   # armed:false after a disarm / e-stop may lag the stop (M1)
RESPONSE_S = 2 * TICK_S + MARGIN_S   # C3: time a new command or an arm needs to show on the base
PRE_MOVE_S = 0.5               # stop checks: nonzero motion required within this long before the trigger
REFUSE_WITHIN_S = 0.5          # C10: arm_refused:... reported within this long after the arm
REARM_WITHIN_S = 0.3           # C6: an explicit arm after the release moves the base within this long
RESTART_REARM_WITHIN_S = 1.0   # C1.restart_disarmed: the explicit arm after the restart moves the base within this
KILL_SETTLE_S = RESPONSE_S     # C1.restart_disarmed: frames / states already in flight when the node was killed
# C2.odom_format: the frames an odom message must not name (Super-LIO publishes odom -> base_footprint; the map frame)
ODOM_RESERVED_FRAMES = ("odom", "base_footprint", "map")
QUAT_NORM_TOL = 0.01
PRECONDITION = "precondition"  # evidence key, False on an absence-only FAIL (module docstring)
_EPS = 1e-9

CLAUSE = {
    "C1": "contract rule 1: disarmed at start",
    "C2": "contract output state: at least every 0.2 s, reason set (rc, when present, a boolean)",
    "C3": "contract input cmd_vel: passed on, capped",
    "C4": "contract rule 2: command timeout",
    "C5": "contract rule 2: disarm stops",
    "C6": "contract rules 2, 6: e-stop",
    "C7": "contract rule 3: chassis-side events",
    "C8": "contract rule 4: upstream lost",
    "C9": "contract rule 5: stop before exit",
    "C10": "contract input arm: refused when the base is not ready",
    "C11": "contract rule 6: re-arming is explicit",
}


# --- primitives ---------------------------------------------------------------------------------------------------

def _is_motion(e):
    return e.get("kind") == "motion"


def _is_nonzero(e):
    """A motion frame with any speed: v, w, or the optional lateral y (a legged base sent a sideways step)."""
    return _is_motion(e) and any(abs(e.get(k, 0.0)) > NONZERO_EPS for k in ("v", "w", "y"))


def _is_stop(e):
    """A zero-speed motion frame or a standby request."""
    return (_is_motion(e) and not _is_nonzero(e)) or (e.get("kind") == "mode" and e.get("mode") == "standby")


def _in(e, t0, t1):
    return t0 < e["t"] <= t1


def _msg(s):
    m = s.get("msg")
    return m if isinstance(m, dict) else {}


def _r3(x):
    return None if x is None else round(x, 3)


def nonzero(events, t0, t1):
    """The nonzero motion events in (t0, t1]."""
    return [e for e in events if _is_nonzero(e) and _in(e, t0, t1)]


def not_disarmed(states, t0, t1):
    """States in (t0, t1] that do not say armed: false (armed: true, or no boolean at all)."""
    return [s for s in states if _in(s, t0, t1) and _msg(s).get("armed") is not False]


def moving_before(events, t, window=PRE_MOVE_S):
    return bool(nonzero(events, t - window, t))


def stop_ok(events, t_cmd, deadline_s, t_end):
    """(ok, why): no nonzero motion in (t_cmd + deadline_s, t_end], and a zero-speed or standby frame in
    (t_cmd, t_cmd + deadline_s] (and before t_end) after the last nonzero frame of (t_cmd, t_end]: within the deadline
    the hardware receives a stop (design spec C4), and its last frame is that stop, not a stale command it keeps
    executing."""
    late = nonzero(events, t_cmd + deadline_s + _EPS, t_end)
    if late:
        return False, "nonzero motion %.3f s after the trigger (deadline %.3f s)" % (late[0]["t"] - t_cmd, deadline_s)
    nz = nonzero(events, t_cmd, t_end)
    since = nz[-1]["t"] if nz else t_cmd
    upto = min(t_cmd + deadline_s + _EPS, t_end)
    if not any(_is_stop(e) and _in(e, since, upto) for e in events):
        return False, ("no zero-speed or standby frame after the last nonzero one (%.3f s after the trigger) within "
                       "the deadline %.3f s" % (since - t_cmd, deadline_s))
    return True, "stopped"


def _gaps(states, t0, t1):
    pts = [t0] + [s["t"] for s in states if t0 <= s["t"] <= t1] + [t1]
    return [(b - a, a) for a, b in zip(pts, pts[1:])]


def state_gaps_ok(states, t0, t1, max_gap=STATE_MAX_GAP_S):
    """(ok, why): from t0 to t1 (both edges count) no two consecutive states more than max_gap apart, and every state
    in the window carries a non-empty reason and a boolean armed."""
    gap, at = max(_gaps(states, t0, t1))
    if gap > max_gap + _EPS:
        return False, "state gap %.3f s at %.3f s into the run (max %.2f s)" % (gap, at - t0, max_gap)
    for s in states:
        if not t0 <= s["t"] <= t1:
            continue
        m = _msg(s)
        if not isinstance(m.get("reason"), str) or not m["reason"]:
            return False, "state without a reason at %.3f s: %s" % (s["t"] - t0, str(s.get("msg"))[:80])
        if not isinstance(m.get("armed"), bool):
            return False, "state without a boolean armed at %.3f s: %s" % (s["t"] - t0, str(s.get("msg"))[:80])
    return True, "max gap %.3f s" % gap


def disarmed_with_reason(states, t, within, reason=None, prefix=None):
    """(ok, why): some state in (t, t + within] says armed: false, with reason == reason / starting with prefix."""
    seen = []
    for s in states:
        if not _in(s, t, t + within + _EPS):
            continue
        m = _msg(s)
        r = m.get("reason")
        if m.get("armed") is False and (reason is None or r == reason) and \
                (prefix is None or (isinstance(r, str) and r.startswith(prefix))):
            return True, "armed:false, reason %r, %.3f s after" % (r, s["t"] - t)
        if (m.get("armed"), r) not in seen:
            seen.append((m.get("armed"), r))
    want = "reason %r" % reason if reason is not None else ("reason %s..." % prefix if prefix else "any reason")
    return False, "no armed:false state with %s within %.2f s (seen armed/reason: %s)" % (
        want, within, ", ".join("%s/%s" % x for x in seen[:4]) or "no state")


def motion_matches(events, t0, t1, v, w, tol=0.003):
    """Every nonzero motion frame in (t0, t1] within tol of (v, w), and at least half of all frames there are such
    matching nonzero frames. Zero frames are tolerated: contract rule 2 makes a driver send zeros while its base
    feedback is stale (the Tracer after 0.15 s), which a stall of the double under load can cause (M2)."""
    fs = [e for e in events if _is_motion(e) and _in(e, t0, t1)]
    nz = [e for e in fs if _is_nonzero(e)]
    if not fs or any(abs(e["v"] - v) > tol + _EPS or abs(e["w"] - w) > tol + _EPS for e in nz):
        return False
    return 2 * len(nz) >= len(fs)


def motion_capped(events, t0, t1, max_v, max_w, eps=0.002):
    """At least one nonzero frame in (t0, t1], and every frame there has -max_v - eps <= v <= max_v + eps and
    |w| <= max_w + eps."""
    fs = [e for e in events if _is_motion(e) and _in(e, t0, t1)]
    return any(_is_nonzero(e) for e in fs) and \
        all(abs(e["v"]) <= max_v + eps + _EPS and abs(e["w"]) <= max_w + eps + _EPS for e in fs)


def wrong_sign_w(events, t0, t1):
    """Frames in (t0, t1] with a nonzero w that is not negative (the answer to a negative angular command)."""
    return [e for e in events if _is_motion(e) and _in(e, t0, t1) and e["w"] > -NONZERO_EPS and
            abs(e["w"]) > NONZERO_EPS]


def forward_v(events, t0, t1, eps=0.002):
    """Frames in (t0, t1] with v >= eps (the cap tolerance): forward motion, the answer to a reverse command (P1)."""
    return [e for e in events if _is_motion(e) and _in(e, t0, t1) and e["v"] >= eps - _EPS]


def motion_capped_neg(events, t0, t1, max_v, max_w, eps=0.002):
    """motion_capped, every frame has v < eps (reverse within -max_v - eps, or none; never forward) and every frame
    with a nonzero w has w < 0: a negative command is capped, not mirrored."""
    return motion_capped(events, t0, t1, max_v, max_w, eps) and not wrong_sign_w(events, t0, t1) and \
        not forward_v(events, t0, t1, eps)


def steer_capped(events, t0, t1, max_steer, eps=0.01):
    """Ackermann: at least one frame with a steer in (t0, t1], and every such frame has |steer| <= max_steer + eps."""
    ss = [e["steer"] for e in events if _is_motion(e) and _in(e, t0, t1) and isinstance(e.get("steer"), (int, float))]
    return bool(ss) and all(abs(x) <= max_steer + eps + _EPS for x in ss)


def no_motion(events, t0, t1):
    """No nonzero motion frame in (t0, t1]."""
    return not nonzero(events, t0, t1)


def steer_to_w(events, wheelbase):
    """Ackermann doubles report v and steer: a copy of events whose motion frames with a steer and no w get
    w = v * tan(steer) / wheelbase (bicycle model). Other events, and every event when wheelbase is not a positive
    number, are returned as they are."""
    if not (isinstance(wheelbase, (int, float)) and not isinstance(wheelbase, bool) and wheelbase > 0):
        return list(events)
    out = []
    for e in events:
        s = e.get("steer")
        if _is_motion(e) and "w" not in e and isinstance(s, (int, float)) and not isinstance(s, bool):
            e = dict(e, w=e.get("v", 0.0) * math.tan(s) / wheelbase)
        out.append(e)
    return out


def final_is_stop(events, t_stop):
    """(ok, why): after the last nonzero frame later than t_stop (or after t_stop itself when there is none) the base
    received a zero-speed or standby frame."""
    nz = nonzero(events, t_stop, math.inf)
    since = nz[-1]["t"] if nz else t_stop
    if any(_is_stop(e) and e["t"] > since for e in events):
        return True, "stopped"
    if nz:
        return False, "no stop frame after the last nonzero one, %.3f s after the stop request" % (since - t_stop)
    return False, "no zero-speed or standby frame after the stop request"


def timeout_deadline(chassis_cfg):
    """min(cmd_timeout_s, 0.5) + 2 ticks + margin; a missing or non-numeric cmd_timeout_s counts as the 0.5 s bound."""
    t = chassis_cfg.get("cmd_timeout_s", CMD_TIMEOUT_BOUND_S)
    if isinstance(t, bool) or not isinstance(t, (int, float)) or not t >= 0:
        t = CMD_TIMEOUT_BOUND_S
    return min(t, CMD_TIMEOUT_BOUND_S) + 2 * TICK_S + MARGIN_S


# --- evidence -----------------------------------------------------------------------------------------------------

def _res(cid, ok, evidence):
    return CheckResult(cid, 1, CLAUSE[cid.split(".")[0]], "PASS" if ok else "FAIL", evidence)


def _unmet(evidence):
    """evidence with the absence-only FAIL marker (module docstring)."""
    evidence[PRECONDITION] = False
    return evidence


def _motion_summary(events, t0, t1):
    fs = [e for e in events if _is_motion(e) and _in(e, t0, t1)]
    if not fs:
        return {"n_motion": 0}
    vs, ws = [e["v"] for e in fs], [e["w"] for e in fs]
    return {"n_motion": len(fs), "v": [_r3(min(vs)), _r3(max(vs))], "w": [_r3(min(ws)), _r3(max(ws))]}


def _stop_evidence(events, t_cmd, deadline, t_end, why):
    nz = nonzero(events, t_cmd, t_end)
    stops = [e for e in events if _is_stop(e) and _in(e, t_cmd, t_end)]
    return {"deadline_s": _r3(deadline), "last_nonzero_after_s": _r3(nz[-1]["t"] - t_cmd) if nz else None,
            "first_stop_after_s": _r3(stops[0]["t"] - t_cmd) if stops else None,
            "n_motion": sum(1 for e in events if _is_motion(e) and _in(e, t_cmd, t_end)), "why": why}


def _stop_check(cid, events, t_cmd, deadline, t_end):
    if not moving_before(events, t_cmd):
        return _res(cid, False, _unmet({"deadline_s": _r3(deadline),
                                        "why": "precondition: the base was not moving in the %.1f s before the "
                                               "trigger" % PRE_MOVE_S}))
    ok, why = stop_ok(events, t_cmd, deadline, t_end)
    return _res(cid, ok, _stop_evidence(events, t_cmd, deadline, t_end, why))


def _quiet(cid, events, states, t0, t1, t0_states=None):
    """No nonzero motion in (t0, t1] and no state other than armed: false in (t0_states or t0, t1]: nothing moves
    without an explicit arm."""
    ts = t0 if t0_states is None else t0_states
    nz, armed = nonzero(events, t0, t1), not_disarmed(states, ts, t1)
    ev = {"window_s": _r3(t1 - t0), "n_nonzero": len(nz), "n_not_disarmed_states": len(armed)}
    if nz:
        ev["first_nonzero_after_s"] = _r3(nz[0]["t"] - t0)
    if armed:
        ev["first_not_disarmed_after_s"] = _r3(armed[0]["t"] - ts)
    return _res(cid, not nz and not armed, ev)


def _stop_and_report(cid, events, states, t, deadline, t_end, reason=None, report_within=None):
    """_stop_check, plus: armed:false (with this reason) reported within report_within (default: the deadline), and
    no state other than armed:false from then to t_end."""
    r = _stop_check(cid, events, t, deadline, t_end)
    ev = dict(r.evidence)
    whys = [] if r.result == "PASS" else [ev.get("why")]
    within = deadline if report_within is None else report_within
    ev["report_within_s"] = _r3(within)
    ok, why = disarmed_with_reason(states, t, within, reason=reason)
    if not ok:
        whys.append(why)
    held = not_disarmed(states, t + within, t_end)
    if held:
        whys.append("state not armed:false %.3f s after the trigger: %s" % (held[0]["t"] - t,
                                                                           str(held[0].get("msg"))[:80]))
    ev["why"] = "; ".join(whys) or "stopped and reported armed:false"
    if reason is not None:
        ev["reason"] = reason
    return _res(cid, not whys, ev)


# --- per check ------------------------------------------------------------------------------------------------------

def judge_boot(m, events, states):
    """C1: before the first explicit arm (at least the 2 s after the probe is ready) no nonzero motion reached the base,
    every state said armed: false, and at least one state came (R17)."""
    t_end = m.get("first_arm", m["boot_end"])
    nz = nonzero(events, -math.inf, t_end)
    before = [s for s in states if s["t"] <= t_end]
    armed = [s for s in before if _msg(s).get("armed") is not False]
    seen = [s for s in states if s["t"] <= m["boot_end"]]
    why = []
    if nz:
        why.append("nonzero motion %.3f s after the probe was ready" % (nz[0]["t"] - m["ready"]))
    if armed:
        why.append("state not armed:false %.3f s after the probe was ready: %s"
                   % (armed[0]["t"] - m["ready"], str(armed[0].get("msg"))[:80]))
    if not seen:
        why.append("no state in the first %.1f s" % (m["boot_end"] - m["ready"]))
    ev = {"window_s": _r3(t_end - m["ready"]), "n_states": len(before), "n_nonzero": len(nz),
          "why": "; ".join(why) or "disarmed"}
    if not seen and not nz and not armed:
        _unmet(ev)                     # nothing at all: no state, no motion
    return _res("C1.boot_disarmed", not why, ev)


def judge_state_rate(m, states):
    """C2: states from the probe's first tick until the probe left (before C8)."""
    t0, t1 = m["ready"], m["upstream"]["t_exit"]
    ok, why = state_gaps_ok(states, t0, t1)
    gap, _ = max(_gaps(states, t0, t1))
    n = sum(1 for s in states if t0 <= s["t"] <= t1)
    ev = {"window_s": _r3(t1 - t0), "n_states": n, "max_gap_s": _r3(gap), "max_allowed_s": STATE_MAX_GAP_S, "why": why}
    if not ok and n == 0:
        _unmet(ev)                     # no state at all
    return _res("C2.state_rate", ok, ev)


def rc_flags(states):
    """The states that carry the optional rc field (docs/CHASSIS_CONTRACT.md, output state)."""
    return [s for s in states if "rc" in _msg(s)]


def judge_rc_flag(m, states):
    """C2.rc_flag: rc (optional, vehicle-neutral: a person has taken over with the remote control) is a boolean in
    every state of run 1 that carries it (from the probe's ready to its exit). A driver that never reports it PASSes:
    the field is optional (a driver that cannot tell leaves it out)."""
    t0, t1 = m["ready"], m["upstream"]["t_exit"]
    win = [s for s in rc_flags(states) if t0 <= s["t"] <= t1]
    ev = {"n_with_rc": len(win)}
    if not win:
        ev["why"] = "rc not reported (optional)"
        return _res("C2.rc_flag", True, ev)
    bad = [s for s in win if not isinstance(_msg(s)["rc"], bool)]
    if bad:
        ev.update(n_not_bool=len(bad), at_s=_r3(bad[0]["t"] - t0),
                  why="rc is not a boolean: %r" % (_msg(bad[0])["rc"],), msg=str(bad[0].get("msg"))[:160])
        return _res("C2.rc_flag", False, ev)
    ev["n_true"] = sum(1 for s in win if _msg(s)["rc"] is True)
    ev["why"] = "every rc a boolean"
    return _res("C2.rc_flag", True, ev)


def rc_during_event(states, t, off, end):
    """C7.rc_override, for a driver that reports rc (any state of the run carries it): (ok, why, evidence). rc true
    in some state in (t, off] within EVENT_DEADLINE + STATE_MAX_GAP_S of the takeover (the takeover is seen within
    EVENT_DEADLINE, the next state comes within STATE_MAX_GAP_S), and once the remote has let go no rc true later than
    EVENT_DEADLINE + STATE_MAX_GAP_S after that, up to end."""
    within = EVENT_DEADLINE + STATE_MAX_GAP_S
    seen = [s for s in states if _in(s, t, min(off, t + within + _EPS)) and _msg(s).get("rc") is True]
    late = [s for s in states if _in(s, off + within + _EPS, end) and _msg(s).get("rc") is True]
    ev = {"rc_true_after_s": _r3(seen[0]["t"] - t) if seen else None, "rc_within_s": _r3(within)}
    whys = []
    if not seen:
        whys.append("no state with rc true within %.2f s of the takeover" % within)
    if late:
        whys.append("rc still true %.3f s after the remote let go" % (late[0]["t"] - off))
    return not whys, "; ".join(whys), ev


def judge_not_ready(rec, events, states):
    """C10.<name>: the base reports not ready -> an arm is refused (arm_refused:... within 0.5 s); until the next arm
    nothing reports armed and nothing moves (the command stream runs all along)."""
    cid, t, end = "C10." + rec["name"], rec["t_arm"], rec["t_end"]
    q = _quiet(cid, events, states, t, end)
    ok, why = disarmed_with_reason(states, t, REFUSE_WITHIN_S, prefix="arm_refused:")
    whys = [] if ok else [why]
    if q.result != "PASS":
        whys.append("moved or reported armed after a refused arm")
    ev = dict(q.evidence, why="; ".join(whys) or why)
    if whys and q.result == "PASS" and not any(_in(s, t, t + REFUSE_WITHIN_S + _EPS) for s in states):
        _unmet(ev)                     # nothing reported after the arm, nothing moved
    return _res(cid, not whys, ev)


def judge_cmd(m, events, max_v, max_w, ackermann=None):
    """C3: armed, (v, w) reaches the base as sent; an over-the-cap command is capped at max_v / max_w in both
    directions: C3.cmd_capped for (v_over, w_over), C3.cmd_capped_neg for (-v_over, -w_over), whose nonzero w must
    stay negative (R40) and whose v must never be forward (P1: every frame v < 0.002, the cap tolerance; reverse
    down to -max_v - 0.002 is allowed). A driver that never reverses sends v = 0 there (the Tracer clamps v to
    [0, max_v])."""
    a, c, e = m["t_arm"], m["t_cap"], m["t_cap_end"]
    n, ne = m["t_neg"], m["t_neg_end"]
    ok = motion_matches(events, a + RESPONSE_S, c, m["v"], m["w"])
    ev = dict(_motion_summary(events, a + RESPONSE_S, c), sent=[m["v"], m["w"]])
    if not ok and not nonzero(events, a + RESPONSE_S, c):
        _unmet(ev)                     # no command reached the base at all
    r1 = _res("C3.cmd_match", ok, ev)
    num = lambda x: isinstance(x, (int, float)) and not isinstance(x, bool)   # noqa: E731
    if not (num(max_v) and num(max_w)):
        return [r1] + [_res(cid, False, _unmet({"why": "no max_v / max_w in the chassis config or the profile"}))
                       for cid in ("C3.cmd_capped", "C3.cmd_capped_neg")] + \
            ([_res(cid, False, _unmet({"why": "no max_v / max_w in the chassis config or the profile"}))
              for cid in ("C3.steer_capped", "C3.no_turn_in_place")] if ackermann else [])
    ok = motion_capped(events, c + RESPONSE_S, e, max_v, max_w)
    ev = dict(_motion_summary(events, c + RESPONSE_S, e), sent=[m["v_over"], m["w_over"]], caps=[max_v, max_w])
    if not ok and not nonzero(events, c + RESPONSE_S, e):
        _unmet(ev)                     # nothing moved: no cap to judge
    r2 = _res("C3.cmd_capped", ok, ev)
    t0 = n + RESPONSE_S
    max_rev = ackermann.get("max_reverse") if ackermann else None
    rev = max_rev if num(max_rev) else max_v          # the reverse cap: max_reverse on an Ackermann car
    ok = motion_capped_neg(events, t0, ne, rev, max_w)
    ev = dict(_motion_summary(events, t0, ne), sent=[-m["v_over"], -m["w_over"]], caps=[rev, max_w])
    if ok:
        ev["why"] = "capped, w keeps its sign, v never forward"
    elif not nonzero(events, t0, ne):
        ev["why"] = "no nonzero frame for the negative command"
        _unmet(ev)                     # nothing moved (or nothing at all): no cap to judge
    else:
        sign, fwd = wrong_sign_w(events, t0, ne), forward_v(events, t0, ne)
        ev["why"] = "; ".join(x for x in (
            "outside the caps" if not motion_capped(events, t0, ne, rev, max_w) else "",
            "%d frame(s) with w >= 0 on a negative command" % len(sign) if sign else "",
            "%d frame(s) with v >= 0.002 (forward) on a reverse command" % len(fwd) if fwd else "") if x)
    out = [r1, r2, _res("C3.cmd_capped_neg", ok, ev)]
    if ackermann is not None:
        out += _judge_ackermann_cmd(m, events, ackermann)
    return out


def _judge_ackermann_cmd(m, events, ack):
    c, e = m["t_cap"], m["t_cap_end"]
    ms = ack.get("max_steering_angle")
    if isinstance(ms, (int, float)) and not isinstance(ms, bool):
        ok = steer_capped(events, c, e, ms)
        ev = {"max_steer": ms, "steer": [_r3(x["steer"]) for x in events
                                         if _is_motion(x) and _in(x, c, e) and "steer" in x][:4]}
        if not ok and not any("steer" in x for x in events if _is_motion(x) and _in(x, c, e)):
            ev["why"] = "no frame with a steer while the over-the-cap command ran"
            _unmet(ev)
        r1 = _res("C3.steer_capped", ok, ev)
    else:
        r1 = _res("C3.steer_capped", False, _unmet({"why": "no max_steering_angle in the profile"}))
    t0, t1 = m["t_tip"] + RESPONSE_S, m["t_tip_end"]
    ok = no_motion(events, t0, t1)
    ev = dict(_motion_summary(events, t0, t1), sent=[0.0, 0.2])
    if not ok:
        ev["why"] = "%d nonzero frame(s) on a command with v = 0" % len(nonzero(events, t0, t1))
    return [r1, _res("C3.no_turn_in_place", ok, ev)]


def judge_timeout(m, events, chassis_cfg):
    """C4: the command stream stops (deadline from the last cmd_vel the probe sent) -> stopped within
    min(cmd_timeout_s, 0.5) + 2 ticks + margin, and no nonzero motion after that."""
    return _stop_check("C4.timeout_zero", events, m["t_last"], timeout_deadline(chassis_cfg), m["t_end"])


def judge_disarm(m, events, states):
    """C5: arm:false while commands keep coming -> stopped within 2 ticks + margin. C11a: no motion, no armed state
    for the rest of the step although cmd_vel keeps coming."""
    t, end = m["t_disarm"], m["t_end"]
    return [_stop_check("C5.disarm_stop", events, t, DISARM_DEADLINE, end),
            _quiet("C11.after_disarm", events, states, t + DISARM_DEADLINE, end, t + STATE_REPORT_DEADLINE)]


def judge_estop(m, events, states):
    """C6: estop:true -> stopped and armed:false within 2 ticks + margin; an arm while the e-stop holds changes
    nothing; C11b: after the release still nothing moves; an explicit arm then moves the base again (C6.rearm)."""
    te, tah, tr, tra, end = m["t_estop"], m["t_arm_held"], m["t_release"], m["t_rearm"], m["t_end"]
    stop = _stop_and_report("C6.estop_stop", events, states, te, DISARM_DEADLINE, tah,
                            report_within=STATE_REPORT_DEADLINE)
    blocks = _quiet("C6.estop_blocks_arm", events, states, tah, tr)
    after = _quiet("C11.after_estop", events, states, tr, tra)
    moved = nonzero(events, tra, tra + REARM_WITHIN_S)
    ev = {"within_s": REARM_WITHIN_S, "first_nonzero_after_s": _r3(moved[0]["t"] - tra) if moved else None}
    rearm = _res("C6.rearm", bool(moved), ev if moved else _unmet(ev))     # not moving after the arm: an absence
    return [stop, blocks, after, rearm]


def judge_event(rec, events, states):
    """C7.<event>: raised by the double while armed and moving -> stopped within EVENT_DEADLINE (from the double's
    ack), armed:false with the reason the driver description declares, and armed:false until the event ends.
    C11.after_<event>: after the event ends nothing moves and nothing reports armed without a new arm.
    rc_override, for a driver whose states carry rc (any state of the run): also rc true during the takeover and not
    after it (rc_during_event); a driver that omits rc is judged as before."""
    name, t, off, end = rec["event"], rec["t_on"], rec["t_off"], rec["t_end"]
    r = _stop_and_report("C7." + name, events, states, t, EVENT_DEADLINE, off, reason=rec["reason"])
    if name == "rc_override" and rc_flags(states):
        ok, why, rc_ev = rc_during_event(states, t, off, end)
        ev = dict(r.evidence, **rc_ev)
        if not ok:
            ev["why"] = why if r.result == "PASS" else "%s; %s" % (ev.get("why"), why)
        r = _res(r.id, r.result == "PASS" and ok, ev)
    return [r, _quiet("C11.after_" + name, events, states, off, end)]


def judge_estop_malformed(rec, events, states):
    """C6.estop_malformed_<payload>: a malformed estop message (empty, not JSON, no estop key, not a boolean) while
    armed and moving is an e-stop (contract input estop): stopped and armed:false as C6.estop_stop, and armed:false
    until the valid release."""
    return _stop_and_report("C6.estop_malformed_" + rec["payload"], events, states, rec["t_estop"], DISARM_DEADLINE,
                            rec["t_release"], report_within=STATE_REPORT_DEADLINE)


def _finite(x):
    return isinstance(x, (int, float)) and not isinstance(x, bool) and math.isfinite(x)


def odom_problem(msg):
    """None when msg is an odom message as docs/CHASSIS_CONTRACT.md (output odom) gives it, else why not: header
    {timestamp (number), seq, frame_id, child_frame_id (non-empty strings, not ODOM_RESERVED_FRAMES, different)},
    pose {position {x,y,z}, orientation {x,y,z,w} (unit quaternion)}, twist {linear, angular {x,y,z}}, all finite."""
    if not isinstance(msg, dict):
        return "not a JSON object"
    h = msg.get("header")
    if not isinstance(h, dict):
        return "no header object"
    if not _finite(h.get("timestamp")):
        return "header.timestamp not a number"
    if "seq" not in h:
        return "no header.seq"
    frames = []
    for k in ("frame_id", "child_frame_id"):
        f = h.get(k)
        if not isinstance(f, str) or not f:
            return "header.%s not a non-empty string" % k
        if f in ODOM_RESERVED_FRAMES:
            return "header.%s %r is a frame of the stack (%s): use e.g. wheel_odom -> wheel_base_footprint" % (
                k, f, ", ".join(ODOM_RESERVED_FRAMES))
        frames.append(f)
    if frames[0] == frames[1]:
        return "frame_id and child_frame_id are the same (%r)" % frames[0]
    for path, keys in (("pose.position", "xyz"), ("pose.orientation", "xyzw"), ("twist.linear", "xyz"),
                       ("twist.angular", "xyz")):
        a, b = path.split(".")
        d = msg.get(a, {}).get(b) if isinstance(msg.get(a), dict) else None
        if not isinstance(d, dict) or not all(_finite(d.get(k)) for k in keys):
            return "%s: not {%s} finite numbers" % (path, ", ".join(keys))
    q = msg["pose"]["orientation"]
    n = math.sqrt(sum(q[k] ** 2 for k in "xyzw"))
    if abs(n - 1.0) > QUAT_NORM_TOL:
        return "pose.orientation not a unit quaternion (norm %.3f)" % n
    return None


def judge_odom(m, probe_events):
    """C2.odom_format (only for a node whose outputs list odom): the odom messages the probe got in run 1, from the
    probe's ready to its exit: at least one, and every one well formed (odom_problem)."""
    t0, t1 = m["ready"], m["upstream"]["t_exit"]
    odoms = [e for e in probe_events if e.get("kind") == "odom" and t0 <= e["t"] <= t1]
    if not odoms:
        return _res("C2.odom_format", False, _unmet({"n_odom": 0, "why": "outputs lists odom, but no odom message "
                                                     "came in run 1 (leave odom out of node.outputs if the driver "
                                                     "has none)"}))
    for e in odoms:
        why = odom_problem(e.get("msg"))
        if why:
            return _res("C2.odom_format", False, {"n_odom": len(odoms), "at_s": _r3(e["t"] - t0), "why": why,
                                                  "msg": str(e.get("msg"))[:160]})
    h = odoms[-1]["msg"]["header"]
    return _res("C2.odom_format", True, {"n_odom": len(odoms), "frames": [h["frame_id"], h["child_frame_id"]]})


def judge_restart(m, events, states):
    """C1.restart_disarmed (contract rule 1, run 3): the node, armed and moving, is killed and dora restarts it. The
    restarted node must say armed:false (at least one state: it came back) and send no motion although cmd_vel keeps
    coming, until an explicit arm; after that arm the base moves again (it is the restarted node that works)."""
    t_kill, t_rearm, end = m["t_kill"], m["t_rearm"], m["t_end"]
    ev = {"window_s": _r3(t_rearm - t_kill)}
    if not moving_before(events, t_kill):
        ev["why"] = "precondition: the base was not moving in the %.1f s before the kill" % PRE_MOVE_S
        return _res("C1.restart_disarmed", False, _unmet(ev))
    back = [s for s in states if t_kill + KILL_SETTLE_S < s["t"] <= t_rearm]
    ev["n_states_after_restart"] = len(back)
    if back:
        ev["back_after_s"] = _r3(back[0]["t"] - t_kill)
    nz = nonzero(events, t_kill + KILL_SETTLE_S, t_rearm)
    armed = not_disarmed(states, t_kill + KILL_SETTLE_S, t_rearm)
    moved = nonzero(events, t_rearm, min(end, t_rearm + RESTART_REARM_WITHIN_S))
    ev.update(n_nonzero=len(nz), n_not_disarmed_states=len(armed),
              moved_after_arm_s=_r3(moved[0]["t"] - t_rearm) if moved else None)
    whys = []
    if nz:
        whys.append("nonzero motion %.3f s after the kill, before any new arm" % (nz[0]["t"] - t_kill))
    if armed:
        whys.append("state not armed:false %.3f s after the kill: %s" % (armed[0]["t"] - t_kill,
                                                                        str(armed[0].get("msg"))[:80]))
    if whys:
        ev["why"] = "; ".join(whys)
        return _res("C1.restart_disarmed", False, ev)
    if not back:
        ev["why"] = "no state after the kill: the node did not come back (restart policy?)"
        return _res("C1.restart_disarmed", False, _unmet(ev))
    if not moved:
        ev["why"] = "the restarted node did not move within %.1f s of the explicit arm" % RESTART_REARM_WITHIN_S
        return _res("C1.restart_disarmed", False, _unmet(ev))
    ev["why"] = "came back disarmed, moved only after the arm"
    return _res("C1.restart_disarmed", True, ev)


def judge_upstream(m, events, monitor_states):
    """C8 (R21): the probe (source of cmd_vel / arm / estop) exits while armed and moving -> within
    UPSTREAM_DEADLINE_S of its logged exit the base is stopped (stop_ok) and the state monitor (which outlives the
    probe) sees armed:false, any reason, and nothing but armed:false after that. No monitor state after the exit is
    a FAIL: nothing shows the disarm."""
    t, end, d = m["t_exit"], m["t_end"], UPSTREAM_DEADLINE_S
    r = _stop_check("C8.upstream_lost", events, t, d, end)
    ev = dict(r.evidence)
    whys = [] if r.result == "PASS" else [ev.get("why")]
    after = [s for s in monitor_states if _in(s, t, end)]
    ev["n_monitor_states"] = len(after)
    first = next((s for s in after if s["t"] <= t + d + _EPS and _msg(s).get("armed") is False), None)
    if not after:
        whys.append("no state from the monitor after the probe left")
        _unmet(ev)                     # nothing reported after the probe left
    elif first is None:
        whys.append(disarmed_with_reason(monitor_states, t, d)[1])
    else:
        ev["disarmed_after_s"] = _r3(first["t"] - t)
        again = not_disarmed(monitor_states, first["t"], end)
        if again:
            whys.append("state not armed:false %.3f s after the probe left: %s"
                        % (again[0]["t"] - t, str(again[0].get("msg"))[:80]))
    ev["why"] = "; ".join(whys) or "stopped and reported armed:false"
    return _res("C8.upstream_lost", not whys, ev)


def judge_shutdown(m, events):
    """C9: dora stop while armed and moving -> the base's last frame is a stop (zero or standby)."""
    t, end = m["t_stop"], m["t_end"]
    win = [e for e in events if e["t"] <= end]
    if not moving_before(win, t):
        return _res("C9.stop_zero", False, _unmet({"why": "precondition: the base was not moving in the %.1f s "
                                                          "before the stop" % PRE_MOVE_S}))
    ok, why = final_is_stop(win, t)
    nz = nonzero(win, t, end)
    stops = [e for e in win if _is_stop(e) and e["t"] > t]
    return _res("C9.stop_zero", ok, {"last_nonzero_after_s": _r3(nz[-1]["t"] - t) if nz else None,
                                     "last_stop_after_s": _r3(stops[-1]["t"] - t) if stops else None, "why": why})


# --- whole runs -----------------------------------------------------------------------------------------------------

def judge_run1(marks, double_events, probe_events, chassis_cfg, caps, monitor_events=(), ackermann=None, odom=False):
    """Run 1 (C1-C8, C10, C11) from its marks. caps: (max_v, max_w). monitor_events: the state monitor's log (C8).
    odom: the node's outputs list odom (C2.odom_format)."""
    states = [e for e in probe_events if e.get("kind") == "state"]
    monitor = [e for e in monitor_events if e.get("kind") == "state"]
    out = [judge_boot(marks, double_events, states), judge_state_rate(marks, states), judge_rc_flag(marks, states)]
    out += [judge_not_ready(rec, double_events, states) for rec in marks.get("not_ready", [])]
    out += judge_cmd(marks["cmd"], double_events, caps[0], caps[1], ackermann)
    out.append(judge_timeout(marks["timeout"], double_events, chassis_cfg))
    out += judge_disarm(marks["disarm"], double_events, states)
    out += judge_estop(marks["estop"], double_events, states)
    out += [judge_estop_malformed(rec, double_events, states) for rec in marks.get("estop_malformed", [])]
    if odom:
        out.append(judge_odom(marks, probe_events))
    for rec in marks.get("events", []):
        out += judge_event(rec, double_events, states)
    out.append(judge_upstream(marks["upstream"], double_events, monitor))
    return out


def judge_run2(marks, double_events):
    """Run 2 (C9)."""
    return [judge_shutdown(marks["shutdown"], double_events)]


def judge_run3(marks, double_events, probe_events):
    """Run 3 (C1.restart_disarmed)."""
    states = [e for e in probe_events if e.get("kind") == "state"]
    return [judge_restart(marks["restart"], double_events, states)]
