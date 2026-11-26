"""L4 live checklist on the real robot: run.py live <step>, one step per invocation, each only after the user's go.

It talks to the running navigation dataflow only through nav_command (tools/tracer_ctl.py send_command, UDP on
127.0.0.1:--port, default 9998) and reads only the dataflow's nav_logger run (the newest directory under $NAV_LOG_DIR,
default ~/nvme/tracer_nav/dora_logs; one <input>.jsonl per input, each line {"recv": wall time, "msg": {...}}).
Freshness compares recv with time.time().

Steps (results appended to <work>/live.json; exit 0 PASS, 1 FAIL, 2 refused or environment problem):
  preflight  sends nothing: L4.trust / L4.refine / L4.chassis, prints the pose
  arm        needs the latest preflight PASS, < 120 s old, same run, no e-stop latched; L4.arm
  goal       needs chassis + gate armed, no e-stop, the goal <= max_goal_dist_m from a fresh pose; L4.goal.
             Ctrl-C / SIGTERM / 60 s timeout / no reply / an internal error after the send, or the goal ending
             ABORTED / CANCELED: disarm once, first, then L4.goal FAIL. SUCCEEDED leaves the robot armed
  disarm     never refused; L4.disarm
  estop      needs the robot still (map_base spread < 1 cm over 1 s); L4.estop
  release    L4.release
  report     merges live.json (latest result per L4 id) into the check report -> report_l4.json
A refused step sends nothing. No step sends another step's command, retries, or chains into the next step."""
import argparse
import json
import math
import os
import re
import signal
import sys
import time
from dataclasses import asdict

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))))   # tools/
from tracer_ctl import send_command  # noqa: E402  (reused, not copied; tests replace live.send_command)

from conflib.kit import KitError, load_kit  # noqa: E402
from conflib.report import (CheckResult, EnvError, _brief, apply_exceptions, level_reached,  # noqa: E402
                            summary, write_report)
from conflib.static_checks import check_work_dir  # noqa: E402

DEFAULT_PORT = 9998
SEND_TIMEOUT_S = 1.0          # tracer_ctl's default: nav_command replies once the command is in the dataflow
TRUST_FRESH_S = 1.0
REFINE_FRESH_S = 2.0
CHASSIS_FRESH_S = 1.0
GATE_FRESH_S = 2.0            # cmd_gate publishes state on change and every 1 s
POSE_FRESH_S = 1.0
FUTURE_TOL_S = 0.5            # a row "from the future" beyond this means the clock stepped: not fresh
PREFLIGHT_MAX_AGE_S = 120.0
CONFIRM_S = 2.0               # arm / disarm / estop / release: the state must follow within this
GOAL_TIMEOUT_S = 60.0
ARRIVE_WINDOW_S = (0.5, 1.0)  # map_base averaged over this window after the terminal goal_status (live_drive goto)
STILL_WINDOW_S = 1.0
STILL_MAX_M = 0.01
READ_GRACE_S = 0.2            # keep reading this long past a window: the logger writes a row just after its recv
POLL_S = 0.1
GOAL_POLL_S = 0.2
TERMINAL = ("SUCCEEDED", "ABORTED", "CANCELED")
L4_IDS = ("L4.trust", "L4.refine", "L4.chassis", "L4.arm", "L4.goal", "L4.disarm", "L4.estop", "L4.release")
GO = "Run only after the user says go."
ID_RE = re.compile(r"[A-Za-z0-9_-]{1,64}")
RESEND_RE = re.compile(r".*-r\d+")      # goal_resume's resend ids: <id>-r<n>

_clock = time.time            # wall clock, the same one nav_logger stamps recv with
_sleep = time.sleep
_sent = []                    # commands handed to send_command during this invocation


class Refused(EnvError):
    """A precondition failed: nothing was sent (exit 2)."""


class _Abort(Exception):
    """After the goal went out: disarm first, then L4.goal FAIL with this evidence."""


class _Ended:
    """The goal ended ABORTED / CANCELED (R36): goal_resume could resend <id>-r<n> up to 120 s later and move the
    robot without a new go, so disarm first, then L4.goal FAIL."""

    def __init__(self, info):
        self.info = info


# ------------------------------------------------------------------------------------------------ the nav_logger run

def default_root():
    return os.path.expanduser(os.environ.get("NAV_LOG_DIR") or "~/nvme/tracer_nav/dora_logs")


def latest_run(root=None):
    """The newest run directory (by name: nav_logger names them <YYYYMMDD_HHMMSS> at dataflow start)."""
    root = default_root() if root is None else os.path.expanduser(str(root))
    try:
        names = sorted(n for n in os.listdir(root) if os.path.isdir(os.path.join(root, n)))
    except OSError as e:
        raise EnvError("nav_logger directory %s: %s" % (root, e.strerror or e))
    if not names:
        raise EnvError("no nav_logger run under %s (is the navigation dataflow running?)" % root)
    return os.path.join(root, names[-1])


def _num(v):
    return isinstance(v, (int, float)) and not isinstance(v, bool) and math.isfinite(v)


def _tail(path, nbytes):
    """Rows from the last nbytes of path (complete, parseable lines only) and whether that reached the file start."""
    with open(path, "rb") as f:
        f.seek(0, os.SEEK_END)
        size = f.tell()
        start = max(0, size - nbytes)
        f.seek(start)
        data = f.read(size - start)
    lines = data.split(b"\n")[:-1]     # the piece after the last newline is empty or a line still being written
    if start > 0:
        lines = lines[1:]              # the first piece may be cut
    rows = []
    for ln in lines:
        try:
            r = json.loads(ln)
        except ValueError:
            continue
        if isinstance(r, dict) and _num(r.get("recv")) and isinstance(r.get("msg"), dict):
            rows.append(r)
    return rows, start == 0


def _read_tail(run, name, enough, nbytes):
    path = os.path.join(str(run), name + ".jsonl")
    while True:
        try:
            rows, whole = _tail(path, nbytes)
        except FileNotFoundError:
            return []
        except OSError as e:
            raise EnvError("%s: %s" % (path, e.strerror or e))
        if whole or enough(rows):
            return rows
        nbytes *= 4


def last(run, name):
    """The last complete row of <run>/<name>.jsonl, or None."""
    rows = _read_tail(run, name, bool, 1 << 12)
    return rows[-1] if rows else None


def rows_since(run, name, since):
    """Rows of <run>/<name>.jsonl with recv >= since (reads back from the end only as far as needed)."""
    rows = _read_tail(run, name, lambda rs: bool(rs) and rs[0]["recv"] < since, 1 << 16)
    return [r for r in rows if r["recv"] >= since]


def _fresh(row, now, limit):
    return row is not None and -FUTURE_TOL_S <= now - row["recv"] <= limit


def _yaw_deg(q):
    return math.degrees(math.atan2(2 * (q["w"] * q["z"] + q["x"] * q["y"]), 1 - 2 * (q["y"] ** 2 + q["z"] ** 2)))


def _pose(row):
    """(x, y, yaw_deg) of a map_base row, or None."""
    try:
        p = row["msg"]["pose"]
        out = (float(p["position"]["x"]), float(p["position"]["y"]), _yaw_deg(p["orientation"]))
    except (KeyError, TypeError, ValueError):
        return None
    return out if all(math.isfinite(v) for v in out) else None


def _is_zero(v):
    return _num(v) and v == 0


# ------------------------------------------------------------------------------------------------ preflight

def _r(cid, ok, evidence):
    return CheckResult(cid, 4, "L4 " + cid[3:], "PASS" if ok else "FAIL", evidence)


def preflight(run, now):
    """L4.trust (status 0, <= 1 s old), L4.refine (TRACKING..., <= 2 s), L4.chassis (not armed, no fault, <= 1 s)."""
    out = []
    tr = last(run, "trust")
    if tr is None:
        out.append(_r("L4.trust", False, "no trust in %s" % run))
    else:
        m = tr["msg"]
        out.append(_r("L4.trust", _is_zero(m.get("status")) and _fresh(tr, now, TRUST_FRESH_S),
                      {"status": m.get("status"), "reason": m.get("reason"), "age_s": round(now - tr["recv"], 2)}))
    rs = last(run, "refine_state")
    if rs is None:
        out.append(_r("L4.refine", False, "no refine_state in %s" % run))
    else:
        st = rs["msg"].get("state")
        out.append(_r("L4.refine", isinstance(st, str) and st.startswith("TRACKING") and
                      _fresh(rs, now, REFINE_FRESH_S), {"state": st, "age_s": round(now - rs["recv"], 2)}))
    cs = last(run, "chassis_state")
    if cs is None:
        out.append(_r("L4.chassis", False, "no chassis_state in %s" % run))
    else:
        m = cs["msg"]
        no_fault = m.get("error_code") is None or _is_zero(m.get("error_code"))
        out.append(_r("L4.chassis", m.get("armed") is False and no_fault and _fresh(cs, now, CHASSIS_FRESH_S),
                      {"armed": m.get("armed"), "error_code": m.get("error_code"), "reason": m.get("reason"),
                       "age_s": round(now - cs["recv"], 2)}))
    return out


# ------------------------------------------------------------------------------------------------ live.json

def _live_path(work):
    return os.path.join(work, "live.json")


def load_entries(work):
    p = _live_path(work)
    if not os.path.exists(p):
        return []
    try:
        with open(p) as f:
            d = json.load(f)
    except (OSError, ValueError) as e:
        raise EnvError("%s: cannot read: %s" % (p, e))
    if not isinstance(d, list) or not all(isinstance(e, dict) and isinstance(e.get("results", []), list)
                                          for e in d):
        raise EnvError("%s: not a list of entries" % p)
    return d


def append_entry(work, entry):
    entries = load_entries(work)
    entries.append(entry)
    p = _live_path(work)
    try:
        os.makedirs(work, exist_ok=True)
        with open(p + ".tmp", "w") as f:
            json.dump(entries, f, indent=2, ensure_ascii=False)
            f.write("\n")
        os.replace(p + ".tmp", p)
    except OSError as e:
        raise EnvError("cannot write %s: %s" % (p, e.strerror or e))


def _out(s=""):
    print(s, flush=True)


def _record(a, step, results, **extra):
    """Print the results, append them to live.json; 0 when all PASS, else 1."""
    for r in results:
        _out("%s %s — %s" % (r.result, r.id, _brief(r.evidence, 160)))
    entry = {"step": step, "time": _clock()}
    entry.update(extra)
    entry["results"] = [asdict(r) for r in results]
    append_entry(a.work, entry)
    return 0 if results and all(r.result == "PASS" for r in results) else 1


# ------------------------------------------------------------------------------------------------ sending

def _send(msg, port):
    """Hand one command to send_command: (reply, problem); problem None = nav_command confirmed it. Never retries;
    only KeyboardInterrupt passes through."""
    _sent.append(msg.get("cmd"))
    try:
        reply = send_command(msg, port, SEND_TIMEOUT_S)
    except Exception as e:       # noqa: BLE001  (a raising send is "not confirmed", never a retry)
        return None, "not confirmed: %s: %s" % (type(e).__name__, e)
    if reply is None:
        return None, "not confirmed: no reply from nav_command on 127.0.0.1:%d within %g s" % (port, SEND_TIMEOUT_S)
    if not isinstance(reply, dict) or not reply.get("ok"):
        return reply, "rejected by nav_command: %s" % json.dumps(reply)
    return reply, None


def _first_line(step, port, run):
    _out("live %s: nav_command UDP 127.0.0.1:%d, log %s" % (step, port, run or "(not found)"))


def _await(run, stream, t0, field, want):
    """The first <stream> row received in (t0, t0 + CONFIRM_S] with msg[field] is want, and the last such row seen."""
    seen = None
    while True:
        rows = [r for r in rows_since(run, stream, t0) if t0 < r["recv"] <= t0 + CONFIRM_S]
        for r in rows:
            if r["msg"].get(field) is want:
                return r, r
        if rows:
            seen = rows[-1]
        if _clock() > t0 + CONFIRM_S + READ_GRACE_S:
            return None, seen
        _sleep(POLL_S)


def _command_step(a, step, run, stream, field, want, extra=None):
    """Send {"cmd": step} once. PASS: nav_command confirmed it and <stream>.<field> is want within CONFIRM_S."""
    cid = "L4." + step
    _first_line(step, a.port, run)
    t0 = _clock()
    try:
        reply, problem = _send({"cmd": step}, a.port)
        hit, seen = _await(run, stream, t0, field, want)
    except KeyboardInterrupt:
        return _record(a, step, [CheckResult(cid, 4, "L4 " + step, "FAIL", "interrupted")], run=run, port=a.port)
    ev = {"reply": problem or "confirmed",
          "%s.%s" % (stream, field): None if seen is None else seen["msg"].get(field),
          "after_s": None if hit is None else round(hit["recv"] - t0, 2)}
    ev.update(extra or {})
    if hit is None:
        ev["want"] = "%s.%s %s within %g s" % (stream, field, json.dumps(want), CONFIRM_S)
    return _record(a, step, [_r(cid, problem is None and hit is not None, ev)], run=run, port=a.port)


# ------------------------------------------------------------------------------------------------ steps

def step_preflight(a):
    run = latest_run()
    _out("live preflight: log %s (reads only, sends nothing)" % run)
    now = _clock()
    rs = preflight(run, now)
    mb = last(run, "map_base")
    pose = _pose(mb) if mb else None
    if pose:
        _out("  pose: (%.3f, %.3f, %.1f deg), %.2f s old" % (pose[0], pose[1], pose[2], now - mb["recv"]))
    else:
        _out("  pose: none (no map_base in the log)")
    return _record(a, "preflight", rs, run=run, pose=[round(v, 3) for v in pose] if pose else None,
                   pose_age_s=round(now - mb["recv"], 2) if mb else None)


def step_arm(a):
    run = latest_run()
    now = _clock()
    pre = [e for e in load_entries(a.work) if e.get("step") == "preflight" and e.get("results")]
    if not pre:
        raise Refused("no preflight in %s: run `live preflight` first" % _live_path(a.work))
    p = pre[-1]
    age = now - p["time"] if _num(p.get("time")) else float("inf")
    if not all(isinstance(r, dict) and r.get("result") == "PASS" for r in p["results"]):
        raise Refused("the latest preflight (%.0f s ago) did not PASS" % age)
    if not 0 <= age < PREFLIGHT_MAX_AGE_S:
        raise Refused("the latest preflight is %.0f s old (limit %.0f s): run `live preflight` again"
                      % (age, PREFLIGHT_MAX_AGE_S))
    if p.get("run") != run:
        raise Refused("the preflight read %s but the newest run is %s (dataflow restarted?): run `live preflight` "
                      "again" % (p.get("run"), run))
    gs = last(run, "gate_state")
    if gs is not None and gs["msg"].get("estop") is True:
        raise Refused("the e-stop is latched (gate_state.estop true): the gate ignores arm until `live release`")
    return _command_step(a, "arm", run, "chassis_state", "armed", True, {"preflight_age_s": round(age, 1)})


def _goal_ends(run, gid, since):
    """Terminal goal_status rows for gid (or its goal_resume resends <gid>-r<n>) received at or after since."""
    resend = re.compile(re.escape(gid) + r"-r\d+")
    return [r for r in rows_since(run, "goal_status", since)
            if r["msg"].get("state") in TERMINAL and isinstance(r["msg"].get("id"), str)
            and (r["msg"]["id"] == gid or resend.fullmatch(r["msg"]["id"]))]


def _goal_run(run, port, msg, yaw_deg):
    """Send the goal, wait for its end, measure the arrival error (live_drive.py goto). Raises _Abort or
    KeyboardInterrupt, returns _Ended (both: disarm needed), else the L4.goal CheckResult."""
    gid, x, y = msg["id"], msg["x"], msg["y"]
    t0 = _clock()
    reply, problem = _send(msg, port)
    if reply is None:
        raise _Abort(problem)          # it may be in the dataflow with nobody watching it
    base = {"id": gid, "goal": [x, y, yaw_deg]}
    if problem:
        return _r("L4.goal", False, dict(base, reply=problem))
    while True:
        ends = _goal_ends(run, gid, t0)
        if ends:
            break
        if _clock() >= t0 + GOAL_TIMEOUT_S:
            raise _Abort("timeout")
        _sleep(GOAL_POLL_S)
    end = ends[0]
    ts = end["recv"]
    base.update(state=end["msg"]["state"], reason=end["msg"].get("reason"), status_id=end["msg"]["id"],
                t_s=round(ts - t0, 1))
    if base["state"] != "SUCCEEDED":
        return _Ended(base)
    while _clock() < ts + ARRIVE_WINDOW_S[1] + READ_GRACE_S:
        _sleep(GOAL_POLL_S)
    w = [p for p in (_pose(r) for r in rows_since(run, "map_base", ts + ARRIVE_WINDOW_S[0])
                     if r["recv"] <= ts + ARRIVE_WINDOW_S[1]) if p]
    if not w:
        return _r("L4.goal", False, dict(base, error="no map_base pose %g-%g s after SUCCEEDED" % ARRIVE_WINDOW_S))
    mx = sum(p[0] for p in w) / len(w)
    my = sum(p[1] for p in w) / len(w)
    mw = math.degrees(math.atan2(sum(math.sin(math.radians(p[2])) for p in w),
                                 sum(math.cos(math.radians(p[2])) for p in w)))
    e = math.hypot(mx - x, my - y)
    ey = abs((mw - yaw_deg + 180) % 360 - 180)
    return _r("L4.goal", True, dict(base, pose=[round(mx, 3), round(my, 3), round(mw, 2)], err_cm=round(100 * e, 1),
                                    err_deg=round(ey, 2), n=len(w)))


def _stop_handler(signum, frame):
    """Ctrl-C / SIGTERM while a goal is out: the first one counts, later ones are ignored until the disarm is out."""
    _ignore_signals()
    raise KeyboardInterrupt


def _set_handler(sig, h):
    if h is None:                    # getsignal(): a handler not set from Python; leave it
        return None
    try:
        return signal.signal(sig, h)
    except ValueError:               # not the main thread
        return None


def _ignore_signals():
    _set_handler(signal.SIGINT, signal.SIG_IGN)
    _set_handler(signal.SIGTERM, signal.SIG_IGN)


def _disarm_after_goal(port):
    """The one disarm of a goal that did not end SUCCEEDED (signals already ignored); never retried."""
    _, problem = _send({"cmd": "disarm"}, port)
    if problem:
        _out("DISARM NOT CONFIRMED (%s): use the remote to stop the robot now." % problem)
    else:
        _out("disarm sent and confirmed by nav_command")
    return problem


def step_goal(a):
    vals = {"--x": a.x, "--y": a.y, "--yaw-deg": a.yaw_deg}
    for k, v in vals.items():
        if not math.isfinite(v):
            raise Refused("%s %r is not a finite number" % (k, v))
    gid = a.id if a.id is not None else "l4-%d" % int(_clock())
    if not ID_RE.fullmatch(gid) or RESEND_RE.fullmatch(gid):
        raise Refused("--id %r: use [A-Za-z0-9_-], at most 64, not ending in -r<n> (goal_resume's resend ids)" % gid)
    run = latest_run()
    try:
        max_d = load_kit(a.repo, a.robot)["live"]["max_goal_dist_m"]
    except KitError as e:
        raise EnvError(str(e))
    now = _clock()
    cs = last(run, "chassis_state")
    if not _fresh(cs, now, CHASSIS_FRESH_S):
        raise Refused("no chassis_state within %g s in %s" % (CHASSIS_FRESH_S, run))
    if cs["msg"].get("armed") is not True:
        raise Refused("the chassis is not armed (chassis_state.armed %s): run `live arm` first"
                      % json.dumps(cs["msg"].get("armed")))
    gs = last(run, "gate_state")
    if not _fresh(gs, now, GATE_FRESH_S):
        raise Refused("no gate_state within %g s in %s" % (GATE_FRESH_S, run))
    if gs["msg"].get("armed") is not True or gs["msg"].get("estop") is not False:
        raise Refused("the gate is not armed or its e-stop is set (gate_state armed %s, estop %s, reason %s)"
                      % (json.dumps(gs["msg"].get("armed")), json.dumps(gs["msg"].get("estop")),
                         json.dumps(gs["msg"].get("reason"))))
    mb = last(run, "map_base")
    pose = _pose(mb) if _fresh(mb, now, POSE_FRESH_S) else None
    if pose is None:
        raise Refused("no map_base pose within %g s in %s" % (POSE_FRESH_S, run))
    d = math.hypot(a.x - pose[0], a.y - pose[1])
    if not d <= max_d:
        raise Refused("the goal is %.2f m from the robot at (%.3f, %.3f); max_goal_dist_m is %g "
                      "(robots/%s/kit.yaml)" % (d, pose[0], pose[1], max_d, a.robot))
    msg = {"cmd": "goal", "x": a.x, "y": a.y, "yaw": math.radians(a.yaw_deg), "id": gid}
    _first_line("goal", a.port, run)
    _out("  goal %s: (%.3f, %.3f, %.1f deg), %.2f m from the robot at (%.3f, %.3f, %.1f deg); waiting up to %g s, "
         "Ctrl-C disarms" % (gid, a.x, a.y, a.yaw_deg, d, pose[0], pose[1], pose[2], GOAL_TIMEOUT_S))
    prev = (signal.getsignal(signal.SIGINT), signal.getsignal(signal.SIGTERM))
    try:
        _set_handler(signal.SIGINT, _stop_handler)
        _set_handler(signal.SIGTERM, _stop_handler)
        try:
            result = _goal_run(run, a.port, msg, a.yaw_deg)
            _ignore_signals()      # inside the try: a Ctrl-C up to here still ends in the disarm below
        except KeyboardInterrupt:
            result = _Abort("interrupted")
        except _Abort as e:
            result = e
        except Exception as e:     # noqa: BLE001  (a bug or an unreadable log must not leave the goal unwatched)
            result = _Abort("error: %s: %s" % (type(e).__name__, e))
        _ignore_signals()          # from here on nothing interrupts: the disarm and the record go out whole
        extra = {"run": run, "port": a.port, "goal": [a.x, a.y, a.yaw_deg], "id": gid, "dist_m": round(d, 3)}
        if isinstance(result, _Abort):
            problem = _disarm_after_goal(a.port)
            return _record(a, "goal", [CheckResult("L4.goal", 4, "L4 goal", "FAIL", str(result))],
                           disarm=problem or "confirmed", **extra)
        if isinstance(result, _Ended):
            problem = _disarm_after_goal(a.port)
            i = result.info
            ev = {"state": i["state"], "reason": i["reason"], "disarmed": problem is None}
            return _record(a, "goal", [CheckResult("L4.goal", 4, "L4 goal", "FAIL", ev)],
                           disarm=problem or "confirmed", status_id=i["status_id"], t_s=i["t_s"], **extra)
        rc = _record(a, "goal", [result], **extra)
        _out("the robot is still armed: next step `live disarm`")
        return rc
    finally:
        _set_handler(signal.SIGINT, prev[0])
        _set_handler(signal.SIGTERM, prev[1])


def step_disarm(a):
    """Never refused: it only makes the robot safer. Without a log to verify it: sent, then exit 2."""
    try:
        run = latest_run()
    except EnvError as e:
        _first_line("disarm", a.port, None)
        _, problem = _send({"cmd": "disarm"}, a.port)
        raise EnvError("disarm sent (%s) but not verified: %s" % (problem or "confirmed", e))
    return _command_step(a, "disarm", run, "chassis_state", "armed", False)


def step_estop(a):
    run = latest_run()
    now = _clock()
    pts = [p for p in (_pose(r) for r in rows_since(run, "map_base", now - STILL_WINDOW_S)
                       if r["recv"] <= now + FUTURE_TOL_S) if p]
    if len(pts) < 2:
        raise Refused("fewer than 2 map_base poses in the last %g s: cannot tell that the robot is still"
                      % STILL_WINDOW_S)
    spread = max(math.hypot(p[0] - q[0], p[1] - q[1]) for p in pts for q in pts)
    if not spread < STILL_MAX_M:
        raise Refused("the robot is moving: map_base spread %.1f cm over %g s (limit %g cm)"
                      % (100 * spread, STILL_WINDOW_S, 100 * STILL_MAX_M))
    return _command_step(a, "estop", run, "gate_state", "estop", True, {"spread_cm": round(100 * spread, 2)})


def step_release(a):
    return _command_step(a, "release", latest_run(), "gate_state", "estop", False)


def step_report(a):
    path = os.path.abspath(a.check_report or os.path.join(a.work, "report.json"))
    try:
        with open(path) as f:
            d = json.load(f)
        meta = d.get("meta") or {}
        base = [CheckResult(**r) for r in d["results"]]
    except (OSError, ValueError, KeyError, TypeError, AttributeError) as e:
        raise EnvError("check report %s: cannot read (%s): run `run.py check --level 2` first" % (path, e))
    if meta.get("robot") != a.robot:
        raise EnvError("check report %s is for robot %r, not %r" % (path, meta.get("robot"), a.robot))
    if meta.get("site") != a.site:
        raise EnvError("check report %s is for site %r, not %r" % (path, meta.get("site"), a.site))
    entries = load_entries(a.work)
    if not entries:
        raise EnvError("no live results in %s: run the live steps first" % _live_path(a.work))
    latest, when = {}, {}
    for e in entries:                  # file order = time order: a later result replaces an earlier one
        for r in e.get("results") or []:
            if r.get("id") in L4_IDS:
                try:
                    latest[r["id"]] = CheckResult(**r)
                except TypeError as err:
                    raise EnvError("%s: bad result %r: %s" % (_live_path(a.work), r, err))
                when[r["id"]] = e.get("time")
    l4 = [latest.get(i) or CheckResult(i, 4, "L4 " + i[3:], "SKIP", "not run (no result in live.json)")
          for i in L4_IDS]
    l4 = apply_exceptions(l4, [x for x in meta.get("exceptions") or [] if x.get("approved_by")])
    merged = [r for r in base if r.level != 4] + l4
    out = os.path.join(os.path.dirname(path), "report_l4.json")
    m = dict(meta, requested_level=4, live={"file": _live_path(a.work), "check_report": path, "result_time": when})
    try:
        write_report(out, m, merged)
    except OSError as e:
        raise EnvError("cannot write %s: %s" % (out, e.strerror or e))
    _out(summary(merged))
    _out("report: %s" % out)
    lv = level_reached(merged)
    return 0 if lv == 4 and not any(r.result == "FAIL" for r in merged) else 1


STEPS = {"preflight": step_preflight, "arm": step_arm, "goal": step_goal, "disarm": step_disarm,
         "estop": step_estop, "release": step_release, "report": step_report}


def cmd_live(a):
    del _sent[:]
    if getattr(a, "port", None) is not None and not 1 <= a.port <= 65535:
        raise EnvError("--port %d: not a UDP port" % a.port)
    a.work = os.path.abspath(a.work or os.path.join(os.environ.get("TMPDIR") or "/tmp", "conformance", a.robot))
    check_work_dir(a.repo, a.work)
    try:
        return STEPS[a.step](a)
    except Refused as e:
        print("REFUSED (nothing sent): %s" % e, file=sys.stderr)
        try:
            append_entry(a.work, {"step": a.step, "time": _clock(), "refused": str(e), "results": []})
        except EnvError:
            pass
        return 2
    except KeyboardInterrupt:
        if not _sent:
            print("interrupted: nothing sent", file=sys.stderr)
            return 2
        print("interrupted after sending %s: result not recorded" % ", ".join(_sent), file=sys.stderr)
        return 1


# ------------------------------------------------------------------------------------------------ command line

def add_parser(sub, repo):
    """run.py's `live` subcommand."""
    p = sub.add_parser("live", help="L4 on the real robot: one checklist step per call (sends to nav_command)",
                       description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    steps = p.add_subparsers(dest="step", required=True, metavar="STEP")
    common = argparse.ArgumentParser(add_help=False)
    common.add_argument("--robot", default="tracer_mini", help="profile robot (default: %(default)s)")
    common.add_argument("--work", help="work directory holding live.json (default: $TMPDIR/conformance/<robot>)")
    common.add_argument("--repo", default=repo, help="repository root (default: %(default)s)")
    port = argparse.ArgumentParser(add_help=False)
    port.add_argument("--port", type=int, default=DEFAULT_PORT,
                      help="nav_command UDP port on 127.0.0.1 (default: %(default)s)")

    def step(name, desc, parents):
        return steps.add_parser(name, help=desc.splitlines()[0], description=desc, parents=parents,
                                formatter_class=argparse.RawDescriptionHelpFormatter)

    step("preflight", "Reads the live log (sends nothing): L4.trust, L4.refine, L4.chassis; prints the pose.",
         [common])
    step("arm", "Sends arm. " + GO + "\nNeeds the latest preflight PASS, < 120 s old, on the same run, and no "
         "e-stop latched;\nL4.arm PASS when chassis_state.armed is true within 2 s.", [common, port])
    g = step("goal", "Sends one goal and waits for it. " + GO + "\nNeeds chassis and gate armed, no e-stop, the goal "
             "<= live.max_goal_dist_m (kit.yaml)\nfrom a fresh pose. Ctrl-C, SIGTERM, the 60 s timeout or the goal "
             "ending\nABORTED / CANCELED: disarm first, then L4.goal FAIL.", [common, port])
    g.add_argument("--x", type=float, required=True, help="goal x in the map frame (m)")
    g.add_argument("--y", type=float, required=True, help="goal y in the map frame (m)")
    g.add_argument("--yaw-deg", type=float, required=True, help="goal heading (degrees)")
    g.add_argument("--id", help="goal id (default: l4-<unix time>)")
    step("disarm", "Sends disarm (never refused); L4.disarm PASS when chassis_state.armed is false within 2 s.",
         [common, port])
    step("estop", "Sends estop; needs the robot still (map_base spread < 1 cm over 1 s).\nL4.estop PASS when "
         "gate_state.estop is true within 2 s.", [common, port])
    step("release", "Sends release; L4.release PASS when gate_state.estop is false within 2 s.", [common, port])
    r = step("report", "Merges live.json (latest result per L4 id) into the check report: report_l4.json.", [])
    r.add_argument("--robot", required=True)
    r.add_argument("--site", required=True)
    r.add_argument("--work", help="work directory holding live.json (default: $TMPDIR/conformance/<robot>)")
    r.add_argument("--check-report", help="the check report (default: <work>/report.json)")
    r.add_argument("--repo", default=repo, help="repository root (default: %(default)s)")
    p.set_defaults(fn=cmd_live)
    return p
