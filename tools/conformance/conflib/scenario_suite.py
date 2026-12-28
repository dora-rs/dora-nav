"""Scenario runs in simulation (tools/conformance/scenarios/*.yaml): one goal (or a sequence of goals, each from where
the previous one ended, like a session on the car) from a start pose, repeated over N runs
with seeded sim realism (sim2d actuator / pose_error, tools/profile/profile_lib/schema.py SIM2D_SPEC). Not a
conformance level and separate from L2 (which stays as it is): it measures, per run, the goal's end, the time, the
final pose and heading (the sim's truth), the time per controller phase and the planned path, and over the runs the
success rate. First use: the Hunter's U-turn (scenarios/hunter_uturn.yaml, docs/superpowers/plans/2026-11-29-uturn.md).

Each run is its own dataflow conf-<robot_id>-scenario in <work>/run_<k>: the L2 sim stack (sim_suite.sim_dataflow:
sim2d, an idle sim_mission, nav_command on UDP 19997 / 19999, goal_resume, the robot's planner, pure_pursuit,
cmd_gate) without the Studio bridge, plus nodes/scenario_recorder.py. sim2d gets <work>/run_<k>/sim2d.json: the
profile's render plus the scenario's sim2d groups (pose_error.seed = k) and its start. A run: nav_command answers ->
arm (operator port 19997) -> the goal -> the first path for it sets the wait (scenario wait) -> its terminal state or
the wait's end (then cancel: TIMEOUT) -> (a sequence: the next goal after a SUCCEEDED one, else the run ends) ->
disarm, dora stop. Between runs the Jetson's thermal zones are read and the
next run waits while one is above THERMAL_PAUSE_MC.

Files: <work>/gen (the render), <work>/run_<k>/{sim2d.json, conf_scenario.yml, recorder.jsonl, result.json,
out/<uuid>/log_<node>.jsonl}, <work>/scenario_report.json, <work>/summary.txt (one line per run, like the
investigation's batch1.log, and the totals).

Refusals (EnvError, exit 2) as L2's: a stack binary missing, a conf-* dataflow running, a test port taken, the site's
map missing; also a bad scenario file. Never touched: the car's dataflows, UDP 9998 / 9999."""
import glob
import json
import math
import os
import re
import shutil
import sys
import time

import yaml

from conflib import dora_util, stop_signals
from conflib.report import EnvError
from conflib.sim_suite import (BRIDGE_NODE, NAV_PORT, _profile, check_leftovers, check_stack, read_node_log,
                               sim_dataflow)
from conflib.static_checks import check_work_dir

HERE = os.path.dirname(os.path.abspath(__file__))
CONF_DIR = os.path.dirname(HERE)
RECORDER = os.path.join(CONF_DIR, "nodes", "scenario_recorder.py")

READY_WITHIN_S = 30.0           # nav_command answers with a fresh gate state
ARMED_WITHIN_S = 5.0
POLL_S = 0.25
FLUSH_S = 1.0                   # after the end: the last messages reach the recorder and the logs
THERMAL_PAUSE_MC = 90000        # milli-degC: a run starts only below this (CLAUDE.md: stop above 90 C)
THERMAL_RESUME_MC = 85000
THERMAL_GLOB = "/sys/devices/virtual/thermal/thermal_zone*/temp"
WHY_RE = re.compile(r"^\[pure_pursuit\] ([a-z_]+)$")
REPLAN_RE = re.compile(r"^\[pure_pursuit\] replan \d+ \(([a-z_]+)\) for goal (\S+)$")   # Ackermann replan requests
TERMINAL = ("SUCCEEDED", "ABORTED", "CANCELED")
WAIT_KEYS = ("base_s", "per_m_s", "per_cusp_s", "cap_s", "no_path_s")
TOP_KEYS = ("scenario", "robot", "site", "goal", "start", "seeds", "wait", "sim2d")

# monkeypatched by the unit tests
_now = time.time
_sleep = time.sleep


def flow_name(robot_id):
    return "conf-%s-scenario" % robot_id


# --- the scenario file ----------------------------------------------------------------------------------------------

def _need_num(d, key, where, positive=False):
    v = d.get(key)
    if isinstance(v, bool) or not isinstance(v, (int, float)) or not math.isfinite(v) or v < 0 or (positive and v <= 0):
        raise EnvError("%s: %s: expected a number %s 0, got %r" % (where, key, ">" if positive else ">=", v))
    return float(v)


def load_scenario(path):
    """The scenario file (scenarios/hunter_uturn.yaml documents the keys), validated; EnvError naming the field."""
    from profile_lib.schema import ProfileError, validate_sim2d
    try:
        with open(path) as f:
            d = yaml.safe_load(f)
    except (OSError, yaml.YAMLError) as e:
        raise EnvError("scenario %s: cannot read: %s" % (path, e))
    if not isinstance(d, dict):
        raise EnvError("scenario %s: top level must be a mapping" % path)
    for k in d:
        if k not in TOP_KEYS:
            raise EnvError("scenario %s: %s: unknown field (known: %s)" % (path, k, ", ".join(TOP_KEYS)))
    for k in ("scenario", "robot", "site"):
        if not isinstance(d.get(k), str) or not d[k]:
            raise EnvError("scenario %s: %s: expected a non-empty string, got %r" % (path, k, d.get(k)))
    goal = d.get("goal")
    seq = goal if isinstance(goal, list) else [goal]
    if not seq or not all(isinstance(g, str) and g for g in seq):
        raise EnvError("scenario %s: goal: expected a non-empty string or a non-empty list of them, got %r"
                       % (path, goal))
    start = d.get("start")
    if start is not None:   # one pose, or a list of them (run k starts from start[(k - 1) % len])
        poses = start if isinstance(start, list) else [start]
        if not poses or not all(isinstance(q, dict) and not set(q) - {"x", "y", "yaw_deg"} and {"x", "y"} <= set(q)
                                for q in poses):
            raise EnvError("scenario %s: start: expected null, {x, y, yaw_deg} or a non-empty list of them, got %r"
                           % (path, start))
        poses = [{"x": _need_num_signed(q, "x", path), "y": _need_num_signed(q, "y", path),
                  "yaw_deg": _need_num_signed(q, "yaw_deg", path) if "yaw_deg" in q else 0.0} for q in poses]
        start = poses if isinstance(start, list) else poses[0]
    seeds = d.get("seeds", 8)
    if isinstance(seeds, bool) or not isinstance(seeds, int) or seeds < 1:
        raise EnvError("scenario %s: seeds: expected an integer >= 1, got %r" % (path, seeds))
    w = d.get("wait")
    if not isinstance(w, dict) or set(w) != set(WAIT_KEYS):
        raise EnvError("scenario %s: wait: expected {%s}, got %r" % (path, ", ".join(WAIT_KEYS), w))
    wait = {k: _need_num(w, k, "scenario %s: wait" % path, positive=k in ("cap_s", "no_path_s")) for k in WAIT_KEYS}

    def fail(field, reason):
        raise ProfileError("scenario %s: sim2d%s: %s" % (path, "." + field if field else "", reason))
    try:
        sim2d = validate_sim2d(d.get("sim2d") or {}, fail)
    except ProfileError as e:
        raise EnvError(str(e))
    return {"scenario": d["scenario"], "robot": d["robot"], "site": d["site"], "goal": d["goal"], "goals": seq,
            "start": start,
            "seeds": seeds, "wait": wait, "sim2d": sim2d, "file": os.path.abspath(path)}


def override(sc, robot=None, site=None):
    """The loaded scenario with robot / site replaced (run.py scenario --robot / --site); the file's values are kept
    under "file_robot" / "file_site" when they change."""
    sc = dict(sc)
    for key, val in (("robot", robot), ("site", site)):
        if val is None:
            continue
        if not isinstance(val, str) or not val:
            raise EnvError("--%s: expected a non-empty name, got %r" % (key, val))
        if val != sc[key]:
            sc["file_" + key], sc[key] = sc[key], val
    return sc


def _need_num_signed(d, key, path):
    v = d.get(key)
    if isinstance(v, bool) or not isinstance(v, (int, float)) or not math.isfinite(v):
        raise EnvError("scenario %s: start.%s: expected a number, got %r" % (path, key, v))
    return float(v)


# --- pure analysis --------------------------------------------------------------------------------------------------

def wrap_deg(a):
    return (a + 180.0) % 360.0 - 180.0


def path_stats(poses):
    """{"poses", "length_m", "cusps"} of a planner path's poses [{"x","y","yaw","dir"}]; a cusp = a change of dir."""
    length = cusps = 0
    for a, b in zip(poses, poses[1:]):
        length += math.hypot(b["x"] - a["x"], b["y"] - a["y"])
        cusps += (a.get("dir", 1) < 0) != (b.get("dir", 1) < 0)
    return {"poses": len(poses), "length_m": round(length, 3), "cusps": cusps}


def goal_wait(stats, w):
    """Seconds to wait for the goal: from the path (scenario wait), at most cap_s; cap_s without a path."""
    if stats is None:
        return w["cap_s"]
    return round(min(w["cap_s"], w["base_s"] + w["per_m_s"] * stats["length_m"] + w["per_cusp_s"] * stats["cusps"]), 1)


def _is_goal(gid, want):
    return gid == want or (gid or "").startswith(want + "-r")


def first_path(recs, gid):
    """The first recorder path for goal gid with poses, or None."""
    for r in recs:
        m = r.get("msg")
        if r.get("id") == "path" and isinstance(m, dict) and _is_goal(m.get("goal_id"), gid) and m.get("poses"):
            return r
    return None


def phases(pp_records, gid, t0, t1):
    """Controller phases of goal gid from pure_pursuit's log ("[pure_pursuit] <why>" on every change while active):
    ({why: seconds}, [why in order], end time stamp). A phase lasts until the next change or the goal's terminal line
    ("[pure_pursuit] goal <gid> <STATE>"), else t1. Records outside [t0, t1 + FLUSH_S] are ignored."""
    seq, t_end = [], None
    for r in pp_records or []:
        ts = r.get("ts")
        if ts is None or ts < t0 - 0.5 or ts > t1 + FLUSH_S + 1.0:
            continue
        m = WHY_RE.match(r["msg"].strip())
        if m:
            if t_end is None:
                seq.append((ts, m.group(1)))
            continue
        parts = r["msg"].split()
        if (len(parts) >= 4 and parts[0] == "[pure_pursuit]" and parts[1] == "goal" and _is_goal(parts[2], gid)
                and parts[3] in TERMINAL and t_end is None):
            t_end = ts
    end = t_end if t_end is not None else t1
    out = {}
    for i, (ts, why) in enumerate(seq):
        nxt = seq[i + 1][0] if i + 1 < len(seq) else end
        out[why] = out.get(why, 0.0) + max(0.0, nxt - ts)
    return {k: round(v, 2) for k, v in out.items()}, [w for _, w in seq], end


def replans(pp_records, gid, t0, t1):
    """{reason: count} of the controller's replan requests for goal gid ("[pure_pursuit] replan <seq> (<reason>) for
    goal <gid>") within [t0, t1 + FLUSH_S]."""
    out = {}
    for r in pp_records or []:
        ts = r.get("ts")
        m = REPLAN_RE.match((r.get("msg") or "").strip())
        if m and ts is not None and t0 - 0.5 <= ts <= t1 + FLUSH_S + 1.0 and _is_goal(m.group(2), gid):
            out[m.group(1)] = out.get(m.group(1), 0) + 1
    return out


def slip_rms_deg(poses, min_step=0.01):
    """RMS (deg) of the angle between the direction of motion and the heading of the published poses
    [(t, x, y, yaw)], taken over pairs about 0.2 s apart that moved >= min_step m; reversing counts as aligned
    (the angle folded into [-90, 90]). None without such a pair."""
    acc, n, j = 0.0, 0, 0
    for i in range(len(poses)):
        while j < len(poses) and poses[j][0] < poses[i][0] + 0.2:
            j += 1
        if j >= len(poses):
            break
        (_, x0, y0, a0), (_, x1, y1, a1) = poses[i], poses[j]
        if math.hypot(x1 - x0, y1 - y0) < min_step:
            continue
        mid = math.atan2(math.sin(a0) + math.sin(a1), math.cos(a0) + math.cos(a1))
        d = wrap_deg(math.degrees(math.atan2(y1 - y0, x1 - x0) - mid))
        if d > 90:
            d -= 180
        elif d < -90:
            d += 180
        acc += d * d
        n += 1
    return round(math.sqrt(acc / n), 1) if n else None


def safety_events(recs, t_goal, t_end):
    """Aggregate optional cmd_gate/state safety telemetry within [t_goal, t_end + FLUSH_S].
    Returns None when no gate_state message carries a `safety` object (legacy robots unchanged)."""
    slowdown = approach = stop = 0
    min_scale = None
    seen = False
    for r in recs:
        if r.get("id") != "gate_state" or not isinstance(r.get("msg"), dict):
            continue
        t = r.get("t")
        if t is None or not (t_goal <= t <= t_end + FLUSH_S):
            continue
        s = r["msg"].get("safety")
        if not isinstance(s, dict):
            continue
        seen = True
        col = str(s.get("collision") or "")
        if col.startswith("collision_slow:"):
            slowdown += 1
        elif col.startswith("collision_approach:"):
            approach += 1
        elif col.startswith("collision_stop:") or col in ("no_scan", "stale_scan"):
            stop += 1
        scale = s.get("speed_scale")
        if isinstance(scale, (int, float)) and not isinstance(scale, bool) and math.isfinite(scale):
            val = round(float(scale), 4)
            min_scale = val if min_scale is None else min(min_scale, val)
    if not seen:
        return None
    return {"slowdown": slowdown, "approach": approach, "stop": stop,
            "min_speed_scale": 1.0 if min_scale is None else min_scale}


def analyze(recs, pp_records, goal, gid, t_goal, t_end, state, reason, plan_stats, wait_s):
    """One run's result dict from the recorder lines, pure_pursuit's log and the run's marks."""
    truth = [r for r in recs if r.get("id") == "sim_state" and isinstance(r.get("msg"), dict)]
    in_run = [r for r in truth if t_goal <= r["t"] <= t_end + FLUSH_S] or truth[-1:]
    final = in_run[-1]["msg"] if in_run else None
    meas = [(r["t"], r["msg"]["x"], r["msg"]["y"], r["msg"]["yaw"]) for r in recs
            if r.get("id") == "map_base" and isinstance(r.get("msg"), dict) and "yaw" in r["msg"]
            and t_goal <= r["t"] <= t_end]
    paths = [r for r in recs if r.get("id") == "path" and isinstance(r.get("msg"), dict)
             and _is_goal(r["msg"].get("goal_id"), gid) and t_goal <= r["t"] <= t_end + FLUSH_S]
    distinct, last = 0, None
    for r in paths:
        key = json.dumps(r["msg"].get("poses"), sort_keys=True)
        distinct += key != last
        last = key
    ph, seq, _ = phases(pp_records, gid, t_goal, t_end)
    out = {"state": state, "reason": reason, "time_s": round(t_end - t_goal, 1), "wait_s": wait_s,
           "plan": plan_stats, "paths": len(paths), "plans": distinct, "phases": ph,
           "cusp_stops": sum(1 for w in seq if w == "cusp_stop"), "slip_rms_deg": slip_rms_deg(meas),
           "replans": replans(pp_records, gid, t_goal, t_end)}
    se = safety_events(recs, t_goal, t_end)
    if se is not None:
        out["safety_events"] = se
    if final:
        gyaw = goal.get("yaw_deg", 0.0)
        out["final"] = {"x": round(final["x"], 3), "y": round(final["y"], 3),
                        "yaw_deg": round(math.degrees(final["yaw"]), 1),
                        "dist_m": round(math.hypot(final["x"] - goal["x"], final["y"] - goal["y"]), 3),
                        "yaw_err_deg": round(wrap_deg(math.degrees(final["yaw"]) - gyaw), 1),
                        "collisions": final.get("collisions"), "min_clearance": final.get("min_clearance")}
    return out


def combine(legs, n_goals):
    """A sequence run's result from its legs' (analyze() dicts with "id", in order; a run stops at the first leg that
    did not succeed): SUCCEEDED when all n_goals legs did, else the failing leg's state and "<id>: <reason>"; times,
    phases, paths and replans summed; plan = the first leg's; final = the last leg's (against its goal)."""
    ok = len(legs) == n_goals and all(l["state"] == "SUCCEEDED" for l in legs)
    bad = next((l for l in legs if l["state"] != "SUCCEEDED"), None)
    out = {"state": "SUCCEEDED" if ok else bad["state"] if bad else "INCOMPLETE",
           "reason": "" if ok or not bad else "%s: %s" % (bad["id"], bad.get("reason") or ""),
           "time_s": round(sum(l["time_s"] for l in legs), 1), "wait_s": round(sum(l["wait_s"] for l in legs), 1),
           "plan": legs[0].get("plan") if legs else None, "paths": sum(l["paths"] for l in legs),
           "plans": sum(l["plans"] for l in legs), "cusp_stops": sum(l["cusp_stops"] for l in legs),
           "phases": {}, "replans": {}, "legs": legs}
    for l in legs:
        for key in ("phases", "replans"):
            for w, v in l[key].items():
                out[key][w] = round(out[key].get(w, 0) + v, 2)
    slips = [l["slip_rms_deg"] for l in legs if l.get("slip_rms_deg") is not None]
    out["slip_rms_deg"] = round(sum(slips) / len(slips), 1) if slips else None
    if legs and legs[-1].get("final"):
        out["final"] = legs[-1]["final"]
    leg_se = [l["safety_events"] for l in legs if l.get("safety_events")]
    if leg_se:
        out["safety_events"] = {
            "slowdown": sum(s["slowdown"] for s in leg_se),
            "approach": sum(s["approach"] for s in leg_se),
            "stop": sum(s["stop"] for s in leg_se),
            "min_speed_scale": min(s["min_speed_scale"] for s in leg_se),
        }
    return out


def line(k, r, label=None):
    """One summary line, like the investigation's batch1.log (label: a sequence leg's, "s<k>.<id>")."""
    end = "%s:%s" % (r["state"], r.get("reason") or "")
    yaw = r.get("final", {}).get("yaw_deg")
    ph = sorted(r["phases"].items(), key=lambda kv: -kv[1])
    plan = r.get("plan") or {}
    dxy = r.get("final", {}).get("dist_m")
    rp = r.get("replans") or {}
    return ("%s: %6.1fs %-26s yaw %7s dxy %s | %s | plan %s cusps, %s m, %d plans, %s, slip %s deg"
            % (label or "s%d" % k, r["time_s"], end, "%+.1f" % yaw if yaw is not None else "?", "%.3f" % dxy if dxy is not None else "?",
               ", ".join("%s %.0fs" % kv for kv in ph) or "-", plan.get("cusps", "?"), plan.get("length_m", "?"),
               r.get("plans", 0), "replans " + (" ".join("%s %d" % kv for kv in sorted(rp.items())) if rp else "0"),
               r.get("slip_rms_deg")))


def totals(runs):
    ok = [r for r in runs if r["state"] == "SUCCEEDED"]
    times = [r["time_s"] for r in ok]
    ends = {}
    for r in runs:
        key = "%s:%s" % (r["state"], r.get("reason") or "")
        ends[key] = ends.get(key, 0) + 1
    phase_sum = {}
    for r in runs:
        for k, v in r["phases"].items():
            phase_sum[k] = phase_sum.get(k, 0.0) + v
    slips = [r["slip_rms_deg"] for r in runs if r.get("slip_rms_deg") is not None]
    return {"runs": len(runs), "succeeded": len(ok), "success_rate": round(len(ok) / len(runs), 3) if runs else None,
            "ends": ends, "time_s_succeeded": {"min": min(times), "mean": round(sum(times) / len(times), 1),
                                               "max": max(times)} if times else None,
            "time_s_all_mean": round(sum(r["time_s"] for r in runs) / len(runs), 1) if runs else None,
            "phase_s_mean": {k: round(v / len(runs), 1) for k, v in sorted(phase_sum.items())},
            "final_yaw_deg": [r.get("final", {}).get("yaw_deg") for r in runs],
            "final_dist_m": [r.get("final", {}).get("dist_m") for r in runs],
            "replans_mean": round(sum(sum((r.get("replans") or {}).values()) for r in runs) / len(runs), 1)
            if runs else None,
            "slip_rms_deg_mean": round(sum(slips) / len(slips), 1) if slips else None}


def totals_text(t):
    s = "%d/%d SUCCEEDED" % (t["succeeded"], t["runs"])
    if t["time_s_succeeded"]:
        s += " (time %.1f / %.1f / %.1f s min / mean / max)" % (t["time_s_succeeded"]["min"],
                                                               t["time_s_succeeded"]["mean"],
                                                               t["time_s_succeeded"]["max"])
    s += "; ends %s" % ", ".join("%s x%d" % kv for kv in sorted(t["ends"].items()))
    s += "; mean time %s s; mean phase s: %s" % (t["time_s_all_mean"], ", ".join(
        "%s %.1f" % kv for kv in sorted(t["phase_s_mean"].items(), key=lambda kv: -kv[1])))
    s += "; replans %s per run; slip rms %s deg" % (t.get("replans_mean"), t["slip_rms_deg_mean"])
    return s


# --- the runs -------------------------------------------------------------------------------------------------------

def _max_temp():
    vals = []
    for p in glob.glob(THERMAL_GLOB):
        try:
            with open(p, "rb") as f:
                raw = f.read()
            if raw:
                vals.append(int(raw.strip()))
        except (OSError, ValueError, TypeError):
            pass
    return max(vals) if vals else None


def _thermal_wait(progress):
    t = _max_temp()
    if t is None or t < THERMAL_PAUSE_MC:
        return
    progress("thermal: %.1f C, pausing until below %.1f C" % (t / 1000, THERMAL_RESUME_MC / 1000))
    while t is not None and t >= THERMAL_RESUME_MC:
        _sleep(10)
        t = _max_temp()


def _read_jsonl(path):
    out = []
    try:
        with open(path, errors="replace") as f:
            for ln in f:
                try:
                    out.append(json.loads(ln))
                except ValueError:
                    pass
    except OSError:
        pass
    return out


def _client():
    from conflib.sim_suite import _nav_client
    return _nav_client().NavClient(NAV_PORT, timeout=1.0)


def _request(cli, cmd, **f):
    try:
        return cli.request(cmd, **f)
    except Exception as e:   # noqa: BLE001  (NavApiError: no reply)
        return {"result": None, "error": str(e)}


def _status(cli):
    r = _request(cli, "status")
    return r.get("status") if r.get("ok") else None


def _wait_ready(cli):
    t0 = _now()
    while _now() - t0 < READY_WITHIN_S:
        st = _status(cli)
        if st and st.get("gate") and "gate" not in st.get("stale", []):
            return st
        _sleep(0.5)
    raise EnvError("nav_command never answered with a fresh gate state within %g s" % READY_WITHIN_S)


def run_dataflow(dora_nav, repo, gen, rundir, robot_d, sim2d_json):
    """The scenario's dataflow dict: the L2 sim stack without the bridge, sim2d on sim2d_json, the recorder."""
    flow = sim_dataflow(dora_nav, repo, gen, rundir, "/nonexistent-bridge", NAV_PORT, robot=robot_d)
    nodes = [n for n in flow["nodes"] if n["id"] != BRIDGE_NODE]
    for n in nodes:
        if n["id"] == "sim2d":
            n["args"] = sim2d_json
    nodes.append({"id": "scenario_recorder", "path": RECORDER,
                  "env": {"RECORDER_LOG": os.path.join(rundir, "recorder.jsonl")},
                  "inputs": {"sim_state": "sim2d/sim_state", "map_base": "sim2d/map_base",
                             "path": "astar_planner/path", "goal_status": "pure_pursuit/goal_status",
                             "gate_cmd": "cmd_gate/cmd_vel", "gate_state": "cmd_gate/state"}})
    return {"nodes": nodes}


def run_start(sc, k):
    """Run k's start pose: the scenario's start, or start[(k - 1) % len] of a list; None = the site's start_pose."""
    st = sc["start"]
    return st[(k - 1) % len(st)] if isinstance(st, list) else st


def run_one(k, sc, goals, robot_d, dora_nav, repo, gen, work, base_sim2d, ideal):
    """One run (run_<k>): its result dict (result.json). goals: the site's test_goal dicts, in order (one goal: the
    analyze() dict; a sequence: combine() of its legs, each sent once the previous one SUCCEEDED)."""
    rundir = os.path.join(work, "run_%d" % k)
    shutil.rmtree(rundir, ignore_errors=True)
    os.makedirs(rundir)
    doc = json.loads(json.dumps(base_sim2d))
    for g in ("actuator", "pose_error", "self_points", "boxes"):
        doc.pop(g, None)
    if not ideal:
        for g, keys in sc["sim2d"].items():
            doc[g] = json.loads(json.dumps(keys)) if isinstance(keys, list) else dict(keys)
        if "pose_error" in doc:
            doc["pose_error"]["seed"] = k
    st = run_start(sc, k)
    if st:
        doc["start"] = [st["x"], st["y"], st["yaw_deg"]]
    sim2d_json = os.path.join(rundir, "sim2d.json")
    with open(sim2d_json, "w") as f:
        json.dump(doc, f, indent=2)
    yml = os.path.join(rundir, "conf_scenario.yml")
    with open(yml, "w") as f:
        f.write("# scenario %s run %d (tools/conformance/conflib/scenario_suite.py); generated, do not edit\n"
                % (sc["scenario"], k))
        yaml.safe_dump(run_dataflow(dora_nav, repo, gen, rundir, robot_d, sim2d_json), f, sort_keys=False,
                       default_flow_style=False)
    name = flow_name(robot_d["robot_id"])
    rec_path = os.path.join(rundir, "recorder.jsonl")
    marks = {"run": k, "uuid": None}
    legs = []   # (goal, gid, t_goal, t_end, state, reason, plan_stats, wait_s)
    cli = _client()
    try:
        marks["uuid"] = dora_util.start(yml, name, rundir)
        _wait_ready(cli)
        marks["arm"] = _request(cli, "arm").get("result")
        t0 = _now()
        while _now() - t0 < ARMED_WITHIN_S:
            st = _status(cli)
            if st and (st.get("gate") or {}).get("armed"):
                break
            _sleep(POLL_S)
        else:
            raise EnvError("run %d: the gate did not arm within %g s (arm: %s)" % (k, ARMED_WITHIN_S, marks["arm"]))
        for i, goal in enumerate(goals):
            t_goal = _now()
            tag = re.sub(r"[^A-Za-z0-9_]", "_", goal["id"]) + ("_%d" % k if len(goals) == 1 else "_%d_%d" % (k, i + 1))
            r = _request(cli, "goal", x=goal["x"], y=goal["y"], yaw=math.radians(goal.get("yaw_deg", 0.0)),
                         goal_id=tag)
            if r.get("result") != "ok":
                raise EnvError("run %d: the goal was refused: %s" % (k, r))
            gid = r["goal_id"]
            plan_stats, wait_s = None, sc["wait"]["cap_s"]
            state = reason = None
            while True:
                el = _now() - t_goal
                if plan_stats is None and el <= sc["wait"]["no_path_s"] + POLL_S:
                    p = first_path(_read_jsonl(rec_path), gid)
                    if p is not None:
                        plan_stats = path_stats(p["msg"]["poses"])
                        wait_s = goal_wait(plan_stats, sc["wait"])
                st = _status(cli)
                g = (st or {}).get("goal")
                if g and _is_goal(g.get("id"), gid) and g.get("state") in TERMINAL:
                    state, reason = g["state"], g.get("reason") or ""
                    break
                if el >= wait_s:
                    state, reason = "TIMEOUT", "%gs" % wait_s
                    _request(cli, "cancel")
                    break
                _sleep(POLL_S)
            legs.append((goal, gid, t_goal, _now(), state, reason, plan_stats, wait_s))
            if state != "SUCCEEDED":
                break
            if i + 1 < len(goals):
                _sleep(FLUSH_S)   # the controller's terminal line and the last poses of this leg
        _sleep(FLUSH_S)
    finally:
        with stop_signals.deferred():
            if marks.get("uuid"):
                marks["disarm"] = _request(cli, "disarm").get("result")
            try:
                dora_util.stop(name)
            finally:
                _write(os.path.join(rundir, "marks.json"), marks)
    pp = read_node_log(os.path.join(dora_util.log_dir(rundir, marks["uuid"]), "log_pure_pursuit.jsonl"))
    recs = _read_jsonl(rec_path)
    results = []
    for goal, gid, t_goal, t_end, state, reason, plan_stats, wait_s in legs:
        res = analyze(recs, pp, goal, gid, t_goal, t_end, state, reason, plan_stats, wait_s)
        res.update(id=goal["id"], goal_id=gid)
        results.append(res)
    if len(goals) == 1:
        res = results[0]
        del res["id"]
    else:
        res = combine(results, len(goals))
    res.update(run=k, seed=None if ideal or "pose_error" not in doc else k)
    _write(os.path.join(rundir, "result.json"), res)
    return res


def _write(path, obj):
    with open(path, "w") as f:
        json.dump(obj, f, indent=2, sort_keys=True, default=str)
        f.write("\n")


def strip_self_filter(gen, base_sim2d):
    """--no-self-filter: the render without the profile's obstacles.self_filter_margin as the sim stack sees it --
    sim2d's scan.self_filter (base_sim2d, in place) and pure_pursuit's self_filter (<gen>/pure_pursuit.json rewritten).
    True when there was one."""
    had = "self_filter" in (base_sim2d.get("scan") or {})
    if had:
        del base_sim2d["scan"]["self_filter"]
        if not base_sim2d["scan"]:
            del base_sim2d["scan"]
    pp = os.path.join(gen, "pure_pursuit.json")
    with open(pp) as f:
        doc = json.load(f)
    if doc.pop("self_filter", None) is not None:
        had = True
        with open(pp, "w") as f:
            json.dump(doc, f, indent=2, sort_keys=True)
            f.write("\n")
    return had


def strip_start_escape(gen):
    """--no-start-escape: the planner's start escape off (<gen>/hybrid_astar.json start_escape_m 0; the Hybrid-A*
    README "start escape"), so a start in the planning margin is start_in_lethal again. True when it was on."""
    path = os.path.join(gen, "hybrid_astar.json")
    if not os.path.exists(path):
        return False
    with open(path) as f:
        doc = json.load(f)
    if not doc.get("start_escape_footprint") or not doc.get("start_escape_m", 0) > 0:
        return False
    doc["start_escape_m"] = 0.0
    with open(path, "w") as f:
        json.dump(doc, f, indent=2, sort_keys=True)
        f.write("\n")
    return True


def strip_carrot_extend(gen):
    """--no-carrot-extend: the controller's carrot past a segment's end off (<gen>/pure_pursuit.json carrot_extend
    false; the pure_pursuit README), so the carrot stops at a cusp / the goal as before 2026-11-30. True when it was
    on."""
    path = os.path.join(gen, "pure_pursuit.json")
    if not os.path.exists(path):
        return False
    with open(path) as f:
        doc = json.load(f)
    if not doc.get("carrot_extend"):
        return False
    doc["carrot_extend"] = False
    with open(path, "w") as f:
        json.dump(doc, f, indent=2, sort_keys=True)
        f.write("\n")
    return True


def _set_key(gen, name, key, value, on):
    """Set <gen>/<name> key to value when on(doc) holds; True when it did."""
    path = os.path.join(gen, name)
    if not os.path.exists(path):
        return False
    with open(path) as f:
        doc = json.load(f)
    if not on(doc):
        return False
    doc[key] = value
    with open(path, "w") as f:
        json.dump(doc, f, indent=2, sort_keys=True)
        f.write("\n")
    return True


def strip_feedback_tracking(gen):
    """--no-feedback-tracking: the controller steers by the carrot again (<gen>/pure_pursuit.json feedback_tracking
    false; the pure_pursuit README), as before 2026-12-01. True when it was on."""
    return _set_key(gen, "pure_pursuit.json", "feedback_tracking", False, lambda d: bool(d.get("feedback_tracking")))


def strip_final_approach(gen):
    """--no-final-approach: the planner's final approach off (<gen>/hybrid_astar.json final_approach_m 0; the
    Hybrid-A* README), as before 2026-12-01. True when it was on."""
    return _set_key(gen, "hybrid_astar.json", "final_approach_m", 0.0, lambda d: d.get("final_approach_m", 0) > 0)


# Printed with every report: what a seed fixes and what it does not (docs/superpowers/plans/2026-11-29-uturn.md,
# "近目标短动作二"). sim2d's time is the wall clock and dora's 50 ms timers are one shared timer per period, so the
# gate's command reaches sim2d about 1 ms before the tick it races with (and the controller's tick races the pose):
# which tick applies a command, and the planner's wall-clock time, change from run to run.
REPRO_NOTE = ("seed k fixes sim2d's noise generators (pose_error, self_points dropout) only; dora timing (shared "
              "50 ms timers racing the commands by ~1 ms, sim time = wall clock, planning time) is not reproducible, "
              "so the same seed can end differently between runs: compare success rates over many seeds")


def run_scenario(repo, scenario_path, work, seeds=None, ideal=False, no_self_filter=False, no_start_escape=False,
                 progress=print, no_carrot_extend=False, robot=None, site=None, no_feedback_tracking=False,
                 no_final_approach=False):
    """Every run of the scenario; the report dict (also <work>/scenario_report.json, <work>/summary.txt).
    no_self_filter: without the profile's scan self-filter (strip_self_filter); no_start_escape: without the
    planner's start escape (strip_start_escape); no_carrot_extend: without the controller's carrot past a segment's
    end (strip_carrot_extend). repo may be a Layout with a robot package (run.py scenario --package --workspace);
    robot / site replace the scenario file's (the same robot and site under a package's names, R3): goals are found
    by id in that site, so its test_goals must hold the scenario's goal ids."""
    from profile_lib.layout import as_layout
    from profile_lib.schema import ProfileError
    sc = override(load_scenario(scenario_path), robot, site)
    n = seeds or sc["seeds"]
    repo = as_layout(repo)
    work = os.path.abspath(str(work))
    check_work_dir(repo, work)
    dora_nav = os.path.abspath(os.path.expanduser(os.environ.get("DORA_NAV") or repo))
    check_stack(dora_nav, repo)
    check_leftovers()
    os.makedirs(work, exist_ok=True)
    try:
        robot_d, goals, _ = _profile(repo, sc["robot"], sc["site"], work)
    except (ProfileError, ValueError) as e:
        raise EnvError("scenario %s: the profile does not render: %s" % (sc["scenario"], e))
    check_stack(dora_nav, repo, robot_d)
    seq = []
    for gid in sc["goals"]:
        goal = next((g for g in goals if g["id"] == gid), None)
        if goal is None:
            raise EnvError("scenario %s: site %s has no test_goal %r (it has %s)"
                           % (sc["scenario"], sc["site"], gid, ", ".join(g["id"] for g in goals) or "none"))
        seq.append(goal)
    gen = os.path.join(work, "gen")
    with open(os.path.join(gen, "sim2d.json")) as f:
        base_sim2d = json.load(f)
    mode = "ideal sim (no sim2d realism)" if ideal else "realistic sim %s" % json.dumps(sc["sim2d"], sort_keys=True)
    if no_self_filter:
        mode += ", no self-filter" + ("" if strip_self_filter(gen, base_sim2d) else " (the profile has none)")
    if no_start_escape:
        mode += ", no start escape" + ("" if strip_start_escape(gen) else " (the planner has none)")
    if no_carrot_extend:
        mode += ", no carrot extend" + ("" if strip_carrot_extend(gen) else " (the controller has none)")
    if no_feedback_tracking:
        mode += ", no feedback tracking" + ("" if strip_feedback_tracking(gen) else " (the controller has none)")
    if no_final_approach:
        mode += ", no final approach" + ("" if strip_final_approach(gen) else " (the planner has none)")
    progress("scenario %s: %s on %s, goal %s from %s, %d runs, %s"
             % (sc["scenario"], sc["robot"], sc["site"],
                " then ".join("%s (%g, %g, %g deg)" % (g["id"], g["x"], g["y"], g.get("yaw_deg", 0.0)) for g in seq),
                ("starts %s (run k: (k - 1) mod %d)" % (sc["start"], len(sc["start"])) if isinstance(sc["start"], list)
                 else "start %s" % sc["start"] if sc["start"] else "the site's start_pose"), n, mode))
    runs, lines = [], []
    for k in range(1, n + 1):
        _thermal_wait(progress)
        r = run_one(k, sc, seq, robot_d, dora_nav, repo, gen, work, base_sim2d, ideal)
        runs.append(r)
        lines.append(line(k, r))
        progress(lines[-1])
        for leg in r.get("legs", []):
            lines.append("  " + line(k, leg, label="s%d.%s" % (k, leg["id"])))
            progress(lines[-1])
    tot = totals(runs)
    progress(totals_text(tot))
    progress("note: " + REPRO_NOTE)
    report = {"scenario": sc, "ideal": ideal, "no_self_filter": no_self_filter, "no_start_escape": no_start_escape,
              "no_carrot_extend": no_carrot_extend, "no_feedback_tracking": no_feedback_tracking,
              "no_final_approach": no_final_approach, "reproducibility": REPRO_NOTE,
              "goal": seq[0] if len(seq) == 1 else seq, "time": _now(), "runs": runs, "totals": tot,
              "dora_nav": dora_nav, "package": repo.package, "workspace": repo.workspace}
    _write(os.path.join(work, "scenario_report.json"), report)
    with open(os.path.join(work, "summary.txt"), "w") as f:
        f.write("# %s, %s\n" % (sc["scenario"], mode))
        f.write("\n".join(lines) + "\n" + totals_text(tot) + "\n# note: " + REPRO_NOTE + "\n")
    return report


def main_progress(msg):
    print(msg)
    sys.stdout.flush()
