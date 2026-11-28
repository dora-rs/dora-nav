#!/usr/bin/env python3
"""loc_check: judge one localization run from the records nav_logger writes (Hunter SE plan 3, Task 4).

    loc_check.py RUN_DIR --phase still|drive [--expect X Y YAW_DEG] [--settle-s 5] [--still-yaw-deg 1.0]

Reads RUN_DIR/trust.jsonl, refine_state.jsonl and map_base.jsonl (one {"recv": host s, "msg": ...} per line).
Everything is timed on each row's `recv`; msg.timestamp is ignored. The judged window starts --settle-s seconds
after the first TRACKING row of refine_state and runs to the last record of any of the three files.
Prints one `PASS|FAIL <name>: <value>` line per criterion, plus stream_<id> liveness lines (every stream: last row
within 2 s of the window end, no gap > 2 s between rows in the window; also from the window start to its first row). Exit 0 all pass, 1 any FAIL, 2 missing/unreadable file.
Malformed lines are skipped and counted (`INFO malformed_lines: N`).
drive: `trusted` is judged over the driving part only -- from 2 s before the first in-window map_base row more than
0.2 m from the window's first map_base pose (`INFO drive_from: +X.X s` after the window start) -- so a still part
before the drive cannot dilute it; `moved` needs >= 2.0 m of map_base path in the window. tracking, no_jump and
stream_* stay over the whole window, end_pose is the last map_base row. A run that never moved fails moved and trusted."""
import argparse
import json
import math
import os
import sys

FILES = ("trust", "refine_state", "map_base")
STILL_MIN_WINDOW_S = 60.0
STILL_TRUSTED, DRIVE_TRUSTED = 0.95, 0.90
STILL_SPREAD_XY_M, STILL_SPREAD_YAW_DEG = 0.05, 1.0   # yaw: --still-yaw-deg (the Hunter rig uses 1.5, user 2026-11-28)
END_XY_M, END_YAW_DEG = 0.10, 3.0
MOTION_START_M, MOTION_LEAD_S, DRIVE_MIN_PATH_M = 0.2, 2.0, 2.0


def _num(v):
    return isinstance(v, (int, float)) and not isinstance(v, bool) and math.isfinite(v)


def wrap_deg(a):
    """Angle wrapped to [-180, 180)."""
    return (a + 180.0) % 360.0 - 180.0


def _yaw_deg(q):
    return math.degrees(math.atan2(2 * (q["w"] * q["z"] + q["x"] * q["y"]), 1 - 2 * (q["y"] ** 2 + q["z"] ** 2)))


def _parse_trust(msg):
    if not _num(msg.get("status")):
        return None
    lio = msg.get("lio")
    return {"status": msg["status"], "reason": msg.get("reason"),
            "lio_reason": lio.get("reason") if isinstance(lio, dict) else None}


def _parse_refine(msg):
    return {"state": msg["state"]} if isinstance(msg.get("state"), str) else None


def _parse_pose(msg):
    try:
        p = msg["pose"]
        v = (float(p["position"]["x"]), float(p["position"]["y"]), _yaw_deg(p["orientation"]))
    except (KeyError, TypeError, ValueError):
        return None
    return v if all(math.isfinite(x) for x in v) else None


PARSERS = {"trust": _parse_trust, "refine_state": _parse_refine, "map_base": _parse_pose}


def load(path, parse):
    """-> (rows [(recv, parsed)] in time order, malformed count). Blank lines are ignored."""
    rows, bad = [], 0
    with open(path, encoding="utf-8") as f:
        for line in f:
            if not line.strip():
                continue
            try:
                d = json.loads(line)
                recv, msg = d["recv"], d["msg"]
                v = parse(msg) if _num(recv) and isinstance(msg, dict) else None
            except (ValueError, KeyError, TypeError, AttributeError):
                v = None
            if v is None:
                bad += 1
            else:
                rows.append((float(recv), v))
    rows.sort(key=lambda r: r[0])
    return rows, bad


def _fmt(ok, name, value):
    return "%s %s: %s" % ("PASS" if ok else "FAIL", name, value)


def _spread(poses):
    """(max xy distance from the mean, max |yaw - circular mean| in deg) or None."""
    if not poses:
        return None
    n = len(poses)
    mx, my = sum(p[0] for p in poses) / n, sum(p[1] for p in poses) / n
    sx = sum(math.sin(math.radians(p[2])) for p in poses)
    cx = sum(math.cos(math.radians(p[2])) for p in poses)
    myaw = math.degrees(math.atan2(sx, cx))
    return (max(math.hypot(p[0] - mx, p[1] - my) for p in poses),
            max(abs(wrap_deg(p[2] - myaw)) for p in poses))


STREAM_MAX_GAP_S = 2.0   # every stream: no gap between rows in the window, and alive up to the window end


def _stream(name, rows, start, t_end):
    """Liveness of one stream inside the window: rows already restricted to the window."""
    if not rows:
        return _fmt(False, "stream_" + name, "no rows in window")
    ts = [t for t, _ in rows]
    gap = max((b - a for a, b in zip(ts, ts[1:])), default=0.0)
    gap = max(gap, ts[0] - start)
    tail = t_end - ts[-1]
    return _fmt(gap <= STREAM_MAX_GAP_S and tail <= STREAM_MAX_GAP_S, "stream_" + name,
                "max gap %.2f s, last %.2f s before end (need <= %g s)" % (gap, tail, STREAM_MAX_GAP_S))


def judge(data, phase, expect, settle_s, still_yaw_deg=STILL_SPREAD_YAW_DEG):
    trust, refine, base = data["trust"], data["refine_state"], data["map_base"]
    out = []
    t0 = next((t for t, v in refine if v["state"] == "TRACKING"), None)
    t_end = max((rows[-1][0] for rows in (trust, refine, base) if rows), default=None)
    start = None if t0 is None else t0 + settle_s
    win = (lambda rows: [(t, v) for t, v in rows if start is not None and start <= t <= t_end])
    wt, wr, wb = win(trust), win(refine), win(base)
    length = (t_end - start) if start is not None and t_end >= start else None
    nodata = "no data (never TRACKING or window empty)"

    if phase == "still":
        out.append(_fmt(length is not None and length >= STILL_MIN_WINDOW_S, "window_long",
                        ("%.1f s" % length) if length is not None else nodata))
    for name, rows in (("trust", wt), ("refine_state", wr), ("map_base", wb)):
        out.append(_stream(name, rows, start, t_end))
    # tracking
    if not wr:
        out.append(_fmt(False, "tracking", nodata))
    elif phase == "still":
        bad = [v["state"] for _, v in wr if v["state"] != "TRACKING"]
        out.append(_fmt(not bad, "tracking", "%d of %d rows not TRACKING" % (len(bad), len(wr))))
    else:
        bad = [v["state"] for _, v in wr if v["state"] in ("FAILED", "RELOCALIZING")]
        out.append(_fmt(not bad, "tracking", "%d of %d rows FAILED/RELOCALIZING" % (len(bad), len(wr))))
    # trusted (drive: over the driving part only)
    need = STILL_TRUSTED if phase == "still" else DRIVE_TRUSTED
    jt = wt
    if phase == "drive":
        t_move = next((t for t, v in wb if math.hypot(v[0] - wb[0][1][0], v[1] - wb[0][1][1]) > MOTION_START_M), None)
        if t_move is None:
            jt = []
            out.append("INFO drive_from: none")
        else:
            t_from = max(start, t_move - MOTION_LEAD_S)
            jt = [(t, v) for t, v in wt if t >= t_from]
            out.append("INFO drive_from: +%.1f s" % (t_from - start))
    if not wt:
        out.append(_fmt(False, "trusted", nodata))
    elif not jt:
        out.append(_fmt(False, "trusted", "no driving (map_base never moved > %g m from its first pose)" % MOTION_START_M))
    else:
        frac = sum(1 for _, v in jt if v["status"] == 0) / len(jt)
        out.append(_fmt(frac >= need, "trusted", "%.1f%% (need >= %g%%)" % (100 * frac, 100 * need)))

    if phase == "still":
        sp = _spread([v for _, v in wb])
        if sp is None:
            out.append(_fmt(False, "spread_xy", nodata))
            out.append(_fmt(False, "spread_yaw", nodata))
        else:
            out.append(_fmt(sp[0] < STILL_SPREAD_XY_M, "spread_xy", "%.3f m (need < %g)" % (sp[0], STILL_SPREAD_XY_M)))
            out.append(_fmt(sp[1] < still_yaw_deg, "spread_yaw",
                            "%.2f deg (need < %g)" % (sp[1], still_yaw_deg)))
    else:
        if not wt:
            out.append(_fmt(False, "no_jump", nodata))
        else:
            n = sum(1 for _, v in wt if "jump" in (v["reason"], v["lio_reason"]))
            out.append(_fmt(n == 0, "no_jump", "%d jump rows" % n))
        if not wb:
            out.append(_fmt(False, "end_pose", "no map_base row in window"))
            out.append(_fmt(False, "moved", "no map_base row in window"))
        else:
            x, y, yaw = wb[-1][1]
            d = math.hypot(x - expect[0], y - expect[1])
            dy = abs(wrap_deg(yaw - expect[2]))
            out.append(_fmt(d <= END_XY_M and dy <= END_YAW_DEG, "end_pose",
                            "%.3f m, %.1f deg (need <= %g m, %g deg)" % (d, dy, END_XY_M, END_YAW_DEG)))
        path = sum(math.hypot(b[1][0] - a[1][0], b[1][1] - a[1][1]) for a, b in zip(wb, wb[1:]))
        out.append(_fmt(path >= DRIVE_MIN_PATH_M, "moved", "%.2f m (need >= %.1f)" % (path, DRIVE_MIN_PATH_M)))
    return out


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("run_dir")
    ap.add_argument("--phase", required=True, choices=("still", "drive"))
    ap.add_argument("--expect", nargs=3, type=float, default=[0.0, 0.0, 0.0], metavar=("X", "Y", "YAW_DEG"),
                    help="drive: where the run should end in the map frame (default 0 0 0)")
    ap.add_argument("--settle-s", type=float, default=5.0, help="seconds after the first TRACKING before judging")
    ap.add_argument("--still-yaw-deg", type=float, default=STILL_SPREAD_YAW_DEG,
                    help="still: yaw spread limit in deg (default %(default)s; the Hunter's 16-beam NDT jitters ~1.3 "
                         "deg in its 3 x 5 m room, its runs pass 1.5 -- user 2026-11-28)")
    a = ap.parse_args(argv)

    data, bad = {}, 0
    for name in FILES:
        path = os.path.join(a.run_dir, name + ".jsonl")
        try:
            data[name], b = load(path, PARSERS[name])
        except OSError as e:
            print("loc_check: cannot read %s: %s" % (path, e.strerror or e), file=sys.stderr)
            print("ERROR cannot read %s" % path)
            return 2
        except UnicodeDecodeError as e:
            print("loc_check: cannot read %s: %s" % (path, e), file=sys.stderr)
            print("ERROR cannot read %s" % path)
            return 2
        bad += b
    lines = judge(data, a.phase, a.expect, a.settle_s, a.still_yaw_deg)
    print("\n".join(lines))
    print("INFO malformed_lines: %d" % bad)
    return 1 if any(l.startswith("FAIL") for l in lines) else 0


if __name__ == "__main__":
    sys.exit(main())
