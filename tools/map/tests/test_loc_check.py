"""loc_check: judge a localization run from nav_logger's records (Hunter SE plan 3, Task 4).
Runs are synthesised in a temp dir: <run>/<input id>.jsonl, one {"recv": s, "msg": ...} per line."""
import json
import math

from loc_check import main


def _w(path, rows):
    with open(path, "w") as f:
        for r in rows:
            f.write((r if isinstance(r, str) else json.dumps(r)) + "\n")


def _odom(x, y, yaw_deg):
    h = math.radians(yaw_deg) / 2
    return {"pose": {"position": {"x": x, "y": y, "z": 0.0},
                     "orientation": {"x": 0.0, "y": 0.0, "z": math.sin(h), "w": math.cos(h)}}}


def make_run(tmp_path, dur=90.0, track_at=3.0, hz=1.0, states=None, status=None, reason=None,
             pose=None, cut=None, hole=None, lio_reason=None, drop=("trust", "refine_state", "map_base"), extra_lines=()):
    """dur seconds of 1/hz rows. states(t)->state, status(t)->int, reason(t)->str|None, pose(t)->(x,y,yaw)."""
    states = states or (lambda t: "TRACKING" if t >= track_at else "RELOCALIZING")
    status = status or (lambda t: 0)
    reason = reason or (lambda t: None)
    pose = pose or (lambda t: (1.0, 2.0, 30.0))
    cut = cut or {}                       # stream id -> last t that stream still publishes
    lio_reason = lio_reason or (lambda t: None)
    ts = [i / hz for i in range(int(dur * hz) + 1)]
    t0 = 1000.0
    t_hole = hole or (0, 0)               # trust rows with t in [a, b) are missing
    rows = {
        "trust": [{"recv": t0 + t, "msg": {"timestamp": t0 + t, "status": status(t), "reason": reason(t),
                                           "lio": {"status": 0, "reason": lio_reason(t)}}} for t in ts
                  if t <= cut.get("trust", 1e9) and not (t_hole[0] <= t < t_hole[1])],
        "refine_state": [{"recv": t0 + t, "msg": {"timestamp": 0, "state": states(t), "reason": ""}} for t in ts if t <= cut.get("refine_state", 1e9)],
        "map_base": [{"recv": t0 + t, "msg": _odom(*pose(t))} for t in ts if t <= cut.get("map_base", 1e9)],
    }
    for k, v in rows.items():
        if k in drop:
            _w(tmp_path / (k + ".jsonl"), v + list(extra_lines))
    return str(tmp_path)


def lap(end=(0.0, 0.0, 0.0), until=60):
    """A drive that moves 0.1 m/s toward `end` for `until` s (6 m of path), then rests there."""
    return lambda t: (end[0] + 0.1 * max(0.0, until - t), end[1], end[2])


def run(tmp_path, capsys, phase, extra=(), **kw):
    d = make_run(tmp_path, **kw)
    code = main([d, "--phase", phase, *extra])
    return code, capsys.readouterr().out


def test_still_pass(tmp_path, capsys):
    jit = lambda t: (1.0 + 0.01 * (int(t) % 2), 2.0, 30.0 + 0.2 * (int(t) % 2))
    code, out = run(tmp_path, capsys, "still", pose=jit)
    assert code == 0, out
    lines = [l for l in out.splitlines() if l.startswith(("PASS", "FAIL"))]
    assert [l.split(":")[0] for l in lines] == ["PASS window_long", "PASS stream_trust", "PASS stream_refine_state",
                                                "PASS stream_map_base", "PASS tracking", "PASS trusted",
                                                "PASS spread_xy", "PASS spread_yaw"]


def test_still_spread_fails(tmp_path, capsys):
    code, out = run(tmp_path, capsys, "still", pose=lambda t: (1.0 + (0.08 if t == 40 else 0.0), 2.0, 30.0))
    assert code == 1
    assert "FAIL spread_xy: 0.0" in out   # distance from the mean, a bit under the 0.08 jump
    assert "PASS spread_yaw" in out


def test_still_spread_exact_value(tmp_path, capsys):
    # two points 0.16 m apart, 82 rows in the window = equal counts -> every point is 0.080 from the mean
    code, out = run(tmp_path, capsys, "still", dur=89.0,
                    pose=lambda t: (1.0 + (0.16 if int(t) % 2 else 0.0), 2.0, 30.0))
    assert code == 1
    assert "FAIL spread_xy: 0.080" in out


def test_still_yaw_wraps(tmp_path, capsys):
    code, out = run(tmp_path, capsys, "still", pose=lambda t: (1.0, 2.0, 179.8 if int(t) % 2 else -179.8))
    assert code == 0, out   # 0.4 deg apart across the wrap, not 359.6
    assert "PASS spread_yaw" in out


def test_still_yaw_fails(tmp_path, capsys):
    code, out = run(tmp_path, capsys, "still", pose=lambda t: (1.0, 2.0, 30.0 + (3.0 if int(t) % 2 else 0.0)))
    assert code == 1
    assert "FAIL spread_yaw" in out


def test_still_never_tracking(tmp_path, capsys):
    code, out = run(tmp_path, capsys, "still", states=lambda t: "RELOCALIZING")
    assert code == 1
    assert "FAIL tracking" in out


def test_still_tracking_lapse_fails(tmp_path, capsys):
    code, out = run(tmp_path, capsys, "still", states=lambda t: "CONVERGING" if t == 50 else
                    ("TRACKING" if t >= 3 else "RELOCALIZING"))
    assert code == 1
    assert "FAIL tracking" in out


def test_still_too_short(tmp_path, capsys):
    code, out = run(tmp_path, capsys, "still", dur=38.0)   # TRACKING at 3 s, settle 5 s -> 30 s window
    assert code == 1
    assert "FAIL window_long: 30" in out


def test_still_untrusted_fails(tmp_path, capsys):
    code, out = run(tmp_path, capsys, "still", status=lambda t: 1 if 20 <= t < 30 else 0)
    assert code == 1
    assert "FAIL trusted" in out


def test_settle_arg(tmp_path, capsys):
    # RELOCALIZING rows right after first TRACKING are inside the default settle but outside --settle-s 0
    st = lambda t: "TRACKING" if t == 3 else ("TRACKING" if t >= 8 else "CONVERGING")
    code, out = run(tmp_path, capsys, "still", states=st)
    assert code == 0, out
    code, out = run(tmp_path, capsys, "still", states=st, extra=["--settle-s", "0"])
    assert code == 1 and "FAIL tracking" in out


def test_drive_pass(tmp_path, capsys):
    code, out = run(tmp_path, capsys, "drive", dur=60.0, status=lambda t: 1 if int(t) % 20 == 7 else 0,
                    pose=lambda t: (0.04, -0.03, 1.5) if t >= 59 else (t / 10, 0.0, 0.0),
                    states=lambda t: "CONVERGING" if 20 <= t < 22 else ("TRACKING" if t >= 3 else "WAIT_DATA"))
    assert code == 0, out
    assert "PASS end_pose" in out and "PASS no_jump" in out
    assert "PASS window_long" not in out and "spread" not in out   # still-only criteria


def test_drive_jump_fails(tmp_path, capsys):
    code, out = run(tmp_path, capsys, "drive", pose=lap(),
                    status=lambda t: 1 if t == 30 else 0, reason=lambda t: "jump" if t == 30 else None)
    assert code == 1
    assert "FAIL no_jump" in out


def test_drive_failed_state_fails(tmp_path, capsys):
    code, out = run(tmp_path, capsys, "drive", pose=lap(),
                    states=lambda t: "FAILED" if t == 40 else ("TRACKING" if t >= 3 else "WAIT_DATA"))
    assert code == 1
    assert "FAIL tracking" in out


def test_drive_end_pose_fails_and_expect(tmp_path, capsys):
    code, out = run(tmp_path, capsys, "drive", pose=lap((2.0, 1.0, 90.0)))
    assert code == 1 and "FAIL end_pose" in out
    code, out = run(tmp_path, capsys, "drive", pose=lap((2.0, 1.0, 90.0)), extra=["--expect", "2.05", "1", "89"])
    assert code == 0, out


def test_drive_end_pose_yaw_wraps(tmp_path, capsys):
    code, out = run(tmp_path, capsys, "drive", pose=lap((0.0, 0.0, -179.0)),
                    extra=["--expect", "0", "0", "180"])
    assert code == 0, out


def test_drive_low_trust_fails(tmp_path, capsys):
    code, out = run(tmp_path, capsys, "drive", pose=lap(),
                    status=lambda t: 1 if int(t) % 5 == 0 else 0)   # ~80 % trusted
    assert code == 1 and "FAIL trusted" in out


def test_missing_file_is_exit_2(tmp_path, capsys):
    d = make_run(tmp_path, drop=("refine_state", "map_base"))
    code = main([d, "--phase", "still"])
    cap = capsys.readouterr()
    assert code == 2
    assert "trust.jsonl" in cap.out + cap.err


def test_empty_file_is_not_enough_data(tmp_path, capsys):
    d = make_run(tmp_path)
    (tmp_path / "map_base.jsonl").write_text("")
    code = main([d, "--phase", "still"])
    out = capsys.readouterr().out
    assert code == 1
    assert "FAIL spread_xy" in out


def test_malformed_lines_skipped_and_counted(tmp_path, capsys):
    code, out = run(tmp_path, capsys, "still", extra_lines=["{not json", '{"recv": 1, "msg": 5}', ""])
    assert code == 0, out
    assert "malformed_lines: 6" in out   # 2 per file x 3 (blank lines ignored)


def test_still_map_base_dies_early(tmp_path, capsys):
    code, out = run(tmp_path, capsys, "still", cut={"map_base": 10})   # 2 s into the window
    assert code == 1
    assert "FAIL stream_map_base" in out


def test_stream_with_no_rows_in_window(tmp_path, capsys):
    code, out = run(tmp_path, capsys, "still", cut={"map_base": 5})
    assert code == 1 and "FAIL stream_map_base: no rows in window" in out


def test_refine_state_stops_while_tracking(tmp_path, capsys):
    code, out = run(tmp_path, capsys, "still", cut={"refine_state": 30})
    assert code == 1
    assert "FAIL stream_refine_state" in out


def test_trust_gap_fails_in_both_phases(tmp_path, capsys):
    for ph in ("still", "drive"):
        code, out = run(tmp_path, capsys, ph, hole=(40, 43), pose=lambda t: (0.0, 0.0, 0.0))   # 4 s between rows
        assert code == 1 and "FAIL stream_trust: max gap 4.00 s" in out, out


def test_trust_short_gap_ok(tmp_path, capsys):
    code, out = run(tmp_path, capsys, "still", hole=(40, 41))   # 2 s between rows is allowed
    assert code == 0, out
    assert "PASS stream_trust: max gap 2.00 s" in out


def test_drive_end_pose_must_be_in_window(tmp_path, capsys):
    code, out = run(tmp_path, capsys, "drive", cut={"map_base": 5}, pose=lambda t: (0.0, 0.0, 0.0))
    assert code == 1 and "FAIL end_pose: no map_base row in window" in out


def test_drive_lio_jump_fails(tmp_path, capsys):
    code, out = run(tmp_path, capsys, "drive", pose=lap(),
                    status=lambda t: 1 if t == 30 else 0,
                    reason=lambda t: "lio:2" if t == 30 else None,
                    lio_reason=lambda t: "jump" if t == 30 else None)
    assert code == 1
    assert "FAIL no_jump" in out


def test_drive_judges_trusted_over_the_driving_part_only(tmp_path, capsys):
    # 100 s still (all trusted) then 60 s driving at 75 % trusted: the whole window would read ~91 %
    still_then_drive = lambda t: (0.0, 0.0, 0.0) if t < 100 else (0.1 * min(t - 100, 160 - t), 0.0, 0.0)
    code, out = run(tmp_path, capsys, "drive", dur=160.0, pose=still_then_drive,
                    status=lambda t: 1 if t >= 100 and int(t) % 4 == 0 else 0)
    assert code == 1, out
    assert "FAIL trusted: 7" in out                       # ~75 %, not ~91 %
    assert "INFO drive_from: +93.0 s" in out              # first row > 0.2 m from the start is t=103; minus 2 s; window starts at t=8
    assert "PASS moved: 6.00 m (need >= 2.0)" in out
    assert "PASS tracking" in out and "PASS no_jump" in out and "PASS end_pose" in out


def test_drive_that_never_moved_fails_moved_and_trusted(tmp_path, capsys):
    code, out = run(tmp_path, capsys, "drive", pose=lambda t: (0.0, 0.0, 0.0))
    assert code == 1
    assert "FAIL moved: 0.00 m (need >= 2.0)" in out
    assert "FAIL trusted: no driving" in out
    assert "INFO drive_from: none" in out


def test_drive_moved_needs_two_metres(tmp_path, capsys):
    code, out = run(tmp_path, capsys, "drive", pose=lap(until=23))    # 1.5 m of path inside the window (it starts at t=8)
    assert code == 1 and "FAIL moved: 1.50 m (need >= 2.0)" in out


def test_still_has_no_moved_or_drive_from(tmp_path, capsys):
    code, out = run(tmp_path, capsys, "still")
    assert code == 0, out
    assert "moved" not in out and "drive_from" not in out


def test_still_yaw_limit_default_1_and_option(tmp_path, capsys):
    # default stays 1.0 deg; the Hunter rig passes --still-yaw-deg 1.5 (user 2026-11-28: its 16-beam NDT jitters
    # ~1.3 deg in a 3 x 5 m room). 2.6 deg apart -> 1.3 from the mean
    pose = lambda t: (1.0, 2.0, 30.0 + (2.6 if int(t) % 2 else 0.0))
    code, out = run(tmp_path, capsys, "still", dur=89.0, pose=pose)
    assert code == 1 and "FAIL spread_yaw: 1.30 deg (need < 1)" in out
    (tmp_path / "a").mkdir()
    code, out = run(tmp_path / "a", capsys, "still", extra=("--still-yaw-deg", "1.5"), dur=89.0, pose=pose)
    assert code == 0, out
    assert "PASS spread_yaw: 1.30 deg (need < 1.5)" in out
    (tmp_path / "b").mkdir()
    code, out = run(tmp_path / "b", capsys, "still", extra=("--still-yaw-deg", "1.5"), dur=89.0,
                    pose=lambda t: (1.0, 2.0, 30.0 + (3.2 if int(t) % 2 else 0.0)))
    assert code == 1 and "FAIL spread_yaw: 1.60 deg (need < 1.5)" in out
