"""L4 live checklist (conflib/live.py, run.py live). Nothing here sends anything: a fake robot writes nav_logger-shaped
rows ({"recv", "msg"} per line, one <input>.jsonl per input) on a fake wall clock, and records every command the step
hands to send_command. The real nav_ctl socket is replaced by one that fails the test if it is ever touched."""
import json
import math
import os
import re
import signal

import pytest

import run as runmod
from conflib import live
from conflib.report import CheckResult, EnvError, write_report

REPO = runmod.REPO
T0 = 1795650000.0          # fake wall clock at the end of the primed history
TICK = 0.01


class _NoSocket:
    def socket(self, *a, **k):
        raise AssertionError("test tried to open a real socket (nothing may be sent)")


@pytest.fixture(autouse=True)
def _never_send(monkeypatch):
    """Every test: the real send path is unusable, and live.send_command only records."""
    import nav_ctl
    monkeypatch.setattr(nav_ctl, "socket", _NoSocket())
    calls = []
    monkeypatch.setattr(live, "send_command", lambda msg, port, timeout=1.0: calls.append((msg, port)) or
                        {"ok": True, "outputs": []})
    monkeypatch.setattr(live, "_sleep", lambda dt: pytest.fail("real sleep in a live test"))
    return calls


class FakeRobot:
    """nav_logger run directory + a fake clock; send() reacts like nav_command -> gate / chassis / executor."""

    def __init__(self, root, name="20261125_120000"):
        self.run = os.path.join(str(root), name)
        os.makedirs(self.run)
        self.n = 0
        self.armed = False           # chassis
        self.gate_armed = False
        self.estop = False
        self.trust = 0
        self.refine = "TRACKING"
        self.error_code = 0
        self.pose = [0.5, -0.2, 30.0]   # x, y, yaw_deg
        self.moving = False
        self.jitter = 0.0               # map_base x alternates +-jitter (localization noise while still)
        self.obeys = True               # arm / disarm / estop / release take effect
        self.reply = {"ok": True, "outputs": ["x"]}
        self.goal_end = ("SUCCEEDED", 3.0)   # state, seconds after the goal[, reason]; None = never ends
        self.arrive_err = (0.03, 0.04, 2.0)  # dx, dy, dyaw_deg at the goal
        self.sent = []                  # (msg, port, t)
        self.events = []                # (t, fn)
        self.on_sleep = None
        self.on_send = None
        self.silent = set()             # streams that stopped
        self.wall_offset = 0.0          # a chrony step moves the wall clock (and recv), not the monotonic one
        self.advance(3.0)               # 3 s of history: self.t == T0

    @property
    def t(self):
        return T0 - 3.0 + self.n * TICK

    def clock(self):
        return self.t + self.wall_offset

    def mono(self):
        return self.t

    def write(self, name, msg, recv=None):
        with open(os.path.join(self.run, name + ".jsonl"), "a") as f:
            f.write(json.dumps({"recv": self.clock() if recv is None else recv, "msg": msg}) + "\n")

    def quat(self, yaw_deg):
        h = math.radians(yaw_deg) / 2
        return {"x": 0.0, "y": 0.0, "z": math.sin(h), "w": math.cos(h)}

    def gate_row(self):
        self.write("gate_state", {"armed": self.gate_armed, "estop": self.estop,
                                  "reason": "estop" if self.estop else ("armed" if self.gate_armed else "disarmed"),
                                  "timestamp": self.t})

    def periodic(self):
        k = self.n
        if self.moving:
            self.pose[0] += 0.001
        if k % 10 == 0 and "map_base" not in self.silent:
            x, y, yd = self.pose
            x += self.jitter if (k // 10) % 2 else -self.jitter
            self.write("map_base", {"header": {"frame_id": "map", "child_frame_id": "base_footprint"},
                                    "pose": {"position": {"x": x, "y": y, "z": 0.0}, "orientation": self.quat(yd)}})
        if k % 10 == 0 and "trust" not in self.silent:
            self.write("trust", {"lio": {"reason": "ok", "status": 0}, "reason": "ok" if self.trust == 0 else "stale",
                                 "status": self.trust, "timestamp": self.t})
        if k % 20 == 0 and "chassis_state" not in self.silent:
            self.write("chassis_state", {"armed": self.armed, "battery_v": 26.0, "control_mode": 1,
                                         "error_code": self.error_code, "estop": self.estop,
                                         "mode": "armed" if self.armed else "disarmed", "reason": "",
                                         "timestamp": self.t, "vehicle_state": 0})
        if k % 50 == 0 and "refine_state" not in self.silent:
            self.write("refine_state", {"reason": "published", "state": self.refine, "timestamp": self.t})
        if k % 100 == 0 and "gate_state" not in self.silent:
            self.gate_row()

    def advance(self, dt):
        for _ in range(max(1, int(round(dt / TICK)))):
            self.n += 1
            for ev in [e for e in self.events if e[0] <= self.t + 1e-9]:
                self.events.remove(ev)
                ev[1]()
            self.periodic()

    def sleep(self, dt):
        self.advance(dt)
        if self.on_sleep:
            self.on_sleep(self)

    def later(self, dt, fn):
        self.events.append((self.t + dt, fn))

    def send(self, msg, port, timeout=1.0):
        self.sent.append((dict(msg), port, self.t))
        if self.on_send:
            r = self.on_send(self, msg)
            if r != "continue":
                return r
        c = msg.get("cmd")
        if self.obeys:
            if c == "arm" and not self.estop:
                self.later(0.15, lambda: self._set(armed=True, gate_armed=True))
            elif c == "disarm":
                self.later(0.15, lambda: self._set(armed=False, gate_armed=False))
            elif c == "estop":
                self.later(0.15, lambda: self._set(estop=True, armed=False, gate_armed=False))
            elif c == "release":
                self.later(0.15, lambda: self._set(estop=False))
            elif c == "goal":
                gid = msg["id"]
                self.later(0.05, lambda: self.write("goal_status", {"id": gid, "reason": "", "state": "ACTIVE",
                                                                    "timestamp": self.t}))
                if self.goal_end:
                    state, after = self.goal_end[:2]
                    why = self.goal_end[2] if len(self.goal_end) > 2 else ""

                    def end():
                        dx, dy, dyaw = self.arrive_err
                        self.pose = [msg["x"] + dx, msg["y"] + dy, math.degrees(msg["yaw"]) + dyaw]
                        self.write("goal_status", {"id": gid, "reason": why, "state": state, "timestamp": self.t})
                    self.later(after, end)
        return self.reply

    def _set(self, **kw):
        for k, v in kw.items():
            setattr(self, k, v)
        self.gate_row()

    def cmds(self):
        return [m["cmd"] for m, _, _ in self.sent]


@pytest.fixture
def robot(tmp_path, monkeypatch):
    root = tmp_path / "dora_logs"
    root.mkdir()
    r = FakeRobot(root)
    monkeypatch.setenv("NAV_LOG_DIR", str(root))
    monkeypatch.setattr(live, "_clock", r.clock)
    monkeypatch.setattr(live, "_mono", r.mono, raising=False)
    monkeypatch.setattr(live, "_sleep", r.sleep)
    monkeypatch.setattr(live, "send_command", r.send)
    return r


def L(tmp_path, *argv):
    """run.py live <argv...> --work <tmp>/w (and --robot tracer_mini unless given), in process."""
    robot = [] if "--robot" in argv else ["--robot", "tracer_mini"]
    return runmod.main(["live"] + list(argv) + robot + ["--work", str(tmp_path / "w")])


def entries(tmp_path):
    p = tmp_path / "w" / "live.json"
    return json.load(open(str(p))) if p.exists() else []


def results(tmp_path, step=None):
    return [r for e in entries(tmp_path) if step is None or e["step"] == step for r in e["results"]]


def armed_robot(tmp_path, robot):
    """preflight + arm as the user would (each its own invocation)."""
    assert L(tmp_path, "preflight") == 0
    assert L(tmp_path, "arm") == 0
    robot.advance(0.5)
    robot.sent.clear()


# ---------------------------------------------------------------- reading the nav_logger run

def test_latest_run_newest_by_name(tmp_path, monkeypatch):
    for d in ("20261124_090000", "20261125_081624", "20261125_070000"):
        (tmp_path / d).mkdir()
    (tmp_path / "zz_not_a_dir.txt").write_text("x")
    assert live.latest_run(str(tmp_path)) == str(tmp_path / "20261125_081624")
    monkeypatch.setenv("NAV_LOG_DIR", str(tmp_path))
    assert live.latest_run() == str(tmp_path / "20261125_081624")


def test_latest_run_missing_is_env_error(tmp_path):
    with pytest.raises(live.EnvError):
        live.latest_run(str(tmp_path / "nope"))
    with pytest.raises(live.EnvError):
        live.latest_run(str(tmp_path))          # no run directories


def test_last_ignores_partial_line_and_missing(tmp_path):
    run = str(tmp_path)
    assert live.last(run, "trust") is None
    with open(os.path.join(run, "trust.jsonl"), "w") as f:
        f.write(json.dumps({"recv": 1.0, "msg": {"status": 2}}) + "\n")
        f.write(json.dumps({"recv": 2.0, "msg": {"status": 0}}) + "\n")
        f.write('{"recv": 3.0, "msg": {"sta')            # nav_logger mid-write
    assert live.last(run, "trust") == {"recv": 2.0, "msg": {"status": 0}}


def test_rows_since_reads_across_blocks(tmp_path):
    run = str(tmp_path)
    with open(os.path.join(run, "map_base.jsonl"), "w") as f:
        for i in range(5000):
            f.write(json.dumps({"recv": 100.0 + i * 0.1, "msg": {"pad": "x" * 100}}) + "\n")
    rows = live.rows_since(run, "map_base", 100.0 + 4000 * 0.1 - 1e-6)
    assert len(rows) == 1000 and rows[0]["recv"] == pytest.approx(500.0)


# ---------------------------------------------------------------- preflight

def test_preflight_all_pass(robot):
    rs = live.preflight(robot.run, robot.t)
    assert [(r.id, r.level, r.result) for r in rs] == [("L4.trust", 4, "PASS"), ("L4.refine", 4, "PASS"),
                                                       ("L4.chassis", 4, "PASS")]


@pytest.mark.parametrize("setup, bad", [
    (lambda r: setattr(r, "trust", 2), "L4.trust"),
    (lambda r: r.silent.add("trust") or r.advance(1.2), "L4.trust"),            # older than 1 s
    (lambda r: setattr(r, "refine", "CONVERGING"), "L4.refine"),
    (lambda r: r.silent.add("refine_state") or r.advance(2.2), "L4.refine"),    # older than 2 s
    (lambda r: setattr(r, "armed", True), "L4.chassis"),
    (lambda r: setattr(r, "error_code", 3), "L4.chassis"),
    (lambda r: r.silent.add("chassis_state") or r.advance(1.2), "L4.chassis"),  # older than 1 s
])
def test_preflight_fails_each(robot, setup, bad):
    setup(robot)
    robot.advance(0.6)
    rs = {r.id: r for r in live.preflight(robot.run, robot.t)}
    assert rs[bad].result == "FAIL"
    assert all(r.result == "PASS" for k, r in rs.items() if k != bad), rs


def test_preflight_refine_tracking_prefix_and_chassis_without_error_code(tmp_path):
    run, now = str(tmp_path), 1000.0
    for name, msg in (("trust", {"status": 0, "reason": "ok"}), ("refine_state", {"state": "TRACKING (held)"}),
                      ("chassis_state", {"armed": False, "reason": "boot"})):
        with open(os.path.join(run, name + ".jsonl"), "w") as f:
            f.write(json.dumps({"recv": now - 0.1, "msg": msg}) + "\n")
    assert [r.result for r in live.preflight(run, now)] == ["PASS", "PASS", "PASS"]


def test_preflight_no_logs_all_fail(tmp_path):
    assert [r.result for r in live.preflight(str(tmp_path), 1000.0)] == ["FAIL", "FAIL", "FAIL"]


def test_cli_preflight_records_and_prints_pose(tmp_path, robot, capsys):
    assert L(tmp_path, "preflight") == 0
    out = capsys.readouterr().out
    assert "pose" in out and "0.500" in out and robot.run in out
    (e,) = entries(tmp_path)
    assert e["step"] == "preflight" and e["run"] == robot.run and e["time"] == pytest.approx(robot.t)
    assert [r["id"] for r in e["results"]] == ["L4.trust", "L4.refine", "L4.chassis"]
    assert e["pose"][0] == pytest.approx(0.5)
    assert robot.sent == []


def test_cli_preflight_fail_exit1(tmp_path, robot):
    robot.trust = 2
    robot.advance(0.5)
    assert L(tmp_path, "preflight") == 1
    assert robot.sent == []


@pytest.mark.parametrize("step", ["preflight", "arm", "estop", "release"])
def test_cli_no_run_dir_exit2_nothing_sent(tmp_path, monkeypatch, _never_send, step, capsys):
    monkeypatch.setenv("NAV_LOG_DIR", str(tmp_path / "none"))
    assert L(tmp_path, step) == 2
    assert _never_send == []
    assert "Traceback" not in capsys.readouterr().err


def test_cli_goal_no_run_dir_exit2_nothing_sent(tmp_path, monkeypatch, _never_send):
    monkeypatch.setenv("NAV_LOG_DIR", str(tmp_path / "none"))
    assert L(tmp_path, "goal", "--x", "0", "--y", "0", "--yaw-deg", "0") == 2
    assert _never_send == []


def test_disarm_is_never_refused(tmp_path, monkeypatch, _never_send, capsys):
    """Disarm only makes the robot safer: it is sent even when the log cannot be found (then exit 2, unverified)."""
    monkeypatch.setenv("NAV_LOG_DIR", str(tmp_path / "none"))
    assert L(tmp_path, "disarm") == 2
    assert _never_send == [({"cmd": "disarm"}, 9998)]
    assert "9998" in capsys.readouterr().out.splitlines()[0]


# ---------------------------------------------------------------- arm

def test_arm_without_preflight_refused(tmp_path, robot, capsys):
    assert L(tmp_path, "arm") == 2
    assert robot.sent == []
    assert "nothing sent" in capsys.readouterr().err


def test_arm_preflight_older_than_120s_refused(tmp_path, robot):
    assert L(tmp_path, "preflight") == 0
    robot.advance(120.5)
    assert L(tmp_path, "arm") == 2
    assert robot.sent == []


def test_arm_preflight_119s_ok(tmp_path, robot, capsys):
    assert L(tmp_path, "preflight") == 0
    robot.advance(119.0)
    capsys.readouterr()
    assert L(tmp_path, "arm") == 0
    assert [(m, p) for m, p, _ in robot.sent] == [({"cmd": "arm"}, 9998)]
    assert "9998" in capsys.readouterr().out.splitlines()[0]
    (r,) = results(tmp_path, "arm")
    assert r["id"] == "L4.arm" and r["result"] == "PASS"


def test_arm_latest_preflight_failed_refused(tmp_path, robot):
    assert L(tmp_path, "preflight") == 0
    robot.trust = 2
    robot.advance(0.5)
    assert L(tmp_path, "preflight") == 1
    assert L(tmp_path, "arm") == 2
    assert robot.sent == []


def test_arm_preflight_from_another_run_refused(tmp_path, robot):
    assert L(tmp_path, "preflight") == 0
    os.makedirs(os.path.join(os.path.dirname(robot.run), "20261125_130000"))   # the dataflow restarted
    assert L(tmp_path, "arm") == 2
    assert robot.sent == []


def test_arm_estop_latched_refused(tmp_path, robot):
    assert L(tmp_path, "preflight") == 0
    robot._set(estop=True)
    robot.advance(0.3)
    assert L(tmp_path, "arm") == 2
    assert robot.sent == []


def test_arm_not_armed_within_2s_fail_no_retry(tmp_path, robot):
    assert L(tmp_path, "preflight") == 0
    robot.obeys = False
    assert L(tmp_path, "arm") == 1
    assert robot.cmds() == ["arm"]
    (r,) = results(tmp_path, "arm")
    assert r["result"] == "FAIL"


def test_arm_armed_before_send_does_not_count(tmp_path, robot):
    """Only chassis_state rows received after the send count."""
    assert L(tmp_path, "preflight") == 0
    robot.obeys = False
    robot.write("chassis_state", {"armed": True, "error_code": 0}, recv=robot.t - 0.01)
    assert L(tmp_path, "arm") == 1


def test_arm_no_reply_is_fail(tmp_path, robot):
    assert L(tmp_path, "preflight") == 0
    robot.reply = None
    assert L(tmp_path, "arm") == 1
    assert robot.cmds() == ["arm"]


# ---------------------------------------------------------------- goal: refusals (nothing sent)

def goal(tmp_path, x, y, yaw, *extra):
    return L(tmp_path, "goal", "--x", str(x), "--y", str(y), "--yaw-deg", str(yaw), *extra)


def test_goal_not_armed_refused(tmp_path, robot):
    assert goal(tmp_path, 0.8, -0.2, 30) == 2
    assert robot.sent == []
    (e,) = entries(tmp_path)
    assert e["step"] == "goal" and e["results"] == [] and "armed" in e["refused"]


@pytest.mark.parametrize("spoil", [
    lambda r: r.silent.add("chassis_state") or r.advance(1.2),       # chassis_state older than 1 s
    lambda r: r._set(armed=False),                                    # chassis not armed
    lambda r: r._set(gate_armed=False),                               # gate not armed
    lambda r: r._set(estop=True),                                     # gate e-stop
    lambda r: r.silent.add("gate_state") or r.advance(2.5),           # gate_state older than 2 s
    lambda r: r.silent.add("map_base") or r.advance(1.2),             # no fresh pose
])
def test_goal_precondition_refused(tmp_path, robot, spoil):
    armed_robot(tmp_path, robot)
    spoil(robot)
    robot.advance(0.3)
    assert goal(tmp_path, 0.8, -0.2, 30) == 2
    assert robot.sent == []
    assert results(tmp_path, "goal") == []


def test_goal_too_far_refused(tmp_path, robot, capsys):
    armed_robot(tmp_path, robot)
    assert goal(tmp_path, 0.5 + 1.01, -0.2, 0) == 2       # max_goal_dist_m 1.0 (robots/tracer_mini/kit.yaml)
    assert robot.sent == []
    assert "max_goal_dist_m" in capsys.readouterr().err


def test_goal_distance_from_the_robots_kit(tmp_path, robot):
    repo = tmp_path / "repo"
    (repo / "robots" / "tracer_mini").mkdir(parents=True)
    (repo / "robots" / "tracer_mini" / "kit.yaml").write_text(
        "kit_version: 1\nrobot: tracer_mini\nstack: lio3d\nclaims: 4\nlive:\n  max_goal_dist_m: 0.3\n")
    armed_robot(tmp_path, robot)
    assert goal(tmp_path, 0.5 + 0.5, -0.2, 0, "--repo", str(repo)) == 2
    assert robot.sent == []


@pytest.mark.parametrize("bad", [["--x", "nan"], ["--yaw-deg", "inf"], ["--id", "a b"], ["--id", "l4-x-r1"]])
def test_goal_bad_arguments_refused(tmp_path, robot, bad):
    armed_robot(tmp_path, robot)
    argv = {"--x": "0.8", "--y": "-0.2", "--yaw-deg": "30"}
    if bad[0] in argv:
        argv[bad[0]] = bad[1]
        extra = []
    else:
        extra = bad
    flat = [s for kv in argv.items() for s in kv]
    assert L(tmp_path, "goal", *flat, *extra) == 2
    assert robot.sent == []


# ---------------------------------------------------------------- goal: sending

def test_goal_succeeded_error_like_live_drive(tmp_path, robot, capsys):
    armed_robot(tmp_path, robot)
    capsys.readouterr()
    assert goal(tmp_path, 1.2, 0.1, 45, "--id", "l4-test") == 0
    assert "9998" in capsys.readouterr().out.splitlines()[0]
    ((m, port, _),) = robot.sent
    assert port == 9998
    assert m == {"cmd": "goal", "x": 1.2, "y": 0.1, "yaw": pytest.approx(math.radians(45)), "id": "l4-test"}
    (r,) = results(tmp_path, "goal")
    ev = r["evidence"]
    assert r["id"] == "L4.goal" and r["result"] == "PASS"
    assert ev["state"] == "SUCCEEDED" and ev["err_cm"] == pytest.approx(5.0, abs=0.05)
    assert ev["err_deg"] == pytest.approx(2.0, abs=0.01) and ev["n"] >= 4


def test_goal_default_id(tmp_path, robot):
    armed_robot(tmp_path, robot)
    assert goal(tmp_path, 1.2, 0.1, 45) == 0
    assert robot.sent[0][0]["id"] == "l4-%d" % int(robot.sent[0][2])


def test_goal_resend_id_counts(tmp_path, robot):
    """goal_resume resends as <id>-r<n>: its terminal state is this goal's."""
    armed_robot(tmp_path, robot)
    robot.goal_end = None

    def resent(r, msg):
        if msg["cmd"] == "goal":
            r.later(2.0, lambda: r.write("goal_status", {"id": msg["id"] + "-r1", "state": "SUCCEEDED",
                                                           "reason": ""}))
        return "continue"
    robot.on_send = resent
    assert goal(tmp_path, 1.0, -0.2, 30, "--id", "g7") == 0


def test_goal_other_ids_ignored_then_timeout(tmp_path, robot):
    armed_robot(tmp_path, robot)
    robot.goal_end = None
    robot.later(1.0, lambda: robot.write("goal_status", {"id": "other", "state": "SUCCEEDED", "reason": ""}))
    robot.later(1.0, lambda: robot.write("goal_status", {"id": "g7-run", "state": "SUCCEEDED", "reason": ""}))
    assert goal(tmp_path, 1.0, -0.2, 30, "--id", "g7") == 1
    assert robot.cmds() == ["goal", "disarm"]


@pytest.mark.parametrize("state, reason", [("ABORTED", "no_path"), ("CANCELED", "loc_lost")])
def test_goal_ended_not_succeeded_disarms_once_first(tmp_path, robot, state, reason):
    """R36: goal_resume could resend <id>-r<n> up to 120 s later and move the car without a new go -> disarm."""
    armed_robot(tmp_path, robot)
    robot.goal_end = (state, 2.0, reason)
    seen, handlers = [], []

    def spy(r, msg):
        if msg["cmd"] == "disarm":
            seen.append([x["id"] for x in results(tmp_path, "goal")])
            handlers.append(signal.getsignal(signal.SIGINT))
        return "continue"
    robot.on_send = spy
    before = signal.getsignal(signal.SIGINT)
    assert goal(tmp_path, 1.0, -0.2, 30) == 1
    assert robot.cmds() == ["goal", "disarm"]
    assert robot.sent[1][1] == 9998
    assert seen == [[]]                                  # disarm before the record
    assert handlers == [signal.SIG_IGN] and signal.getsignal(signal.SIGINT) is before
    (r,) = results(tmp_path, "goal")
    assert r["id"] == "L4.goal" and r["result"] == "FAIL"
    assert r["evidence"] == {"state": state, "reason": reason, "disarmed": True}
    robot.advance(0.3)
    assert not robot.armed and not robot.gate_armed


@pytest.mark.parametrize("state", ["ABORTED", "CANCELED"])
def test_goal_ended_disarm_not_confirmed(tmp_path, robot, state, capsys):
    armed_robot(tmp_path, robot)
    robot.goal_end = (state, 2.0, "x")

    def no_reply_to_disarm(r, msg):
        return None if msg["cmd"] == "disarm" else "continue"
    robot.on_send = no_reply_to_disarm
    assert goal(tmp_path, 1.0, -0.2, 30) == 1
    assert robot.cmds() == ["goal", "disarm"]               # no retry
    (r,) = results(tmp_path, "goal")
    assert r["result"] == "FAIL" and r["evidence"] == {"state": state, "reason": "x", "disarmed": False}
    assert "remote" in capsys.readouterr().out


def test_goal_resend_ending_aborted_disarms(tmp_path, robot):
    armed_robot(tmp_path, robot)
    robot.goal_end = None

    def resent(r, msg):
        if msg["cmd"] == "goal":
            r.later(2.0, lambda: r.write("goal_status", {"id": msg["id"] + "-r2", "state": "ABORTED",
                                                           "reason": "no_path"}))
        return "continue"
    robot.on_send = resent
    assert goal(tmp_path, 1.0, -0.2, 30, "--id", "g7") == 1
    assert robot.cmds() == ["goal", "disarm"]
    assert results(tmp_path, "goal")[0]["evidence"]["state"] == "ABORTED"


def test_goal_succeeded_stays_armed(tmp_path, robot, capsys):
    armed_robot(tmp_path, robot)
    assert goal(tmp_path, 1.0, -0.2, 30) == 0
    assert robot.cmds() == ["goal"]
    assert robot.armed and "next step `live disarm`" in capsys.readouterr().out


def test_goal_rejected_fail_no_disarm(tmp_path, robot):
    armed_robot(tmp_path, robot)
    robot.reply = {"ok": False, "outputs": []}
    assert goal(tmp_path, 1.0, -0.2, 30) == 1
    assert robot.cmds() == ["goal"]
    assert results(tmp_path, "goal")[0]["result"] == "FAIL"


def _disarm_spy(tmp_path, seen):
    """on_send: when the disarm goes out, note whether L4.goal was already recorded (it must not be)."""
    def spy(r, msg):
        if msg["cmd"] == "disarm":
            seen.append([x["id"] for x in results(tmp_path, "goal")])
        return "continue"
    return spy


def test_goal_ctrl_c_disarms_first_exactly_once(tmp_path, robot):
    armed_robot(tmp_path, robot)
    robot.goal_end = ("SUCCEEDED", 10.0)
    seen = []
    robot.on_send = _disarm_spy(tmp_path, seen)

    def ctrl_c(r):
        if r.cmds() == ["goal"] and r.t - r.sent[0][2] > 1.0:
            raise KeyboardInterrupt
    robot.on_sleep = ctrl_c
    assert goal(tmp_path, 1.0, -0.2, 30) == 1
    assert robot.cmds() == ["goal", "disarm"]
    assert robot.sent[1][1] == 9998
    assert seen == [[]]                                  # disarm went out before anything was recorded
    (r,) = results(tmp_path, "goal")
    assert r["id"] == "L4.goal" and r["result"] == "FAIL" and r["evidence"] == "interrupted"


def test_goal_ctrl_c_during_goal_send_disarms(tmp_path, robot):
    armed_robot(tmp_path, robot)

    def interrupted_send(r, msg):
        if msg["cmd"] == "goal":
            raise KeyboardInterrupt
        return "continue"
    robot.on_send = interrupted_send
    assert goal(tmp_path, 1.0, -0.2, 30) == 1
    assert robot.cmds() == ["goal", "disarm"]
    assert results(tmp_path, "goal")[0]["evidence"] == "interrupted"


def test_goal_ctrl_c_disarm_raises_no_retry(tmp_path, robot, capsys):
    armed_robot(tmp_path, robot)
    robot.goal_end = None

    def failing_disarm(r, msg):
        if msg["cmd"] == "disarm":
            raise OSError("network down")
        return "continue"
    robot.on_send = failing_disarm
    robot.on_sleep = lambda r: (_ for _ in ()).throw(KeyboardInterrupt) if r.t - r.sent[0][2] > 0.5 else None
    assert goal(tmp_path, 1.0, -0.2, 30) == 1
    assert robot.cmds() == ["goal", "disarm"]
    assert results(tmp_path, "goal")[0]["evidence"] == "interrupted"
    assert "remote" in capsys.readouterr().out


def test_goal_second_ctrl_c_during_disarm_ignored(tmp_path, robot):
    armed_robot(tmp_path, robot)
    robot.goal_end = None
    handlers = []

    def disarm_sees_sigint(r, msg):
        if msg["cmd"] == "disarm":
            handlers.append(signal.getsignal(signal.SIGINT))
        return "continue"
    robot.on_send = disarm_sees_sigint
    robot.on_sleep = lambda r: (_ for _ in ()).throw(KeyboardInterrupt) if r.t - r.sent[0][2] > 0.5 else None
    before = signal.getsignal(signal.SIGINT)
    assert goal(tmp_path, 1.0, -0.2, 30) == 1
    assert handlers == [signal.SIG_IGN]
    assert signal.getsignal(signal.SIGINT) is before


def test_goal_timeout_disarms_first(tmp_path, robot):
    armed_robot(tmp_path, robot)
    robot.goal_end = None
    seen = []
    robot.on_send = _disarm_spy(tmp_path, seen)
    assert goal(tmp_path, 1.0, -0.2, 30) == 1
    assert robot.cmds() == ["goal", "disarm"]
    assert seen == [[]]
    t_goal, t_disarm = robot.sent[0][2], robot.sent[1][2]
    assert 60.0 <= t_disarm - t_goal < 61.0
    assert results(tmp_path, "goal")[0]["evidence"] == "timeout"


def test_goal_timeout_from_ackermann_plan(tmp_path, robot):
    """An Ackermann robot's planner logs plan_info: the limit follows the first plan (7.4 m, 11 cusps -> 133.2 s)."""
    armed_robot(tmp_path, robot)
    robot.goal_end = None
    seen = []
    spy = _disarm_spy(tmp_path, seen)

    def on_send(r, msg):
        if msg["cmd"] == "goal":
            r.later(0.3, lambda: r.write("plan_info", {"goal_id": msg["id"], "ok": True, "poses": 80, "cusps": 11,
                                                       "length_m": 7.4}))
            r.later(1.3, lambda: r.write("plan_info", {"goal_id": msg["id"], "ok": True, "poses": 9, "cusps": 1,
                                                       "length_m": 0.5, "replan_seq": 1}))
        return spy(r, msg)
    robot.on_send = on_send
    assert goal(tmp_path, 1.0, -0.2, 30) == 1
    assert robot.cmds() == ["goal", "disarm"]
    t_goal, t_disarm = robot.sent[0][2], robot.sent[1][2]
    assert 133.2 <= t_disarm - t_goal < 134.2
    assert results(tmp_path, "goal")[0]["evidence"] == "timeout (133.2 s, from the plan)"


@pytest.mark.parametrize("info,want", [(None, 60.0), ({"ok": False, "cusps": 9, "length_m": 9.0}, 60.0),
                                       ({"ok": True, "cusps": 0, "length_m": 1.0}, 60.0),
                                       ({"ok": True, "cusps": 11, "length_m": 7.4}, 133.2),
                                       ({"ok": True, "cusps": 30, "length_m": 12.0}, 180.0)])
def test_goal_timeout_values(info, want):
    assert live.goal_timeout(info) == want


def test_goal_sigterm_is_ctrl_c(tmp_path, robot):
    armed_robot(tmp_path, robot)
    robot.goal_end = None
    before = signal.getsignal(signal.SIGTERM)
    fired = []

    def term(r):
        if not fired and r.t - r.sent[0][2] > 0.5:
            fired.append(1)
            h = signal.getsignal(signal.SIGTERM)
            assert h not in (signal.SIG_DFL, None, before), "no SIGTERM handler during goal: would kill pytest"
            os.kill(os.getpid(), signal.SIGTERM)
    robot.on_sleep = term
    assert goal(tmp_path, 1.0, -0.2, 30) == 1
    assert robot.cmds() == ["goal", "disarm"]
    assert results(tmp_path, "goal")[0]["evidence"] == "interrupted"
    assert signal.getsignal(signal.SIGTERM) is before


def test_goal_not_confirmed_disarms(tmp_path, robot):
    """No reply: the goal may be in the dataflow without anyone watching it -> disarm, FAIL."""
    armed_robot(tmp_path, robot)
    robot.reply = None
    assert goal(tmp_path, 1.0, -0.2, 30) == 1
    assert robot.cmds() == ["goal", "disarm"]
    assert results(tmp_path, "goal")[0]["result"] == "FAIL"


def test_goal_internal_error_disarms(tmp_path, robot, monkeypatch):
    armed_robot(tmp_path, robot)

    def boom(*a, **k):
        raise RuntimeError("log unreadable")
    monkeypatch.setattr(live, "_goal_ends", boom)
    assert goal(tmp_path, 1.0, -0.2, 30) == 1
    assert robot.cmds() == ["goal", "disarm"]
    assert "log unreadable" in results(tmp_path, "goal")[0]["evidence"]


def test_goal_ctrl_c_before_send_sends_nothing(tmp_path, robot, monkeypatch):
    armed_robot(tmp_path, robot)

    def ctrl_c(*a, **k):
        raise KeyboardInterrupt
    monkeypatch.setattr(live, "load_kit", ctrl_c)
    assert goal(tmp_path, 1.0, -0.2, 30) == 2
    assert robot.sent == []


# ---------------------------------------------------------------- disarm / estop / release

def test_disarm_pass(tmp_path, robot, capsys):
    armed_robot(tmp_path, robot)
    capsys.readouterr()
    assert L(tmp_path, "disarm") == 0
    assert [(m, p) for m, p, _ in robot.sent] == [({"cmd": "disarm"}, 9998)]
    assert "9998" in capsys.readouterr().out.splitlines()[0]
    assert results(tmp_path, "disarm")[0]["id"] == "L4.disarm"
    assert results(tmp_path, "disarm")[0]["result"] == "PASS"


def test_disarm_stays_armed_fail(tmp_path, robot):
    armed_robot(tmp_path, robot)
    robot.obeys = False
    assert L(tmp_path, "disarm") == 1
    assert robot.cmds() == ["disarm"]


def test_disarm_custom_port(tmp_path, robot, capsys):
    assert L(tmp_path, "disarm", "--port", "19997") == 0
    assert robot.sent[0][1] == 19997
    assert "19997" in capsys.readouterr().out.splitlines()[0]


def test_estop_moving_refused(tmp_path, robot):
    robot.moving = True
    robot.advance(1.5)
    assert L(tmp_path, "estop") == 2
    assert robot.sent == []


def test_estop_no_fresh_pose_refused(tmp_path, robot):
    robot.silent.add("map_base")
    robot.advance(1.2)
    assert L(tmp_path, "estop") == 2
    assert robot.sent == []


STILL_RULE_WORDS = ("chassis_state", "armed", "spread", "5 cm")


def _estop_refused(tmp_path, robot, capsys):
    assert L(tmp_path, "estop") == 2
    assert robot.sent == []
    err = capsys.readouterr().err
    assert "nothing sent" in err and all(w in err for w in STILL_RULE_WORDS), err      # names both conditions


def test_estop_2cm_jitter_disarmed_sends(tmp_path, robot):
    """R45: map_base jitters 2-3 cm/s while the car stands still; that must not block the e-stop test."""
    robot.jitter = 0.01                     # spread 2 cm
    robot.advance(1.5)
    assert L(tmp_path, "estop") == 0
    assert robot.cmds() == ["estop"]
    assert results(tmp_path, "estop")[0]["evidence"]["spread_cm"] == pytest.approx(2.0, abs=0.01)


def test_estop_armed_refused(tmp_path, robot, capsys):
    robot._set(armed=True)
    robot.advance(0.5)
    _estop_refused(tmp_path, robot, capsys)


def test_estop_stale_chassis_refused(tmp_path, robot, capsys):
    robot.silent.add("chassis_state")
    robot.advance(1.2)
    _estop_refused(tmp_path, robot, capsys)


def test_estop_6cm_spread_refused(tmp_path, robot, capsys):
    robot.jitter = 0.03                     # spread 6 cm
    robot.advance(1.5)
    _estop_refused(tmp_path, robot, capsys)


def test_estop_one_pose_refused(tmp_path, robot, capsys):
    robot.silent.add("map_base")
    robot.advance(1.2)
    robot.write("map_base", {"pose": {"position": {"x": 0.5, "y": -0.2, "z": 0.0}, "orientation": robot.quat(30)}})
    _estop_refused(tmp_path, robot, capsys)


def test_estop_spread_just_under_1cm_ok(tmp_path, robot):
    robot.pose[0] += 0.009
    robot.advance(0.3)
    assert L(tmp_path, "estop") == 0
    assert robot.cmds() == ["estop"]


def test_estop_pass_and_fail(tmp_path, robot):
    assert L(tmp_path, "estop") == 0
    assert robot.cmds() == ["estop"]
    (r,) = results(tmp_path, "estop")
    assert r["id"] == "L4.estop" and r["result"] == "PASS"
    robot._set(estop=False)
    robot.obeys = False
    robot.advance(0.5)
    assert L(tmp_path, "estop") == 1
    assert robot.cmds() == ["estop", "estop"]


def test_release(tmp_path, robot):
    robot._set(estop=True)
    robot.advance(0.3)
    assert L(tmp_path, "release") == 0
    assert robot.cmds() == ["release"]
    assert results(tmp_path, "release")[0]["result"] == "PASS"
    robot._set(estop=True)
    robot.obeys = False
    assert L(tmp_path, "release") == 1


# ---------------------------------------------------------------- help, one step per call

@pytest.mark.parametrize("step", ["arm", "goal"])
def test_help_says_go(step, capsys):
    with pytest.raises(SystemExit) as e:
        runmod.main(["live", step, "--help"])
    assert e.value.code == 0
    assert "Run only after the user says go." in capsys.readouterr().out


def test_live_needs_a_step(capsys):
    with pytest.raises(SystemExit) as e:
        runmod.main(["live"])
    assert e.value.code == 2


def test_each_step_sends_only_its_own_command(tmp_path, robot):
    assert L(tmp_path, "preflight") == 0
    assert robot.cmds() == []
    assert L(tmp_path, "arm") == 0
    assert robot.cmds() == ["arm"]
    robot.advance(0.5)
    assert goal(tmp_path, 1.0, -0.2, 30) == 0
    assert robot.cmds() == ["arm", "goal"]
    assert L(tmp_path, "disarm") == 0
    assert robot.cmds() == ["arm", "goal", "disarm"]
    robot.advance(1.5)
    assert L(tmp_path, "estop") == 0
    assert L(tmp_path, "release") == 0
    assert robot.cmds() == ["arm", "goal", "disarm", "estop", "release"]
    ids = [r["id"] for r in results(tmp_path)]
    assert ids == ["L4.trust", "L4.refine", "L4.chassis", "L4.arm", "L4.goal", "L4.disarm", "L4.estop",
                   "L4.release"]


# ---------------------------------------------------------------- report

def _check_report(tmp_path, robot="tracer_mini", site="garage_20261121", exceptions=(), **meta):
    w = tmp_path / "w"
    w.mkdir(exist_ok=True)
    rs = [CheckResult("static.x", 0, "L0", "PASS", "ok"), CheckResult("C1.boot_disarmed", 1, "rule 1", "PASS", {}),
          CheckResult("S1.streams", 2, "L2 S1", "PASS", {})]
    write_report(str(w / "report.json"), dict({"robot": robot, "site": site, "requested_level": 2, "repo": REPO,
                                               "exceptions": list(exceptions)}, **meta), rs)
    return w / "report.json"


def _live_json(tmp_path, *entries_):
    w = tmp_path / "w"
    w.mkdir(exist_ok=True)
    (w / "live.json").write_text(json.dumps(list(entries_)))


def _entry(step, t, *res, port=9998, run="/r"):
    e = {"step": step, "time": t, "run": run, "results": [
        {"id": i, "level": 4, "clause": "L4", "result": v, "evidence": None} for i, v in res]}
    if step != "preflight":
        e["port"] = port
    return e


ALL_PASS = [_entry("preflight", 1.0, ("L4.trust", "PASS"), ("L4.refine", "PASS"), ("L4.chassis", "PASS")),
            _entry("arm", 2.0, ("L4.arm", "PASS")), _entry("goal", 3.0, ("L4.goal", "PASS")),
            _entry("disarm", 4.0, ("L4.disarm", "PASS")), _entry("estop", 5.0, ("L4.estop", "PASS")),
            _entry("release", 6.0, ("L4.release", "PASS"))]


def report(tmp_path, *extra):
    return L(tmp_path, "report", "--robot", "tracer_mini", "--site", "garage_20261121", *extra)


def test_report_merges_to_level4(tmp_path, capsys):
    _check_report(tmp_path)
    _live_json(tmp_path, *ALL_PASS)
    assert report(tmp_path) == 0
    d = json.load(open(str(tmp_path / "w" / "report_l4.json")))
    assert d["level"] == 4 and d["meta"]["requested_level"] == 4 and d["meta"]["site"] == "garage_20261121"
    assert [r["id"] for r in d["results"] if r["level"] == 4] == list(live.L4_IDS)
    assert "level: L4" in capsys.readouterr().out
    assert json.load(open(str(tmp_path / "w" / "report.json")))["level"] == 2     # the check report is untouched


def test_report_latest_result_per_id(tmp_path):
    _check_report(tmp_path)
    _live_json(tmp_path, _entry("goal", 0.5, ("L4.goal", "FAIL")), *ALL_PASS)
    assert report(tmp_path) == 0
    _live_json(tmp_path, *ALL_PASS, _entry("goal", 9.0, ("L4.goal", "FAIL")))
    assert report(tmp_path) == 1
    assert json.load(open(str(tmp_path / "w" / "report_l4.json")))["level"] == 2


def test_report_missing_step_is_skip_not_l4(tmp_path):
    _check_report(tmp_path)
    _live_json(tmp_path, *[e for e in ALL_PASS if e["step"] != "estop"])
    assert report(tmp_path) == 1
    d = json.load(open(str(tmp_path / "w" / "report_l4.json")))
    assert d["level"] == 2
    assert [r["result"] for r in d["results"] if r["id"] == "L4.estop"] == ["SKIP"]


def test_report_refusals_are_not_results(tmp_path):
    _check_report(tmp_path)
    _live_json(tmp_path, *ALL_PASS, {"step": "goal", "time": 9.0, "run": "/r", "refused": "too far",
                                     "results": []})
    assert report(tmp_path) == 0


def test_report_l4_exception_is_not_exemptable(tmp_path):
    """Final review F2: only C7.rc_override, C7.base_fault and C10.not_ready can be exempted (conflib/kit.py
    EXEMPTABLE). An L4 exception in the check report (load_kit refuses one in kit.yaml) exempts nothing."""
    ex = {"check": "L4.estop", "reason": "no estop on this base", "approved_by": "bob", "date": "2026-11-25"}
    _check_report(tmp_path, exceptions=[ex])
    _live_json(tmp_path, *[e for e in ALL_PASS if e["step"] != "estop"], _entry("estop", 5.0, ("L4.estop", "FAIL")))
    assert report(tmp_path) == 1
    d = json.load(open(str(tmp_path / "w" / "report_l4.json")))
    assert [r["result"] for r in d["results"] if r["id"] == "L4.estop"] == ["FAIL"] and d["level"] is None
    assert [r["result"] for r in d["results"] if r["id"] == "kit.exception.L4.estop"] == ["FAIL"]


def test_report_approved_exception_from_the_allow_list_still_applies(tmp_path):
    ex = {"check": "C7.rc_override", "reason": "no remote", "approved_by": "bob", "date": "2026-11-25"}
    _check_report(tmp_path, exceptions=[ex])
    _live_json(tmp_path, *ALL_PASS)
    assert report(tmp_path) == 0
    d = json.load(open(str(tmp_path / "w" / "report_l4.json")))
    assert d["level"] == 4 and not any(r["id"].startswith("kit.exception") for r in d["results"])


def test_report_check_report_option(tmp_path):
    p = _check_report(tmp_path)
    other = tmp_path / "elsewhere"
    other.mkdir()
    os.rename(str(p), str(other / "r.json"))
    _live_json(tmp_path, *ALL_PASS)
    assert report(tmp_path, "--check-report", str(other / "r.json")) == 0
    assert json.load(open(str(other / "report_l4.json")))["level"] == 4


@pytest.mark.parametrize("bad", ["robot", "site", "no_report", "no_live"])
def test_report_env_errors(tmp_path, bad, capsys):
    if bad != "no_report":
        _check_report(tmp_path, robot="other" if bad == "robot" else "tracer_mini",
                      site="elsewhere" if bad == "site" else "garage_20261121")
    if bad != "no_live":
        _live_json(tmp_path, *ALL_PASS)
    assert report(tmp_path) == 2
    assert not (tmp_path / "w" / "report_l4.json").exists()
    assert "Traceback" not in capsys.readouterr().err


def test_bad_port_exit2_nothing_sent(tmp_path, robot):
    assert L(tmp_path, "disarm", "--port", "70000") == 2
    assert robot.sent == []


def test_corrupt_live_json_arm_exit2_nothing_sent(tmp_path, robot):
    (tmp_path / "w").mkdir()
    (tmp_path / "w" / "live.json").write_text('{"not": "a list"}')
    assert L(tmp_path, "arm") == 2
    assert robot.sent == []


# ---------------------------------------------------------------- fix round 1: the disarm can not be skipped

def test_ignore_signals_survives_a_ctrl_c(monkeypatch):
    calls = []

    def flaky(sig, h):
        calls.append(sig)
        if len(calls) == 1:
            raise KeyboardInterrupt          # a signal landing while the handlers are being switched off
        return None
    monkeypatch.setattr(live, "_set_handler", flaky)
    try:
        live._ignore_signals()
    except KeyboardInterrupt:
        pytest.fail("_ignore_signals let a KeyboardInterrupt through")
    assert {signal.SIGINT, signal.SIGTERM, signal.SIGHUP} <= set(calls[1:])


def test_goal_record_failing_after_disarm_no_second_disarm(tmp_path, robot):
    """live.json breaks right after the disarm went out: the record fails, the backstop must not disarm again."""
    armed_robot(tmp_path, robot)
    robot.goal_end = None

    def break_live_json(r, msg):
        if msg["cmd"] == "disarm":
            (tmp_path / "w" / "live.json").write_text("{broken")
        return "continue"
    robot.on_send = break_live_json
    assert goal(tmp_path, 1.0, -0.2, 30) == 2            # run.py: cannot read live.json (after the one disarm)
    assert robot.cmds() == ["goal", "disarm"]


@pytest.mark.parametrize("scenario", ["timeout", "no_reply", "aborted", "error"])
@pytest.mark.parametrize("raise_on", [(1,), (1, 2), (2,)])
def test_goal_ctrl_c_while_handling_the_end_disarms_once(tmp_path, robot, monkeypatch, scenario, raise_on):
    """Reviewer's probe: a Ctrl-C landing before the signals are off (the _ignore_signals call sites in goal and
    in cmd_live's backstop). Whatever the path, exactly one disarm, L4.goal FAIL, handlers restored."""
    armed_robot(tmp_path, robot)
    robot.goal_end = {"timeout": None, "no_reply": ("SUCCEEDED", 3.0), "aborted": ("ABORTED", 2.0, "no_path"),
                      "error": ("SUCCEEDED", 3.0)}[scenario]
    if scenario == "no_reply":
        robot.reply = None
    if scenario == "error":
        monkeypatch.setattr(live, "_goal_ends", lambda *a: 1 / 0)
    orig, calls = live._ignore_signals, []

    def sigint_at_call_site():
        calls.append(1)
        if len(calls) in raise_on:
            raise KeyboardInterrupt
        orig()
    monkeypatch.setattr(live, "_ignore_signals", sigint_at_call_site)
    before = [signal.getsignal(s) for s in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP)]
    assert goal(tmp_path, 1.0, -0.2, 30) == 1
    assert robot.cmds() == ["goal", "disarm"]
    (r,) = results(tmp_path, "goal")
    assert r["id"] == "L4.goal" and r["result"] == "FAIL"
    assert [signal.getsignal(s) for s in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP)] == before


def test_goal_other_exception_escaping_still_disarms_once(tmp_path, robot, monkeypatch, capsys):
    armed_robot(tmp_path, robot)
    robot.goal_end = None
    orig, calls = live._ignore_signals, []

    def boom():
        calls.append(1)
        if len(calls) == 1:
            raise RuntimeError("escaped")
        orig()
    monkeypatch.setattr(live, "_ignore_signals", boom)
    assert goal(tmp_path, 1.0, -0.2, 30) == 2           # run.py: a crash is exit 2, not a verdict (final review F4)
    assert robot.cmds() == ["goal", "disarm"]
    assert "internal error (not a verdict): RuntimeError: escaped" in capsys.readouterr().err


# --- pre-phase-2 P7: exit 2 after the goal went out (what live.py's docstring and the README say) ---------------

def test_goal_internal_error_after_the_goal_exits_2_after_the_backstop_disarmed_and_recorded(tmp_path, robot,
                                                                                            monkeypatch, capsys):
    """run.py's catch-all (final review F4) turns the escaping error into exit 2, but only after cmd_live's backstop
    sent the one disarm and recorded L4.goal FAIL."""
    armed_robot(tmp_path, robot)
    robot.goal_end = None
    orig, calls = live._ignore_signals, []

    def boom():
        calls.append(1)
        if len(calls) == 1:
            raise RuntimeError("escaped")
        orig()
    monkeypatch.setattr(live, "_ignore_signals", boom)
    assert goal(tmp_path, 1.0, -0.2, 30) == 2
    assert robot.cmds() == ["goal", "disarm"]
    (e,) = [x for x in entries(tmp_path) if x["step"] == "goal"]
    assert e["backstop"] is True and e["disarm"] == "confirmed"
    assert [(r["id"], r["result"]) for r in e["results"]] == [("L4.goal", "FAIL")]
    assert "internal error (not a verdict)" in capsys.readouterr().err


def test_goal_succeeded_but_unrecorded_exits_2_and_stays_armed(tmp_path, robot, monkeypatch, capsys):
    """live.json cannot be written when the goal ends SUCCEEDED: exit 2 with the goal sent, no disarm (SUCCEEDED
    leaves the robot armed on purpose) and no L4.goal recorded."""
    armed_robot(tmp_path, robot)
    real = live.append_entry

    def append(work, entry):
        if entry.get("step") == "goal":
            raise EnvError("cannot write live.json: disk full")
        real(work, entry)
    monkeypatch.setattr(live, "append_entry", append)
    assert goal(tmp_path, 1.0, -0.2, 30) == 2
    assert robot.cmds() == ["goal"] and robot.armed is True
    assert results(tmp_path, "goal") == []
    err = capsys.readouterr().err
    assert "cannot write live.json: disk full" in err and "internal error" not in err


def test_goal_sighup_is_ctrl_c(tmp_path, robot):
    armed_robot(tmp_path, robot)
    robot.goal_end = ("ABORTED", 30.0)
    before = signal.getsignal(signal.SIGHUP)
    fired = []

    def hup(r):
        if not fired and r.t - r.sent[0][2] > 0.5:
            fired.append(1)
            h = signal.getsignal(signal.SIGHUP)
            assert h not in (signal.SIG_DFL, signal.SIG_IGN, None, before), "no SIGHUP handler: would kill pytest"
            os.kill(os.getpid(), signal.SIGHUP)
    robot.on_sleep = hup
    assert goal(tmp_path, 1.0, -0.2, 30) == 1
    assert fired and robot.cmds() == ["goal", "disarm"]
    assert results(tmp_path, "goal")[0]["evidence"] == "interrupted"
    assert signal.getsignal(signal.SIGHUP) is before


def test_goal_sighup_dead_terminal_still_records(tmp_path, robot, monkeypatch):
    """After a SIGHUP the terminal is gone and print raises EIO: the disarm and the record still happen."""
    armed_robot(tmp_path, robot)
    robot.goal_end = None
    import builtins
    real_print = builtins.print

    def hangup(r):
        if r.t - r.sent[0][2] > 0.5:
            def dead(*a, **k):
                raise OSError(5, "Input/output error")
            monkeypatch.setattr(builtins, "print", dead)
            raise KeyboardInterrupt
    robot.on_sleep = hangup
    try:
        assert goal(tmp_path, 1.0, -0.2, 30) == 1
    finally:
        monkeypatch.setattr(builtins, "print", real_print)
    assert robot.cmds() == ["goal", "disarm"]
    assert results(tmp_path, "goal")[0]["evidence"] == "interrupted"


def test_goal_timeout_is_monotonic(tmp_path, robot):
    """A chrony step back of 1 h during the wait must not lengthen the 60 s timeout."""
    armed_robot(tmp_path, robot)
    robot.goal_end = None

    def step_back(r):
        if r.wall_offset == 0 and r.t - r.sent[0][2] > 10:
            r.wall_offset = -3600.0
        if r.t - r.sent[0][2] > 120:
            pytest.fail("goal still waiting 120 s after the send (wall-clock deadline)")
    robot.on_sleep = step_back
    assert goal(tmp_path, 1.0, -0.2, 30) == 1
    assert robot.cmds() == ["goal", "disarm"]
    assert 60.0 <= robot.sent[1][2] - robot.sent[0][2] < 61.0
    assert results(tmp_path, "goal")[0]["evidence"] == "timeout"


def test_confirm_wait_is_monotonic(tmp_path, robot):
    assert L(tmp_path, "preflight") == 0
    robot.obeys = False

    def step_back(r):
        if r.wall_offset == 0 and r.sent and r.t - r.sent[0][2] > 0.5:
            r.wall_offset = -3600.0
        if r.sent and r.t - r.sent[0][2] > 10:
            pytest.fail("arm still waiting 10 s after the send (wall-clock deadline)")
    robot.on_sleep = step_back
    assert L(tmp_path, "arm") == 1
    assert robot.cmds() == ["arm"]


# ---------------------------------------------------------------- fix round 1: live.json must be usable before a send

def _spoil_live_json(tmp_path, how):
    w = tmp_path / "w"
    w.mkdir(exist_ok=True)
    if how == "corrupt":
        (w / "live.json").write_text('{"not": "a list"}')
    else:
        os.chmod(str(w), 0o500)


@pytest.mark.skipif(hasattr(os, "geteuid") and os.geteuid() == 0, reason="root ignores directory permissions")
@pytest.mark.parametrize("how", ["corrupt", "readonly"])
@pytest.mark.parametrize("step", ["goal", "estop", "release", "preflight"])
def test_unusable_live_json_refuses_before_sending(tmp_path, robot, step, how, capsys):
    if step == "goal":
        armed_robot(tmp_path, robot)
    _spoil_live_json(tmp_path, how)
    try:
        argv = ["--x", "1.0", "--y", "-0.2", "--yaw-deg", "30"] if step == "goal" else []
        assert L(tmp_path, step, *argv) == 2
        assert robot.sent == []
        err = capsys.readouterr().err
        assert "nothing sent" in err and ("live.json" in err or "not writable" in err)
    finally:
        os.chmod(str(tmp_path / "w"), 0o700)


def test_unusable_live_json_disarm_still_sent(tmp_path, robot):
    _spoil_live_json(tmp_path, "corrupt")
    assert L(tmp_path, "disarm") == 2               # sent, then the record fails
    assert robot.cmds() == ["disarm"]


def test_command_step_unreadable_log_after_send_is_fail_not_exit2(tmp_path, robot, monkeypatch):
    def unreadable(*a, **k):
        raise live.EnvError("chassis_state.jsonl: Permission denied")
    monkeypatch.setattr(live, "rows_since", unreadable)
    assert L(tmp_path, "release") == 1
    assert robot.cmds() == ["release"]
    assert "Permission denied" in json.dumps(results(tmp_path, "release")[0]["evidence"])


# ---------------------------------------------------------------- fix round 1: report merges real-car entries only

def test_report_skips_entries_not_sent_to_the_real_car(tmp_path, capsys):
    _check_report(tmp_path)
    fake = [_entry("preflight", 0.5, ("L4.trust", "PASS"), ("L4.refine", "PASS"), ("L4.chassis", "PASS"),
                   run="/fake"),
            _entry("estop", 7.0, ("L4.estop", "PASS"), port=19997, run="/fake")]
    _live_json(tmp_path, *[e for e in ALL_PASS if e["step"] != "estop"], *fake)
    assert report(tmp_path) == 1
    d = json.load(open(str(tmp_path / "w" / "report_l4.json")))
    assert [r["result"] for r in d["results"] if r["id"] == "L4.estop"] == ["SKIP"] and d["level"] == 2
    out = capsys.readouterr().out
    assert "skipped" in out and "19997" in out and "/fake" in out
    assert len(d["meta"]["live"]["skipped"]) == 2


def test_report_fake_port_fail_does_not_override_real_pass(tmp_path):
    _check_report(tmp_path)
    _live_json(tmp_path, *ALL_PASS, _entry("goal", 9.0, ("L4.goal", "FAIL"), port=19997))
    assert report(tmp_path) == 0


def test_report_preflight_counts_only_on_a_real_car_run(tmp_path):
    _check_report(tmp_path)
    entries_ = [dict(e, run="/fake") if e["step"] == "preflight" else e for e in ALL_PASS]
    _live_json(tmp_path, *entries_)
    assert report(tmp_path) == 1
    d = json.load(open(str(tmp_path / "w" / "report_l4.json")))
    assert [r["result"] for r in d["results"] if r["id"] == "L4.trust"] == ["SKIP"]


# ---------------------------------------------------------------- final review F10 / F11: entries that belong together

def test_report_warns_when_l4_results_are_older_than_the_check_report(tmp_path, capsys):
    _check_report(tmp_path, time=3.5)
    _live_json(tmp_path, *ALL_PASS)                     # preflight 1.0, arm 2.0, goal 3.0: before the check
    assert report(tmp_path) == 0                        # a warning, not a refusal
    out = capsys.readouterr().out
    line = [x for x in out.splitlines() if "older than the check report" in x]
    assert len(line) == 1 and line[0].startswith("WARNING") and "preflight" in line[0] and "goal" in line[0]
    assert "disarm" not in line[0]
    warns = json.load(open(str(tmp_path / "w" / "report_l4.json")))["meta"]["live"]["warnings"]
    assert len(warns) == 1 and "older than the check report" in warns[0]


def test_report_no_warning_when_the_l4_results_are_newer(tmp_path, capsys):
    _check_report(tmp_path, time=0.5)
    _live_json(tmp_path, *ALL_PASS)
    assert report(tmp_path) == 0
    assert "WARNING" not in capsys.readouterr().out
    assert json.load(open(str(tmp_path / "w" / "report_l4.json")))["meta"]["live"]["warnings"] == []


def test_report_check_time_falls_back_to_the_file_time(tmp_path, capsys):
    _check_report(tmp_path)                             # a report written before meta.time existed
    _live_json(tmp_path, *ALL_PASS)
    assert report(tmp_path) == 0
    out = capsys.readouterr().out
    assert "older than the check report" in out and "file time" in out


def test_report_only_results_that_count_are_dated(tmp_path, capsys):
    _check_report(tmp_path, time=3.5)
    old_goal = _entry("goal", 3.0, ("L4.goal", "FAIL"))
    _live_json(tmp_path, old_goal, *[dict(e, time=e["time"] + 10) for e in ALL_PASS])
    assert report(tmp_path) == 0
    assert "WARNING" not in capsys.readouterr().out      # the old goal was replaced by a newer one


def test_report_warns_when_l4_results_span_nav_logger_runs(tmp_path, capsys):
    _check_report(tmp_path, time=0.5)
    entries_ = [dict(e, run="/r2") if e["step"] in ("estop", "release") else e for e in ALL_PASS]
    _live_json(tmp_path, *entries_)
    assert report(tmp_path) == 0
    out = capsys.readouterr().out
    line = [x for x in out.splitlines() if "nav_logger runs" in x]
    assert len(line) == 1 and line[0].startswith("WARNING") and "/r2" in line[0] and "2 nav_logger runs" in line[0]


def test_report_meta_has_its_own_and_the_checks_provenance(tmp_path):
    _check_report(tmp_path, time=0.5, provenance={"git_head": "abc", "dirty": []})
    _live_json(tmp_path, *ALL_PASS)
    assert report(tmp_path) == 0
    meta = json.load(open(str(tmp_path / "w" / "report_l4.json")))["meta"]
    assert re.fullmatch(r"[0-9a-f]{40}", meta["provenance"]["git_head"])
    assert meta["live"]["check_provenance"] == {"git_head": "abc", "dirty": []}


# ---------------------------------------------------------------- W2: --robot required, the log root by robot

@pytest.mark.parametrize("step", ["preflight", "arm", "disarm", "estop", "release"])
def test_robot_is_required(tmp_path, step, capsys):
    with pytest.raises(SystemExit) as e:
        runmod.main(["live", step, "--work", str(tmp_path / "w")])
    assert e.value.code == 2 and "--robot" in capsys.readouterr().err


def test_log_root_is_the_robots_own(monkeypatch):
    """No NAV_LOG_DIR: each robot reads the directory tools/profile renders for its nav_logger (by robot_id), so an L4
    step on the Hunter never reads the Tracer's run; NAV_LOG_DIR still wins."""
    monkeypatch.delenv("NAV_LOG_DIR", raising=False)
    assert live.log_root(REPO, "tracer_mini") == os.path.expanduser("~/nvme/tracer_nav/dora_logs")
    assert live.log_root(REPO, "hunter_se") == os.path.expanduser("~/nvme/hunter_nav/dora_logs")
    with pytest.raises(live.EnvError):
        live.log_root(REPO, "no_such_robot")
    monkeypatch.setenv("NAV_LOG_DIR", "/x/logs")
    assert live.log_root(REPO, "hunter_se") == "/x/logs"


def test_step_reads_the_robots_log_root(tmp_path, robot, monkeypatch):
    """cmd_live points the steps at --robot's root: with NAV_LOG_DIR unset, a hunter_se preflight looks under
    ~/nvme/hunter_nav/dora_logs (HOME moved to tmp), not the Tracer's."""
    monkeypatch.delenv("NAV_LOG_DIR")
    monkeypatch.setenv("HOME", str(tmp_path / "home"))
    os.makedirs(str(tmp_path / "home" / "nvme" / "tracer_nav" / "dora_logs" / "20990101_000000"))
    assert L(tmp_path, "preflight", "--robot", "hunter_se") == 2      # no hunter_nav run: refused, nothing sent
    assert robot.sent == []
    hunter = tmp_path / "home" / "nvme" / "hunter_nav"
    hunter.mkdir(parents=True)
    os.symlink(str(tmp_path / "dora_logs"), str(hunter / "dora_logs"))   # the fake robot's run, under hunter_nav
    assert L(tmp_path, "preflight", "--robot", "hunter_se") == 0


def test_every_logger_name_live_reads_is_in_l4_logger_reads():
    """One source of truth: the literal input names passed to last() / rows_since() / _command_step() in live.py are
    exactly live.L4_LOGGER_READS + L4_ACKERMANN_READS (the assembled dataflows are checked against it by apps/common/test_viz_overlay.py)."""
    import ast
    tree = ast.parse(open(live.__file__).read())
    names = set()
    for n in ast.walk(tree):
        if isinstance(n, ast.Call) and isinstance(n.func, ast.Name):
            idx = {"last": 1, "rows_since": 1, "_command_step": 3}.get(n.func.id)
            if idx is not None and len(n.args) > idx and isinstance(n.args[idx], ast.Constant):
                names.add(n.args[idx].value)
    assert names == set(live.L4_LOGGER_READS) | set(live.L4_ACKERMANN_READS)
    assert set(live.L4_LOCALIZATION_READS) <= set(live.L4_LOGGER_READS)
