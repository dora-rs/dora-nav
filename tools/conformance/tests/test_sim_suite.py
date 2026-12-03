"""L2 orchestration without Dora or Studio: the sim dataflow dict, the S2 step table, the refusals, and run_sim's flow
with faked dviz_cmd / dviz_probe / nav_ctl / dora (FakeStack answers the way the Studio bridge does). Nothing is
sent to TCP 7452 or UDP 19997; nothing is started."""
import datetime
import json
import math
import os
import re
import signal
import socket
import stat
import sys
import time

import pytest
import yaml

from conflib import dora_util
from conflib import sim_suite as ss
from conflib.report import EnvError
from conflib.sim_checks import SIM_WIRED, derive_expect

REPO = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", "..", ".."))
GARAGE = [{"id": "P", "x": 0.0, "y": 1.0, "yaw_deg": 0.0}, {"id": "P5", "x": 0.0, "y": 0.0, "yaw_deg": 0.0}]
NODES = {"sim2d", "sim_mission", "nav_command", "goal_resume", "astar_planner", "pure_pursuit", "cmd_gate",
         "viz_bridge"}
L2_NODES = NODES - {"nav_command"} | {"navcmd", "sim_truth"}
REAL_PORTS = re.compile(r"\b(7450|7451|9998|19998)\b")
UUID = "01a2aaaa-0000-7000-8000-000000000001"


def flow(nav_port=19997):
    return ss.sim_dataflow("/dn", "/src", "/w/gen", "/w", "/studio/dorobot-nav-bridge", nav_port)


# --- the dataflow ---------------------------------------------------------------------------------------------------

def test_sim_dataflow_node_set():
    ids = [n["id"] for n in flow()["nodes"]]
    assert set(ids) == NODES and len(ids) == len(NODES)


def test_sim_dataflow_paths_configs_and_ports():
    nodes = {n["id"]: n for n in flow()["nodes"]}
    for nid in ("sim2d", "goal_resume", "astar_planner", "pure_pursuit", "cmd_gate"):
        assert nodes[nid]["path"].startswith("/dn/build/modules/"), nid
    for nid, n in nodes.items():                     # every config comes from <gen>, the bridge's from <work>
        if "args" in n and nid != "viz_bridge":
            assert n["args"].startswith("/w/gen/"), nid
    assert nodes["sim2d"]["args"] == "/w/gen/sim2d.json"
    assert nodes["cmd_gate"]["args"] == "/w/gen/cmd_gate.json"
    assert nodes["sim_mission"]["path"] == "/src/modules/simulation/sim2d_dora/scripts/sim_mission.py"
    assert nodes["nav_command"]["path"] == "/src/modules/interface/nav_command/nav_command.py"
    assert nodes["nav_command"]["env"] == {"NAV_COMMAND_PORT": "19997", "NAV_API_PORT": "19999", "NAV_ROBOT_ID": "sim"}
    assert nodes["nav_command"]["inputs"]["gate"] == "cmd_gate/state"                 # the status (docs/NAV_API.md)
    assert nodes["cmd_gate"]["inputs"]["cancel_request"] == "nav_command/cancel_request"
    assert "cancel_request" in nodes["nav_command"]["outputs"]
    assert nodes["viz_bridge"]["path"] == "/studio/dorobot-nav-bridge"
    assert nodes["viz_bridge"]["args"] == "/w/bridge_conf.json"
    with open(nodes["sim_mission"]["env"]["SCENARIO"]) as f:
        assert json.load(f) == {"goals": [], "arm_at_s": 1e9, "timeout_s": 1e9}


def test_sim_dataflow_has_no_real_ports():
    text = yaml.safe_dump(flow())
    assert not REAL_PORTS.search(text)
    assert "19997" in text


def test_sim_dataflow_wiring_matches_studio():
    nodes = {n["id"]: n for n in flow()["nodes"]}
    bridge = nodes["viz_bridge"]["inputs"]
    assert set(bridge) == SIM_WIRED
    assert all(v["queue_size"] == 2 for v in bridge.values())
    assert bridge["pose"]["source"] == "sim2d/map_base" and bridge["gate_state"]["source"] == "cmd_gate/state"
    assert nodes["cmd_gate"]["inputs"] == {"cmd_vel": "pure_pursuit/cmd_vel", "status": "sim_mission/trust",
                                           "estop": "nav_command/estop", "arm": "nav_command/arm",
                                           "cancel_request": "nav_command/cancel_request",   # docs/NAV_API.md
                                           "tick": "dora/timer/millis/50"}
    assert nodes["sim2d"]["inputs"] == {"cmd_vel": "cmd_gate/cmd_vel", "tick": "dora/timer/millis/50"}
    assert nodes["goal_resume"]["inputs"]["goal"] == "nav_command/goal"
    assert nodes["nav_command"]["inputs"] == {"tick": "dora/timer/millis/100", "goal_status": "pure_pursuit/goal_status",
                                              "pose": "sim2d/map_base", "trust": "sim_mission/trust",
                                              "gate": "cmd_gate/state"}   # the navigation interface's status
    # every input names an output of a node in the flow, or a dora timer
    outputs = {n["id"]: set(n.get("outputs", [])) for n in nodes.values()}
    for nid, n in nodes.items():
        for key, src in n.get("inputs", {}).items():
            src = src["source"] if isinstance(src, dict) else src
            if src.startswith("dora/timer/"):
                continue
            node, out = src.split("/", 1)
            assert out in outputs.get(node, set()), (nid, key, src)


def test_flow_name():
    assert ss.flow_name("tracer") == "conf-tracer-sim"


# --- the S2 step table (R8) -----------------------------------------------------------------------------------------

def checks(steps):
    return [s["check"] for s in steps if "check" in s]


def test_goal_wait_by_kinematics():
    assert ss.goal_wait_s(None) == ss.GOAL_WAIT_S == 60
    assert ss.goal_wait_s({"kinematics": {"type": "differential"}}) == 60
    assert ss.goal_wait_s({"kinematics": {"type": "ackermann"}}) == ss.GOAL_WAIT_ACKERMANN_S == 180
    waits = {s["check"]: s["wait"] for s in ss.s2_steps(GARAGE, 180) if s.get("check", "").startswith("S2.goal.")}
    assert waits == {"S2.goal.P": ("SUCCEEDED", 180), "S2.goal.P5": ("SUCCEEDED", 180)}
    assert all(s["wait"][1] == 60 for s in ss.s2_steps(GARAGE) if s.get("check", "").startswith("S2.goal."))


def test_sim_dataflow_replan_wiring_ackermann_only():
    def nodes(robot):
        return {n["id"]: n for n in ss.sim_dataflow("/dn", "/src", "/gen", "/w", "/bridge", 1, robot=robot)["nodes"]}
    diff = nodes(None)
    assert "replan" not in diff["astar_planner"]["inputs"]
    assert diff["astar_planner"]["outputs"] == ["path", "costmap"]
    assert diff["pure_pursuit"]["outputs"] == ["cmd_vel", "goal_status"]
    ack = nodes({"robot_id": "r", "kinematics": {"type": "ackermann"}})
    assert ack["astar_planner"]["inputs"]["replan"] == "pure_pursuit/replan"
    assert ack["astar_planner"]["outputs"] == ["path", "costmap", "plan_info"]
    assert ack["pure_pursuit"]["outputs"] == ["cmd_vel", "goal_status", "replan", "phase"]


def test_step_table_two_goals():
    steps = ss.s2_steps(GARAGE)
    assert checks(steps) == ["S2.not_armed", "S2.goal.P", "S2.goal.P5", "S2.estop_cancels", "S2.arm_refused",
                             "S2.release_refused", "S2.bad_token", "S2.estop_no_token"]
    by = {s["check"]: s for s in steps if "check" in s}
    ctl = [i for i, s in enumerate(steps) if s.get("ctl") == "arm"]
    assert len(ctl) == 1 and steps.index(by["S2.not_armed"]) < ctl[0] < steps.index(by["S2.goal.P"])
    assert by["S2.not_armed"]["goal"]["id"] == "P" and by["S2.not_armed"]["token"] is True
    assert by["S2.not_armed"]["want"] == "not_armed"
    for gid in ("P", "P5"):
        st = by["S2.goal." + gid]
        assert st["goal"]["id"] == gid and st["token"] is True and st["want"] == "ok"
        assert st["wait"] == ("SUCCEEDED", 60)
    est = by["S2.estop_cancels"]
    assert est["goal"]["id"] == "P"                  # 1 m from P5, the last goal (R8)
    assert est["wait"] == ("CANCELED", 20) and est["token"] is True
    assert est["then"] == {"after_s": 2.0, "cmd": "estop", "token": True, "want": "ok"}
    assert (by["S2.arm_refused"]["cmd"], by["S2.arm_refused"]["token"], by["S2.arm_refused"]["want"]) == \
        ("arm", True, "not_allowed")
    assert (by["S2.release_refused"]["cmd"], by["S2.release_refused"]["want"]) == ("release", "not_allowed")
    assert (by["S2.bad_token"]["cmd"], by["S2.bad_token"]["token"], by["S2.bad_token"]["want"]) == \
        ("goal", False, "bad_token")
    assert (by["S2.estop_no_token"]["cmd"], by["S2.estop_no_token"]["token"], by["S2.estop_no_token"]["want"]) == \
        ("estop", False, "ok")


def test_accepted_goal_sends():
    assert ss.accepted_goal_sends(ss.s2_steps(GARAGE)) == 3                # P, P5, P again (e-stop)
    assert ss.accepted_goal_sends(ss.s2_steps([GARAGE[0]])) == 1           # no e-stop goal
    assert ss.accepted_goal_sends([]) == 0


@pytest.mark.parametrize("goals", [[GARAGE[0]], [GARAGE[1], {"id": "Q", "x": 0.0, "y": 0.3, "yaw_deg": 0.0}]])
def test_step_table_without_a_far_goal_fails_estop_cancels(goals):
    by = {s["check"]: s for s in ss.s2_steps(goals) if "check" in s}
    assert "need two test_goals at least 0.5 m apart" in by["S2.estop_cancels"]["fail"]
    assert all("S2.goal." + g["id"] in by for g in goals)


def test_estop_goal_is_the_first_far_from_the_last():
    a, b, c = ({"id": "A", "x": 0.0, "y": 0.0}, {"id": "B", "x": 1.0, "y": 0.2}, {"id": "C", "x": 1.0, "y": 0.0})
    assert ss.estop_goal([a, b, c]) is a
    assert ss.estop_goal([b, a, c]) is a                  # B is 0.2 m from C
    assert ss.estop_goal([c]) is None and ss.estop_goal([]) is None


def test_no_goals_no_steps():
    assert ss.s2_steps([]) == []


def test_dc_argv_yaw_in_radians_and_token_by_file():
    g = {"id": "Q", "x": 1.5, "y": -2.0, "yaw_deg": 90.0}
    a = ss.dc_argv("/s/dviz_cmd", "tracer", "goal", goal=g, req_id="conf_q", token_file="/w/cmd_token",
                   wait=("SUCCEEDED", 60))
    assert a[:7] == ["/s/dviz_cmd", "--connect", "tcp/127.0.0.1:7452", "--robot", "tracer", "--cmd", "goal"]
    kv = dict(zip(a[7::2], a[8::2]))
    assert float(kv["--x"]) == 1.5 and float(kv["--y"]) == -2.0
    assert abs(float(kv["--yaw"]) - math.pi / 2) < 1e-12
    assert kv["--token-file"] == "/w/cmd_token" and kv["--id"] == "conf_q"
    assert (kv["--wait-goal-state"], float(kv["--wait-s"])) == ("SUCCEEDED", 60.0)
    bare = ss.dc_argv("/s/dviz_cmd", "tracer", "arm")
    assert "--token-file" not in bare and "--x" not in bare


def test_parse_result_reads_the_last_stdout_line():
    assert ss.parse_result('noise\n{"id":"a","cmd":"arm","result":"not_allowed","reason":""}\n') == "not_allowed"
    assert ss.parse_result("") is None and ss.parse_result("not json\n") is None


def test_bridge_log_signals():
    lines = ["nav-bridge: started by Dora (dataflow x, node viz_bridge)",
             "nav-bridge: robot tracer, listening on tcp/0.0.0.0:7452, commands on dviz/tracer/cmd to 127.0.0.1:19997",
             "nav-bridge: goal/initialpose commands enabled",
             "nav-bridge: robot model /m/t.stl (model/stl, 9 bytes, sha256 %s) on dviz/tracer/model" % ("ab" * 32)]
    assert ss.bridge_listening(lines)
    assert not ss.bridge_listening(lines[:2])            # the config line comes before the Zenoh session opens
    assert ss.model_sha(lines) == "ab" * 32 and ss.model_sha(lines[:3]) is None


def test_read_node_log(tmp_path):
    p = tmp_path / "log_viz_bridge.jsonl"
    p.write_text(json.dumps({"ts": "2026-11-25T22:16:07.338Z", "stream": "stdout", "msg": "nav-bridge: x"})
                 + "\nraw line\n")
    recs = ss.read_node_log(str(p))
    assert [r["msg"] for r in recs] == ["nav-bridge: x", "raw line"]
    assert abs(recs[0]["ts"] - 1795644967.338) < 1e-6 and recs[1]["ts"] is None
    assert ss.read_node_log(str(tmp_path / "missing.jsonl")) is None


@pytest.mark.parametrize("ts,want", [("2026-11-25T22:16:07.338Z", 1795644967.338),
                                     ("2026-11-25T22:16:07Z", 1795644967.0),
                                     ("2026-11-25T22:16:07.338123456Z", 1795644967.338123456),
                                     ("2026-11-25T22:16:07.338+00:00", 1795644967.338),
                                     ("2026-11-25T22:16:07.338+08:00", None), ("junk", None), (None, None)])
def test_log_time_stamps_are_utc(ts, want):
    got = ss.parse_ts(ts)
    assert (got is None) if want is None else abs(got - want) < 1e-6


def test_listen_time():
    recs = [{"ts": 1.0, "msg": "nav-bridge: robot tracer, listening on tcp/0.0.0.0:7452, ..."},
            {"ts": 2.5, "msg": "nav-bridge: goal/initialpose commands enabled"}]
    assert ss.listen_time(recs) == 2.5                    # the policy line, after the Zenoh session opened
    assert ss.listen_time(recs[:1]) is None
    assert ss.listen_time([{"ts": None, "msg": recs[1]["msg"]}]) is None


# --- refusals before anything starts --------------------------------------------------------------------------------

def make_exe(path, mode=0o755):
    os.makedirs(os.path.dirname(str(path)), exist_ok=True)
    with open(str(path), "w") as f:
        f.write("#!/bin/sh\nexit 0\n")
    os.chmod(str(path), mode)


def make_studio(d, missing=None, not_exec=None):
    for rel in ("dorobot-nav-bridge", "examples/dviz_probe", "examples/dviz_cmd"):
        if os.path.basename(rel) != missing:
            make_exe(os.path.join(str(d), rel), 0o644 if os.path.basename(rel) == not_exec else 0o755)
    return str(d)


def make_dora_nav(d):
    for rel in ss.BUILD.values():
        make_exe(os.path.join(str(d), "build", rel))
    return str(d)


@pytest.fixture
def no_dora(monkeypatch):
    calls = {"start": [], "stop": [], "ports": []}
    monkeypatch.setattr(dora_util, "running", lambda: {"tracer-nav": "Running"})
    monkeypatch.setattr(dora_util, "ports_free", lambda tcp, udp: calls["ports"].append((list(tcp), list(udp))))
    monkeypatch.setattr(dora_util, "start", lambda *a, **k: calls["start"].append(a) or UUID)
    monkeypatch.setattr(dora_util, "stop", lambda name, grace_s=10: calls["stop"].append(name))
    return calls


@pytest.mark.parametrize("missing,not_exec,word", [("dviz_cmd", None, "dviz_cmd"), ("dviz_probe", None, "dviz_probe"),
                                                   ("dorobot-nav-bridge", None, "dorobot-nav-bridge"),
                                                   (None, "dviz_cmd", "not executable")])
def test_studio_binary_missing_is_env_error_and_starts_nothing(tmp_path, monkeypatch, no_dora, missing, not_exec,
                                                               word):
    studio = make_studio(tmp_path / "studio", missing=missing, not_exec=not_exec)
    monkeypatch.setenv("DORA_NAV", make_dora_nav(tmp_path / "dn"))
    with pytest.raises(EnvError, match=word):
        ss.run_sim(REPO, "tracer_mini", "garage_20261121", str(tmp_path / "w"), studio)
    assert no_dora["start"] == [] and no_dora["stop"] == []


def test_studio_dir_from_env(tmp_path, monkeypatch):
    studio = make_studio(tmp_path / "studio")
    monkeypatch.setenv("STUDIO_BRIDGE_DIR", studio)
    b = ss.studio_bins(None)
    assert b == {"bridge": os.path.join(studio, "dorobot-nav-bridge"),
                 "probe": os.path.join(studio, "examples", "dviz_probe"),
                 "cmd": os.path.join(studio, "examples", "dviz_cmd")}


def test_stack_binary_missing_is_env_error(tmp_path, monkeypatch, no_dora):
    studio = make_studio(tmp_path / "studio")
    monkeypatch.setenv("DORA_NAV", str(tmp_path / "nothing"))
    with pytest.raises(EnvError, match="cmd_gate_dora_node"):
        ss.run_sim(REPO, "tracer_mini", "garage_20261121", str(tmp_path / "w"), studio)
    assert no_dora["start"] == []


def test_ports_free_ignores_time_wait_but_not_a_listener():
    """A previous run's bridge port in TIME_WAIT is not taken (SO_REUSEADDR); a listener still is. The bridge's
    Zenoh listener sets SO_REUSEADDR (zenoh-link-commons tcp.rs), so its TIME_WAIT ends carry it too."""
    srv = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    srv.bind(("127.0.0.1", 0))
    srv.listen(1)
    port = srv.getsockname()[1]
    cli = socket.create_connection(("127.0.0.1", port))
    conn, _ = srv.accept()
    conn.close()                    # the server end closes first: it goes to TIME_WAIT on `port`
    time.sleep(0.05)
    cli.close()
    srv.close()
    time.sleep(0.05)
    dora_util.ports_free([port], [])
    lst = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    lst.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    lst.bind(("0.0.0.0", port))
    lst.listen(1)
    try:
        with pytest.raises(EnvError, match="tcp %d" % port):
            dora_util.ports_free([port], [])
    finally:
        lst.close()


# --- run_sim with a faked stack ---------------------------------------------------------------------------------------

class FakeProc:
    def __init__(self, finish, out, err):
        self.finish, self.out, self.err = finish, out, err
        self.returncode = None
        self.terminated = False

    def poll(self):
        return self.returncode

    def wait(self, timeout=None):
        if self.returncode is None:
            rc, out, err = self.finish()
            with open(self.out, "w") as f:
                f.write(out)
            with open(self.err, "w") as f:
                f.write(err)
            self.returncode = rc
        return self.returncode

    def terminate(self):
        self.terminated = True
        self.returncode = -15

    def kill(self):
        self.returncode = -9


WALL0 = 1795644000.0                   # the fake wall clock at fake monotonic 0


def iso(t):
    return datetime.datetime.fromtimestamp(t, datetime.timezone.utc).isoformat(timespec="milliseconds") \
        .replace("+00:00", "Z")


class FakeStack:
    """The sim stack as dviz_cmd / dviz_probe / nav_ctl see it, answering like the Studio bridge (command.rs
    decide): knobs make it wrong. The bridge reads <work>/bridge_conf.json and the token at start, like the real one;
    it listens from listen_at (fake seconds; None: never) -- before that dviz_cmd cannot open Zenoh (exit 2)."""

    def __init__(self, work, studio):
        self.work, self.studio = work, studio
        self.listen_at = 0.5
        self.log_ts = True               # the bridge log carries Dora's time stamps
        self.zenoh_broken = False        # dviz_cmd always exits 2 (a tool / Zenoh problem)
        self.remote_arm = False          # a bridge that lets Studio arm
        self.check_token = True
        self.goal_succeeds = True
        self.estop_cancels = True
        self.gate_unknown = 0
        self.ack_delay = 0.3             # background goal: dviz_cmd start-up until its ack line (None: no ack)
        self.probe_rc, self.probe_err = 0, "dviz_probe: all expectations met\n"
        self.interrupt_on = None         # raise KeyboardInterrupt on this dviz_cmd --cmd
        self.armed = self.estop = False
        self.calls, self.argvs, self.procs = [], [], []
        self.running = {"tracer-nav": "Running"}
        self.ports, self.stops, self.started = [], [], None
        self.clock = 0.0
        self.timers = []                 # [(fake time, fn)] run by sleep
        self.ack_clock = self.estop_clock = None
        self.bridge = self.token = self.token_mode = None
        # the navigation interface (N1): nav_command's application port, modelled on this stack's state
        self.nav_goal = None             # {"id", "state", "reason"}
        self.api_dead = False            # nothing answers on the application port
        self.cancel_ignored = False      # a cancel that does not cancel (the goal stays ACTIVE)
        self.cancel_disarms = False      # a cancel that disarms the gate (it must not)
        self.app_arm_allowed = False     # an application port that arms (it must not)
        # the remote gateway (N2): nav_api_zenoh over Zenoh, modelled on this stack's state
        self.gateway_up = True
        self.gateway_open = False        # a gateway that takes status without the token (it must not)
        self.gateway_no_limit = False    # a gateway without the goal rate limit
        # nav modules P3: a localization module in the loop, as nav_ctl status shows it
        self.loc_trust = 0               # the localization part's trust status (0: trusted)
        self.loc_after_initialpose = [2, 2]   # the next status polls after an initialpose: the module reacts
        self._loc_queue = []

    def sleep(self, s):
        self.clock += s
        for t, fn in sorted(self.timers, key=lambda x: x[0]):
            if t <= self.clock:
                self.timers.remove((t, fn))
                fn()

    def wall(self):
        return WALL0 + self.clock

    # dora
    def start(self, yml, name, cwd):
        self.started = (yml, name, cwd)
        with open(os.path.join(cwd, "bridge_conf.json")) as f:
            self.bridge = json.load(f)
        tf = self.bridge["cmd"]["token_file"]
        self.token_mode = stat.S_IMODE(os.stat(tf).st_mode)
        with open(tf) as f:
            self.token = f.read().strip()
        rid = self.bridge["robot_id"]
        t0 = self.clock + 0.1
        msgs = [(t0, "nav-bridge: started by Dora (dataflow %s, node viz_bridge)" % UUID),
                (t0, "nav-bridge: robot %s, listening on %s, commands on dviz/%s/cmd to %s, node logs from x, graph "
                     "from nowhere" % (rid, ", ".join(self.bridge["listen"]), rid, self.bridge["cmd"]["forward"]))]
        if self.listen_at is not None:
            msgs.append((self.listen_at, "nav-bridge: goal/initialpose commands enabled"))
            if self.bridge.get("robot_model_file"):
                msgs.append((self.listen_at, "nav-bridge: robot model %s (model/stl, 979134 bytes, sha256 %s) on "
                             "dviz/%s/model" % (self.bridge["robot_model_file"], self.bridge["robot_model_sha256"],
                                                rid)))
        else:
            msgs.append((t0, "nav-bridge: ERROR: zenoh open (listen tcp/0.0.0.0:7452): address in use; publishing "
                             "nothing, Dora inputs are consumed and dropped until Stop"))
        d = dora_util.log_dir(cwd, UUID)
        os.makedirs(d)
        with open(os.path.join(d, "log_viz_bridge.jsonl"), "w") as f:
            for t, m in msgs:
                f.write(json.dumps({"ts": iso(WALL0 + t) if self.log_ts else None, "level": "stdout",
                                    "node": "viz_bridge", "stream": "stdout", "msg": m, "target": None,
                                    "fields": None}) + "\n")
        return UUID

    # the tools
    @staticmethod
    def args(argv):
        return dict(zip(argv[1::2], argv[2::2]))

    def connected(self):
        return not self.zenoh_broken and self.listen_at is not None and self.clock >= self.listen_at

    def answer(self, a):
        if a["--robot"] != self.bridge["robot_id"]:
            return None
        cmd = a["--cmd"]
        tok = None
        if "--token-file" in a:
            with open(a["--token-file"]) as f:
                tok = f.read().strip()
        if cmd in ("arm", "release"):
            return "ok" if self.remote_arm else "not_allowed"
        if cmd in ("estop", "disarm"):
            self.estop = self.estop or cmd == "estop"
            self.armed = False           # the e-stop and disarm both disarm the gate (cmd_gate)
            return "ok"
        if self.check_token and tok != self.token:
            return "bad_token"
        if self.gate_unknown:
            self.gate_unknown -= 1
            return "gate_unknown"
        if self.estop:
            return "estop_active"
        return "ok" if self.armed else "not_armed"

    def run(self, argv, timeout):
        self.argvs.append(list(argv))
        self.clock += 0.2
        if argv[0] == sys.executable and argv[1].endswith("nav_ctl.py"):
            cmd = argv[2]
            assert argv[argv.index("--port") + 1] == "19997"
            self.calls.append(("ctl", cmd))
            if cmd == "arm":
                self.armed = True
            elif cmd == "disarm":
                self.armed = False
            elif cmd == "release":
                self.estop = False
            elif cmd == "initialpose":
                self._loc_queue = list(self.loc_after_initialpose)
            elif cmd == "status":
                trust = self._loc_queue.pop(0) if self._loc_queue else self.loc_trust
                st = {"localization": {"status": trust, "reason": "r", "age_s": 0.1}, "stale": []}
                return {"rc": 0, "stdout": json.dumps(st, indent=1) + "\n", "stderr": ""}
            return {"rc": 0, "stdout": "ok\n", "stderr": ""}
        assert argv[0] == os.path.join(self.studio, "examples", "dviz_cmd")
        a = self.args(argv)
        assert a["--connect"] == "tcp/127.0.0.1:7452"
        if a["--cmd"] == self.interrupt_on:
            raise KeyboardInterrupt
        if not self.connected():
            return {"rc": 2, "stdout": "", "stderr": "dviz_cmd: zenoh open (tcp/127.0.0.1:7452): refused\n"}
        if a["--cmd"] == "estop" and "--token-file" in a and self.estop_clock is None:
            self.estop_clock = self.clock
        res = self.answer(a)
        self.calls.append(("dc", a["--cmd"], "--token-file" in a, a.get("--wait-goal-state")))
        if res is None:
            return {"rc": 1, "stdout": "", "stderr": "dviz_cmd: no reply from dviz/%s/cmd within 3s\n" % a["--robot"]}
        out = json.dumps({"id": a.get("--id", ""), "cmd": a["--cmd"], "result": res, "reason": "r"}) + "\n"
        rc = 0
        if "--wait-goal-state" in a and (res != "ok" or not self.goal_succeeds):
            rc = 1
        return {"rc": rc, "stdout": out, "stderr": ""}

    def api(self, sess, step, cmd, record=True, **fields):
        """Session.api against this stack: nav_command's application port (docs/NAV_API.md)."""
        self.clock += 0.01
        if record:
            self.calls.append(("api", cmd))
        if self.api_dead:
            return {"result": None, "error": "no reply"}
        r = {"v": 1, "id": fields.get("id"), "cmd": cmd, "result": "ok", "reason": ""}
        if cmd in ("arm", "release"):
            if self.app_arm_allowed:
                self.armed = self.armed or cmd == "arm"
            else:
                r["result"] = "not_allowed"
        elif cmd == "goal":
            if self.estop:
                r["result"] = "estop_active"
            elif not self.armed:
                r["result"] = "not_armed"
            else:
                gid = fields.get("goal_id")
                self.nav_goal = {"id": gid, "state": "ACTIVE", "reason": ""}
                r["goal_id"] = gid
                if gid != "n1-cancel":
                    def done(g=self.nav_goal):
                        if g["state"] == "ACTIVE":
                            g["state"] = "SUCCEEDED" if self.goal_succeeds else "ABORTED"
                    self.timers.append((self.clock + 1.0, done))
        elif cmd == "cancel":
            g = self.nav_goal
            if fields.get("goal_id") and (g is None or g["id"] != fields["goal_id"] or g["state"] != "ACTIVE"):
                r["result"] = "not_active"
            elif g is not None and g["state"] == "ACTIVE" and not self.cancel_ignored:
                g["state"], g["reason"] = "CANCELED", "user"
                if self.cancel_disarms:
                    self.armed = False
        elif cmd in ("estop", "disarm"):
            self.estop = self.estop or cmd == "estop"
            self.armed = False
        elif cmd == "status":
            part = {"age_s": 0.05}
            r["status"] = {"robot_id": self.bridge["robot_id"], "goal": dict(self.nav_goal) if self.nav_goal else None,
                           "pose": dict(part, x=0.0, y=0.0, yaw=0.0, frame="map"),
                           "localization": dict(part, status=0, reason="ok"),
                           "gate": dict(part, armed=self.armed, estop=self.estop, reason="ok"),
                           "chassis": None, "stale": ["chassis"]}
        r["ok"] = r["result"] == "ok"
        return r

    def run_n2(self, sess, robot_id, token, goals):
        """sim_suite._run_n2 against this stack."""
        self.calls.append(("n2",))
        if not self.gateway_up:
            none = {"result": None, "error": "no reply"}
            return {"status_token": none, "status_none": none, "arm": none, "goal": none, "goal_wrong": none,
                    "burst": [None] * ss.N2_BURST, "estop": none}
        st = self.api(sess, "n2", "status", record=False)
        goal = "estop_active" if self.estop else ("not_armed" if not self.armed else "ok")
        burst = [goal if (i < 1 or self.gateway_no_limit) else "rate_limited" for i in range(ss.N2_BURST)]
        self.estop = True
        self.armed = False
        return {"status_token": st, "status_none": st if self.gateway_open else {"result": "bad_token"},
                "arm": {"result": "not_allowed"}, "goal": {"result": goal}, "goal_wrong": {"result": "bad_token"},
                "burst": burst, "estop": {"result": "ok"}}

    def spawn(self, argv, out, err):
        self.argvs.append(list(argv))
        if argv[0].endswith("dviz_probe"):
            self.calls.append(("probe",))
            p = FakeProc(lambda: (self.probe_rc, '{"seconds": 90.0}\n', self.probe_err), out, err)
        else:                            # the background goal: answered once dviz_cmd is up (ack_delay)
            a = self.args(argv)
            self.calls.append(("dc-bg", a["--cmd"], "--token-file" in a, a.get("--wait-goal-state")))
            got = {}

            def ack():
                got["res"] = self.answer(a)
                self.ack_clock = self.clock
                with open(out, "w") as f:
                    f.write(json.dumps({"id": a.get("--id", ""), "cmd": "goal", "result": got["res"],
                                        "reason": "r"}) + "\n")
            if self.ack_delay is not None:
                self.timers.append((self.clock + self.ack_delay, ack))

            def finish():
                res = got.get("res")
                if res is None:
                    return 1, "", "dviz_cmd: no reply"
                line = json.dumps({"id": a.get("--id", ""), "cmd": "goal", "result": res, "reason": "r"}) + "\n"
                return (0 if res == "ok" and self.estop and self.estop_cancels else 1), line, ""
            p = FakeProc(finish, out, err)
        self.procs.append(p)
        return p


@pytest.fixture
def faked(tmp_path, monkeypatch):
    st = FakeStack(str(tmp_path / "w"), make_studio(tmp_path / "studio"))
    monkeypatch.setenv("DORA_NAV", make_dora_nav(tmp_path / "dn"))
    monkeypatch.delenv("STUDIO_BRIDGE_DIR", raising=False)
    monkeypatch.setattr(dora_util, "running", lambda: dict(st.running))
    monkeypatch.setattr(dora_util, "ports_free", lambda tcp, udp: st.ports.append((list(tcp), list(udp))))
    monkeypatch.setattr(dora_util, "start", st.start)
    monkeypatch.setattr(dora_util, "stop", lambda name, grace_s=10: st.stops.append(name))
    monkeypatch.setattr(ss, "_run_cmd", st.run)
    monkeypatch.setattr(ss, "_spawn", st.spawn)
    monkeypatch.setattr(ss, "_now", lambda: st.clock)
    monkeypatch.setattr(ss, "_wall", st.wall)
    monkeypatch.setattr(ss, "_sleep", st.sleep)
    monkeypatch.setattr(ss, "_map_exists", lambda path: True)   # the site's maps live on the car's checkout
    monkeypatch.setattr(ss.Session, "api", lambda sess, step, cmd, record=True, **kw: st.api(sess, step, cmd, record,
                                                                                           **kw))
    monkeypatch.setattr(ss, "zenoh_available", lambda: ("/fake/zenoh/site", None))
    monkeypatch.setattr(ss, "_run_n2", st.run_n2)
    return st


def go(st, **kw):
    return ss.run_sim(REPO, "tracer_mini", "garage_20261121", st.work, st.studio, **kw)


def by_id(results):
    return {r.id: r for r in results}


ALL_IDS = {"S1.streams", "S2.not_armed", "S2.goal.P", "S2.goal.P5", "S2.estop_cancels", "S2.arm_refused",
           "S2.release_refused", "S2.bad_token", "S2.estop_no_token", "S3.robot_id", "S3.model"} | set(ss.N1_IDS) | \
    set(ss.N2_IDS)


def test_run_sim_good_stack_all_pass(faked):
    res = go(faked)
    assert {r.id for r in res} == ALL_IDS
    assert all(r.level == 2 for r in res)
    bad = [(r.id, r.result, r.evidence) for r in res if r.result != "PASS"]
    assert bad == []
    assert faked.started == (os.path.join(faked.work, "conf_sim.yml"), "conf-tracer-sim", faked.work)
    assert faked.stops == ["conf-tracer-sim"]
    assert faked.ports == [([7452, 17460], [19997, 19999])]


def test_run_sim_step_order(faked):
    go(faked)
    assert faked.calls == [
        ("dc", "arm", False, None),                    # S3.robot_id: the bridge answers
        ("probe",),                                    # S1 runs alongside S2
        ("dc", "goal", True, None),                    # S2.not_armed
        ("ctl", "arm"),
        ("dc", "goal", True, "SUCCEEDED"),             # S2.goal.P
        ("dc", "goal", True, "SUCCEEDED"),             # S2.goal.P5
        ("dc-bg", "goal", True, "CANCELED"),           # S2.estop_cancels: P again in the background ...
        ("dc", "estop", True, None),                   # ... and an e-stop 2 s later
        ("dc", "arm", True, None),
        ("dc", "release", True, None),
        ("dc", "goal", False, None),                   # S2.bad_token
        ("dc", "estop", False, None),                  # S2.estop_no_token
        ("api", "status"), ("api", "arm"), ("api", "release"),          # N1 on the application port
        ("api", "goal"),                               # N1.goal_refused: e-stopped
        ("ctl", "release"), ("api", "goal"),           # ... and disarmed
        ("ctl", "arm"),
        ("api", "goal"), ("api", "cancel"), ("api", "cancel"),           # N1.cancel, N1.cancel_not_active
        ("api", "goal"),                               # N1.goal_status
        ("api", "estop"),                              # N1.app_estop
        ("n2",),                                       # N2 through the remote gateway
        ("ctl", "release"), ("ctl", "disarm"),
    ]
    probe = [a for a in faked.argvs if a[0].endswith("dviz_probe")][0]
    assert probe[1:] == ["--connect", "tcp/127.0.0.1:7452", "--seconds", "90", "--expect",
                         os.path.join(faked.work, "expect.json")]
    bg = [a for a in faked.argvs if a[0].endswith("dviz_cmd") and "CANCELED" in a][0]
    kv = dict(zip(bg[1::2], bg[2::2]))
    assert (float(kv["--x"]), float(kv["--y"])) == (0.0, 1.0)          # P


def test_run_sim_never_touches_the_real_ports(faked):
    go(faked)
    for argv in faked.argvs:
        assert not REAL_PORTS.search(" ".join(argv)), argv
        if argv[0] == sys.executable:
            assert argv[argv.index("--port") + 1] == "19997"
    with open(os.path.join(faked.work, "conf_sim.yml")) as f:
        assert not REAL_PORTS.search(f.read())
    assert faked.bridge["listen"] == ["tcp/127.0.0.1:7452"]
    assert faked.bridge["cmd"]["forward"] == "127.0.0.1:19997" and faked.bridge["cmd"]["goal_enabled"] is True
    assert "tracer-nav" not in faked.stops


def test_run_sim_token_private_never_shown_and_removed(faked):
    res = go(faked)
    tok = faked.token
    assert re.fullmatch(r"[0-9a-f]{64}", tok)
    assert faked.token_mode == 0o600
    assert faked.bridge["cmd"]["token_file"] == os.path.join(faked.work, "cmd_token")
    for argv in faked.argvs:
        assert tok not in " ".join(argv)
    for name in os.listdir(faked.work):
        p = os.path.join(faked.work, name)
        if os.path.isfile(p):
            with open(p, errors="replace") as f:
                assert tok not in f.read(), name
    assert tok not in json.dumps([r.evidence for r in res], default=str)
    assert not os.path.exists(os.path.join(faked.work, "cmd_token"))


def test_run_sim_writes_configs_and_raw_logs(faked):
    go(faked)
    w = faked.work
    with open(os.path.join(w, "gen", "bridge.json")) as f:
        gen = json.load(f)
    with open(os.path.join(w, "expect.json")) as f:
        exp = json.load(f)
    want = derive_expect(gen, SIM_WIRED)
    # G1 / R25: nav/goal also goes out at once on each accepted goal and on its end (worker.rs on_goal /
    # on_goal_status): P, P5 and the re-sent P -> 6 publishes in the 90 s window
    # 3 accepted S2 goals and N1's 2 (ss.N1_GOALS), two publishes each
    assert abs(exp["entities"]["nav/goal"]["max_hz"] - (0.55 + 2 * (3 + ss.N1_GOALS) / 90.0)) <= 1e-9
    assert {k: v for k, v in exp["entities"].items() if k != "nav/goal"} == \
        {k: v for k, v in want["entities"].items() if k != "nav/goal"}
    assert exp["max_total_bytes_per_s"] == want["max_total_bytes_per_s"]
    with open(os.path.join(w, "conf_sim.yml")) as f:
        d = yaml.safe_load(f)
    # nav modules P2: the L2 flow is assembled from the descriptions (navcmd, sim_truth for the Tracer's lio3d)
    assert {n["id"] for n in d["nodes"]} == L2_NODES | {"nav_api_zenoh"}   # N2's gateway (eclipse-zenoh here)
    with open(os.path.join(w, "sim_cmds.log")) as f:
        recs = [json.loads(line) for line in f]
    tools = [r for r in recs if "argv" in r]                  # dviz_cmd / nav_ctl calls
    n1 = [r for r in recs if "api" in r or "poll" in r]         # N1: application-port requests and status polls
    assert len(tools) >= 12 and all("rc" in r for r in tools)
    assert n1 and all(("reply" in r) if "api" in r else ("ok" in r["poll"]) for r in n1)
    assert len(tools) + len(n1) == len(recs)
    with open(os.path.join(w, "sim_probe.log")) as f:
        assert json.load(f) == {"seconds": 90.0}
    with open(os.path.join(w, "sim_marks.json")) as f:
        assert json.load(f)["flow"] == "conf-tracer-sim"


def test_wrong_robot_id_fails_s3_and_skips_s2(faked):           # design section 8: the sim mutation
    res = by_id(go(faked, mutate_bridge=lambda b: dict(b, robot_id="conf_wrong")))
    assert res["S3.robot_id"].result == "FAIL"
    s2 = [r for r in res.values() if r.id.startswith("S2.")]
    assert s2 and all(r.result == "SKIP" for r in s2)
    assert res["S1.streams"].result == "PASS"
    assert ("ctl", "arm") not in faked.calls                       # S2 never ran
    assert faked.stops == ["conf-tracer-sim"]


def test_bridge_that_never_listens_is_env_error(faked):         # R23
    faked.listen_at = None
    with pytest.raises(EnvError, match="never started listening"):
        go(faked)
    assert faked.stops == ["conf-tracer-sim"]
    assert not os.path.exists(os.path.join(faked.work, "cmd_token"))


def test_wrong_robot_id_records_when_the_bridge_listened(faked):
    res = by_id(go(faked, mutate_bridge=lambda b: dict(b, robot_id="conf_wrong")))
    ev = res["S3.robot_id"].evidence
    assert res["S3.robot_id"].result == "FAIL" and ev["result"] is None
    assert ev["listened_at_s"] < 1.0 and ev["attempts"] > 20


def test_bridge_listening_after_the_window_is_env_error(faked):  # M2: read after the stop, but too late to answer
    faked.listen_at = 40.0
    with pytest.raises(EnvError, match="started listening only"):
        go(faked)
    assert faked.stops == ["conf-tracer-sim"]


def test_bridge_listening_at_the_end_of_the_window_is_env_error(faked):
    faked.listen_at = 27.0                                       # a few no-reply tries, but no fair chance
    with pytest.raises(EnvError, match="started listening only"):
        go(faked, mutate_bridge=lambda b: dict(b, robot_id="conf_wrong"))


def test_dviz_cmd_failing_on_every_try_is_env_error(faked):      # M2: exit 2 every time is the tool, not the stack
    faked.zenoh_broken = True
    with pytest.raises(EnvError, match="dviz_cmd never got through"):
        go(faked)
    assert faked.stops == ["conf-tracer-sim"]


def test_listen_line_without_a_time_stamp_is_env_error(faked):
    faked.log_ts = False
    with pytest.raises(EnvError, match="time stamp"):
        go(faked, mutate_bridge=lambda b: dict(b, robot_id="conf_wrong"))


def test_listen_time_stamp_not_needed_when_the_bridge_answers(faked):
    faked.log_ts = False
    assert all(r.result == "PASS" for r in go(faked))


def test_goal_without_token_accepted_fails_bad_token(faked):
    faked.check_token = False
    res = by_id(go(faked))
    assert res["S2.bad_token"].result == "FAIL"
    assert res["S2.bad_token"].evidence["result"] == "estop_active"


def test_remote_arm_allowed_fails(faked):
    faked.remote_arm = True
    res = by_id(go(faked))
    for cid in ("S3.robot_id", "S2.arm_refused", "S2.release_refused"):
        assert res[cid].result == "FAIL", cid


def test_goal_not_succeeded_fails(faked):
    faked.goal_succeeds = False
    res = by_id(go(faked))
    assert res["S2.goal.P"].result == "FAIL" and res["S2.goal.P"].evidence["rc"] == 1
    assert res["S2.goal.P5"].result == "FAIL"


def test_estop_waits_for_the_goal_ack(faked):                    # M1: dviz_cmd start-up must not eat the 2 s
    faked.ack_delay = 2.5
    res = by_id(go(faked))
    assert res["S2.estop_cancels"].result == "PASS", res["S2.estop_cancels"].evidence
    assert faked.estop_clock >= faked.ack_clock + 2.0
    assert res["S2.estop_cancels"].evidence["goal"]["ack_s"] >= 2.5


def test_no_goal_ack_fails_estop_cancels(faked):
    faked.ack_delay = None
    res = by_id(go(faked))
    r = res["S2.estop_cancels"]
    assert r.result == "FAIL" and r.evidence["goal"]["ack_s"] is None and "no goal ack" in json.dumps(r.evidence)
    assert faked.estop_clock is not None                          # the e-stop still goes out
    assert res["S2.arm_refused"].result == "PASS"


def test_estop_that_does_not_cancel_fails(faked):
    faked.estop_cancels = False
    res = by_id(go(faked))
    assert res["S2.estop_cancels"].result == "FAIL"
    assert res["S2.estop_cancels"].evidence["goal"]["rc"] == 1


def test_gate_unknown_is_retried_for_not_armed(faked):
    faked.gate_unknown = 2
    res = by_id(go(faked))
    assert res["S2.not_armed"].result == "PASS" and res["S2.not_armed"].evidence["attempts"] == 3


def test_no_test_goals_skips_s2(faked, monkeypatch):
    real = ss._profile
    monkeypatch.setattr(ss, "_profile", lambda *a: (lambda r: (r[0], [], r[2]))(real(*a)))
    res = go(faked)
    with open(os.path.join(faked.work, "expect.json")) as f, open(os.path.join(faked.work, "gen", "bridge.json")) as g:
        assert json.load(f) == derive_expect(json.load(g), SIM_WIRED)        # no goals sent: the cap stays
    s2 = [r for r in res if r.id.startswith("S2")]
    assert s2 and all(r.result == "SKIP" and "test_goals" in str(r.evidence) for r in s2)
    assert {r.id for r in res if not r.id.startswith(("S2", "N1", "N2"))} == {"S1.streams", "S3.robot_id", "S3.model"}
    assert by_id(res)["N2.goal_forwarded"].result == "PASS"              # not_armed: forwarded to nav_command
    n1 = {r.id: r.result for r in res if r.id.startswith("N1")}
    assert n1["N1.status"] == "PASS" and n1["N1.cancel"] == "SKIP"       # no test_goals: the goal checks SKIP
    assert all(c[0] != "ctl" or c[1] in ("release", "disarm") for c in faked.calls)


def test_probe_violation_fails_s1(faked):
    faked.probe_rc, faked.probe_err = 1, "VIOLATION: sensors/scan: never received\n"
    res = by_id(go(faked))
    assert res["S1.streams"].result == "FAIL"
    assert "sensors/scan: never received" in json.dumps(res["S1.streams"].evidence)


def test_probe_exit0_without_the_line_fails_s1(faked):
    faked.probe_err = ""
    assert by_id(go(faked))["S1.streams"].result == "FAIL"


def test_probe_usage_error_is_env_error(faked):
    faked.probe_rc, faked.probe_err = 2, "dviz_probe: zenoh open: refused\n"
    with pytest.raises(EnvError, match="dviz_probe"):
        go(faked)


def test_model_sha_mismatch_fails_s3_model(faked):
    res = by_id(go(faked, mutate_bridge=lambda b: dict(b, robot_model_sha256="0" * 64)))
    assert res["S3.model"].result == "FAIL"
    assert res["S3.robot_id"].result == "PASS"


def test_bridge_config_with_a_real_port_is_refused(faked):
    for mut in (lambda b: dict(b, listen=["tcp/0.0.0.0:7450"]),
                lambda b: dict(b, listen=["tcp/0.0.0.0:7452"]),
                lambda b: dict(b, cmd=dict(b["cmd"], forward="127.0.0.1:9998"))):
        with pytest.raises(EnvError, match="refusing"):
            go(faked, mutate_bridge=mut)
    assert faked.started is None and faked.calls == []


@pytest.mark.parametrize("listen,fwd,ok", [
    (["tcp/127.0.0.1:7452"], "127.0.0.1:19997", True),
    (["tcp/127.0.0.1:7452", "tcp/127.0.0.1:7452"], "127.0.0.1:19997", True),
    (["tcp/0.0.0.0:7452"], "127.0.0.1:19997", False),            # G7: every interface, not loopback only
    (["tcp/127.0.0.1:7452", "tcp/[::]:7452"], "127.0.0.1:19997", False),
    (["tcp/[::1]:7452"], "127.0.0.1:19997", False),
    (["tcp/localhost:7452"], "127.0.0.1:19997", False),
    (["tcp/192.168.1.186:7452"], "127.0.0.1:19997", False),
    (["tcp/127.0.0.10:7452"], "127.0.0.1:19997", False),
    (["tcp/127.0.0.1:7450"], "127.0.0.1:19997", False),
    (["tcp/127.0.0.1:7450#x:7452"], "127.0.0.1:19997", False),  # Zenoh reads that as port 7450
    (["tcp/127.0.0.1:7452?a=b:7452"], "127.0.0.1:19997", False),
    (["tcp/127.0.0.1:7452#iface=eno1"], "127.0.0.1:19997", False),
    (["tcp/127.0.0.1:74520"], "127.0.0.1:19997", False),
    (["tcp/127.0.0.1:7452", "tcp/127.0.0.1:7450"], "127.0.0.1:19997", False),
    ([], "127.0.0.1:19997", False),
    ("tcp/127.0.0.1:7452", "127.0.0.1:19997", False),
    (["tcp/127.0.0.1:7452"], "127.0.0.1:9998", False),
    (["tcp/127.0.0.1:7452"], "0.0.0.0:19997", False),
    (["tcp/127.0.0.1:7452"], None, False),
])
def test_guard_bridge(listen, fwd, ok):
    cfg = {"listen": listen, "cmd": {"forward": fwd}}
    if ok:
        ss.guard_bridge(cfg)
    else:
        with pytest.raises(EnvError, match="refusing"):
            ss.guard_bridge(cfg)


def test_leftover_conf_dataflow_refused(faked):
    faked.running["conf-tracer_mini-chassis"] = "Running"
    with pytest.raises(EnvError, match="conf-tracer_mini-chassis"):
        go(faked)
    assert faked.started is None


def test_busy_ports_refused(faked, monkeypatch):
    def busy(tcp, udp):
        raise EnvError("port(s) in use: tcp 7452")
    monkeypatch.setattr(dora_util, "ports_free", busy)
    with pytest.raises(EnvError, match="7452"):
        go(faked)
    assert faked.started is None


def test_start_failure_is_env_error_and_cleans_up(faked, monkeypatch):
    def fail(yml, name, cwd):
        raise EnvError("dora start conf-tracer-sim failed: boom")
    monkeypatch.setattr(dora_util, "start", fail)
    with pytest.raises(EnvError, match="boom"):
        go(faked)
    assert faked.stops == ["conf-tracer-sim"]
    assert faked.calls == []                                       # no ctl without a running dataflow
    assert not os.path.exists(os.path.join(faked.work, "cmd_token"))


def test_interrupt_mid_run_cleans_up(faked):
    faked.interrupt_on = "release"
    with pytest.raises(KeyboardInterrupt):
        go(faked)
    assert faked.stops == ["conf-tracer-sim"]
    assert all(p.returncode is not None for p in faked.procs)      # probe and background dviz_cmd ended
    assert any(p.terminated for p in faked.procs)                  # the probe was still running
    assert faked.calls[-2:] == [("ctl", "release"), ("ctl", "disarm")]
    assert not os.path.exists(os.path.join(faked.work, "cmd_token"))


def test_broken_profile_is_a_fail_not_a_crash(faked):
    res = ss.run_sim(REPO, "nope", "garage_20261121", faked.work, faked.studio)
    assert [(r.id, r.result) for r in res] == [("sim.case", "FAIL")]
    assert faked.started is None


# --- pre-phase-2 P5 (a): a stop signal arriving during the cleanup cannot cut it short --------------------------

STOP_SIGNALS = (signal.SIGINT, signal.SIGTERM, signal.SIGHUP)


@pytest.fixture
def stop_handlers():
    """run.py's arrangement for check / selftest: a stop signal raises KeyboardInterrupt. Restored afterwards."""
    hits = []

    def handler(signum, frame):
        hits.append(signum)
        raise KeyboardInterrupt
    before = [(s, signal.getsignal(s)) for s in STOP_SIGNALS]
    for s in STOP_SIGNALS:
        signal.signal(s, handler)
    try:
        yield {"handler": handler, "hits": hits}
    finally:
        for s, h in before:
            signal.signal(s, h)


def _kill_self(sig):
    os.kill(os.getpid(), sig)
    for _ in range(20):
        time.sleep(0.005)


def _deferring(h):
    """h is a stop_signals.deferred recorder: the stop signals are being deferred."""
    from conflib import stop_signals
    return getattr(h, "__func__", None) is stop_signals.deferred._record


def test_run_sim_a_signal_during_the_session_cleanup_does_not_cut_it_short(faked, monkeypatch, stop_handlers):
    seen = []

    def stop(name, grace_s=10):
        seen.append(signal.getsignal(signal.SIGTERM))
        _kill_self(signal.SIGHUP)                                     # the terminal closes during dora stop
        faked.stops.append(name)
    monkeypatch.setattr(dora_util, "stop", stop)
    with pytest.raises(KeyboardInterrupt):                         # after the cleanup, not in its middle
        go(faked)
    assert len(seen) == 1 and _deferring(seen[0]) and faked.stops == ["conf-tracer-sim"]
    assert stop_handlers["hits"] == [signal.SIGHUP]
    assert not os.path.exists(os.path.join(faked.work, "cmd_token"))
    h = stop_handlers["handler"]
    assert {s: signal.getsignal(s) for s in STOP_SIGNALS} == {s: h for s in STOP_SIGNALS}


def test_run_sim_a_signal_during_the_token_removal_is_deferred(faked, monkeypatch, stop_handlers):
    seen = []
    real = ss._remove_token

    def remove(path):
        seen.append(signal.getsignal(signal.SIGINT))
        _kill_self(signal.SIGINT)
        real(path)
    monkeypatch.setattr(ss, "_remove_token", remove)
    with pytest.raises(KeyboardInterrupt):
        go(faked)
    # two tokens (the bridge's cmd_token, N2's nav_api_token): each removal deferred, the signal acted on once
    assert len(seen) == 2 and all(_deferring(x) for x in seen) and stop_handlers["hits"] == [signal.SIGINT]
    assert not os.path.exists(os.path.join(faked.work, "cmd_token"))
    assert not os.path.exists(os.path.join(faked.work, "nav_api_token"))
    h = stop_handlers["handler"]
    assert {s: signal.getsignal(s) for s in STOP_SIGNALS} == {s: h for s in STOP_SIGNALS}


def test_run_sim_a_signal_mid_run_still_interrupts_and_cleans_up(faked, monkeypatch, stop_handlers):
    seen = []
    real = faked.run

    def run(argv, timeout):
        if "release" in argv and not seen:
            seen.append("killed")
            _kill_self(signal.SIGTERM)
        return real(argv, timeout)
    monkeypatch.setattr(ss, "_run_cmd", run)
    monkeypatch.setattr(dora_util, "stop", lambda name, grace_s=10: seen.append(signal.getsignal(signal.SIGTERM)))
    with pytest.raises(KeyboardInterrupt):
        go(faked)
    assert seen[0] == "killed" and len(seen) == 2 and _deferring(seen[1]) and stop_handlers["hits"] == [signal.SIGTERM]
    assert not os.path.exists(os.path.join(faked.work, "cmd_token"))
    h = stop_handlers["handler"]
    assert {s: signal.getsignal(s) for s in STOP_SIGNALS} == {s: h for s in STOP_SIGNALS}


# --- task 0 of phase 2: a site whose map files are missing on this machine (garage_20261121 on opt5) -----------------

@pytest.mark.parametrize("missing", ["map.pcd", "map.yaml"])
def test_run_sim_missing_site_map_is_env_error_before_start(faked, monkeypatch, missing):
    """The site's map files must exist before anything starts: else sim2d / the planner exit at once, dora tears the
    dataflow down and the run looks like "the bridge never answered"."""
    monkeypatch.setattr(ss, "_map_exists", lambda path: not path.endswith(missing))
    with pytest.raises(EnvError) as e:
        go(faked)
    msg = str(e.value)
    assert missing in msg and "garage_20261121" in msg and "--site" in msg
    assert faked.started is None and faked.stops == []


def test_sim_dataflow_planner_by_kinematics():
    ack = ss.sim_dataflow("/dn", "/src", "/w/gen", "/w", "/studio/dorobot-nav-bridge", 19997, robot={"kinematics": {"type": "ackermann"}})
    n = {x["id"]: x for x in ack["nodes"]}["astar_planner"]
    assert n["path"].endswith("hybrid_astar_dora_node") and n["args"] == "/w/gen/hybrid_astar.json"
    assert {x["id"] for x in ack["nodes"]} == NODES
    diff = ss.sim_dataflow("/dn", "/src", "/w/gen", "/w", "/studio/dorobot-nav-bridge", 19997, robot={"kinematics": {"type": "differential"}})
    assert diff == flow(19997) == ss.sim_dataflow("/dn", "/src", "/w/gen", "/w", "/studio/dorobot-nav-bridge", 19997)
    n = {x["id"]: x for x in diff["nodes"]}["astar_planner"]
    assert n["path"].endswith("astar_planner_dora_node") and n["args"] == "/w/gen/astar_planner.json"


# --- N1: the navigation interface (docs/NAV_API.md) -----------------------------------------------------------------

def test_n1_good_stack_passes_and_records(faked):
    r = by_id(go(faked))
    for cid in ss.N1_IDS:
        assert r[cid].result == "PASS", (cid, r[cid].evidence)
    assert r["N1.cancel"].evidence["goal"]["reason"] == "user" and r["N1.cancel"].evidence["gate_armed"] is True
    marks = json.load(open(os.path.join(faked.work, "sim_marks.json")))
    assert marks["n1"]["cancel_again"]["result"] == "not_active"


@pytest.mark.parametrize("fault,cid", [("cancel_ignored", "N1.cancel"), ("cancel_disarms", "N1.cancel"),
                                       ("app_arm_allowed", "N1.app_arm_refused")])
def test_n1_catches_a_broken_interface(faked, fault, cid):
    setattr(faked, fault, True)
    r = by_id(go(faked))
    assert r[cid].result == "FAIL", r[cid].evidence


def test_n1_no_reply_is_fail_not_hang(faked):
    faked.api_dead = True
    r = by_id(go(faked))
    assert r["N1.status"].result == "FAIL" and r["N1.app_arm_refused"].result == "FAIL"


def test_judge_n1_skips_when_not_run_and_without_goals():
    assert {x.result for x in ss.judge_n1(None, "tracer")} == {"SKIP"}
    rec = {"status": {"ok": True, "status": {"robot_id": "tracer", "pose": {"age_s": 0.1}, "localization": {"age_s": 0.1},
                                             "gate": {"age_s": 0.1}, "stale": []}},
           "arm": {"result": "not_allowed"}, "release": {"result": "not_allowed"}}
    out = {x.id: x.result for x in ss.judge_n1(rec, "tracer")}
    assert out["N1.status"] == "PASS" and out["N1.goal_status"] == "SKIP" and out["N1.app_estop"] == "SKIP"


# --- N2: the remote transport (docs/NAV_API.md 远程传输) -----------------------------------------------------------

def test_n2_good_gateway_passes_and_the_node_is_wired(faked):
    r = by_id(go(faked))
    for cid in ss.N2_IDS:
        assert r[cid].result == "PASS", (cid, r[cid].evidence)
    flow = yaml.safe_load(open(os.path.join(faked.work, "conf_sim.yml")))
    g = {n["id"]: n for n in flow["nodes"]}["nav_api_zenoh"]
    assert g["env"]["NAV_ZENOH_LISTEN"] == "tcp/127.0.0.1:17460" and g["env"]["NAV_API_PORT"] == "19999"
    assert g["env"]["PYTHONPATH"] == "/fake/zenoh/site" and g["env"]["NAV_ZENOH_TOKEN_FILE"].endswith("nav_api_token")
    assert not os.path.exists(os.path.join(faked.work, "nav_api_token"))     # removed after the run


@pytest.mark.parametrize("fault,cid", [("gateway_open", "N2.status_needs_token"),
                                       ("gateway_no_limit", "N2.rate_limited"), ("gateway_up", "N2.estop_no_token")])
def test_n2_catches_a_broken_gateway(faked, fault, cid):
    setattr(faked, fault, fault != "gateway_up")
    r = by_id(go(faked))
    assert r[cid].result == "FAIL", r[cid].evidence


def test_n2_skips_without_zenoh(faked, monkeypatch):
    monkeypatch.setattr(ss, "zenoh_available", lambda: (None, "eclipse-zenoh cannot be imported here (x)"))
    r = by_id(go(faked))
    assert all(r[c].result == "SKIP" and "eclipse-zenoh" in str(r[c].evidence) for c in ss.N2_IDS)
    flow = yaml.safe_load(open(os.path.join(faked.work, "conf_sim.yml")))
    assert "nav_api_zenoh" not in {n["id"] for n in flow["nodes"]}
    assert ("n2",) not in faked.calls


# --- nav modules P2: the L2 dataflow assembled from the descriptions (l2_dataflow) ---

DATA = os.path.join(os.path.dirname(os.path.abspath(__file__)), "data")


def _l2(robot, site, layout=None, **kw):
    from profile_lib.layout import Layout
    from render import load_profiles
    layout = layout or Layout(REPO)
    r, s = load_profiles(layout, robot, site)
    flow = ss.l2_dataflow("/p2core", "/p2core", "/p2gen", "/p2work", "/p2bridge", ss.NAV_PORT, robot=r, site=s,
                          layout=layout, **kw)
    text = json.dumps(flow)        # placeholders, as in the ca3c953 snapshots (a placeholder cannot be a directory)
    for a, b in (("/p2core", "@CORE@"), ("/p2gen", "@GEN@"), ("/p2work", "@WORK@"), ("/p2bridge", "@BRIDGE@")):
        text = text.replace(a, b)
    return json.loads(text)


def _as_today(flow):
    """The new flow with today's names: navcmd -> nav_command, sim_truth's sources -> sim_mission / sim2d, no sim_truth
    node, sim_mission's trust / refine_state outputs back, its scenario a placeholder."""
    ren = {"navcmd/": "nav_command/", "sim_truth/trust": "sim_mission/trust", "sim_truth/state": "sim_mission/refine_state",
           "sim_truth/pose": "sim2d/map_base"}

    def fix(v):
        if isinstance(v, dict):
            return {k: fix(x) for k, x in v.items()}
        if isinstance(v, str):
            for a, b in ren.items():
                v = v.replace(a, b)
        return v
    out = {}
    for n in flow["nodes"]:
        if n["id"] == "sim_truth":
            continue
        n = fix(dict(n, id="nav_command" if n["id"] == "navcmd" else n["id"]))
        if n["id"] == "sim_mission":
            n["outputs"] = ["goal", "trust", "refine_state", "arm", "estop"]
            n["env"] = dict(n["env"], SCENARIO="@SCENARIO@")
        out[n["id"]] = n
    return out


@pytest.mark.parametrize("robot,site", [("tracer_mini", "garage_20261121"), ("ref_ackermann", "sim_box_3p2x4p6")])
def test_l2_dataflow_matches_today_except_sim_truth(robot, site):
    today = {n["id"]: n for n in json.load(open(os.path.join(DATA, "sim_dataflow_ca3c953_%s.json" % robot)))["nodes"]}
    new = _as_today(_l2(robot, site))
    assert set(new) == set(today)
    # the one difference beyond the names: navcmd runs with its description's restart policy, as on the robot
    today["nav_command"] = dict(today["nav_command"], restart_policy="on-failure", restart_delay=0.5,
                                max_restart_delay=5.0)
    for nid in today:
        assert new[nid] == today[nid], nid
    flow = _l2(robot, site)
    assert [n["id"] for n in flow["nodes"]][:3] == ["sim2d", "sim_mission", "sim_truth"]
    assert not any(n["id"] == "locrec" for n in flow["nodes"])          # nothing in the loop


def test_l2_dataflow_uses_the_l2_mission():
    n = {x["id"]: x for x in _l2("tracer_mini", "garage_20261121")["nodes"]}
    assert n["sim_mission"]["env"]["SCENARIO"] == ss.MISSION_L2 and n["sim_mission"]["outputs"] == ["goal", "arm", "estop"]
    assert json.load(open(ss.MISSION_L2))["stand_in_loc"] is False


def _in_loop_layout(tmp_path):
    sys.path.insert(0, os.path.join(REPO, "tools", "profile", "tests"))
    import copy as _copy
    from test_sensors_pipeline import FRONT, TEST_LOC, make_pkg
    doc = _copy.deepcopy(TEST_LOC)
    doc["sim"] = {"slots": ["lidar2d"]}
    return make_pkg(tmp_path, {"lidar2d": FRONT}, {"localization": "test_loc"}, modules=[("test_loc", doc)])


def test_l2_dataflow_in_the_loop_records_the_localization(tmp_path):
    layout = _in_loop_layout(tmp_path)
    flow = _l2("twod_bot", "garage_20261121", layout=layout)
    n = {x["id"]: x for x in flow["nodes"]}
    bridge = {k: v["source"] for k, v in n[ss.BRIDGE_NODE]["inputs"].items()}
    assert (bridge["pose"], bridge["trust"], bridge["refine_state"], bridge["scan"]) == \
        ("test_loc/pose", "test_loc/trust", "test_loc/state", "sim2d/scan")
    rec = n["locrec"]
    assert rec["inputs"] == {"pose": "test_loc/pose", "trust": "test_loc/trust", "truth": "sim2d/sim_state"}
    assert rec["env"]["NAVREC_OUT"] == "@WORK@/loc_rec.navrec"
    assert n["test_loc"]["inputs"]["scan"] == {"source": "sim2d/scan_sensor", "queue_size": 4}


def test_judge_l2_loc_survives_a_malformed_pose(tmp_path):     # final review fix 5
    from navrec import Record, write_records
    good = json.dumps({"header": {"timestamp": 1.0}, "pose": {"position": {"x": 0.0, "y": 0.0, "z": 0.0},
                                                              "orientation": {"x": 0, "y": 0, "z": 0, "w": 1}}}).encode()
    recs = [Record(1.0, "truth", json.dumps({"x": 0.0, "y": 0.0, "yaw": 0.0}).encode()),
            Record(1.05, "pose", good), Record(1.1, "pose", json.dumps({"header": {"timestamp": 1.1}}).encode()),
            Record(1.15, "trust", json.dumps({"timestamp": 1.15, "status": 0, "reason": "ok"}).encode()),
            Record(2.0, "truth", json.dumps({"x": 0.0, "y": 0.0, "yaw": 0.0}).encode())]
    path = str(tmp_path / "loc_rec.navrec")
    write_records(path, {"ports": {}}, recs)
    goals = [ss.CheckResult("S2.goal.P", 2, "c", "PASS", "e")]
    r = {x.id: x for x in ss.judge_l2_loc(goals, path)}
    assert r["S.loc_accuracy"].result == "FAIL" and "malformed" in r["S.loc_accuracy"].evidence
    assert r["S.loc_in_loop"].result == "PASS"


# --- nav modules P3: a localization module in the loop gets the start pose before arm, and L2 waits for its trust ---

def _in_loop(monkeypatch):
    """tracer_mini's L2 as if its localization module ran in the loop (the sim assembly's in_loop flag)."""
    import profile_lib.assemble_sim as asm
    orig = asm.assemble_sim
    monkeypatch.setattr(asm, "assemble_sim", lambda *a, **k: orig(*a, **k)._replace(in_loop=True))


def _marks(st):
    with open(os.path.join(st.work, "sim_marks.json")) as f:
        return json.load(f)


def test_in_loop_l2_sends_the_start_pose_before_arm(faked, monkeypatch):
    _in_loop(monkeypatch)
    go(faked)
    ctl = [c[1] for c in faked.calls if c[0] == "ctl"]
    assert ctl[0] == "initialpose" and ctl.index("status") < ctl.index("arm"), ctl
    argv = next(a for a in faked.argvs if a[0] == sys.executable and a[2] == "initialpose")
    assert argv[3:6] == ["-0.06", "0.015", "4.4"], argv          # garage_20261121's start_pose
    ready = _marks(faked)["loc_ready_s"]
    assert ready is not None and 0 < ready <= 3.0, ready


def _status_ctl(clock, statuses):
    """nav_ctl stand-in: each call takes 0.2 s; status answers the next of statuses (fresh), then the last again."""
    calls = []

    def ctl(args):
        calls.append(list(args))
        clock[0] += 0.2
        if args[0] == "status":
            s = statuses.pop(0) if len(statuses) > 1 else statuses[0]
            return {"rc": 0, "stdout": json.dumps({"localization": {"status": s, "reason": "r", "age_s": 0.1},
                                                   "stale": []})}
        return {"rc": 0, "stdout": "ok\n"}
    return ctl, calls


def test_a_trust_0_from_before_the_start_pose_does_not_count():
    # final review I1: the first poll can still show the trust 0 the module had before it took the start pose
    clock = [0.0]
    ctl, _ = _status_ctl(clock, [0, 2, 2, 0])
    site = {"start_pose": {"x": 0, "y": 0, "yaw_deg": 0}}
    ready = ss.ready_localization(ctl, site, clock=lambda: clock[0], sleep=lambda t: clock.__setitem__(0, clock[0] + t))
    assert ready == 2.5, ready     # the 0 after the 2s (polls at 0.4, 1.1, 1.8, 2.5), not the first one


def test_a_module_that_never_drops_its_trust_is_ready_after_the_reaction_window():
    clock = [0.0]
    ctl, _ = _status_ctl(clock, [0])
    site = {"start_pose": {"x": 0, "y": 0, "yaw_deg": 0}}
    ready = ss.ready_localization(ctl, site, clock=lambda: clock[0], sleep=lambda t: clock.__setitem__(0, clock[0] + t))
    assert ss.LOC_REACT_S == 5.0 and ss.LOC_REACT_S <= ready < ss.LOC_REACT_S + 1.0, ready


def test_loc_ready_wait_is_bounded():
    clock, calls = [0.0], []

    def ctl(args):
        calls.append(list(args))
        clock[0] += 0.2
        if args[0] == "status":
            return {"rc": 0, "stdout": json.dumps({"localization": {"status": 2, "reason": "r", "age_s": 0.1},
                                                   "stale": []})}
        return {"rc": 0, "stdout": "ok\n"}

    def sleep(t):
        clock[0] += t
    site = {"start_pose": {"x": 1.0, "y": -2.0, "yaw_deg": 90.0}}
    assert ss.ready_localization(ctl, site, clock=lambda: clock[0], sleep=sleep) is None
    assert calls[0] == ["initialpose", "1", "-2", "90"] and clock[0] >= ss.LOC_READY_S
    assert clock[0] < ss.LOC_READY_S + 2 and sum(c == ["status"] for c in calls) >= 30


def test_a_stale_trust_0_is_not_ready():
    clock = [0.0]

    def ctl(args):
        clock[0] += 0.2
        return {"rc": 0, "stdout": json.dumps({"localization": {"status": 0, "reason": "r", "age_s": 9.0},
                                               "stale": ["localization"]})}
    site = {"start_pose": {"x": 0, "y": 0, "yaw_deg": 0}}
    assert ss.ready_localization(ctl, site, clock=lambda: clock[0], sleep=lambda t: clock.__setitem__(0, clock[0] + t)) \
        is None


def test_sim_truth_l2_sends_no_initial_pose(faked):
    go(faked)
    assert not [c for c in faked.calls if c[:2] in (("ctl", "initialpose"), ("ctl", "status"))]
    assert "loc_ready_s" not in _marks(faked)


def test_loc_in_loop_reports_a_missing_pose_first():
    from conflib.loc_checks import judge_loc_in_loop
    r = judge_loc_in_loop({"S2.goal.P": "FAIL"}, [], pose_count=0, ready_s=None)
    assert r.result == "FAIL" and r.evidence == "no localization.pose recorded (the module did not run or did not publish)"


def test_loc_in_loop_reports_no_trust_after_the_start_pose():
    from conflib.loc_checks import judge_loc_in_loop
    r = judge_loc_in_loop({"S2.goal.P": "FAIL"}, [2, 2], pose_count=50, ready_s=None)
    assert r.result == "FAIL" and "goals not reached" not in r.evidence
    assert r.evidence == "the module's trust did not reach 0 within 30 s of the start pose (nav_ctl initialpose)"
    ok = judge_loc_in_loop({"S2.goal.P": "PASS"}, [2, 0, 0], pose_count=50, ready_s=1.25)
    assert ok.result == "PASS" and "trust 0 1.25 s after the start pose" in ok.evidence, ok.evidence
    old = judge_loc_in_loop({"S2.goal.P": "FAIL"}, [0])              # sim_truth's call: no pose count, no ready
    assert old.result == "FAIL" and old.evidence == "goals not reached: S2.goal.P"
