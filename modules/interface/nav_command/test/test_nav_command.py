"""nav_command: the loopback-only UDP entry for human commands (Plan 7 design §4.5: arm only from a person)."""
import json
import math
import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
import nav_command as nc  # noqa: E402


def cmd(**kw):
    return json.dumps(kw).encode()


def test_parse_each_command():
    assert nc.parse_command(cmd(cmd="arm")) == [("arm", {"arm": True})]
    assert nc.parse_command(cmd(cmd="disarm")) == [("arm", {"arm": False})]
    assert nc.parse_command(cmd(cmd="estop")) == [("estop", {"estop": True})]
    [(out, g)] = nc.parse_command(cmd(cmd="goal", x=1.5, y=1.5, yaw=0.0, id="Q"))
    assert out == "goal" and g == {"id": "Q", "source": "user", "x": 1.5, "y": 1.5, "yaw": 0.0}
    [(out, p)] = nc.parse_command(cmd(cmd="initialpose", x=0.5, y=0.0, yaw=math.pi / 6))
    assert out == "initialpose"
    assert p["header"]["frame_id"] == "map" and isinstance(p["header"]["timestamp"], float)
    assert p["pose"]["position"] == {"x": 0.5, "y": 0.0, "z": 0.0}
    q = p["pose"]["orientation"]
    assert abs(q["z"] - math.sin(math.pi / 12)) < 1e-12 and abs(q["w"] - math.cos(math.pi / 12)) < 1e-12


def test_goal_without_yaw_or_id():
    [(out, g)] = nc.parse_command(cmd(cmd="goal", x=1, y=2))
    assert out == "goal" and "yaw" not in g and g["id"].startswith("g") and g["source"] == "user"


def test_bad_json_ignored():
    assert nc.parse_command(b"{not json") == []
    assert nc.parse_command(cmd(cmd="fly")) == []
    assert nc.parse_command(b"[1, 2]") == []


def test_goal_needs_xy():
    assert nc.parse_command(cmd(cmd="goal", x=1.0)) == []
    assert nc.parse_command(cmd(cmd="goal", x="a", y=1.0)) == []
    assert nc.parse_command(cmd(cmd="initialpose", x=1.0, y=2.0)) == []  # an initial pose needs a heading


def test_estop_release_maps_to_estop_false():
    assert nc.parse_command(cmd(cmd="release")) == [("estop", {"estop": False})]


def test_binds_loopback_only():
    s = nc.make_socket(0)
    try:
        assert s.getsockname()[0] == "127.0.0.1"
    finally:
        s.close()


def test_hostile_datagrams_dropped_not_raised():
    # review I2: one datagram used to kill the node (and with it disarm / estop)
    assert nc.parse_command(b'{"cmd":"goal","x":' + b"9" * 400 + b',"y":0}') == []    # OverflowError in isfinite
    assert nc.parse_command(b"[" * 3000) == []                                          # RecursionError in json
    assert nc.parse_command(b'{"cmd":"initialpose","x":1e400,"y":0,"yaw":0}') == []    # inf


def _pair():
    import socket
    srv = nc.make_socket(0)
    cli = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    cli.bind(("127.0.0.1", 0))
    cli.settimeout(1.0)
    return srv, cli


def test_drain_emits_and_replies_to_each_datagram():
    import time
    srv, cli = _pair()
    try:
        cli.sendto(cmd(cmd="arm"), srv.getsockname())
        cli.sendto(b"{junk", srv.getsockname())
        time.sleep(0.05)
        got = []
        nc.drain(srv, lambda out, payload: got.append((out, payload)))
        assert got == [("arm", {"arm": True})]
        r1, r2 = json.loads(cli.recv(4096)), json.loads(cli.recv(4096))
        # the old reply's fields stay (tools/nav_ctl.py, the Studio bridge); v1 fields are added
        assert {k: r1[k] for k in ("ok", "outputs")} == {"ok": True, "outputs": ["arm"]}
        assert {k: r2[k] for k in ("ok", "outputs")} == {"ok": False, "outputs": []}
        assert r1["v"] == 1 and r1["result"] == "ok" and r2["result"] == "bad_request"
    finally:
        srv.close(); cli.close()


def test_drain_does_not_reply_when_emit_fails():
    # a command that did not reach the dataflow must not be acknowledged
    import socket
    import time
    srv, cli = _pair()
    try:
        cli.sendto(cmd(cmd="estop"), srv.getsockname())
        time.sleep(0.05)

        def boom(out, payload):
            raise RuntimeError("send_output failed")
        try:
            nc.drain(srv, boom)
        except RuntimeError:
            pass
        cli.settimeout(0.2)
        try:
            cli.recv(4096)
            assert False, "acknowledged a command that was not delivered"
        except socket.timeout:
            pass
    finally:
        srv.close(); cli.close()


TOOLS = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "..", "..", "..", "tools")


def _ctl(name="nav_ctl"):
    import importlib.util
    spec = importlib.util.spec_from_file_location(name, os.path.join(TOOLS, name + ".py"))
    m = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(m)
    return m


def test_nav_ctl_reports_no_reply():
    import socket
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    s.bind(("127.0.0.1", 0))
    port = s.getsockname()[1]
    s.close()                                         # nothing listens there now
    assert _ctl().send_command({"cmd": "estop"}, port, timeout=0.3) is None


def test_nav_ctl_returns_the_reply():
    import threading
    srv = nc.make_socket(0)
    srv.setblocking(True)
    srv.settimeout(2.0)

    def answer():
        raw, addr = srv.recvfrom(4096)
        srv.sendto(json.dumps({"ok": True, "outputs": ["estop"]}).encode(), addr)
    th = threading.Thread(target=answer)
    th.start()
    try:
        assert _ctl().send_command({"cmd": "estop"}, srv.getsockname()[1], timeout=1.0) == {"ok": True, "outputs": ["estop"]}
    finally:
        th.join(); srv.close()


# --- navigation interface v1 (docs/NAV_API.md) ----------------------------------------------------------------------

def _cache(t=100.0, armed=True, estop=False, goal=None, gate_age=0.1):
    c = nc.StatusCache("hunter")
    c.on_input("gate", {"armed": armed, "estop": estop, "reason": "ok"}, t - gate_age)
    if goal:
        c.on_input("goal_status", {"id": goal[0], "state": goal[1], "reason": ""}, t - 0.2)
    return c


def test_app_port_refuses_arm_and_release():
    for k in ("arm", "release"):
        outs, r = nc.handle(cmd(cmd=k, id="r1"), nc.APP, _cache(), 100.0)
        assert outs == [] and r["result"] == "not_allowed" and r["id"] == "r1" and "outputs" not in r


def test_operator_port_still_arms():
    outs, r = nc.handle(cmd(cmd="arm"), nc.OPERATOR, _cache(), 100.0)
    assert outs == [("arm", {"arm": True})] and r["ok"] and r["outputs"] == ["arm"]


def test_app_goal_needs_an_armed_gate_without_estop_and_fresh_state():
    g = cmd(cmd="goal", x=1.0, y=2.0, yaw=0.5, goal_id="g7", id="req1")
    assert nc.handle(g, nc.APP, _cache(armed=False), 100.0)[1]["result"] == "not_armed"
    assert nc.handle(g, nc.APP, _cache(estop=True), 100.0)[1]["result"] == "estop_active"
    assert nc.handle(g, nc.APP, _cache(gate_age=3.0), 100.0)[1]["result"] == "gate_unknown"
    assert nc.handle(g, nc.APP, nc.StatusCache(), 100.0)[1]["result"] == "gate_unknown"
    outs, r = nc.handle(g, nc.APP, _cache(), 100.0)
    assert r["result"] == "ok" and r["goal_id"] == "g7" and r["id"] == "req1"
    assert outs == [("goal", {"id": "g7", "source": "user", "x": 1.0, "y": 2.0, "yaw": 0.5})]


def test_goal_id_defaults_to_the_request_id():
    outs, r = nc.handle(cmd(cmd="goal", x=1, y=2, id="abc"), nc.APP, _cache(), 100.0)
    assert r["goal_id"] == "abc" and outs[0][1]["id"] == "abc"


def test_cancel_sends_a_cancel_request_and_checks_the_goal_id():
    outs, r = nc.handle(cmd(cmd="cancel"), nc.APP, _cache(), 100.0)
    assert outs == [("cancel_request", {"reason": "user"})] and r["ok"]
    outs, r = nc.handle(cmd(cmd="cancel", goal_id="g1"), nc.APP, _cache(goal=("g1-r2", "ACTIVE")), 100.0)
    assert outs == [("cancel_request", {"reason": "user", "goal_id": "g1"})] and r["ok"]   # a resend of g1
    for goal in (("g2", "ACTIVE"), ("g1", "SUCCEEDED"), None):
        outs, r = nc.handle(cmd(cmd="cancel", goal_id="g1"), nc.APP, _cache(goal=goal), 100.0)
        assert outs == [] and r["result"] == "not_active", goal


def test_estop_and_disarm_are_always_taken_on_the_app_port():
    for k, out in (("estop", ("estop", {"estop": True})), ("disarm", ("arm", {"arm": False}))):
        outs, r = nc.handle(cmd(cmd=k), nc.APP, nc.StatusCache(), 100.0)       # even with no status at all
        assert outs == [out] and r["ok"]


def test_status_snapshot_parts_ages_and_stale():
    c = nc.StatusCache("hunter")
    c.on_input("pose", {"header": {"frame_id": "map"},
                        "pose": {"position": {"x": 1.0, "y": 2.0, "z": 0.0},
                                 "orientation": {"x": 0.0, "y": 0.0, "z": math.sin(0.25), "w": math.cos(0.25)}}}, 99.5)
    c.on_input("trust", {"status": 0, "reason": "ok"}, 97.0)                  # 3 s old: stale
    c.on_input("chassis", {"armed": False, "reason": "boot", "battery_v": 26.4}, 99.9)
    c.on_input("goal_status", {"id": "g1", "state": "SUCCEEDED", "reason": ""}, 90.0)
    c.on_input("chassis", {"no": "armed field"}, 99.95)                       # malformed: ignored
    outs, r = nc.handle(cmd(cmd="status"), nc.APP, c, 100.0)
    s = r["status"]
    assert outs == [] and r["ok"] and s["robot_id"] == "hunter"
    assert s["pose"]["x"] == 1.0 and abs(s["pose"]["yaw"] - 0.5) < 1e-9 and s["pose"]["age_s"] == 0.5
    assert s["chassis"]["battery_v"] == 26.4 and s["chassis"]["age_s"] == 0.1
    assert s["goal"]["state"] == "SUCCEEDED"                                  # a goal is never stale
    assert s["gate"] is None and sorted(s["stale"]) == ["gate", "localization"]


def test_bad_requests_are_answered_not_raised():
    for raw in (b"{junk", b"[]", cmd(cmd="fly"), cmd(cmd="goal", x="1", y=2), cmd(cmd="cancel", goal_id=3)):
        outs, r = nc.handle(raw, nc.APP, _cache(), 100.0)
        assert outs == [] and r["result"] == "bad_request" and not r["ok"]
    assert nc.parse_command(cmd(cmd="status")) == []          # a valid request that sends nothing


def test_tracer_ctl_forwards_to_nav_ctl():
    """tools/tracer_ctl.py (the old name, used on the robots) is the same tool: same send_command, same CLI."""
    import socket
    import subprocess
    old = _ctl("tracer_ctl")
    assert old.send_command.__module__ == "nav_ctl" and old.main.__module__ == "nav_ctl"
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    s.bind(("127.0.0.1", 0))
    port = s.getsockname()[1]
    s.close()                                         # nothing listens there: NOT CONFIRMED, exit 2, as nav_ctl
    p = subprocess.run([sys.executable, os.path.join(TOOLS, "tracer_ctl.py"), "status", "--port", str(port),
                        "--timeout", "0.3"], stdout=subprocess.PIPE, stderr=subprocess.PIPE, universal_newlines=True)
    assert p.returncode == 2 and p.stdout.startswith("NOT CONFIRMED"), (p.returncode, p.stdout, p.stderr)
    assert "nav_ctl.py" in p.stderr


# --- review 2026-11-29 (Codex): goal ids ending in -r<n>; preemption results; a cancel's goal_id travels on -------------

def test_cancel_a_user_goal_id_that_ends_in_r_digits():
    # "dock-r2" is a valid user goal id: cancelling it by its own id works (it used to answer not_active)
    outs, r = nc.handle(cmd(cmd="cancel", goal_id="dock-r2"), nc.APP, _cache(goal=("dock-r2", "ACTIVE")), 100.0)
    assert r["ok"] and outs == [("cancel_request", {"reason": "user", "goal_id": "dock-r2"})]
    for gid, active in (("dock", "dock-rover"), ("dock", "dock-r"), ("dock", "dock-r2x"), ("do", "dock-r2"),
                        ("dock-r2", "dock")):
        outs, r = nc.handle(cmd(cmd="cancel", goal_id=gid), nc.APP, _cache(goal=(active, "ACTIVE")), 100.0)
        assert outs == [] and r["result"] == "not_active", (gid, active)


def test_same_goal():
    assert nc.same_goal("g1", "g1") and nc.same_goal("g1-r2", "g1") and nc.same_goal("dock-r2", "dock-r2")
    assert nc.same_goal("dock-r2-r1", "dock-r2")
    assert not any(nc.same_goal(a, g) for a, g in (("g1", "g1-r2"), ("g1-r", "g1"), ("g10", "g1"), ("g1-rx", "g1"),
                                                   ("", "g1"), ("g1", "")))


def test_status_keeps_the_recent_goals_newest_first():
    # the controller ends A (preempted) and starts B in one go: a poll after both still finds A's end
    c = _cache()
    c.on_input("goal_status", {"id": "A", "state": "ACTIVE", "reason": ""}, 99.0)
    c.on_input("goal_status", {"id": "A", "state": "CANCELED", "reason": "preempted"}, 99.5)
    c.on_input("goal_status", {"id": "B", "state": "ACTIVE", "reason": ""}, 99.5)
    s = c.snapshot(100.0)
    assert s["goal"]["id"] == "B"
    assert [(g["id"], g["state"], g["reason"]) for g in s["recent_goals"]] == [("B", "ACTIVE", ""),
                                                                               ("A", "CANCELED", "preempted")]
    assert s["recent_goals"][1]["age_s"] == 0.5
    for i in range(20):
        c.on_input("goal_status", {"id": "g%d" % i, "state": "SUCCEEDED", "reason": ""}, 99.9)
    ids = [g["id"] for g in c.snapshot(100.0)["recent_goals"]]
    assert len(ids) == nc.RECENT_GOALS and ids[0] == "g19" and "A" not in ids
    assert nc.StatusCache().snapshot(1.0)["recent_goals"] == []


def _client(name):
    import importlib.util
    p = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "..", "..", "..", "tools", "nav_api", name + ".py")
    spec = importlib.util.spec_from_file_location(name, p)
    m = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(m)
    return m


def test_wait_goal_finds_a_preempted_goal_and_follows_resends():
    m = _client("nav_client")
    c = _cache()
    c.on_input("goal_status", {"id": "A", "state": "CANCELED", "reason": "preempted"}, 99.5)
    c.on_input("goal_status", {"id": "B", "state": "ACTIVE", "reason": ""}, 99.5)

    class Fake(m.NavClient):
        def __init__(self, snap):
            self.snap = snap

        def status(self):
            return self.snap
    got = Fake(c.snapshot(100.0)).wait_goal("A", timeout=0.0, poll_s=0.0)
    assert got and got["id"] == "A" and got["reason"] == "preempted"
    assert Fake(c.snapshot(100.0)).wait_goal("B", timeout=0.0, poll_s=0.0) is None          # still ACTIVE
    # lost localization: A cancelled (loc_lost), then resent as A-r1: the newest of A's family counts
    c.on_input("goal_status", {"id": "A", "state": "CANCELED", "reason": "loc_lost"}, 99.8)
    c.on_input("goal_status", {"id": "A-r1", "state": "ACTIVE", "reason": ""}, 99.9)
    assert Fake(c.snapshot(100.0)).wait_goal("A", timeout=0.0, poll_s=0.0) is None
    old = {"goal": {"id": "A", "state": "SUCCEEDED", "reason": ""}}                           # a status without recent_goals
    assert Fake(old).wait_goal("A", timeout=0.0, poll_s=0.0)["state"] == "SUCCEEDED"
    z = _client("nav_zenoh_client")
    assert z.ZenohNavClient.wait_goal is not None and hasattr(z, "_newest_of")
