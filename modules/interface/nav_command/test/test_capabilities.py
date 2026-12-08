"""nav_api 1.5: the read-only `capabilities` command (docs/NAV_API.md "能力"), its reference-client helper and the
optional `api_capabilities` block of the nav-exec/2 describe."""
import hashlib
import json
import os
import socket
import sys
import threading
import uuid

import pytest

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
import nav_command as nc  # noqa: E402

LIMITS = {"max_linear": 0.15, "max_angular": 0.1472072816879318, "max_reverse": 0.1}
INSTANCE = "1e04c6eb-0c34-472c-8352-97554bff09df"


def cmd(**kw):
    return json.dumps(kw).encode()


def caps(**kw):
    args = dict(operator_port=9998, app_port=9999)
    args.update(kw)
    return nc.build_capabilities("hunter", INSTANCE, **args)


def canonical_sha(value):
    return hashlib.sha256(json.dumps(value, sort_keys=True, separators=(",", ":"), ensure_ascii=False).encode()).hexdigest()


def reply(c, kind=nc.APP, cache=None, **kw):
    outs, r = nc.handle(cmd(cmd="capabilities", id="c1"), kind, cache or nc.StatusCache("hunter"), 100.0, capabilities=c, **kw)
    assert outs == []                                   # read-only: nothing goes into the dataflow
    return r


def test_capabilities_reply_has_the_shared_shape_on_the_app_port():
    r = reply(caps(config={"limits": LIMITS}))
    assert r["ok"] and r["result"] == "ok" and r["v"] == 1 and r["id"] == "c1" and r["cmd"] == "capabilities"
    c = r["capabilities"]
    assert set(c) == {"api", "version", "robot", "instance_id", "config_sha256", "resources", "commands", "limits",
                      "frames", "units", "ports", "rc"}
    assert (c["api"], c["version"], c["robot"], c["resources"], c["frames"]) == ("nav_api", "1.5", "hunter", ["base"], ["map"])
    assert uuid.UUID(c["instance_id"]).version == 4
    assert c["ports"] == {"operator": 9998, "app": 9999}
    assert c["units"] == {"position": "m", "angle": "rad", "linear_speed": "m/s", "angular_speed": "rad/s"}
    assert c["limits"] == dict(LIMITS, reverse=True)
    assert c["commands"]["goal"]["ports"] == ["app", "operator"] and set(c["commands"]["goal"]["params"]) == {"x", "y", "yaw", "goal_id"}
    assert c["commands"]["arm"]["ports"] == ["operator"] and c["commands"]["release"]["ports"] == ["operator"]
    assert c["commands"]["capabilities"] == {"ports": ["app", "operator"], "params": {}}
    assert set(c["commands"]) == {"goal", "cancel", "estop", "disarm", "status", "initialpose", "arm", "release", "capabilities"}


def test_config_sha256_covers_what_the_server_acts_on_but_not_ports_instance_or_rc():
    c = caps(config={"limits": LIMITS})
    hashed = {k: c[k] for k in ("robot", "resources", "commands", "limits", "frames", "units")}
    assert c["config_sha256"] == canonical_sha(hashed) == nc.config_sha256(c)
    other = nc.build_capabilities("hunter", str(uuid.uuid4()), operator_port=19998, app_port=None, config={"limits": LIMITS})
    assert other["config_sha256"] != c["config_sha256"]          # app port off changes the commands' ports
    same = nc.build_capabilities("hunter", str(uuid.uuid4()), operator_port=19998, app_port=19999, config={"limits": LIMITS})
    assert same["config_sha256"] == c["config_sha256"]           # other port numbers and a new instance: same config
    slower = caps(config={"limits": dict(LIMITS, max_linear=0.1)})
    assert slower["config_sha256"] != c["config_sha256"]


def test_without_a_capabilities_config_the_limits_are_unknown_not_guessed():
    c = reply(caps())["capabilities"]
    assert c["limits"] == {"max_linear": None, "max_angular": None, "max_reverse": None, "reverse": None}


def test_a_robot_that_cannot_reverse_says_so():
    c = caps(config={"limits": dict(LIMITS, max_reverse=0.0)})
    assert c["limits"]["reverse"] is False and c["limits"]["max_reverse"] == 0.0


def test_app_port_off_leaves_only_the_operator_port():
    c = reply(caps(app_port=None), kind=nc.OPERATOR)["capabilities"]
    assert c["ports"] == {"operator": 9998, "app": None}
    assert all(spec["ports"] == ["operator"] for spec in c["commands"].values())


def test_execution_mode_lists_only_what_the_operator_port_still_accepts():
    c = nc.build_capabilities("hunter", INSTANCE, operator_port=9998, app_port=None, execution_mode=True)
    assert set(c["commands"]) == {"status", "disarm", "estop", "capabilities"}
    r = reply(c, kind=nc.OPERATOR, execution_mode=True)
    assert r["ok"] and r["capabilities"]["commands"] == c["commands"]   # read-only, so allowed in execution mode
    with_resets = nc.build_capabilities("hunter", INSTANCE, operator_port=9998, app_port=None, execution_mode=True,
                                        operator_resets=True)
    assert with_resets["commands"]["initialpose"]["ports"] == ["operator"]
    assert "request_ref" in with_resets["commands"]["initialpose"]["params"]


def test_initialpose_request_ref_is_advertised_as_the_object_the_server_accepts():
    from localization_reset import LocalizationResetSequencer
    text = caps(operator_resets=True)["commands"]["initialpose"]["params"]["request_ref"]
    assert text.startswith("object, required")
    assert all(field in text for field in ("source_id", "source_instance", "seq"))
    resets = LocalizationResetSequencer("navcmd", "n1", {"operator": "o1"})
    advertised = dict(cmd="initialpose", x=1, y=2, yaw=0,
                      request_ref=dict(source_id="operator", source_instance="o1", seq="1"))
    _, r = nc.handle(json.dumps(advertised).encode(), nc.OPERATOR, None, 0, localization_resets=resets)
    assert r["ok"]
    _, r = nc.handle(json.dumps(dict(advertised, request_ref="r-2")).encode(), nc.OPERATOR, None, 0,
                     localization_resets=resets)
    assert not r["ok"]                                  # the string the old text described is refused


def test_source_mode_initialpose_is_operator_only_in_the_command_table():
    c = caps(operator_resets=True)
    assert c["commands"]["initialpose"]["ports"] == ["operator"]


def test_rc_is_observed_from_the_chassis_state():
    c = caps()
    cache = nc.StatusCache("hunter")
    assert reply(c, cache=cache)["capabilities"]["rc"] is None                    # no chassis state yet
    cache.on_input("chassis", {"armed": False, "reason": "disarm"}, 99.0)
    assert reply(c, cache=cache)["capabilities"]["rc"] is False                   # the driver does not report rc
    cache.on_input("chassis", {"armed": False, "reason": "disarm", "rc": False}, 99.5)
    assert reply(c, cache=cache)["capabilities"]["rc"] is True                    # it reports rc (no takeover now)
    cache.on_input("chassis", {"armed": False, "reason": "disarm"}, 99.8)
    assert reply(c, cache=cache)["capabilities"]["rc"] is True                    # a state without rc (mode not known
    #                                                                               yet, CHASSIS_CONTRACT) keeps it
    cache.on_input("chassis", {"armed": False, "reason": "disarm", "rc": "yes"}, 99.9)
    assert nc.StatusCache().snapshot(1.0)["chassis"] is None
    fresh = nc.StatusCache("hunter")
    fresh.on_input("chassis", {"armed": False, "reason": "disarm", "rc": "yes"}, 99.9)
    assert reply(c, cache=fresh)["capabilities"]["rc"] is False                   # a non-boolean rc is not the flag
    assert "rc" not in c                                                          # observed, not configuration


def test_capabilities_takes_no_dataflow_action_and_ignores_unknown_fields():
    outs, r = nc.handle(cmd(cmd="capabilities", extra=1), nc.APP, nc.StatusCache(), 1.0, capabilities=caps())
    assert outs == [] and r["ok"]
    assert nc.parse_command(cmd(cmd="capabilities")) == []


@pytest.mark.parametrize("config,error", [
    ({"limits": LIMITS, "extra": 1}, "capabilities config"),
    ({"limits": dict(LIMITS, max_jerk=1.0)}, "capabilities limits"),
    ({"limits": {k: v for k, v in LIMITS.items() if k != "max_reverse"}}, "capabilities limits"),
    ({"limits": dict(LIMITS, max_reverse=0.2)}, "max_reverse"),
    ({"limits": dict(LIMITS, max_linear=0.0)}, "max_linear"),
    ({"limits": dict(LIMITS, max_angular=True)}, "max_angular"),
])
def test_capabilities_config_is_strict(tmp_path, config, error):
    p = tmp_path / "caps.json"
    p.write_text(json.dumps(config))
    with pytest.raises(ValueError, match=error):
        nc.load_capabilities_config(str(p))


def test_capabilities_config_rejects_duplicate_keys_and_non_finite_numbers(tmp_path):
    p = tmp_path / "caps.json"
    p.write_text('{"limits": {"max_linear": 0.1, "max_linear": 0.2, "max_angular": 0.1, "max_reverse": 0}}')
    with pytest.raises(ValueError):
        nc.load_capabilities_config(str(p))
    p.write_text('{"limits": {"max_linear": NaN, "max_angular": 0.1, "max_reverse": 0}}')
    with pytest.raises(ValueError):
        nc.load_capabilities_config(str(p))
    p.write_text(json.dumps({"limits": LIMITS}))
    assert nc.load_capabilities_config(str(p)) == {"limits": LIMITS}


def test_drain_answers_capabilities_on_the_socket():
    import time
    srv = nc.make_socket(0)
    cli = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    cli.bind(("127.0.0.1", 0))
    cli.settimeout(1.0)
    try:
        cli.sendto(cmd(cmd="capabilities", id="k"), srv.getsockname())
        time.sleep(0.05)
        nc.drain(srv, lambda *a: None, kind=nc.APP, cache=nc.StatusCache("hunter"), capabilities=caps())
        r = json.loads(cli.recv(65536))
        assert r["ok"] and r["capabilities"]["api"] == "nav_api"
    finally:
        srv.close()
        cli.close()


def _client(name):
    import importlib.util
    p = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "..", "..", "..", "tools", "nav_api", name + ".py")
    spec = importlib.util.spec_from_file_location(name, p)
    m = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(m)
    return m


def _serve_once(reply_for):
    srv = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    srv.bind(("127.0.0.1", 0))
    srv.settimeout(2.0)

    def run():
        raw, addr = srv.recvfrom(4096)
        srv.sendto(json.dumps(reply_for(json.loads(raw))).encode(), addr)
    t = threading.Thread(target=run, daemon=True)
    t.start()
    return srv, t


def test_nav_client_capabilities_returns_the_payload():
    m = _client("nav_client")
    payload = caps(config={"limits": LIMITS})
    srv, t = _serve_once(lambda q: dict(v=1, id=q["id"], cmd=q["cmd"], result="ok", reason="", ok=True, capabilities=payload))
    try:
        got = m.NavClient(srv.getsockname()[1], timeout=1.0).capabilities()
        assert got == payload
    finally:
        t.join(2)
        srv.close()


def test_nav_client_capabilities_raises_unless_ok():
    m = _client("nav_client")
    srv, t = _serve_once(lambda q: dict(v=1, id=q["id"], cmd=q["cmd"], result="bad_request", reason="", ok=False))
    try:
        with pytest.raises(m.NavApiError):
            m.NavClient(srv.getsockname()[1], timeout=1.0).capabilities()
    finally:
        t.join(2)
        srv.close()


def test_nav_client_cli_has_a_capabilities_command(capsys):
    m = _client("nav_client")
    payload = caps()
    srv, t = _serve_once(lambda q: dict(v=1, id=q["id"], cmd=q["cmd"], result="ok", reason="", ok=True, capabilities=payload))
    try:
        assert m.main(["--port", str(srv.getsockname()[1]), "capabilities"]) == 0
        assert json.loads(capsys.readouterr().out)["capabilities"]["api"] == "nav_api"
    finally:
        t.join(2)
        srv.close()


# --- the nav-exec/2 describe (contracts/execution_v2.md "api_capabilities") ------------------------------------------

def test_execution_v2_describe_carries_the_api_capabilities_block_only_when_given():
    from test_execution_v2 import started, request
    plain, _ = started()
    _, replies = plain.receive(request("describe", {}), ("client", 1), 21)
    assert "api_capabilities" not in replies[0][1]["value"]                     # the /2 describe is otherwise unchanged
    block = nc.build_capabilities("r", INSTANCE, operator_port=9998, app_port=None, execution_mode=True)
    seen = [None, False]
    relay, _ = started(api_capabilities=lambda: dict(block, rc=seen[-1]))
    _, replies = relay.receive(request("describe", {}), ("client", 1), 21)
    value = replies[0][1]["value"]
    assert value["api_capabilities"] == dict(block, rc=False)
    assert value["capabilities"] == ["execution.feedback/2", "execution.arm_ack/2", "execution.command_fence/2",
                                     "execution.mode/1"]                        # the execution capability names stay
    value["api_capabilities"]["limits"]["max_linear"] = 9.0                     # a copy: the reply cannot change it
    seen.append(True)
    _, replies = relay.receive(request("describe", {}, rid="rpc2"), ("client", 1), 22)
    assert replies[0][1]["value"]["api_capabilities"]["limits"]["max_linear"] is None
    assert replies[0][1]["value"]["api_capabilities"]["rc"] is True


def test_execution_v2_rejects_a_non_callable_api_capabilities():
    from test_execution_v2 import started
    with pytest.raises(ValueError, match="api_capabilities"):
        started(api_capabilities=caps())


def _fake_dataflow(monkeypatch, events):
    import types
    sent = []

    class Node:
        def __iter__(self):
            return iter(events)

        def send_output(self, port, value):
            sent.append((port, json.loads(value)))
    monkeypatch.setitem(sys.modules, "dora", types.SimpleNamespace(Node=Node))
    monkeypatch.setitem(sys.modules, "numpy", types.SimpleNamespace(frombuffer=lambda data, dtype: data, uint8="u8"))
    monkeypatch.setitem(sys.modules, "pyarrow", types.SimpleNamespace(array=lambda data: data))
    return sent


def test_production_main_answers_capabilities_on_both_ports_with_one_instance(tmp_path, monkeypatch):
    from test_runtime_lifecycle import DatagramQueue
    p = tmp_path / "caps.json"
    p.write_text(json.dumps({"limits": LIMITS}))
    for k in ("NAV_EXECUTION_CONFIG", "NAV_SOURCE_CONFIG", "NAV_SOURCE_BINDING"):
        monkeypatch.delenv(k, raising=False)
    monkeypatch.setenv("NAV_CAPABILITIES_CONFIG", str(p))
    monkeypatch.setenv("NAV_ROBOT_ID", "hunter")
    monkeypatch.setenv("NAV_COMMAND_PORT", "12003")
    monkeypatch.setenv("NAV_API_PORT", "12004")
    sockets = {}

    def fake_socket(port):
        sockets[port] = DatagramQueue([cmd(cmd="capabilities", id="k%d" % port)])
        return sockets[port]
    monkeypatch.setattr(nc, "make_socket", fake_socket)
    sent = _fake_dataflow(monkeypatch, [dict(type="INPUT", id="tick", value=None)])
    nc.main()
    assert sent == []
    op, app = sockets[12003].sent[0]["capabilities"], sockets[12004].sent[0]["capabilities"]
    assert op == app and uuid.UUID(op["instance_id"]).version == 4
    assert op["ports"] == {"operator": 12003, "app": 12004} and op["limits"] == dict(LIMITS, reverse=True)
    assert op["robot"] == "hunter" and op["config_sha256"] == nc.config_sha256(op)


def test_production_main_refuses_to_start_on_a_bad_capabilities_config(tmp_path, monkeypatch):
    p = tmp_path / "caps.json"
    p.write_text(json.dumps({"limits": dict(LIMITS, max_reverse=0.5)}))
    for k in ("NAV_EXECUTION_CONFIG", "NAV_SOURCE_CONFIG", "NAV_SOURCE_BINDING"):
        monkeypatch.delenv(k, raising=False)
    monkeypatch.setenv("NAV_CAPABILITIES_CONFIG", str(p))
    monkeypatch.setattr(nc, "make_socket", lambda port: pytest.fail("bound a port before checking the config"))
    _fake_dataflow(monkeypatch, [])
    with pytest.raises(ValueError, match="max_reverse"):
        nc.main()


def test_production_main_execution_describe_carries_the_same_instance(tmp_path, monkeypatch):
    from test_runtime_lifecycle import install_bootstrap_main
    p = tmp_path / "caps.json"
    p.write_text(json.dumps({"limits": LIMITS}))
    monkeypatch.setenv("NAV_CAPABILITIES_CONFIG", str(p))
    monkeypatch.setenv("NAV_ROBOT_ID", "r")
    _, sockets = install_bootstrap_main(tmp_path, monkeypatch, [dict(type="INPUT", id="tick", value=None)])
    nc.main()
    block = sockets[12001].sent[0]["value"]["api_capabilities"]
    assert uuid.UUID(block["instance_id"]).version == 4 and block["rc"] is None
    assert block["ports"] == {"operator": 12002, "app": None} and block["limits"] == dict(LIMITS, reverse=True)
    assert set(block["commands"]) == {"status", "disarm", "estop", "capabilities", "initialpose"}
    assert block["commands"]["initialpose"]["ports"] == ["operator"]
