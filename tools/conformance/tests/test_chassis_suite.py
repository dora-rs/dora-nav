"""L1 orchestration without Dora: guard, leftovers, dataflow wiring, dora_util, the double / probe clients and
run_case's cleanup. Every subprocess, dora call, /sys and /proc read is faked; no UDP goes to the real probe port."""
import itertools
import json
import os
import queue
import signal
import socket
import subprocess
import sys
import threading
import time

import pytest
import yaml

from conflib import chassis_suite as cs
from conflib import dora_util
from conflib.report import EnvError

REPO = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", "..", ".."))
DOUBLE = os.path.join(REPO, "modules", "chassis", "tracer_dora_node", "double", "fake_tracer_base.py")


def tracer_block(path="/opt/x/tracer_dora_node", args="/w/chassis_test.json"):
    return {"id": "tracer", "path": path, "restart_policy": "on-failure", "restart_delay": 1.0,
            "max_restart_delay": 10.0, "args": args,
            "inputs": {"cmd_vel": "cmd_gate/cmd_vel", "arm": "navcmd/arm", "estop": "navcmd/estop",
                       "tick": "dora/timer/millis/20"},
            "outputs": ["odom", "state"]}


def make_case(port="vcan0", events=None, not_ready=None, path="/opt/x/tracer_dora_node"):
    double = {"program": DOUBLE, "args": ["--iface", "vcan0"], "bind": {"params": {"port": "vcan0"}},
              "requires": ["vcan0"],
              "events": {"base_silent": "base_silent", "rc_override": "rc_override", "base_fault": "base_fault"}
              if events is None else events,
              "not_ready": ["no_feedback", "low_battery"] if not_ready is None else not_ready}
    cfg = {"port": port, "cmd_timeout_s": 0.5, "max_v": 0.2, "max_w": 0.6, "stop_hold_s": 0.5}
    return cs.ChassisCase("tracer_mini", tracer_block(path), cfg, double, {"port": "can_usb"},
                          {"max_v": 0.2, "max_w": 0.6})


# --- guard ----------------------------------------------------------------------------------------------------------

def test_guard_refuses_the_real_link(monkeypatch):
    monkeypatch.setattr(cs, "_read_operstate", lambda iface: "unknown")
    with pytest.raises(EnvError, match="can_usb"):
        cs.guard(make_case(port="can_usb"))


def test_guard_needs_vcan0(monkeypatch):
    monkeypatch.setattr(cs, "_read_operstate", lambda iface: None)
    with pytest.raises(EnvError) as e:
        cs.guard(make_case())
    msg = str(e.value)
    assert "vcan0" in msg and "modprobe vcan" in msg and "type vcan" in msg and "set up vcan0" in msg


def test_guard_needs_vcan0_up(monkeypatch):
    monkeypatch.setattr(cs, "_read_operstate", lambda iface: "down")
    with pytest.raises(EnvError, match="down"):
        cs.guard(make_case())


@pytest.mark.parametrize("state", ["unknown", "up"])
def test_guard_ok(monkeypatch, state):
    seen = []
    monkeypatch.setattr(cs, "_read_operstate", lambda iface: seen.append(iface) or state)
    cs.guard(make_case())
    assert seen == ["vcan0"]


def test_read_operstate_missing_interface():
    assert cs._read_operstate("conf-no-such-if0") is None


# --- guard: every way the test run could reach the real link (final review F1) ----------------------------------------

def no_sys_read(monkeypatch):
    reads = []
    monkeypatch.setattr(cs, "_read_operstate", lambda iface: reads.append(iface) or "unknown")
    return reads


@pytest.mark.parametrize("args", [["--iface", "can_usb"], ["--iface=can_usb"], ["--port", "/dev/can_usb"]])
def test_guard_refuses_the_real_link_in_the_double_args(monkeypatch, args):
    reads = no_sys_read(monkeypatch)
    case = make_case()
    case.double["args"] = args
    with pytest.raises(EnvError) as e:
        cs.guard(case)
    msg = str(e.value)
    assert "can_usb" in msg and "double" in msg and "real link" in msg
    assert reads == []                                                    # refused before any /sys read


@pytest.mark.parametrize("where, value", [
    ("env", {"IFACE": "can_usb"}),
    ("env", {"CHASSIS_ARGS": "--port can_usb --rate 50"}),
    ("args", "--port=can_usb"),
    ("path", "/opt/can_usb/tracer_dora_node"),
])
def test_guard_refuses_the_real_link_anywhere_in_the_node_block(monkeypatch, where, value):
    reads = no_sys_read(monkeypatch)
    case = make_case()
    case.node_block[where] = value
    with pytest.raises(EnvError) as e:
        cs.guard(case)
    assert "can_usb" in str(e.value) and "node" in str(e.value) and reads == []


@pytest.mark.parametrize("where, value", [
    ("env", {"CHASSIS_CFG": "@GEN@/chassis.json"}),
    ("env", {"CHASSIS_CFG": "gen/chassis.json"}),
    ("env", {"CHASSIS_CFG": "../gen/chassis.json"}),
    ("env", {"CHASSIS_CFG": "/home/x/DORA_NAV/apps/tracer/gen/chassis.json"}),
    ("args", "gen/chassis.json"),
    ("args", "--config=@GEN@/chassis.json"),
])
def test_guard_refuses_a_generated_config_reference_in_the_node_block(monkeypatch, where, value):
    reads = no_sys_read(monkeypatch)
    case = make_case()
    case.node_block[where] = value
    with pytest.raises(EnvError) as e:
        cs.guard(case)
    assert "gen/" in str(e.value) and reads == []


def test_guard_refuses_a_generated_config_reference_in_the_double_args(monkeypatch):
    no_sys_read(monkeypatch)
    case = make_case()
    case.double["args"] = ["--iface", "vcan0", "--config", "../gen/chassis.json"]
    with pytest.raises(EnvError, match="gen/"):
        cs.guard(case)


def test_guard_refuses_the_reviewers_scratch_case(monkeypatch):
    """The final review's demonstration: double.args [--iface, can_usb] and node env CHASSIS_CFG @GEN@/chassis.json
    (gen/chassis.json next to the old dataflow cwd was L0's real-link config) passed the guard."""
    no_sys_read(monkeypatch)
    case = make_case()
    case.double["args"] = ["--iface", "can_usb"]
    case.node_block["env"] = {"CHASSIS_CFG": "@GEN@/chassis.json"}
    with pytest.raises(EnvError):
        cs.guard(case)
    case.double["args"] = ["--iface", "vcan0"]
    with pytest.raises(EnvError):
        cs.guard(case)


def test_guard_does_not_trip_on_longer_names(monkeypatch):
    reads = no_sys_read(monkeypatch)
    case = make_case()
    case.double["args"] = ["--iface", "vcan0", "--name", "can_usb0", "--other", "xcan_usb"]
    case.node_block["env"] = {"A": "/w/l1_gen/x.json", "B": "oxygen/x", "C": "can_usb.notes"}
    cs.guard(case)
    assert reads == ["vcan0"]


def test_guard_numeric_link_values_match_whole_words_only(monkeypatch):
    """A network link (e.g. a DDS domain) can be a number: the same value as a whole word is the real link, a digit
    inside another word or number is not."""
    no_sys_read(monkeypatch)
    case = make_case()
    case.real_link = {"dds_domain": 0}
    case.chassis_cfg["dds_domain"] = 77
    case.double["bind"] = {"params": {"dds_domain": 77}}
    case.node_block["env"] = {"X": "1.0", "Y": "garage_20261121", "Z": "dora/timer/millis/20"}
    cs.guard(case)
    case.node_block["env"] = {"ROS_DOMAIN_ID": "0"}
    with pytest.raises(EnvError, match="ROS_DOMAIN_ID|'0'"):
        cs.guard(case)
    case.node_block["env"] = {}
    case.double["args"] = ["--domain", "0"]
    with pytest.raises(EnvError, match="double"):
        cs.guard(case)


# --- pre-phase-2 P2: numeric node env values and args are compared too ------------------------------------------------

def numeric_link_case():
    """A network link with a numeric key (a DDS domain), bound to the double's 77."""
    case = make_case()
    case.real_link = {"port": "can_usb", "dds_domain": 0, "rate_hz": 1.5}
    case.chassis_cfg.update(dds_domain=77, rate_hz=2.5)
    case.double["bind"] = {"params": {"port": "vcan0", "dds_domain": 77, "rate_hz": 2.5}}
    return case


@pytest.mark.parametrize("where, value, word", [
    ("env", {"ROS_DOMAIN_ID": 0}, "0"),                  # the reviewer's probe: int 0 against a real dds_domain 0
    ("env", {"RATE": 1.5}, "1.5"),                       # a float
    ("env", {"DOMAINS": [77, 0]}, "0"),                  # inside a list
    ("args", 0, "0"),                                    # a number as the node's args
    ("args", [1.5], "1.5"),
])
def test_guard_refuses_a_numeric_real_link_value_in_the_node_env_or_args(monkeypatch, where, value, word):
    reads = no_sys_read(monkeypatch)
    case = numeric_link_case()
    case.node_block[where] = value
    with pytest.raises(EnvError) as e:
        cs.guard(case)
    msg = str(e.value)
    assert "node" in msg and "real link" in msg and repr(word) in msg and reads == []


@pytest.mark.parametrize("value", [
    {"ROS_DOMAIN_ID": 77},                               # the double's domain
    {"N": 10, "M": 2.5, "K": -1},                        # other numbers: 10 is not the word 0
    {"FLAG": True, "OFF": False},                        # booleans are never compared
])
def test_guard_accepts_other_numbers_and_booleans_in_the_node_env(monkeypatch, value):
    reads = no_sys_read(monkeypatch)
    case = numeric_link_case()
    case.node_block["env"] = value
    cs.guard(case)
    assert reads == ["vcan0"]


def test_guard_never_compares_a_boolean_env_value_even_with_a_string_link_value(monkeypatch):
    no_sys_read(monkeypatch)
    case = make_case()
    case.real_link = {"port": "can_usb", "flag": "True"}
    case.double["bind"] = {"params": {"port": "vcan0", "flag": "False"}}
    case.chassis_cfg["flag"] = "False"
    case.node_block["env"] = {"FLAG": True}
    cs.guard(case)
    case.node_block["env"] = {"FLAG": "True"}                # the same text as a string is the real link
    with pytest.raises(EnvError, match="node"):
        cs.guard(case)


# --- pre-phase-2 P3: a gen reference without a trailing slash ----------------------------------------------------

@pytest.mark.parametrize("value", ["../gen", "@GEN@", "/abs/apps/tracer/gen", "gen", "--config=gen", "a gen",
                                   "../gen --x", "../gen:/opt", "../gen,x"])
def test_guard_refuses_a_gen_directory_without_a_trailing_slash(monkeypatch, value):
    reads = no_sys_read(monkeypatch)
    case = make_case()
    case.node_block["env"] = {"CFG_DIR": value}
    with pytest.raises(EnvError, match="generated config"):
        cs.guard(case)
    case = make_case()
    case.node_block["args"] = value
    with pytest.raises(EnvError, match="generated config"):
        cs.guard(case)
    case = make_case()
    case.double["args"] = ["--iface", "vcan0", "--config", value]
    with pytest.raises(EnvError, match="generated config"):
        cs.guard(case)
    assert reads == []


@pytest.mark.parametrize("value", ["generic/", "generic", "/w/generated/x.json", "oxygen", "/w/l1_gen",
                                   "/w/l1_gen/x.json", "gen.json", "my-gen", "gen_x/y"])
def test_guard_accepts_words_that_only_contain_gen(monkeypatch, value):
    reads = no_sys_read(monkeypatch)
    case = make_case()
    case.node_block["env"] = {"CFG_DIR": value}
    case.double["args"] = ["--iface", "vcan0", "--name", value]
    cs.guard(case)
    assert reads == ["vcan0"]


def test_gen_ref_pattern():
    assert cs.GEN_REF.search("../gen") and cs.GEN_REF.search("gen/x") and not cs.GEN_REF.search("generic/")
    for s in ("../gen --x", "../gen:/opt", "../gen,x", "a gen"):
        assert cs.GEN_REF.search(s), s
    for s in ("gen.json", "my-gen", "gen_x/y", "l1_gen", "oxygen"):
        assert not cs.GEN_REF.search(s), s


# --- final fix wave 2, G4 (R42 b): the binding must override every key of the real link -------------------------------

@pytest.mark.parametrize("bind", [{"port": "vcan0"}, {}, {"iface": "vcan0"}])
def test_guard_refuses_a_real_link_key_the_binding_leaves(monkeypatch, bind):
    """A real-link key double.bind.params does not override keeps whatever the profile or the driver's default gives
    it in the test config: the run could reach the real link through it."""
    reads = no_sys_read(monkeypatch)
    case = make_case()
    case.real_link = {"port": "can_usb", "bitrate": 500000}
    case.double["bind"] = {"params": bind}
    with pytest.raises(EnvError) as e:
        cs.guard(case)
    msg = str(e.value)
    assert "bind.params" in msg and "bitrate" in msg and "real link" in msg and reads == []
    if "port" not in bind:
        assert "port" in msg


def test_guard_accepts_a_binding_of_every_real_link_key(monkeypatch):
    reads = no_sys_read(monkeypatch)
    case = make_case()
    case.real_link = {"port": "can_usb", "bitrate": 500000}
    case.double["bind"] = {"params": {"port": "vcan0", "bitrate": 1000000}}
    case.chassis_cfg["bitrate"] = 1000000
    cs.guard(case)
    assert reads == ["vcan0"]


def test_the_committed_tracer_kit_passes_guard(tmp_path, monkeypatch):
    reads = no_sys_read(monkeypatch)
    case = cs.case_from_profile(REPO, "tracer_mini", "garage_20261121", str(tmp_path / "w"))
    assert set(case.real_link) <= set(case.double["bind"]["params"])
    cs.guard(case)
    assert reads == ["vcan0"]


# --- dataflow ---------------------------------------------------------------------------------------------------------

def test_chassis_dataflow_wiring():
    case = make_case()
    before = json.dumps(case.node_block, sort_keys=True)
    flow = cs.chassis_dataflow(case, "/p/contract_probe.py", "/w/run1_probe.jsonl", 19995,
                               monitor_log="/w/run1_monitor.jsonl")
    assert json.dumps(case.node_block, sort_keys=True) == before          # the case is not modified
    nodes = {n["id"]: n for n in flow["nodes"]}
    assert list(nodes) == ["probe", "monitor", "tracer"]
    tr = nodes["tracer"]
    assert tr["path"] == "/opt/x/tracer_dora_node" and tr["args"] == "/w/chassis_test.json"
    assert tr["inputs"] == {"cmd_vel": "probe/cmd_vel", "arm": "probe/arm", "estop": "probe/estop",
                            "tick": "dora/timer/millis/20"}
    assert tr["outputs"] == ["odom", "state"]
    for k in ("restart_policy", "restart_delay", "max_restart_delay"):
        assert k not in tr                                                 # a restart would hide a crash (R4)
    pr = nodes["probe"]
    assert pr["path"] == "/p/contract_probe.py"
    assert pr["inputs"] == {"state": "tracer/state", "odom": "tracer/odom", "tick": "dora/timer/millis/20"}
    assert pr["outputs"] == ["cmd_vel", "arm", "estop"]
    assert pr["env"] == {"PROBE_CTL_PORT": "19995", "PROBE_LOG": "/w/run1_probe.jsonl"}
    mon = nodes["monitor"]                                                 # R21: outlives the probe (C8)
    assert mon["path"] == cs.MONITOR_PATH and os.path.isfile(mon["path"])
    assert mon["inputs"] == {"state": "tracer/state"} and "outputs" not in mon
    assert mon["env"] == {"MONITOR_LOG": "/w/run1_monitor.jsonl"}
    assert yaml.safe_load(yaml.safe_dump(flow)) == flow


def test_chassis_dataflow_without_odom():
    case = make_case()
    case.node_block["outputs"] = ["state"]
    pr = {n["id"]: n for n in cs.chassis_dataflow(case, "/p.py", "/l", 19995)["nodes"]}["probe"]
    assert pr["inputs"] == {"state": "tracer/state", "tick": "dora/timer/millis/20"}


def test_flow_name():
    assert cs.flow_name(make_case()) == "conf-tracer_mini-chassis"


# --- case from the profile ------------------------------------------------------------------------------------------

def test_case_from_profile_tracer(tmp_path, monkeypatch):
    monkeypatch.setenv("DORA_NAV", str(tmp_path / "dn"))
    work = tmp_path / "w"
    case = cs.case_from_profile(REPO, "tracer_mini", "garage_20261121", str(work))
    assert case.name == "tracer_mini"
    nb = case.node_block
    assert nb["id"] == "tracer"
    assert nb["path"] == os.path.join(str(tmp_path / "dn"), "build", "modules", "chassis", "tracer_dora_node",
                                      "tracer_dora_node")
    assert nb["args"] == os.path.join(str(work), "chassis_test.json")
    assert "restart_policy" not in nb and nb["inputs"]["tick"] == "dora/timer/millis/20"
    assert case.chassis_cfg["port"] == "vcan0" and case.chassis_cfg["cmd_timeout_s"] == 0.5
    assert case.chassis_cfg["max_v"] == 0.2 and case.chassis_cfg["max_w"] == 0.6
    assert case.real_link == {"port": "can_usb"}
    assert case.double["program"] == DOUBLE and case.double["requires"] == ["vcan0"]
    assert case.limits == {"max_v": 0.2, "max_w": 0.6}
    assert json.load(open(str(work / "chassis_test.json"))) == case.chassis_cfg
    assert not os.path.exists(os.path.join(REPO, "apps", "tracer", "gen", "chassis_test.json"))


def test_case_python_node_resolves_in_the_repo(tmp_path, monkeypatch):
    monkeypatch.setenv("DORA_NAV", str(tmp_path / "dn"))
    assert cs._resolve_node_path(REPO, "tracer", "../../modules/chassis/x/node.py") == \
        os.path.join(REPO, "modules", "chassis", "x", "node.py")
    assert cs._resolve_node_path(REPO, "tracer", "/abs/node") == "/abs/node"


def test_run_chassis_broken_profile_is_a_fail_not_a_crash(tmp_path, monkeypatch):
    called = []
    monkeypatch.setattr(cs, "run_case", lambda *a, **k: called.append(a))
    rs = cs.run_chassis(REPO, "no_such_robot", "garage_20261121", str(tmp_path))
    assert called == [] and len(rs) == 1 and rs[0].result == "FAIL" and rs[0].level == 1


# --- leftovers (R14) ---------------------------------------------------------------------------------------------------

def leftovers_env(monkeypatch, flows=None, procs=None):
    ports = []
    monkeypatch.setattr(dora_util, "running", lambda: dict(flows or {}))
    monkeypatch.setattr(cs, "_proc_cmdlines", lambda: dict(procs or {}))
    monkeypatch.setattr(dora_util, "ports_free", lambda tcp, udp: ports.append((tcp, udp)))
    return ports


def test_leftover_conf_dataflow_refused(monkeypatch):
    leftovers_env(monkeypatch, flows={"tracer-nav": "Running", "conf-tracer_mini-chassis": "Running"})
    with pytest.raises(EnvError, match="dora stop --name conf-tracer_mini-chassis"):
        cs.check_leftovers(make_case())


def test_leftover_double_process_refused(monkeypatch):
    leftovers_env(monkeypatch, flows={"tracer-nav": "Running"},
                  procs={4321: ["/usr/bin/python3", DOUBLE, "--iface", "vcan0"]})
    with pytest.raises(EnvError, match="kill 4321"):
        cs.check_leftovers(make_case())


def test_leftover_double_from_another_checkout_refused(monkeypatch):
    other = "/home/x/DORA_NAV/modules/chassis/tracer_dora_node/double/fake_tracer_base.py"
    leftovers_env(monkeypatch, procs={77: ["python3", other]})
    with pytest.raises(EnvError, match="kill 77"):
        cs.check_leftovers(make_case())


def test_leftover_ignores_self_and_editors(monkeypatch):
    ports = leftovers_env(monkeypatch, procs={os.getpid(): ["python3", DOUBLE], 55: ["vim", DOUBLE]})
    cs.check_leftovers(make_case())
    assert ports == [([], [cs.PROBE_PORT])]


def test_leftover_probe_port_taken(monkeypatch):
    monkeypatch.setattr(dora_util, "running", lambda: {})
    monkeypatch.setattr(cs, "_proc_cmdlines", lambda: {})
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    s.bind(("127.0.0.1", 0))
    try:
        with pytest.raises(EnvError, match=str(s.getsockname()[1])):
            cs.check_leftovers(make_case(), probe_port=s.getsockname()[1])
    finally:
        s.close()


def test_proc_cmdlines_reads_this_process():
    cmd = cs._proc_cmdlines()
    assert os.getpid() in cmd and any("python" in a for a in cmd[os.getpid()][:1])


# --- dora_util ----------------------------------------------------------------------------------------------------------

def cp(rc=0, out="", err=""):
    return subprocess.CompletedProcess([], rc, out, err)


def test_start_refuses_non_conf_names(monkeypatch):
    monkeypatch.setattr(dora_util, "running", lambda: {})
    monkeypatch.setattr(dora_util, "_dora", lambda *a, **k: pytest.fail("dora must not run"))
    with pytest.raises(EnvError, match="conf-"):
        dora_util.start("/w/x.yml", "tracer-nav", "/w")


def test_start_refuses_a_running_name(monkeypatch):
    monkeypatch.setattr(dora_util, "running", lambda: {"conf-a": "Running"})
    monkeypatch.setattr(dora_util, "_dora", lambda *a, **k: pytest.fail("dora must not run"))
    with pytest.raises(EnvError, match="already running"):
        dora_util.start("/w/x.yml", "conf-a", "/w")


def test_start_returns_the_uuid(monkeypatch):
    calls = []
    monkeypatch.setattr(dora_util, "running", lambda: {"tracer-nav": "Running"})
    monkeypatch.setattr(dora_util, "_dora", lambda args, cwd=None, timeout=30: calls.append((args, cwd)) or
                        cp(0, "dataflow started: 01a2137e-72d9-7266-ba87-347ab4935272\n"))
    assert dora_util.start("/w/x.yml", "conf-a", "/w") == "01a2137e-72d9-7266-ba87-347ab4935272"
    assert calls == [(["start", "/w/x.yml", "--name", "conf-a", "--detach"], "/w")]


def test_start_failure_is_env_error(monkeypatch):
    monkeypatch.setattr(dora_util, "running", lambda: {})
    monkeypatch.setattr(dora_util, "_dora", lambda *a, **k: cp(1, "", "error: node tracer: no such file"))
    with pytest.raises(EnvError, match="no such file"):
        dora_util.start("/w/x.yml", "conf-a", "/w")


LIST = "\n".join([
    json.dumps({"uuid": "u1", "name": "tracer-nav", "status": "Running", "nodes": 15}),
    json.dumps({"uuid": "u2", "name": "conf-old", "status": "Finished", "nodes": 2}),
    json.dumps({"uuid": "u3", "name": None, "status": "Running", "nodes": 1}),
    "warning: something"]) + "\n"


def test_running_parses_json_lines(monkeypatch):
    monkeypatch.setattr(dora_util, "_dora", lambda args, cwd=None, timeout=30: cp(0, LIST))
    assert dora_util.running() == {"tracer-nav": "Running", "u3": "Running"}


COORD_MSG = ("dora coordinator not reachable: start the car's stack (systemctl --user start dora-nav) or run "
             "`dora up` yourself")


def test_running_never_brings_dora_up(monkeypatch):               # R41: the coordinator is the car's dora-nav's
    calls = []
    monkeypatch.setattr(dora_util, "_dora", lambda args, cwd=None, timeout=30: calls.append(args) or
                        cp(1, "", "could not connect"))
    with pytest.raises(EnvError) as e:
        dora_util.running()
    assert str(e.value) == COORD_MSG
    assert calls == [["list", "-f", "json"]]


def test_running_unreachable_is_env_error(monkeypatch):
    monkeypatch.setattr(dora_util, "_dora", lambda args, cwd=None, timeout=30: cp(1, "", "could not connect"))
    with pytest.raises(EnvError, match="coordinator not reachable"):
        dora_util.running()


def test_no_dora_up_subprocess_ever(monkeypatch, tmp_path):
    """Every dora_util entry point against an unreachable coordinator: no subprocess is ever `dora up`."""
    argvs = []

    def fake_run(argv, **kw):
        argvs.append(list(argv))
        return cp(1, "", "could not connect")
    monkeypatch.setenv("DORA_BIN", "/fake/dora")
    monkeypatch.setattr(dora_util.subprocess, "run", fake_run)
    for call in (dora_util.running, lambda: dora_util.start("/w/x.yml", "conf-a", "/w"),
                 lambda: dora_util.stop("conf-a")):
        with pytest.raises(EnvError, match="coordinator not reachable"):
            call()
    assert argvs and all(a[0] == "/fake/dora" for a in argvs)
    assert [a for a in argvs if "up" in a[1:]] == []


def test_dora_missing_is_env_error(monkeypatch):
    monkeypatch.setenv("DORA_BIN", "/nonexistent/dora")
    with pytest.raises(EnvError, match="dora"):
        dora_util._dora(["list"])


def test_stop(monkeypatch):
    calls = []
    monkeypatch.setattr(dora_util, "_dora", lambda args, cwd=None, timeout=30: calls.append(args) or cp(0))
    dora_util.stop("conf-a", grace_s=2.5)
    assert calls == [["stop", "--name", "conf-a", "--grace-duration", "2500ms"]]


@pytest.mark.parametrize("name", ["tracer-nav", "go2-nav", "", None, "xconf-a", "CONF-a"])
def test_stop_refuses_non_conf_names(monkeypatch, name):                 # final review F7: as start
    monkeypatch.setattr(dora_util, "running", lambda: pytest.fail("dora must not run"))
    monkeypatch.setattr(dora_util, "_dora", lambda *a, **k: pytest.fail("dora must not run"))
    with pytest.raises(EnvError, match="conf-"):
        dora_util.stop(name)


def test_stop_of_a_stopped_flow_is_quiet_but_a_stuck_one_is_not(monkeypatch):
    monkeypatch.setattr(dora_util, "_dora", lambda *a, **k: cp(1, "", "no dataflow with name"))
    monkeypatch.setattr(dora_util, "running", lambda: {})
    dora_util.stop("conf-a")
    monkeypatch.setattr(dora_util, "running", lambda: {"conf-a": "Running"})
    with pytest.raises(EnvError, match="conf-a"):
        dora_util.stop("conf-a")


def test_log_dir():
    assert dora_util.log_dir("/w", "u1") == "/w/out/u1"


def test_ports_free_detects_a_bound_udp_port():
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    s.bind(("127.0.0.1", 0))
    port = s.getsockname()[1]
    try:
        with pytest.raises(EnvError, match="udp %d" % port):
            dora_util.ports_free([], [port])
    finally:
        s.close()


def test_ports_free_detects_a_listening_tcp_port_and_passes_free_ones():
    s = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    s.bind(("127.0.0.1", 0))
    s.listen(1)
    port = s.getsockname()[1]
    try:
        with pytest.raises(EnvError, match="tcp %d" % port):
            dora_util.ports_free([port], [])
    finally:
        s.close()
    u = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    u.bind(("127.0.0.1", 0))
    free = u.getsockname()[1]
    u.close()
    assert dora_util.ports_free([], [free]) is None


# --- the double client (a stand-in script, not the real double) -----------------------------------------------------

STANDIN = r'''
import json, sys, time
print(json.dumps({"kind": "ready", "t": time.monotonic()}), flush=True)
for line in sys.stdin:
    cmd = json.loads(line)
    if cmd.get("cmd") == "hang":
        time.sleep(30)
    print(json.dumps({"kind": "ack", "cmd": cmd.get("cmd"), "t": time.monotonic()}), flush=True)
    if cmd.get("cmd") == "quit":
        break
'''


def test_double_client_ready_ack_quit(tmp_path):
    prog = tmp_path / "standin.py"
    prog.write_text(STANDIN)
    d = cs.Double([sys.executable, str(prog)], str(tmp_path / "d.err"), str(tmp_path))
    try:
        t = d.wait_ready(10)
        ack = d.command({"cmd": "event", "name": "rc_override", "on": True})
        assert ack["kind"] == "ack" and ack["t"] >= t
        assert d.command({"cmd": "not_ready", "name": "low_battery", "on": False})["cmd"] == "not_ready"
        assert [e["kind"] for e in d.events()] == ["ready", "ack", "ack"]
    finally:
        d.close()
    assert d.proc.returncode == 0                                          # quit, not killed


def test_double_client_terminates_a_hung_double(tmp_path, monkeypatch):
    monkeypatch.setattr(cs, "DOUBLE_QUIT_WAIT_S", 0.3)
    prog = tmp_path / "standin.py"
    prog.write_text(STANDIN)
    d = cs.Double([sys.executable, str(prog)], str(tmp_path / "d.err"), str(tmp_path))
    d.wait_ready(10)
    with pytest.raises(EnvError, match="acknowledge"):
        d.command({"cmd": "hang"}, timeout=0.3)
    d.close()
    assert d.proc.returncode is not None and d.proc.returncode != 0


def test_double_client_early_exit(tmp_path):
    prog = tmp_path / "bad.py"
    prog.write_text("import sys\nprint('fake_tracer_base: cannot open CAN interface vcan0', file=sys.stderr)\n"
                    "sys.exit(2)\n")
    d = cs.Double([sys.executable, str(prog)], str(tmp_path / "d.err"), str(tmp_path))
    try:
        with pytest.raises(EnvError, match="cannot open CAN interface"):
            d.wait_ready(10)
    finally:
        d.close()


# A double's stdout reaches EOF a moment before its exit status can be read (a loaded host widens that window: CI, -n
# auto). The exit, not a ready or ack timeout, is what must be reported. These doubles hold the window open on purpose.
EXITS_AFTER_EOF = ("import os, sys, time\n{before}os.close(1)\n"
                   "print('fake_tracer_base: cannot open CAN interface vcan0', file=sys.stderr)\n"
                   "time.sleep(0.5)\nos._exit(2)\n")


def test_double_exit_after_stdout_eof_is_reported_as_the_exit_before_ready(tmp_path):
    prog = tmp_path / "bad.py"
    prog.write_text(EXITS_AFTER_EOF.format(before=""))
    d = cs.Double([sys.executable, str(prog)], str(tmp_path / "d.err"), str(tmp_path))
    try:
        with pytest.raises(EnvError, match=r"exited with code 2 .*cannot open CAN interface.* before it was ready"):
            d.wait_ready(10)
    finally:
        d.close()


def test_double_exit_after_stdout_eof_is_reported_as_the_exit_during_the_run(tmp_path):
    prog = tmp_path / "bad.py"
    prog.write_text(EXITS_AFTER_EOF.format(
        before="print('{\"t\": 0.0, \"kind\": \"ready\"}', flush=True)\nsys.stdin.readline()\n"))
    d = cs.Double([sys.executable, str(prog)], str(tmp_path / "d.err"), str(tmp_path))
    try:
        d.wait_ready(10)
        with pytest.raises(EnvError, match=r"exited with code 2 .*cannot open CAN interface.* during the run"):
            d.command({"cmd": "stop"}, timeout=10)
    finally:
        d.close()


# --- the probe client (an ephemeral port, never the real probe port) ---------------------------------------------------

def test_probe_client_request_and_timeout():
    srv = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    srv.bind(("127.0.0.1", 0))
    port = srv.getsockname()[1]

    def serve():
        for _ in range(2):
            data, addr = srv.recvfrom(4096)
            op = json.loads(data)
            srv.sendto(json.dumps({"ok": True, "id": op["id"] - 100}).encode(), addr)      # a stale reply first
            if op["op"] == "ping":
                srv.sendto(json.dumps({"ok": True, "id": op["id"], "t": 5.0, "t_ready": 4.0}).encode(), addr)
    th = threading.Thread(target=serve, daemon=True)
    th.start()
    c = cs.ProbeClient(port)
    try:
        assert c.wait_ready(5) == 4.0
        with pytest.raises(EnvError, match="did not answer"):
            c.request({"op": "arm", "value": True}, timeout=0.3)
    finally:
        c.close()
        srv.close()


def test_probe_client_not_up():
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    s.bind(("127.0.0.1", 0))
    port = s.getsockname()[1]
    s.close()
    c = cs.ProbeClient(port)
    try:
        with pytest.raises(EnvError, match="did not come up"):
            c.wait_ready(0.5, hint="/w/out/u")
    finally:
        c.close()


# --- run_case with everything faked ------------------------------------------------------------------------------------

class FakeProc:
    """subprocess.Popen stand-in for the double: acks every command on its stdout."""
    instances = []

    def __init__(self, argv, exit_code=None, ready=True, die_after=None, **kw):
        self.argv, self.code, self.cmds, self.die_after = argv, exit_code, [], die_after
        self.terminated = self.killed = False
        self.q = queue.Queue()
        if ready and exit_code is None:
            self.q.put(json.dumps({"kind": "ready", "t": CLOCK.now()}) + "\n")
        if exit_code is not None:
            self.q.put(None)
        self.stdin, self.stdout = self, iter(self.q.get, None)
        self.returncode = exit_code
        FakeProc.instances.append(self)

    def write(self, s):
        cmd = json.loads(s)
        self.cmds.append(cmd)
        if self.die_after is not None and len(self.cmds) > self.die_after:
            self.code = self.returncode = 1
            self.q.put(None)
            return
        self.q.put(json.dumps({"kind": "ack", "cmd": cmd.get("cmd"), "t": CLOCK.now()}) + "\n")
        if cmd.get("cmd") == "quit":
            self.code = self.returncode = 0
            self.q.put(None)

    def flush(self):
        pass

    def close(self):
        pass

    def poll(self):
        return self.code

    def wait(self, timeout=None):
        return self.code

    def terminate(self):
        self.terminated = True
        self.code = self.returncode = -15
        self.q.put(None)

    def kill(self):
        self.killed = True
        self.terminate()


class Clock:
    def __init__(self):
        self.t = 1000.0

    def now(self):
        return self.t

    def sleep(self, s):
        self.t += s


CLOCK = Clock()


class FakeProbe:
    instances = []

    def __init__(self, port):
        self.port, self.ops, self.closed = port, [], False
        FakeProbe.instances.append(self)

    def wait_ready(self, timeout=None, hint=""):
        return CLOCK.now()

    def request(self, op, timeout=None):
        self.ops.append(op)
        CLOCK.t += 0.02
        return {"ok": True, "t": CLOCK.now(), "t_last": CLOCK.now() - 0.02}

    def close(self):
        self.closed = True


@pytest.fixture
def faked(monkeypatch, tmp_path):
    """run_case with a fake double, probe, dora and clock. Returns the recorder."""
    FakeProc.instances.clear()
    FakeProbe.instances.clear()
    rec = {"start": [], "stop": [], "popen": {}}
    node = tmp_path / "tracer_dora_node"
    node.write_text("")
    monkeypatch.setattr(cs, "_read_operstate", lambda iface: "unknown")
    monkeypatch.setattr(cs, "_proc_cmdlines", lambda: {})
    monkeypatch.setattr(dora_util, "running", lambda: {"tracer-nav": "Running"})
    monkeypatch.setattr(dora_util, "ports_free", lambda tcp, udp: None)
    counter = itertools.count(1)
    rec["logs"] = {"probe_ready": True, "probe_state": True, "monitor_state": True}

    def start(yml, name, cwd):
        """Stands in for dora: the probe and the monitor write their logs as the real nodes would."""
        rec["start"].append((yml, name, cwd))
        env = {n["id"]: n.get("env", {}) for n in yaml.safe_load(open(yml))["nodes"]}
        state = {"t": CLOCK.now() + 0.01, "kind": "state", "msg": {"armed": False, "reason": "boot"}}
        with open(env["probe"]["PROBE_LOG"], "w") as f:
            if rec["logs"]["probe_ready"]:
                f.write(json.dumps({"t": CLOCK.now(), "kind": "ready"}) + "\n")
            if rec["logs"]["probe_state"]:
                f.write(json.dumps(state) + "\n")
        with open(env["monitor"]["MONITOR_LOG"], "w") as f:
            f.write(json.dumps({"t": CLOCK.now(), "kind": "start"}) + "\n")
            if rec["logs"]["monitor_state"]:
                f.write(json.dumps(state) + "\n")
        return "uuid-%d" % next(counter)
    monkeypatch.setattr(dora_util, "start", start)
    monkeypatch.setattr(dora_util, "stop", lambda name, grace_s=10: rec["stop"].append(name))
    monkeypatch.setattr(cs.subprocess, "Popen", lambda argv, **kw: FakeProc(argv, **rec["popen"]))
    monkeypatch.setattr(cs, "ProbeClient", FakeProbe)
    monkeypatch.setattr(cs, "_now", CLOCK.now)
    monkeypatch.setattr(cs, "_sleep", CLOCK.sleep)
    rec["case"] = make_case(path=str(node))
    rec["work"] = str(tmp_path / "w")
    return rec


def test_run_case_guard_refusal_starts_nothing(faked, monkeypatch):
    case = make_case(port="can_usb", path=faked["case"].node_block["path"])
    with pytest.raises(EnvError, match="can_usb"):
        cs.run_case(case, faked["work"])
    assert FakeProc.instances == [] and faked["start"] == []


def test_run_case_leftover_refusal_starts_nothing(faked, monkeypatch):
    monkeypatch.setattr(dora_util, "running", lambda: {"conf-x": "Running"})
    with pytest.raises(EnvError, match="dora stop --name conf-x"):
        cs.run_case(faked["case"], faked["work"])
    assert FakeProc.instances == [] and faked["start"] == []


def test_run_case_missing_driver_binary(faked):
    case = make_case(path="/nonexistent/tracer_dora_node")
    with pytest.raises(EnvError, match="/nonexistent/tracer_dora_node"):
        cs.run_case(case, faked["work"])
    assert FakeProc.instances == []


def test_run_case_double_fails_to_start(faked):
    faked["popen"] = {"exit_code": 2}
    with pytest.raises(EnvError, match="double"):
        cs.run_case(faked["case"], faked["work"])
    assert faked["start"] == []                                            # no dataflow, no C results
    assert len(FakeProc.instances) == 1


def test_run_case_exception_mid_run_cleans_up(faked, monkeypatch):
    def boom(self, value):
        raise RuntimeError("boom in the e-stop step")
    monkeypatch.setattr(cs.Session, "estop", boom)
    with pytest.raises(RuntimeError, match="boom"):
        cs.run_case(faked["case"], faked["work"])
    assert faked["stop"] == ["conf-tracer_mini-chassis"]
    p = FakeProc.instances[0]
    assert {"cmd": "quit"} in p.cmds or p.terminated
    assert p.poll() is not None
    assert FakeProbe.instances[0].closed
    assert os.path.isfile(os.path.join(faked["work"], cs.L1_DIR, "run1_double.jsonl"))


def test_run_case_keyboard_interrupt_cleans_up(faked, monkeypatch):
    def ctrl_c(self, *a):
        raise KeyboardInterrupt
    monkeypatch.setattr(cs.Session, "stream_off", ctrl_c)
    with pytest.raises(KeyboardInterrupt):
        cs.run_case(faked["case"], faked["work"])
    assert faked["stop"] == ["conf-tracer_mini-chassis"] and FakeProc.instances[0].poll() is not None


def test_run_case_double_dies_mid_run_is_env_error(faked):
    faked["popen"] = {"die_after": 3}
    with pytest.raises(EnvError, match="double"):
        cs.run_case(faked["case"], faked["work"])
    assert faked["stop"] == ["conf-tracer_mini-chassis"]


def test_run_case_full_flow_ids(faked):
    rs = cs.run_case(faked["case"], faked["work"])
    ids = [r.id for r in rs]
    groups = {i.split(".")[0] for i in ids}
    assert groups == {"C%d" % n for n in range(1, 12)}
    for ev in ("base_silent", "rc_override", "base_fault"):
        assert "C7." + ev in ids and "C11.after_" + ev in ids
    assert "C10.no_feedback" in ids and "C10.low_battery" in ids and "C9.stop_zero" in ids
    assert all(r.level == 1 for r in rs)
    d = {r.id: r for r in rs}
    assert d["C1.boot_disarmed"].result == "PASS"                     # one disarmed state, nothing moved
    for k in ("C3.cmd_match", "C4.timeout_zero", "C8.upstream_lost", "C9.stop_zero"):
        assert d[k].result == "FAIL", k                                # the fake base never moves
    names = [n for _, n, _ in faked["start"]]
    assert names == ["conf-tracer_mini-chassis"] * 2                     # run 1 and run 2
    assert faked["stop"].count("conf-tracer_mini-chassis") >= 2
    assert len(FakeProc.instances) == 2 and all(p.poll() is not None for p in FakeProc.instances)
    for n in (1, 2):
        for f in ("run%d_double.jsonl" % n, "double_run%d.err" % n, "conf_chassis_run%d.yml" % n,
                  "run%d_probe.jsonl" % n, "run%d_monitor.jsonl" % n):
            assert os.path.isfile(os.path.join(faked["work"], cs.L1_DIR, f)), f
    flow = yaml.safe_load(open(os.path.join(faked["work"], cs.L1_DIR, "conf_chassis_run1.yml")))
    tr = {n["id"]: n for n in flow["nodes"]}["tracer"]
    assert tr["args"] == os.path.join(faked["work"], "chassis_test.json")
    assert json.load(open(tr["args"]))["port"] == "vcan0"
    double_cmds = FakeProc.instances[0].cmds
    assert {"cmd": "event", "name": "rc_override", "on": True} in double_cmds
    assert {"cmd": "not_ready", "name": "low_battery", "on": True} in double_cmds
    ops = [o["op"] for o in FakeProbe.instances[0].ops]
    assert ops[-1] == "exit" and "estop" in ops and "stream_off" in ops
    streams = [(o["v"], o["w"]) for o in FakeProbe.instances[0].ops if o["op"] == "stream"]
    assert streams[:3] == [(0.1, 0.2), (1.0, 2.0), (-1.0, -2.0)]          # C3: match, over the cap, negative (G2)
    allops = FakeProbe.instances[0].ops
    i_neg = next(i for i, o in enumerate(allops) if o["op"] == "stream" and o["v"] < 0)
    assert allops[i_neg + 1]["op"] == "stream_off"                         # then C4
    assert "C3.cmd_capped_neg" in ids


def test_run_case_skips_events_the_double_cannot_raise(faked):
    case = make_case(events={"base_silent": "base_silent"}, path=faked["case"].node_block["path"])
    d = {r.id: r for r in cs.run_case(case, faked["work"])}
    assert d["C7.rc_override"].result == "SKIP" and d["C7.base_fault"].result == "SKIP"
    assert "C7.base_silent" in d


def test_run_case_event_subset(faked):                                   # M3: unexercised events are SKIP
    rs = cs.run_case(faked["case"], faked["work"], events=["base_silent"])
    c7 = {r.id: r for r in rs if r.id.startswith("C7.")}
    assert sorted(c7) == ["C7.base_fault", "C7.base_silent", "C7.rc_override"]
    assert c7["C7.base_silent"].result != "SKIP"
    for k in ("C7.base_fault", "C7.rc_override"):
        assert c7[k].result == "SKIP" and "not exercised" in c7[k].evidence
    assert [FakeProc.instances[0].cmds.count({"cmd": "event", "name": n, "on": True})
            for n in ("base_silent", "rc_override", "base_fault")] == [1, 0, 0]


def test_run_case_probe_log_without_ready_is_env_error(faked):          # M5
    faked["logs"]["probe_ready"] = False
    with pytest.raises(EnvError, match="ready"):
        cs.run_case(faked["case"], faked["work"])
    assert faked["stop"] == ["conf-tracer_mini-chassis"] and FakeProc.instances[0].poll() is not None


def test_run_case_monitor_without_states_is_env_error(faked):           # M5: the monitor is mis-wired
    faked["logs"]["monitor_state"] = False
    with pytest.raises(EnvError, match="monitor") as e:
        cs.run_case(faked["case"], faked["work"])
    assert os.path.join(faked["work"], cs.L1_DIR, "out", "uuid-1") in str(e.value)     # F5: the run's own log dir


# --- final review F5: an EnvError after the dataflow started names the chassis node's log ----------------------------

def _names_the_node_log(msg, work, uuid="uuid-1"):
    log = os.path.join(work, cs.L1_DIR, "out", uuid, "log_tracer.jsonl")
    return log in msg and "chassis node may have exited" in msg


def test_run_case_probe_not_up_names_the_chassis_node_log(faked, monkeypatch):
    def not_up(self, timeout=None, hint=""):
        raise EnvError("the probe node did not come up within 30 s")
    monkeypatch.setattr(FakeProbe, "wait_ready", not_up)
    with pytest.raises(EnvError) as e:
        cs.run_case(faked["case"], faked["work"])
    msg = str(e.value)
    assert msg.startswith("the probe node did not come up") and _names_the_node_log(msg, faked["work"]), msg
    assert faked["stop"] == ["conf-tracer_mini-chassis"] and FakeProc.instances[0].poll() is not None


def test_run_case_probe_stops_answering_names_the_chassis_node_log(faked, monkeypatch):
    real = FakeProbe.request

    def request(self, op, timeout=None):
        if op.get("op") == "estop":
            raise EnvError("the probe did not answer estop within 2 s")
        return real(self, op, timeout)
    monkeypatch.setattr(FakeProbe, "request", request)
    with pytest.raises(EnvError) as e:
        cs.run_case(faked["case"], faked["work"])
    msg = str(e.value)
    assert msg.startswith("the probe did not answer estop") and _names_the_node_log(msg, faked["work"]), msg
    assert faked["stop"] == ["conf-tracer_mini-chassis"]


def test_run_case_double_dying_mid_run_names_the_chassis_node_log(faked):
    """The double exiting can be the driver's doing (bad frames): the message points at the node's log too."""
    faked["popen"] = {"die_after": 3}
    with pytest.raises(EnvError) as e:
        cs.run_case(faked["case"], faked["work"])
    msg = str(e.value)
    assert "the double exited" in msg and _names_the_node_log(msg, faked["work"]), msg


# --- pre-phase-2 P6: every exit 2 after the dataflow started names the chassis node's log ----------------------------

def test_run_case_cleanup_error_names_the_chassis_node_log(faked, monkeypatch):
    def stop(name, grace_s=10):
        raise EnvError("dora stop --name %s: still running after 10 s" % name)
    monkeypatch.setattr(dora_util, "stop", stop)
    with pytest.raises(EnvError) as e:
        cs.run_case(faked["case"], faked["work"])
    msg = str(e.value)
    assert msg.startswith("cleanup after run 1: dora stop") and _names_the_node_log(msg, faked["work"]), msg


def test_run_case_probe_log_without_ready_names_the_chassis_node_log(faked):
    faked["logs"]["probe_ready"] = False
    with pytest.raises(EnvError) as e:
        cs.run_case(faked["case"], faked["work"])
    msg = str(e.value)
    assert "no ready record" in msg and _names_the_node_log(msg, faked["work"]), msg


def test_run_case_monitor_miswired_names_the_chassis_node_log(faked):
    faked["logs"]["monitor_state"] = False
    with pytest.raises(EnvError) as e:
        cs.run_case(faked["case"], faked["work"])
    msg = str(e.value)
    assert "state monitor logged no state" in msg and _names_the_node_log(msg, faked["work"]), msg
    assert os.path.join(faked["work"], cs.L1_DIR, "run1_monitor.jsonl") in msg


def test_run_case_env_errors_before_the_dataflow_name_no_node_log(faked):
    faked["popen"] = {"exit_code": 2}
    with pytest.raises(EnvError) as e:
        cs.run_case(faked["case"], faked["work"])
    assert "log_tracer.jsonl" not in str(e.value) and faked["start"] == []


def test_run_case_no_state_anywhere_is_the_drivers_fail(faked):
    faked["logs"]["probe_state"] = faked["logs"]["monitor_state"] = False
    d = {r.id: r for r in cs.run_case(faked["case"], faked["work"])}
    assert d["C1.boot_disarmed"].result == "FAIL" and d["C2.state_rate"].result == "FAIL"


def test_run_case_chassis_without_state_output_fails_without_running(faked):
    case = make_case(path=faked["case"].node_block["path"])
    case.node_block["outputs"] = ["odom"]
    rs = cs.run_case(case, faked["work"])
    assert [(r.id, r.result) for r in rs] == [("chassis.case", "FAIL")] and "state" in rs[0].evidence
    assert FakeProc.instances == [] and faked["start"] == []


def test_run_case_unknown_event_refused(faked):
    with pytest.raises(EnvError, match="nope"):
        cs.run_case(faked["case"], faked["work"], events=["nope"])


def test_run_case_no_not_ready_is_skip(faked):
    case = make_case(not_ready=[], path=faked["case"].node_block["path"])
    d = {r.id: r for r in cs.run_case(case, faked["work"])}
    assert d["C10.not_ready"].result == "SKIP"


# --- F1 (b): the dataflow and the double run in <work>/l1, where no generated (real-link) gen/ sits -------------------

def test_run_case_runs_in_its_own_l1_dir(faked):
    work = faked["work"]
    os.makedirs(os.path.join(work, "gen"))                              # L0's configs-only render (port can_usb)
    with open(os.path.join(work, "gen", "chassis.json"), "w") as f:
        json.dump({"port": "can_usb"}, f)
    cs.run_case(faked["case"], work)
    l1 = os.path.join(work, cs.L1_DIR)
    assert [(os.path.dirname(y), cwd) for y, _, cwd in faked["start"]] == [(l1, l1)] * 2
    for n in (1, 2):
        for f in ("run%d_double.jsonl" % n, "double_run%d.err" % n, "conf_chassis_run%d.yml" % n,
                  "run%d_probe.jsonl" % n, "run%d_monitor.jsonl" % n):
            assert os.path.isfile(os.path.join(l1, f)), f
    assert not os.path.exists(os.path.join(l1, "gen"))
    assert os.path.isfile(os.path.join(work, "chassis_test.json"))        # the test config stays in <work>


def test_run_case_double_runs_in_the_l1_dir(faked, monkeypatch):
    cwds = []
    monkeypatch.setattr(cs.subprocess, "Popen", lambda argv, **kw: cwds.append(kw.get("cwd")) or FakeProc(argv))
    cs.run_case(faked["case"], faked["work"])
    assert cwds == [os.path.join(faked["work"], cs.L1_DIR)] * 2


def test_run_case_refuses_a_gen_dir_in_the_l1_dir(faked):
    os.makedirs(os.path.join(faked["work"], cs.L1_DIR, "gen"))           # e.g. check --level 0 --work <work>/l1
    with pytest.raises(EnvError, match="gen"):
        cs.run_case(faked["case"], faked["work"])
    assert FakeProc.instances == [] and faked["start"] == []


def test_run_case_guard_sees_the_final_node_block(faked):
    case = make_case(path=faked["case"].node_block["path"])
    case.node_block["env"] = {"CHASSIS_CFG": "@GEN@/chassis.json"}
    with pytest.raises(EnvError, match="gen/"):
        cs.run_case(case, faked["work"])
    assert FakeProc.instances == [] and faked["start"] == []


# --- pre-phase-2 P5 (a): a stop signal arriving during _run's cleanup cannot cut it short -----------------------------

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


def _deferring(h):
    """h is a stop_signals.deferred recorder: the stop signals are being deferred."""
    from conflib import stop_signals
    return getattr(h, "__func__", None) is stop_signals.deferred._record


def _kill_self(sig):
    """A real signal to this process; the Python handler runs between bytecodes, before this returns."""
    os.kill(os.getpid(), sig)
    for _ in range(20):
        time.sleep(0.005)


def test_run_case_a_signal_during_the_cleanup_does_not_cut_it_short(faked, monkeypatch, stop_handlers):
    """The reviewer's probe_signal.py on the real _run: a SIGTERM (a tool timeout) arriving while run 1's finally is in
    dora stop. The finally defers the stop signals: the cleanup runs to its end (dora stop, probe, double, logs), then
    the signal reaches the stop handler and the run stops (no run 2)."""
    seen = []

    def stop(name, grace_s=10):
        seen.append(signal.getsignal(signal.SIGTERM))
        if len(seen) == 1:
            _kill_self(signal.SIGTERM)
        faked["stop"].append(name)
    monkeypatch.setattr(dora_util, "stop", stop)
    with pytest.raises(KeyboardInterrupt):
        cs.run_case(faked["case"], faked["work"])
    h = stop_handlers["handler"]
    assert len(seen) == 1 and _deferring(seen[0])           # run 1 cleanup only
    assert stop_handlers["hits"] == [signal.SIGTERM] and faked["stop"] == ["conf-tracer_mini-chassis"]
    assert len(FakeProc.instances) == 1 and FakeProc.instances[0].poll() is not None
    assert all(p.closed for p in FakeProbe.instances)
    assert os.path.isfile(os.path.join(faked["work"], cs.L1_DIR, "run1_double.jsonl"))
    assert {s: signal.getsignal(s) for s in STOP_SIGNALS} == {s: h for s in STOP_SIGNALS}     # restored


def test_run_case_a_signal_mid_run_still_interrupts_and_cleans_up(faked, monkeypatch, stop_handlers):
    seen = []

    def estop(self, value):
        _kill_self(signal.SIGTERM)
        seen.append("not interrupted")
    monkeypatch.setattr(cs.Session, "estop", estop)
    monkeypatch.setattr(dora_util, "stop", lambda name, grace_s=10: seen.append(signal.getsignal(signal.SIGTERM)))
    with pytest.raises(KeyboardInterrupt):
        cs.run_case(faked["case"], faked["work"])
    assert len(seen) == 1 and _deferring(seen[0]) and stop_handlers["hits"] == [signal.SIGTERM]
    assert FakeProc.instances[0].poll() is not None and FakeProbe.instances[0].closed
    h = stop_handlers["handler"]
    assert {s: signal.getsignal(s) for s in STOP_SIGNALS} == {s: h for s in STOP_SIGNALS}


def test_run_case_cleanup_error_still_restores_the_handlers(faked, monkeypatch, stop_handlers):
    def stop(name, grace_s=10):
        raise EnvError("dora stop %s: stuck" % name)
    monkeypatch.setattr(dora_util, "stop", stop)
    with pytest.raises(EnvError, match="cleanup after run 1"):
        cs.run_case(faked["case"], faked["work"])
    h = stop_handlers["handler"]
    assert {s: signal.getsignal(s) for s in STOP_SIGNALS} == {s: h for s in STOP_SIGNALS}


# --- Task 9: Ackermann probe ---------------------------------------------------------------------------------------

class StreamLog:
    """The Session interface timeline_run1 uses, recording every stream()."""
    def __init__(self):
        self.t, self.streams, self.timed = 0.0, [], []

    def now(self):
        return self.t

    def wait(self, s):
        self.t += s

    def _tick(self):
        self.t += 0.001
        return self.t

    arm = estop = estop_raw = event = not_ready = exit_probe = lambda self, *a: self._tick()   # noqa: E731

    def stream(self, v, w):
        self.streams.append((v, w))
        self.timed.append((self.t, v, w))
        return self._tick()

    def stream_off(self):
        self.timed.append((self.t, None, None))
        return self._tick()


ACK_KIN = {"type": "ackermann", "max_linear": 0.3, "max_angular": 0.5, "max_reverse": 0.2, "wheelbase": 0.6,
           "max_steering_angle": 0.30628, "min_turning_radius": 1.9}


def test_ackermann_probe_values():
    case = make_case()
    case = cs.dataclasses.replace(case, kinematics=ACK_KIN, limits={"max_v": 0.3, "max_w": 0.5})
    case.chassis_cfg.update(max_v=0.3, max_w=0.5)
    s = StreamLog()
    m = cs.timeline_run1(s, case, [], 0.0, 0.0)
    assert s.streams[0] == pytest.approx((0.1, 0.1 / 3.8))
    assert s.streams[1] == pytest.approx((1.0, 2 / 1.9)) and s.streams[2] == pytest.approx((-1.0, -2 / 1.9))
    assert s.streams[3] == (0.0, 0.2)
    assert s.streams[4] == pytest.approx((0.1, 0.1 / 3.8)) and s.streams[5] == (cs.MOVE_V, cs.MOVE_W)
    assert [x[1] for x in s.timed if x[1] is None] == [None]
    i = [x[1] for x in s.timed].index(None)
    assert s.timed[i - 1][1:] == pytest.approx((0.1, 0.1 / 3.8))           # moving right before stream_off
    assert s.timed[i][0] - s.timed[i - 1][0] == pytest.approx(cs.CMD_WINDOW_S, abs=0.01)
    assert m["cmd"]["t_cap_end"] <= m["cmd"]["t_neg"] and m["cmd"]["t_tip_end"] - m["cmd"]["t_tip"] == pytest.approx(1.0, abs=0.01)


def test_tracer_probe_values_unchanged():
    s = StreamLog()
    m = cs.timeline_run1(s, make_case(), [], 0.0, 0.0)
    assert s.streams[:3] == [(0.1, 0.2), (1.0, 2.0), (-1.0, -2.0)]
    assert s.streams[3] == (cs.MOVE_V, cs.MOVE_W)                  # no tip stream: C4's stream follows C3
    assert "t_tip" not in m["cmd"]


def test_case_from_profile_carries_kinematics(tmp_path, monkeypatch):
    monkeypatch.setenv("DORA_NAV", str(tmp_path / "dn"))
    case = cs.case_from_profile(REPO, "tracer_mini", "garage_20261121", str(tmp_path / "w"))
    assert case.kinematics["type"] == "differential" and case.kinematics["wheelbase"] is None
    assert case.kinematics["max_reverse"] == 0.0


def test_ackermann_c4_passes_for_a_correct_driver():
    """A driver that follows the stream (v = 0 stops it) and stops within the timeout after stream_off: C4 PASS."""
    from conflib import chassis_checks as cc
    case = cs.dataclasses.replace(make_case(), kinematics=ACK_KIN, limits={"max_v": 0.3, "max_w": 0.5})
    case.chassis_cfg.update(max_v=0.3, max_w=0.5)
    s = StreamLog()
    m = cs.timeline_run1(s, case, [], 0.0, 0.0)
    t_off = next(t for t, v, _ in s.timed if v is None)
    ev = []
    for i in range(int(t_off / 0.02) + 30):
        t = i * 0.02
        cur = [x for x in s.timed if x[0] <= t][-1]
        v = 0.0 if cur[1] is None or cur[1] == 0.0 or t > t_off + 0.2 else min(cur[1], 0.3)
        ev.append({"t": t, "kind": "motion", "v": v, "w": 0.0})
    m["timeout"] = {"t_last": t_off, "t_end": t_off + 0.5 + 0.04 + 0.1 + 1.0}
    r = cc.judge_timeout(m["timeout"], ev, case.chassis_cfg)
    assert r.result == "PASS", r.evidence


def test_case_from_profile_without_a_lidar_entry(tmp_path):
    """A profile whose sensors table has no `lidar` (a 2D-lidar robot of a package) still gets its chassis case: the
    chassis suite needs no lidar driver (nav modules P1b, Task 8)."""
    sys.path.insert(0, os.path.join(os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))),
                                    "profile", "tests"))
    from test_sensors_pipeline import FRONT, make_pkg
    layout = make_pkg(tmp_path / "pk", {"lidar2d": FRONT}, {"localization": "test_loc"})
    case = cs.case_from_profile(layout, "twod_bot", "garage_20261121", str(tmp_path / "w"))
    assert case.node_block["id"] and os.path.isfile(str(tmp_path / "w" / "chassis_test.json"))
