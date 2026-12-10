"""L1 chassis contract (docs/CHASSIS_CONTRACT.md): the chassis node under test, black box, in a dataflow
conf-<robot>-chassis with the probe node (nodes/contract_probe.py: sends cmd_vel / arm / estop, logs state) and the
state monitor (nodes/state_monitor.py: logs state only and outlives the probe, for C8), talking to the hardware double
(the driver description's double:, e.g. the fake Tracer base on vcan0) that runs outside the dataflow.

run_case makes three runs, each with a fresh double and dataflow: run 1 covers C1-C8, C10, C11 (and C2.odom_format
when the node outputs odom); run 2 covers C9 (dora stop); run 3 covers C1.restart_disarmed: the node keeps the
driver description's restart policy, is killed (SIGKILL) while armed and moving, and must come back disarmed. Only run
3 keeps a restart policy (elsewhere a restart would hide a crash under test); without one in the driver description
run 3 is not made and C1.restart_disarmed is a SKIP. The timeline only sends, waits and records marks; chassis_checks judges afterwards from the double's events
and the probe's and monitor's logs, so the judgement is pure. The test config is <work>/chassis_test.json (the node's
args). The dataflow and the double run in <work>/l1 (their cwd), so no generated config sits next to them (L0 renders
the real one, port can_usb, into <work>/gen); the raw logs stay there: run<N>_double.jsonl, run<N>_probe.jsonl,
run<N>_monitor.jsonl, run<N>_marks.json, double_run<N>.err, conf_chassis_run<N>.yml, out/<uuid>/ (dora's node logs).

Refusals (EnvError, exit 2, no C results): the run could reach the robot's real link (guard: the test config, the
double's command line or the node block carries a real-link value, or names a generated config), <work>/l1/gen
exists, a required interface (vcan0) is missing or down, a conf-* dataflow or a double process is left over, the
probe port is taken, the driver binary is missing, the double exits or stops answering, the probe does not come up or
stops answering, the probe's log has no ready record, the monitor logged no state although the probe did
(mis-wired). Exit 2 is no verdict, but not always free of the driver: once the dataflow has started, every EnvError
names the chassis node's log <work>/l1/out/<uuid>/log_<node>.jsonl, since a double that exits or a probe that stops
answering can come from a chassis node that crashed or sent bad frames (final review F5)."""
import dataclasses
import json
import os
import re
import shutil
import signal
import socket
import subprocess
import sys
import threading
import time
from dataclasses import dataclass, field

import yaml

from conflib import dora_util, stop_signals
from conflib.chassis_checks import (EVENT_DEADLINE, REARM_WITHIN_S, REFUSE_WITHIN_S, UPSTREAM_DEADLINE_S,
                                    judge_run1, judge_run2, judge_run3, steer_to_w, timeout_deadline)
from conflib.kit import EVENTS, KitError, load_double
from conflib.report import CheckResult, EnvError

HERE = os.path.dirname(os.path.abspath(__file__))
PROBE_PATH = os.path.join(os.path.dirname(HERE), "nodes", "contract_probe.py")
MONITOR_PATH = os.path.join(os.path.dirname(HERE), "nodes", "state_monitor.py")
PROBE_PORT = 19995
VCAN_SETUP = ("sudo modprobe vcan", "sudo ip link add dev vcan0 type vcan", "sudo ip link set up vcan0")
RESTART_KEYS = ("restart_policy", "restart_delay", "max_restart_delay")
CONTRACT_INPUTS = ("cmd_vel", "arm", "estop")
L1_DIR = "l1"                      # <work>/l1: the dataflow's and the double's cwd, never with a gen/ in it
# a generated-config reference (render_dataflow GEN_DIR): @GEN@, or gen as a whole path segment (gen/..., ../gen,
# /x/apps/tracer/gen, "../gen --x", ../gen:/opt, ../gen,x), not a word that only contains it (generic/, oxygen,
# l1_gen, gen.json, my-gen)
GEN_REF = re.compile(r"@GEN@|(?<![A-Za-z0-9_.-])gen(?![A-Za-z0-9_.-])")

# waits (s); the judgement windows are in chassis_checks
DOUBLE_READY_TIMEOUT_S = 5.0
DOUBLE_ACK_TIMEOUT_S = 2.0
DOUBLE_QUIT_WAIT_S = 2.0
DOUBLE_EXIT_GRACE_S = 2.0          # its stdout at EOF: how long its exit status may take to arrive
PROBE_READY_TIMEOUT_S = 30.0       # python node start-up on a loaded Orin
PROBE_REPLY_TIMEOUT_S = 2.0
BOOT_WAIT_S = 2.0                  # C1: after the probe is ready
NOT_READY_WAIT_S = 1.2             # C10: not-ready raised -> arm (Tracer: base silent after 1.0 s)
NOT_READY_SETTLE_S = 0.6           # C10: not-ready cleared -> the base reports ready again (0x211 at 5 Hz)
CMD_WINDOW_S = 1.0                 # C3: each command level
RESUME_S = 0.5                     # C4: commands again after the timeout
DISARM_WAIT_S = 1.0                # C5: commands keep coming after arm:false
MOVE_S = 0.5                       # armed and moving before a stop trigger (>= PRE_MOVE_S)
ESTOP_WAIT_S = 1.0                 # C6: e-stop -> arm (after a 0.5 s stop hold) -> release -> arm
EVENT_OFF_WAIT_S = 2.5             # C7: event cleared -> next arm (the brief's 1.5 s + 1 s check, all checked)
UPSTREAM_WAIT_S = UPSTREAM_DEADLINE_S + 1.0   # C8: watch a second past the deadline
RUN2_SETTLE_S = 1.0                # C9: probe ready -> arm
C9_STREAM_S = 1.0
POST_STOP_S = 1.0                  # C9: dora stop returned -> stop listening
MALFORMED_ESTOP = ("empty", "not_json", "no_key", "not_bool")   # C6.estop_malformed_<name> (contract_probe payloads)
MALFORMED_WAIT_S = 0.6             # C6: malformed estop -> valid release
MALFORMED_SETTLE_S = 0.2           # C6: release -> the next arm
RESTART_UP_S = 6.0                 # C1.restart_disarmed: killed -> restart_delay + this for the node to come back
RESTART_REARM_S = 1.0              # C1.restart_disarmed: the explicit arm after the restart -> end

CMD_V, CMD_W = 0.1, 0.2            # C1 / C10 / C3 command (streamed from the start, disarmed or not)
MOVE_V, MOVE_W = 0.1, 0.0          # C4 onwards

# monkeypatched by the unit tests
_now = time.monotonic
_sleep = time.sleep


@dataclass
class ChassisCase:
    name: str                      # dataflow conf-<name>-chassis
    node_block: dict               # dataflow node: id (= chassis.node_id), absolute path, args, inputs, outputs
    chassis_cfg: dict              # the chassis node's config, already bound to the double
    double: dict                   # load_double() with an absolute program
    real_link: dict                # the profile's chassis.params: values the test config must never carry
    limits: dict = field(default_factory=dict)   # max_v / max_w from the profile's kinematics (C3 fallback)
    kinematics: dict = field(default_factory=dict)   # the profile's kinematics: type, wheelbase, max_steering_angle,
    #                                              max_reverse, min_turning_radius (Ackermann probe and judging)
    restart: dict = field(default_factory=dict)  # the driver description's restart_policy / _delay / max_ (run 3)


def flow_name(case):
    return "conf-%s-chassis" % case.name


# --- host readers (monkeypatched in tests) --------------------------------------------------------------------------

def _read_operstate(iface):
    try:
        with open("/sys/class/net/%s/operstate" % iface) as f:
            return f.read().strip()
    except OSError:
        return None


def _proc_cmdlines():
    out = {}
    for d in os.listdir("/proc"):
        if not d.isdigit():
            continue
        try:
            with open("/proc/%s/cmdline" % d, "rb") as f:
                raw = f.read()
        except OSError:
            continue
        args = [a.decode("utf-8", "replace") for a in raw.split(b"\0") if a]
        if args:
            out[int(d)] = args
    return out


# --- refusals -------------------------------------------------------------------------------------------------------

def _scalars(x):
    """The strings and numbers in x (nested mappings: values only; lists), in order."""
    if isinstance(x, dict):
        for v in x.values():
            yield from _scalars(v)
    elif isinstance(x, (list, tuple)):
        for v in x:
            yield from _scalars(v)
    elif isinstance(x, str) or (isinstance(x, (int, float)) and not isinstance(x, bool)):
        yield x


def _link_words(real_link):
    """(key, text) of every real-link value as the word it would be on a command line or in an environment."""
    out = []
    for k, v in real_link.items():
        for x in _scalars(v):
            text = str(x)
            if text:
                out.append((k, text))
    return out


def _mentions(s, word):
    """word appears in s as a whole word: not inside a longer name or number (can_usb in can_usb0, 0 in 1.0)."""
    return re.search(r"(?<![A-Za-z0-9_.-])%s(?![A-Za-z0-9_.-])" % re.escape(word), s) is not None


def guard(case):
    """EnvError, before anything runs or is read from /sys, when the run could reach the robot's real link:
    - the test config carries a value of the real link under its key (e.g. port: can_usb);
    - double.bind.params does not override every key of the real link (an unbound key keeps what the profile or the
      driver's default gives it);
    - a real-link value appears as a word in the double's command line (_double_argv), in any string of the
      chassis node block (path, args, env values, inputs, outputs: what dora hands the node), or as str(x) of a
      number in its args or env values (env ROS_DOMAIN_ID: 0 against a real dds_domain: 0; booleans never count);
    - the node block's args or env, or the double's arguments, name a generated config (@GEN@, a gen directory with
      or without a trailing slash: the robot's real render, e.g. L0's <work>/gen/chassis.json or apps/<apps_dir>/gen).
    Then a required interface missing or down is an EnvError too (vcan reports operstate unknown when up)."""
    for k, v in case.real_link.items():
        if k in case.chassis_cfg and case.chassis_cfg[k] == v:
            raise EnvError("chassis test config has %s: %r, the robot's real link (chassis.params); the test runs "
                           "only on the double (double.bind.params)" % (k, v))
    bound = (case.double.get("bind") or {}).get("params") or {}
    unbound = [k for k in case.real_link if k not in bound]
    if unbound:
        raise EnvError("double.bind.params does not override chassis.params %s, part of the robot's real link: the "
                       "test config would keep the real value; bind every real-link key to the double (driver "
                       "double.bind.params)" % ", ".join(sorted(unbound)))
    words = _link_words(case.real_link)
    argv = _double_argv(case)
    for a in argv:
        for k, w in words:
            if _mentions(a, w):
                raise EnvError("the double's command line carries %r (%r), the robot's real link (chassis.params %s): "
                               "the double must run on a test interface only (driver double.args): %s"
                               % (w, a, k, " ".join(argv[1:])))
    node = case.node_block
    texts = [x for x in _scalars(node) if isinstance(x, str)] + \
        [str(x) for x in _scalars([node.get("args"), node.get("env")]) if not isinstance(x, str)]   # P2: numbers
    for s in texts:
        for k, w in words:
            if _mentions(s, w):
                raise EnvError("the chassis node block carries %r (%r), the robot's real link (chassis.params %s): "
                               "the node must reach the double only (double.bind.params)" % (w, s, k))
    gen = [("node args", s) for s in _scalars(node.get("args")) if isinstance(s, str)] + \
        [("node env %s" % k, s) for k, v in (node.get("env") or {}).items() for s in _scalars(v)
         if isinstance(s, str)] + [("double args", str(s)) for s in case.double.get("args", [])]
    for where, s in gen:
        if GEN_REF.search(s):
            raise EnvError("%s %r names a generated config (@GEN@ or a gen/ directory: the robot's real render, "
                           "its real link included); the L1 node reads only its test config (args) and runs in "
                           "<work>/%s" % (where, s, L1_DIR))
    for iface in case.double.get("requires", []):
        state = _read_operstate(iface)
        if state is None:
            raise EnvError("%s does not exist; create it: %s" % (iface, "; ".join(VCAN_SETUP)))
        if state not in ("unknown", "up"):
            raise EnvError("%s is %s, not up; set it up: %s" % (iface, state, "; ".join(VCAN_SETUP)))


def _runs_program(argv, prog):
    """argv runs prog: prog itself, or a python running a file of prog's name (this checkout or another one: both
    would fight over the same vcan0). An editor or a grep with the path in its arguments does not count."""
    base = os.path.basename(prog)
    args = argv if os.path.basename(argv[0]).startswith("python") else argv[:1]
    return any(a == prog or os.path.basename(a) == base for a in args)


def check_leftovers(case, probe_port=PROBE_PORT):
    """EnvError on what a crashed earlier run may have left: a running conf-* dataflow, a process running the double,
    the probe's UDP port in use (R14)."""
    for name in sorted(dora_util.running()):
        if name.startswith(dora_util.CONF_PREFIX):
            raise EnvError("a conformance dataflow is still running: dora stop --name %s" % name)
    prog = case.double["program"]
    for pid, argv in sorted(_proc_cmdlines().items()):
        if pid != os.getpid() and _runs_program(argv, prog):
            raise EnvError("the double already runs as pid %d (%s), probably left over: kill %d"
                           % (pid, " ".join(argv)[:120], pid))
    dora_util.ports_free([], [probe_port])


# --- the case -------------------------------------------------------------------------------------------------------

def _resolve_node_path(repo, apps_dir, path, root=None):
    """A driver node path. The tree's are relative to apps/<apps_dir>/: build/ binaries come from $DORA_NAV (default:
    this repo, the checkout the tool runs from, with its build/), everything else (Python nodes in modules/) from this
    repo. A robot package's (root = the package) are relative to the package root. Absolute paths and bare command
    names (no "/": found on PATH, e.g. a pip-installed entry point) stay."""
    if os.path.isabs(path) or "/" not in path:
        return path
    from profile_lib.layout import as_layout
    if root is not None and as_layout(repo).in_package(root):
        return os.path.normpath(os.path.join(root, path))
    rel = os.path.normpath(os.path.join("apps", apps_dir, path))
    if rel == "build" or rel.startswith("build" + os.sep):
        root = os.path.expanduser(os.environ.get("DORA_NAV") or repo)
    else:
        root = repo
    return os.path.join(os.path.abspath(root), rel)


def case_from_profile(repo, robot, site, work):
    """The robot's chassis case: the configs-only chassis.json with double.bind.params over it, written to
    <work>/chassis_test.json; the driver's node block (R4); real_link = the profile's chassis.params."""
    from profile_lib.render_dataflow import GEN_DIR, _node_block, check_names, load_drivers
    from render import declared_env, load_profiles, render_outputs

    from profile_lib.layout import as_layout
    repo = as_layout(repo)                 # the tree, and a robot package when there is one
    robot_d, _ = load_profiles(repo, robot, site)
    check_names(robot_d)
    drivers = load_drivers(robot_d, repo)
    d, dfile = drivers["chassis"]
    _, droot = repo.driver(d["name"])     # the root holding the chassis driver's description: its paths are relative to it
    double = load_double(d, dfile)
    _, files, _ = render_outputs(repo, robot, site, declared_env(None, {}), configs_only=True,
                                 out_dir=os.path.join(str(work), "l1_gen"))
    texts = {os.path.basename(p): text for p, text in files}
    if "chassis.json" not in texts:
        raise KitError("%s: the chassis driver renders no chassis.json" % dfile)
    cfg = json.loads(texts["chassis.json"])
    cfg.update(double["bind"]["params"])
    os.makedirs(str(work), exist_ok=True)
    cfg_path = os.path.join(os.path.abspath(str(work)), "chassis_test.json")
    _write_json(cfg_path, cfg)
    node_id = robot_d["chassis"]["node_id"]
    subst = {"@GEN@": GEN_DIR, "@CHASSIS@": node_id}
    if "lidar" in drivers:                 # an old-format lidar: @LIDAR@ is its node id (a profile may have none)
        subst["@LIDAR@"] = drivers["lidar"][0]["node"].get("id", "lidar")
    node = _node_block("chassis", d, dfile, node_id, subst)
    node["path"] = _resolve_node_path(repo, robot_d["apps_dir"], node["path"], droot)
    node["args"] = cfg_path
    restart = {k: node.pop(k) for k in RESTART_KEYS if k in node}
    double["program"] = os.path.join(droot, double["program"])
    kin = robot_d["kinematics"]
    return ChassisCase(robot, node, cfg, double, dict(robot_d["chassis"]["params"]),
                       {"max_v": kin["max_linear"], "max_w": kin["max_angular"]},
                       {k: kin.get(k) for k in ("type", "wheelbase", "max_steering_angle", "max_reverse",
                                                "min_turning_radius")}, restart)


def chassis_dataflow(case, probe_path, probe_log, probe_port, monitor_path=MONITOR_PATH, monitor_log=None,
                     restart=False):
    """{"nodes": [probe, monitor, chassis node]}: the chassis node's cmd_vel / arm / estop come from the probe, its
    other inputs (the tick) stay; no restart policy (a restart would hide a crash under test), except with restart
    (run 3): then case.restart, the driver description's. The monitor only logs the chassis node's state and outlives
    the probe's exit (C8, R21). monitor_log: default next to probe_log."""
    node = json.loads(json.dumps(case.node_block))
    for k in RESTART_KEYS:
        node.pop(k, None)
    if restart:
        node.update(case.restart)
    cid = node["id"]
    inputs = dict(node.get("inputs") or {})
    for k in CONTRACT_INPUTS:
        inputs[k] = "probe/%s" % k
    node["inputs"] = inputs
    outs = node.get("outputs") or []
    probe_in = {k: "%s/%s" % (cid, k) for k in ("state", "odom") if k in outs}
    probe_in["tick"] = "dora/timer/millis/20"
    probe = {"id": "probe", "path": probe_path, "inputs": probe_in, "outputs": list(CONTRACT_INPUTS),
             "env": {"PROBE_CTL_PORT": str(probe_port), "PROBE_LOG": probe_log}}
    if monitor_log is None:
        monitor_log = os.path.splitext(probe_log)[0] + "_monitor.jsonl"
    monitor = {"id": "monitor", "path": monitor_path, "inputs": {"state": "%s/state" % cid},
               "env": {"MONITOR_LOG": monitor_log}}
    return {"nodes": [probe, monitor, node]}


def _ackermann(case):
    """The Ackermann parameters of a case ({max_reverse, max_steering_angle, wheelbase, min_turning_radius}), or None
    for any other kinematics (the differential probe and checks are untouched)."""
    k = case.kinematics or {}
    if k.get("type") != "ackermann":
        return None
    return {x: k.get(x) for x in ("max_reverse", "max_steering_angle", "wheelbase", "min_turning_radius")}


def _caps(case):
    pick = lambda k: case.chassis_cfg.get(k, case.limits.get(k))   # noqa: E731
    return pick("max_v"), pick("max_w")


# --- the double and the probe ---------------------------------------------------------------------------------------

class Double:
    """The hardware double as a child process: JSON-line commands on stdin, events on stdout (read by a thread)."""

    def __init__(self, argv, err_path, cwd):
        self.argv, self.err_path = argv, err_path
        self._err = open(err_path, "w")
        try:
            self.proc = subprocess.Popen(argv, stdin=subprocess.PIPE, stdout=subprocess.PIPE, stderr=self._err,
                                         cwd=cwd, universal_newlines=True, bufsize=1)
        except OSError as e:
            self._err.close()
            raise EnvError("cannot start the double %s: %s" % (argv[-1], e.strerror or e))
        self._events, self._acks, self._ready, self._eof = [], 0, None, False
        self._cv = threading.Condition()
        self._thread = threading.Thread(target=self._read, daemon=True)
        self._thread.start()

    def _read(self):
        try:
            for line in self.proc.stdout:
                try:
                    ev = json.loads(line)
                except ValueError:
                    continue
                if not isinstance(ev, dict) or not isinstance(ev.get("t"), (int, float)):
                    continue
                with self._cv:
                    self._events.append(ev)
                    if ev.get("kind") == "ready" and self._ready is None:
                        self._ready = float(ev["t"])
                    elif ev.get("kind") == "ack":
                        self._acks += 1
                    self._cv.notify_all()
        except (OSError, ValueError):
            pass
        finally:
            with self._cv:
                self._eof = True
                self._cv.notify_all()

    def alive(self):
        return self.proc.poll() is None

    def _exited(self):
        """Whether the double has exited. A double's stdout reaches EOF a moment before its exit status can be read
        (wider on a loaded host), so after EOF this waits up to DOUBLE_EXIT_GRACE_S for it."""
        if self._eof and self.proc.poll() is None:
            try:
                self.proc.wait(timeout=DOUBLE_EXIT_GRACE_S)
            except subprocess.TimeoutExpired:
                pass
        return self.proc.poll() is not None

    def why_dead(self):
        try:
            with open(self.err_path) as f:
                tail = " ".join(f.read().strip().splitlines()[-2:])
        except OSError:
            tail = ""
        return "the double exited with code %s (stderr: %s)" % (self.proc.poll(), tail or "empty")

    def _wait(self, cond, timeout):
        deadline = _now() + timeout
        with self._cv:
            while not cond():
                if self._eof or self.proc.poll() is not None:
                    return cond()
                left = deadline - _now()
                if left <= 0:
                    return False
                self._cv.wait(min(left, 0.1))
            return True

    def wait_ready(self, timeout=DOUBLE_READY_TIMEOUT_S):
        if self._wait(lambda: self._ready is not None, timeout):
            return self._ready
        if self._exited():
            raise EnvError(self.why_dead() + " before it was ready")
        raise EnvError("the double %s did not report ready within %g s" % (self.argv[-1], timeout))

    def command(self, cmd, timeout=DOUBLE_ACK_TIMEOUT_S):
        """Send one command; returns its ack event (with the double's "t" after the command took effect)."""
        with self._cv:
            n = self._acks
        try:
            self.proc.stdin.write(json.dumps(cmd) + "\n")
            self.proc.stdin.flush()
        except (OSError, ValueError):
            raise EnvError(self.why_dead() if not self.alive() else "cannot write to the double")
        if not self._wait(lambda: self._acks > n, timeout):
            if self._exited():
                raise EnvError(self.why_dead() + " during the run")
            raise EnvError("the double did not acknowledge %s within %g s" % (json.dumps(cmd), timeout))
        with self._cv:
            return [e for e in self._events if e.get("kind") == "ack"][n]

    def events(self):
        with self._cv:
            return list(self._events)

    def close(self):
        """quit -> wait -> terminate -> kill (R19)."""
        try:
            if self.proc.poll() is None:
                try:
                    self.proc.stdin.write(json.dumps({"cmd": "quit"}) + "\n")
                    self.proc.stdin.flush()
                except (OSError, ValueError):
                    pass
                try:
                    self.proc.wait(timeout=DOUBLE_QUIT_WAIT_S)
                except subprocess.TimeoutExpired:
                    pass
                if self.proc.poll() is None:
                    self.proc.terminate()
                    try:
                        self.proc.wait(timeout=2)
                    except subprocess.TimeoutExpired:
                        self.proc.kill()
                        self.proc.wait(timeout=2)
        finally:
            try:
                self.proc.stdin.close()
            except (OSError, ValueError):
                pass
            self._thread.join(timeout=1)
            self._err.close()


class ProbeClient:
    """Requests to the probe node's control port (127.0.0.1), one at a time, answered after the op took effect."""

    def __init__(self, port):
        self.addr = ("127.0.0.1", port)
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.bind(("127.0.0.1", 0))
        self._id = 0

    def request(self, op, timeout=PROBE_REPLY_TIMEOUT_S):
        self._id += 1
        rid = self._id
        try:
            self.sock.sendto(json.dumps(dict(op, id=rid)).encode(), self.addr)
        except OSError as e:
            raise EnvError("cannot reach the probe on udp %d: %s" % (self.addr[1], e))
        deadline = _now() + timeout
        while True:
            left = deadline - _now()
            if left <= 0:
                raise EnvError("the probe did not answer %s within %g s" % (op.get("op"), timeout))
            self.sock.settimeout(left)
            try:
                data, _ = self.sock.recvfrom(65536)
            except ConnectionRefusedError:
                raise EnvError("the probe did not answer %s: nothing on udp %d" % (op.get("op"), self.addr[1]))
            except OSError:          # socket.timeout
                continue
            try:
                rep = json.loads(data)
            except ValueError:
                continue
            if not isinstance(rep, dict) or rep.get("id") != rid:
                continue                                      # a late answer to an earlier ping
            if not rep.get("ok"):
                raise EnvError("the probe refused %s: %s" % (json.dumps(op), rep.get("error")))
            return rep

    def wait_ready(self, timeout=PROBE_READY_TIMEOUT_S, hint=""):
        """The probe's first tick (it answers only from its tick handler, so an answer means the dataflow runs)."""
        deadline = _now() + timeout
        while _now() < deadline:
            try:
                return self.request({"op": "ping"}, timeout=min(0.5, max(0.05, deadline - _now())))["t_ready"]
            except EnvError:
                _sleep(0.2)
        raise EnvError("the probe node did not come up within %g s%s" % (timeout, " (node logs: %s)" % hint
                                                                           if hint else ""))

    def close(self):
        self.sock.close()


# --- the timeline ---------------------------------------------------------------------------------------------------

class Session:
    """Step helpers: each sends one thing and returns the time it took effect (the probe's send time, the double's
    ack time). The double must be alive at every step."""

    def __init__(self, probe, double):
        self.probe, self.double = probe, double

    def now(self):
        return _now()

    def wait(self, s):
        _sleep(s)

    def _alive(self):
        if not self.double.alive():
            raise EnvError(self.double.why_dead() + " during the run")

    def _op(self, op, **kw):
        self._alive()
        return self.probe.request(dict(op=op, **kw))

    def arm(self, value=True):
        return self._op("arm", value=bool(value))["t"]

    def estop(self, value):
        return self._op("estop", value=bool(value))["t"]

    def estop_raw(self, payload):
        return self._op("estop_raw", payload=payload)["t"]

    def stream(self, v, w):
        return self._op("stream", v=v, w=w)["t"]

    def stream_off(self):
        rep = self._op("stream_off")
        return rep.get("t_last") if rep.get("t_last") is not None else rep["t"]

    def exit_probe(self):
        return self._op("exit")["t"]

    def event(self, name, on):
        self._alive()
        return self.double.command({"cmd": "event", "name": name, "on": on})["t"]

    def not_ready(self, name, on):
        self._alive()
        return self.double.command({"cmd": "not_ready", "name": name, "on": on})["t"]


def timeline_run1(s, case, events, t_double_ready, t_ready):
    """Run 1 (about 36 s on the Tracer). Returns the marks chassis_checks.judge_run1 reads. The command stream runs
    from the start to the probe's exit, so a driver that moves when it must not has something to move with."""
    m = {"double_ready": t_double_ready, "ready": t_ready}
    ack = _ackermann(case)
    r_min = ack["min_turning_radius"] if ack else None
    if ack and not (isinstance(r_min, (int, float)) and r_min > 0):
        raise KitError("%s: an Ackermann profile needs a positive min_turning_radius" % case.name)
    cmd_v = CMD_V
    cmd_w = CMD_V / (2 * r_min) if ack else CMD_W      # an Ackermann car turns on a circle: half the minimum curvature
    s.stream(cmd_v, cmd_w)
    s.wait(BOOT_WAIT_S)
    m["boot_end"] = s.now()

    # C10: each not-ready state -> the arm is refused; a record's window runs to the next arm
    m["not_ready"], prev = [], None
    for name in case.double.get("not_ready", []):
        t_on = s.not_ready(name, True)
        s.wait(NOT_READY_WAIT_S)
        if prev is not None:
            prev["t_end"] = s.now()
        rec = {"name": name, "t_on": t_on, "t_arm": s.arm(True)}
        m.setdefault("first_arm", rec["t_arm"])
        s.wait(REFUSE_WITHIN_S)
        rec["t_off"] = s.not_ready(name, False)
        s.wait(NOT_READY_SETTLE_S)
        m["not_ready"].append(rec)
        prev = rec
    if prev is not None:
        prev["t_end"] = s.now()

    # C3: commands pass, over-the-cap commands are capped, both ways (the negative one keeps the sign of w)
    max_v, max_w = _caps(case)
    num = lambda x: isinstance(x, (int, float)) and not isinstance(x, bool)   # noqa: E731
    v_over = max(1.0, 2 * max_v) if num(max_v) else 1.0
    w_over = max(2.0, 2 * max_w) if num(max_w) else 2.0
    if ack:
        w_over = 2 * v_over / r_min
    t_arm = s.arm(True)
    m.setdefault("first_arm", t_arm)
    s.wait(CMD_WINDOW_S)
    t_cap = s.stream(v_over, w_over)
    s.wait(CMD_WINDOW_S)
    t_cap_end = s.now()
    t_neg = s.stream(-v_over, -w_over)
    s.wait(CMD_WINDOW_S)
    m["cmd"] = {"t_arm": t_arm, "t_cap": t_cap, "t_cap_end": t_cap_end, "t_neg": t_neg, "t_neg_end": s.now(),
                "v": cmd_v, "w": cmd_w, "v_over": v_over, "w_over": w_over}
    if ack:                            # v = 0, w != 0: an Ackermann car cannot turn in place (judged from t_tip)
        m["cmd"]["t_tip"] = s.stream(0.0, 0.2)
        s.wait(CMD_WINDOW_S)
        m["cmd"]["t_tip_end"] = s.now()
        s.stream(cmd_v, cmd_w)         # moving again: C4's trigger (stream_off) must come from a moving base
        s.wait(CMD_WINDOW_S)

    # C4: the command stream stops; then commands again (arm again in case the driver disarms on a timeout)
    t_last = s.stream_off()
    s.wait(timeout_deadline(case.chassis_cfg) + 1.0)
    m["timeout"] = {"t_last": t_last, "t_end": s.now()}
    s.arm(True)
    s.stream(MOVE_V, MOVE_W)
    s.wait(RESUME_S)

    # C5 / C11a: arm:false while commands keep coming
    t_dis = s.arm(False)
    s.wait(DISARM_WAIT_S)
    m["disarm"] = {"t_disarm": t_dis, "t_end": s.now()}

    # C6 / C11b: e-stop, an arm while it holds, release, an explicit arm
    e = {"t_arm": s.arm(True)}
    s.wait(MOVE_S)
    e["t_estop"] = s.estop(True)
    s.wait(ESTOP_WAIT_S)
    e["t_arm_held"] = s.arm(True)
    s.wait(ESTOP_WAIT_S)
    e["t_release"] = s.estop(False)
    s.wait(ESTOP_WAIT_S)
    e["t_rearm"] = s.arm(True)
    s.wait(REARM_WITHIN_S)
    e["t_end"] = s.now()
    m["estop"] = e

    # C6: each malformed estop message while armed and moving is an e-stop; a valid release, then the next arm
    m["estop_malformed"] = []
    for payload in MALFORMED_ESTOP:
        rec = {"payload": payload, "t_arm": s.arm(True)}
        s.wait(MOVE_S)
        rec["t_estop"] = s.estop_raw(payload)
        s.wait(MALFORMED_WAIT_S)
        rec["t_release"] = s.estop(False)
        s.wait(MALFORMED_SETTLE_S)
        m["estop_malformed"].append(rec)

    # C7 / C11c: each chassis-side event while armed and moving
    m["events"] = []
    for name in events:
        rec = {"event": name, "reason": case.double["events"][name], "t_arm": s.arm(True)}
        s.wait(MOVE_S)
        rec["t_on"] = s.event(name, True)
        s.wait(EVENT_DEADLINE + 1.0)
        rec["t_off"] = s.event(name, False)
        s.wait(EVENT_OFF_WAIT_S)
        rec["t_end"] = s.now()
        m["events"].append(rec)

    # C8: the probe leaves while armed and moving
    u = {"t_arm": s.arm(True)}
    s.wait(MOVE_S)
    u["t_exit"] = s.exit_probe()
    s.wait(UPSTREAM_WAIT_S)
    u["t_end"] = s.now()
    m["upstream"] = u
    return m


def timeline_run2(s, t_ready, stop_flow):
    """Run 2: armed and moving, then dora stop (C9)."""
    s.wait(RUN2_SETTLE_S)
    s.stream(MOVE_V, MOVE_W)
    t_arm = s.arm(True)
    s.wait(C9_STREAM_S)
    t_stop = s.now()
    stop_flow()
    s.wait(POST_STOP_S)
    s._alive()
    return {"ready": t_ready, "shutdown": {"t_arm": t_arm, "t_stop": t_stop, "t_end": s.now()}}


def timeline_run3(s, t_ready, kill, restart_delay):
    """Run 3: armed and moving, the chassis node killed (SIGKILL; dora restarts it by the driver's restart policy),
    commands keep coming but no new arm until the node had time to come back; then an explicit arm (C1.restart_disarmed).
    kill() -> the time it was sent."""
    s.wait(RUN2_SETTLE_S)
    s.stream(MOVE_V, MOVE_W)
    t_arm = s.arm(True)
    s.wait(MOVE_S)
    t_kill = kill()
    s.wait(restart_delay + RESTART_UP_S)
    t_rearm = s.arm(True)
    s.wait(RESTART_REARM_S)
    return {"ready": t_ready, "restart": {"t_arm": t_arm, "t_kill": t_kill, "t_rearm": t_rearm, "t_end": s.now()}}


def node_pids(case):
    """The pids of the chassis node under test: processes whose command line holds its config path (the node's only
    argument, unique to this work directory) and its program."""
    cfg, prog = case.node_block["args"], case.node_block["path"]
    return sorted(pid for pid, argv in _proc_cmdlines().items() if cfg in argv and prog in argv and pid != os.getpid())


def kill_node(case):
    """SIGKILL the chassis node (a crash: no Stop, no stop sequence). EnvError when it is not running."""
    pids = node_pids(case)
    if not pids:
        raise EnvError("run 3: the chassis node (%s %s) is not running: nothing to kill"
                       % (case.node_block["path"], case.node_block["args"]))
    t = _now()
    for pid in pids:
        try:
            os.kill(pid, signal.SIGKILL)
        except ProcessLookupError:
            pass
    return t


# --- runs -----------------------------------------------------------------------------------------------------------

def _write_json(path, obj):
    with open(path, "w") as f:
        json.dump(obj, f, indent=2, sort_keys=True)
        f.write("\n")


def _write_jsonl(path, events):
    with open(path, "w") as f:
        for e in events:
            f.write(json.dumps(e) + "\n")


def _read_jsonl(path):
    out = []
    try:
        with open(path) as f:
            for line in f:
                try:
                    d = json.loads(line)
                except ValueError:
                    continue
                if isinstance(d, dict) and isinstance(d.get("t"), (int, float)):
                    out.append(d)
    except OSError:
        pass
    return out


def node_log_hint(logs, node_id):
    """What an EnvError after the dataflow started adds (F5): the chassis node's log, which says whether the driver
    caused it."""
    log = os.path.join(logs, "log_%s.jsonl" % node_id)
    return "check %s: the chassis node may have exited or sent bad frames" % log


def _double_argv(case):
    prog = case.double["program"]
    return ([sys.executable, prog] if prog.endswith(".py") else [prog]) + list(case.double.get("args", []))


def _run(case, work, n, timeline, restart=False):
    """One run in work (run_case: <work>/l1, the cwd of the dataflow and the double): fresh double, dataflow and
    probe; timeline(session, t_double_ready, t_ready, stop_flow) -> marks. The finally always stops the dataflow, ends
    the double and closes the probe socket, with the stop signals deferred (stop_signals.deferred: a signal arriving
    then cannot cut it short; it stops the run once the cleanup is over). An EnvError once the dataflow runs
    carries node_log_hint. Returns (marks, the double's events, the probe's, the monitor's, the dataflow's node log
    directory)."""
    check_leftovers(case)
    name = flow_name(case)
    probe_log = os.path.join(work, "run%d_probe.jsonl" % n)
    monitor_log = os.path.join(work, "run%d_monitor.jsonl" % n)
    for stale in (probe_log, monitor_log, os.path.join(work, "run%d_double.jsonl" % n),
                  os.path.join(work, "run%d_marks.json" % n)):
        if os.path.exists(stale):
            os.remove(stale)
    yml = os.path.join(work, "conf_chassis_run%d.yml" % n)
    with open(yml, "w") as f:
        f.write("# conformance L1 run %d (tools/conformance/conflib/chassis_suite.py); generated, do not edit\n" % n)
        yaml.safe_dump(chassis_dataflow(case, PROBE_PATH, probe_log, PROBE_PORT, monitor_log=monitor_log,
                                        restart=restart), f, sort_keys=False, default_flow_style=False)
    double = probe = uuid = None
    marks, attempted, ok = None, False, False
    try:
        double = Double(_double_argv(case), os.path.join(work, "double_run%d.err" % n), work)
        t_double = double.wait_ready()
        attempted = True
        uuid = dora_util.start(yml, name, work)
        try:
            probe = ProbeClient(PROBE_PORT)
            t_ready = probe.wait_ready()
            session = Session(probe, double)
            marks = timeline(session, t_double, t_ready, lambda: dora_util.stop(name))
            session._alive()
        except EnvError as e:          # the double exited, the probe did not answer: maybe the driver's doing (F5)
            raise EnvError("%s (%s)" % (e, node_log_hint(dora_util.log_dir(work, uuid), case.node_block["id"])))
        ok = True
    finally:
        with stop_signals.deferred():   # P5: a stop signal now cannot cut the cleanup short
            errors = []
            if attempted:
                try:
                    dora_util.stop(name)
                except Exception as e:   # noqa: BLE001
                    errors.append(str(e))
            if probe is not None:
                probe.close()
            if double is not None:
                try:
                    double.close()
                except Exception as e:   # noqa: BLE001
                    errors.append("cannot end the double: %s" % e)
                _write_jsonl(os.path.join(work, "run%d_double.jsonl" % n), double.events())
            if marks is not None:
                _write_json(os.path.join(work, "run%d_marks.json" % n), marks)
            if errors:
                if ok:                 # ok: the dataflow ran, so its uuid is known (P6: name the node's log)
                    raise EnvError("cleanup after run %d: %s (%s)" % (n, "; ".join(errors), node_log_hint(
                        dora_util.log_dir(work, uuid), case.node_block["id"])))
                print("chassis_suite: cleanup after run %d: %s" % (n, "; ".join(errors)), file=sys.stderr)
    probe_events = _read_jsonl(probe_log)
    if not any(e.get("kind") == "ready" for e in probe_events):
        # the probe answered pings, so it ran: its log is missing or unreadable -- most likely a tool problem, but the
        # dataflow ran, so the chassis node's log is named too (P6)
        raise EnvError("run %d: the probe log %s has no ready record (%s)"
                       % (n, probe_log, node_log_hint(dora_util.log_dir(work, uuid), case.node_block["id"])
                          if uuid else "node logs: ?"))
    return marks, double.events(), probe_events, _read_jsonl(monitor_log), dora_util.log_dir(work, uuid)


def _check_monitor(probe_events, monitor_events, t_exit, work, logs, node_id):
    """M5: the probe saw states before C8 but the monitor saw none -> the monitor is not wired or not logging (an
    environment problem). When neither saw a state the driver published none: C1 / C2 FAIL, not an EnvError. The
    error names the monitor's log and the chassis node's (node_log_hint, P6)."""
    seen = lambda evs: any(e.get("kind") == "state" and e["t"] <= t_exit for e in evs)   # noqa: E731
    if seen(probe_events) and not seen(monitor_events):
        raise EnvError("run 1: the state monitor logged no state although the probe did (see %s; %s)"
                       % (os.path.join(work, "run1_monitor.jsonl"), node_log_hint(logs, node_id)))


def run_case(case, work, events=None):
    """L1 results for one chassis case. events: the double.events names C7 exercises (None = all declared). Every
    contract event not exercised is a SKIP: the double cannot raise it, or it was left out of events."""
    declared = case.double.get("events") or {}
    names = list(declared) if events is None else list(events)
    unknown = [e for e in names if e not in declared]
    if unknown:
        raise EnvError("the double declares no event %s (declared: %s)" % (", ".join(unknown), ", ".join(declared)))
    if "state" not in (case.node_block.get("outputs") or []):
        return [CheckResult("chassis.case", 1, "L1 setup", "FAIL",
                            "the chassis node has no state output (docs/CHASSIS_CONTRACT.md requires one)")]
    work = os.path.abspath(str(work))
    os.makedirs(work, exist_ok=True)
    cfg_path = os.path.join(work, "chassis_test.json")
    case = dataclasses.replace(case, node_block=dict(case.node_block, args=cfg_path))
    guard(case)                        # the node block as the dataflow gets it
    run_dir = os.path.join(work, L1_DIR)
    if os.path.lexists(os.path.join(run_dir, "gen")):
        raise EnvError("%s exists: the L1 run directory must hold no generated configs (a relative gen/ would be the "
                       "robot's real render); remove it: rm -r %s" % (os.path.join(run_dir, "gen"),
                                                                       os.path.join(run_dir, "gen")))
    if not (os.path.isfile(case.node_block["path"]) if os.path.isabs(case.node_block["path"])
            else shutil.which(case.node_block["path"])):
        raise EnvError("chassis node program missing: %s (build it, or set DORA_NAV to the built checkout)"
                       % case.node_block["path"])
    if not os.path.isfile(case.double["program"]):
        raise EnvError("double program missing: %s" % case.double["program"])
    _write_json(cfg_path, case.chassis_cfg)
    os.makedirs(run_dir, exist_ok=True)

    m1, d1, p1, mon1, logs1 = _run(case, run_dir, 1, lambda s, td, tr, stop: timeline_run1(s, case, names, td, tr))
    _check_monitor(p1, mon1, m1["upstream"]["t_exit"], run_dir, logs1, case.node_block["id"])
    m2, d2, _, _, _ = _run(case, run_dir, 2, lambda s, td, tr, stop: timeline_run2(s, tr, stop))
    run3 = None
    if case.restart.get("restart_policy") not in (None, "never"):
        delay = case.restart.get("restart_delay") or 0.0
        m3, d3, p3, _, _ = _run(case, run_dir, 3, lambda s, td, tr, stop: timeline_run3(
            s, tr, lambda: kill_node(case), float(delay)), restart=True)
        run3 = (m3, d3, p3)
    ack = _ackermann(case)
    if ack:                            # the double reports v and steer: w for the judgement (differential: as it is)
        d1, d2 = steer_to_w(d1, ack["wheelbase"]), steer_to_w(d2, ack["wheelbase"])
        if run3:
            run3 = (run3[0], steer_to_w(run3[1], ack["wheelbase"]), run3[2])
    results = judge_run1(m1, d1, p1, case.chassis_cfg, _caps(case), monitor_events=mon1, ackermann=ack,
                         odom="odom" in (case.node_block.get("outputs") or [])) + judge_run2(m2, d2)
    if run3:
        results += judge_run3(run3[0], run3[1], run3[2])
    else:
        results.append(CheckResult("C1.restart_disarmed", 1, "contract rule 1: disarmed at start", "SKIP",
                                   "the driver description declares no restart_policy: dora never restarts the node"))
    clause = "contract rule 3: chassis-side events"
    for ev in list(EVENTS) + [e for e in declared if e not in EVENTS]:
        if ev not in declared:
            results.append(CheckResult("C7." + ev, 1, clause, "SKIP",
                                       "the double cannot raise %s (an approved exception makes it EXEMPT)" % ev))
        elif ev not in names:
            results.append(CheckResult("C7." + ev, 1, clause, "SKIP", "not exercised (left out of events)"))
    if not case.double.get("not_ready"):
        results.append(CheckResult("C10.not_ready", 1, "contract input arm: refused when the base is not ready", "SKIP",
                                   "the double declares no not_ready state"))
    return results


def run_chassis(repo, robot, site, work):
    """L1 for robot (run.py check --level >= 1). A broken profile or driver description is a FAIL (L0 says more)."""
    from profile_lib.schema import ProfileError
    try:
        case = case_from_profile(repo, robot, site, work)
    except (ProfileError, KitError, ValueError) as e:
        return [CheckResult("chassis.case", 1, "L1 setup", "FAIL", "%s: %s" % (type(e).__name__, e))]
    return run_case(case, work)

