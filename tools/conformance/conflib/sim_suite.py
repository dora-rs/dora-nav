"""L2 stack in simulation (spec section 7, L2): the DORA_NAV navigation stack on the 2D simulator with the Studio
bridge, in a dataflow conf-<robot_id>-sim wired like Studio's runtime/nav-bridge/tests/sim/nav_sim_cmd.yml.in: sim2d
stands in for the chassis and the localization, an idle sim_mission sends only trust / refine_state, nav_command
listens on UDP 19997, goal_resume / astar / pure_pursuit / cmd_gate as on the robot, and the bridge runs the robot's
generated bridge.json with listen tcp/127.0.0.1:7452 (loopback only), goal commands on and a token in <work>.

The checks use only Studio's tools (dviz_cmd, dviz_probe) and tools/nav_ctl.py --port 19997 as the person on the
robot. Order (waits in the constants below):
  S3.robot_id  dviz_cmd --robot <profile robot_id> --cmd arm, no token, every 1 s for up to 30 s: not_allowed
  S1 start     dviz_probe --seconds 90 --expect <work>/expect.json in the background, as soon as the bridge has
               answered (a Zenoh client fails at once when nobody listens yet)
  S2           check_cmds.sh's sequence (R8): goal while disarmed -> not_armed; nav_ctl arm; every test_goal ->
               ok + SUCCEEDED; a goal >= 0.5 m from the last one again and an e-stop 2 s after its ack -> CANCELED;
               arm / release -> not_allowed; goal without token -> bad_token; e-stop without token -> ok
  N1           the navigation interface v1 (docs/NAV_API.md) on nav_command's application port UDP 19999, with
               tools/nav_api/nav_client.py: status parts present and fresh; arm / release not_allowed; a goal while
               e-stopped -> estop_active, while disarmed -> not_armed; armed: a goal, ACTIVE, cancel -> CANCELED (user)
               within 1 s and the gate still armed; the same cancel again -> not_active; a goal -> its end in the status;
               estop -> gate.estop in the status within 1 s
  N2           the remote transport (docs/NAV_API.md "远程传输"): the nav_api_zenoh gateway in the sim dataflow on
               tcp/127.0.0.1:17460 (a token in <work>/nav_api_token), tools/nav_api/nav_zenoh_client.py: status needs
               the token; arm not_allowed by the gateway; a goal with the token reaches nav_command (estop_active);
               a wrong token bad_token; rapid goals rate_limited; estop without a token ok. SKIP when eclipse-zenoh
               cannot be imported here
  S1 judge     the probe's exit 0 and "dviz_probe: all expectations met"; the expectations are the profile's
               (derive_expect), with the nav/goal cap raised by the suite's own goals (R25: two publishes each)
  cleanup      nav_ctl release, disarm; dora stop
  S3.model     the bridge log's "robot model ... sha256 <sha>" == bridge.json robot_model_sha256 == the model file's
The steps only send and record (marks); judge() decides afterwards from the marks and the bridge's node log. Raw
outputs stay in <work>: sim_cmds.log (every dviz_cmd / nav_ctl call), sim_probe.log (dviz_probe's JSON summary),
sim_probe_stderr.log, sim_estop_goal.log, sim_estop_goal_stderr.log, sim_marks.json, conf_sim.yml, bridge_conf.json,
expect.json, gen/, out/<uuid>/ (Dora's node logs).

Never touched: TCP 7450 / 7451, UDP 9998 / 9999 / 19998 and the car's tracer-nav dataflow. A bridge config that listens on
anything but tcp/127.0.0.1:7452 or forwards anywhere but 127.0.0.1:19997 is refused. The token is never printed and never on a
command line (--token-file); it is removed after the run.

Refusals (EnvError, exit 2, no results), all before Dora is asked to start anything: a Studio binary, a stack binary
or script is missing or not executable; a conf-* dataflow is running; TCP 7452 or UDP 19997 is taken. EnvError also
when the dataflow does not start; when the bridge never answers within 30 s and its log shows it never listened, or
listened too late, or dviz_cmd never got through (exit 2 on every try) (R23, M2; when it listened in time and
dviz_cmd got "no reply", that is S3.robot_id FAIL: a wrong robot_id); when dviz_probe cannot run to its end."""
import datetime
import hashlib
import json
import math
import os
import re
import secrets
import shutil
import subprocess
import sys
import time

import yaml

from conflib import dora_util, stop_signals
import importlib.util
from conflib.report import CheckResult, EnvError
from conflib.loc_checks import LIMITS as LOC_LIMITS, LOC_READY_S
from conflib.sim_checks import SIM_WIRED, allow_event_publishes, derive_expect, sim_bridge_config
from conflib.static_checks import check_work_dir

HERE = os.path.dirname(os.path.abspath(__file__))
CONF_DIR = os.path.dirname(HERE)
TOOL_REPO = os.path.dirname(os.path.dirname(CONF_DIR))
MISSION_IDLE = os.path.join(CONF_DIR, "templates", "mission_idle.json")
# L2 since nav modules P2: sim_mission sends no trust / refine_state (sim_truth or the module in the loop does)
MISSION_L2 = os.path.join(CONF_DIR, "templates", "mission_l2.json")
RECORDER = os.path.join(CONF_DIR, "nodes", "recorder.py")
LOC_REC = "loc_rec.navrec"      # <work>/: the in-loop module's pose and trust and sim2d's truth (S.loc_*)
NAV_CTL = os.path.join(TOOL_REPO, "tools", "nav_ctl.py")

BRIDGE_PORT = 7452
NAV_PORT = 19997
CONNECT = "tcp/127.0.0.1:%d" % BRIDGE_PORT
# the one listen endpoint: loopback, the bridge port, no Zenoh metadata (?) or config (#) part that could name another
# address or interface
LISTEN = "tcp/127.0.0.1:%d" % BRIDGE_PORT
FORWARD = "127.0.0.1:%d" % NAV_PORT
BRIDGE_NODE = "viz_bridge"
NAV_API_PORT = 19999            # nav_command's application port in the sim (docs/NAV_API.md; the robot's is 9999)
ZENOH_PORT = 17460              # N2: the nav_api_zenoh gateway's endpoint in the sim (the robot's default is 7460)
ZENOH_LISTEN = "tcp/127.0.0.1:%d" % ZENOH_PORT
NAV_API_ZENOH = "modules/interface/nav_api_zenoh/nav_api_zenoh.py"
STUDIO_DIR_DEFAULT = "~/nvme/dora-lab/tmp/nav-bridge-target/release"   # the Orin's; elsewhere set STUDIO_BRIDGE_DIR

# node -> its binary under <DORA_NAV>/build, its script under the repo (nav_sim_cmd.yml.in)
BUILD = {
    "sim2d": "modules/simulation/sim2d_dora/sim2d_dora_node",
    "goal_resume": "modules/interface/goal_resume_dora/goal_resume_dora_node",
    "astar_planner": "modules/planner/global_planner/astar_planner_dora/astar_planner_dora_node",
    "pure_pursuit": "modules/planner/local_planner/pure_pursuit_dora/pure_pursuit_dora_node",
    "cmd_gate": "modules/safety/cmd_gate_dora/cmd_gate_dora_node",
}
SCRIPTS = {
    "sim_mission": "modules/simulation/sim2d_dora/scripts/sim_mission.py",
    "nav_command": "modules/interface/nav_command/nav_command.py",
}
# the bridge's dora inputs (= SIM_WIRED, the bridge.json input keys) and their sources
BRIDGE_SOURCES = {
    "pose": "sim2d/map_base", "path": "astar_planner/path", "goal": "goal_resume/goal",
    "goal_status": "pure_pursuit/goal_status", "scan": "sim2d/scan", "trust": "sim_mission/trust",
    "refine_state": "sim_mission/refine_state", "gate_state": "cmd_gate/state", "costmap": "astar_planner/costmap",
}

# waits and timeouts (s)
ANSWER_WITHIN_S = 30.0          # S3.robot_id: the bridge answers
RETRY_S = 1.0                   # between two tries
GATE_SETTLE_S = 2.0             # the first cmd_gate state reaches the bridge (check_cmds.sh)
GATE_UNKNOWN_FOR_S = 10.0       # S2.not_armed: gate_unknown is tried again for this long
ARM_SETTLE_S = 1.0              # nav_ctl arm -> the gate is armed (check_cmds.sh)
GOAL_WAIT_S = 60                # every test_goal SUCCEEDED
# an Ackermann robot's goal (multi-point turns, a replan at every cusp): run.py scenario's cap. dviz_cmd takes its wait
# when the goal is sent, before the plan is known, so L2 cannot size it from the plan as scenario and live do
GOAL_WAIT_ACKERMANN_S = 180
CANCEL_WAIT_S = 20              # the e-stopped goal CANCELED
ACK_WITHIN_S = 10.0             # e-stop goal: dviz_cmd started -> its ack line in sim_estop_goal.log
ACK_POLL_S = 0.05
ESTOP_AFTER_S = 2.0             # e-stop goal acknowledged -> e-stop (check_cmds.sh)
ESTOP_GOAL_MIN_M = 0.5          # the re-sent goal is this far from the last one (R8)
PROBE_SECONDS = 90
PROBE_GRACE_S = 30.0            # dviz_probe: Zenoh open, summary, exit
DC_SLACK_S = 15.0               # dviz_cmd beyond its own wait: Zenoh open, the 3 s query, exit
LISTEN_MARGIN_S = 5.0           # S3.robot_id is judged only if the bridge listened this long before the window's end
CTL_TIMEOUT_S = 10.0            # nav_ctl waits 1 s for nav_command
LOC_POLL_S = 0.5                # in the loop: nav_ctl status this often until the module's trust is 0 (LOC_READY_S)
LOC_REACT_S = LOC_LIMITS["initialpose_s"]   # a module reacts to an initial pose within this (contract)
API_TIMEOUT_S = 1.0             # N1: a reply within 0.5 s (docs/NAV_API.md), 0.5 s slack
N1_ACTIVE_WITHIN_S = 3.0        # N1.cancel: the accepted goal shows ACTIVE in the status
N1_CANCEL_WITHIN_S = 1.0        # N1.cancel: CANCELED (user) in the status (docs/NAV_API.md 时限)
N1_ESTOP_WITHIN_S = 1.0         # N1.app_estop: gate.estop in the status
N1_POLL_S = 0.05
N1_GOALS = 2                    # accepted goals N1 sends (the nav/goal publish allowance, R25)
N2_READY_WITHIN_S = 15.0        # N2: the gateway answers (python start-up, Zenoh open)
N2_TIMEOUT_S = 2.0              # N2: one query
N2_BURST = 4                    # N2.rate_limited: goals sent back to back

PROBE_OK = "dviz_probe: all expectations met"
MODEL_RE = re.compile(r"nav-bridge: robot model .* sha256 ([0-9a-f]{64})\)")
CLAUSE_S1 = "L2 S1 Studio streams (dviz_probe --expect)"
CLAUSE_S2 = "L2 S2 command safety (check_cmds.sh)"
CLAUSE_S3 = "L2 S3 identity"
CLAUSE_N1 = "L2 N1 navigation interface v1 (docs/NAV_API.md)"
N1_IDS = ("N1.status", "N1.app_arm_refused", "N1.app_release_refused", "N1.goal_refused", "N1.cancel",
          "N1.cancel_not_active", "N1.goal_status", "N1.app_estop")
CLAUSE_N2 = "L2 N2 navigation interface remote transport (docs/NAV_API.md 远程传输)"
N2_IDS = ("N2.status_needs_token", "N2.arm_refused", "N2.goal_forwarded", "N2.bad_token", "N2.rate_limited",
          "N2.estop_no_token")
S2_IDS = ("S2.not_armed", "S2.goal", "S2.estop_cancels", "S2.arm_refused", "S2.release_refused", "S2.bad_token",
          "S2.estop_no_token")
STALE = ("cmd_token", "nav_api_token", LOC_REC, "conf_sim.yml", "bridge_conf.json", "expect.json", "sim_cmds.log", "sim_marks.json",
         "sim_probe.log", "sim_probe_stderr.log", "sim_estop_goal.log", "sim_estop_goal_stderr.log")

# monkeypatched by the unit tests
_now = time.monotonic
_sleep = time.sleep
_wall = time.time            # Dora's log time stamps are wall-clock UTC


def flow_name(robot_id):
    return "conf-%s-sim" % robot_id


# --- the dataflow ---------------------------------------------------------------------------------------------------

def _planner(robot):
    """(config file in gen/, binary under build/) of the global planner: by the robot's kinematics, the A* one without."""
    if robot is None:
        return "astar_planner.json", BUILD["astar_planner"]
    from profile_lib.render_configs import planner_for
    return planner_for(robot)


def sim_dataflow(dora_nav, src, gen, work, bridge_bin, nav_port, scenario=MISSION_IDLE, robot=None,
                 api_port=NAV_API_PORT, zenoh=None):
    """{"nodes": [...]}: nav_sim_cmd.yml.in's nodes and wiring; binaries from <dora_nav>/build, Python nodes from
    <src>/modules, every config from <gen>, the bridge's from <work>/bridge_conf.json, nav_command on nav_port. robot: its profile; the global planner's binary and config
    follow its kinematics (render_configs.planner_for), under the node id astar_planner. None: the differential one."""
    planner_cfg, planner_bin = _planner(robot)
    b = lambda node: os.path.join(dora_nav, "build", planner_bin if node == "astar_planner" else BUILD[node])   # noqa

    s = lambda node: os.path.join(src, SCRIPTS[node])                      # noqa: E731
    g = lambda name: os.path.join(gen, name)                               # noqa: E731
    t50, t100 = "dora/timer/millis/50", "dora/timer/millis/100"
    # Ackermann (as the profile's dataflow): pure_pursuit's replan requests go to the Hybrid-A* planner
    ackermann = ((robot or {}).get("kinematics") or {}).get("type") == "ackermann"
    replan_in = {"replan": "pure_pursuit/replan"} if ackermann else {}
    pp_out = ["replan", "phase"] if ackermann else []
    from profile_lib.assemble import gate_needs_scan
    gate_scan_in = {"scan": "sim2d/scan"} if (robot and gate_needs_scan(robot)) else {}
    return {"nodes": [
        {"id": "sim2d", "path": b("sim2d"), "args": g("sim2d.json"),
         "inputs": {"cmd_vel": "cmd_gate/cmd_vel", "tick": t50},
         "outputs": ["map_base", "scan", "sim_state"]},
        {"id": "sim_mission", "path": s("sim_mission"), "env": {"SCENARIO": scenario},
         "inputs": {"tick": t50, "goal_status": "pure_pursuit/goal_status", "sim_state": "sim2d/sim_state",
                    "gate_cmd": "cmd_gate/cmd_vel", "gate_state": "cmd_gate/state", "cancel": "cmd_gate/cancel",
                    "fwd_goal": "goal_resume/goal"},
         "outputs": ["goal", "trust", "refine_state", "arm", "estop"]},
        {"id": "nav_command", "path": s("nav_command"),
         "env": {"NAV_COMMAND_PORT": str(nav_port), "NAV_API_PORT": str(api_port),
                 "NAV_ROBOT_ID": (robot or {}).get("robot_id") or "sim"},
         "inputs": {"tick": t100, "goal_status": "pure_pursuit/goal_status", "pose": "sim2d/map_base",
                    "trust": "sim_mission/trust", "gate": "cmd_gate/state"},
         "outputs": ["arm", "estop", "goal", "initialpose", "cancel_request"]},
        {"id": "goal_resume", "path": b("goal_resume"), "args": g("goal_resume.json"),
         "inputs": {"goal": "nav_command/goal", "goal_status": "pure_pursuit/goal_status",
                    "trust": "sim_mission/trust", "refine_state": "sim_mission/refine_state",
                    "gate_cancel": "cmd_gate/cancel", "tick": t100},
         "outputs": ["goal"]},
        {"id": "astar_planner", "path": b("astar_planner"), "args": g(planner_cfg),
         "inputs": {"pose": "sim2d/map_base", "goal": "goal_resume/goal", "cancel": "cmd_gate/cancel",
                    "goal_status": "pure_pursuit/goal_status", "scan": "sim2d/scan", "tick": t100, **replan_in},
         "outputs": ["path", "costmap"] + (["plan_info"] if ackermann else [])},
        {"id": "pure_pursuit", "path": b("pure_pursuit"), "args": g("pure_pursuit.json"),
         "inputs": {"goal": "goal_resume/goal", "path": "astar_planner/path", "pose": "sim2d/map_base",
                    "cancel": "cmd_gate/cancel", "scan": "sim2d/scan", "tick": t50},
         "outputs": ["cmd_vel", "goal_status"] + pp_out},
        {"id": "cmd_gate", "path": b("cmd_gate"), "args": g("cmd_gate.json"),
         "inputs": {"cmd_vel": "pure_pursuit/cmd_vel", "status": "sim_mission/trust", "estop": "nav_command/estop",
                    "arm": "nav_command/arm", "cancel_request": "nav_command/cancel_request", "tick": t50,
                    **gate_scan_in},
         "outputs": ["cmd_vel", "state", "cancel"]},
        {"id": BRIDGE_NODE, "path": bridge_bin, "args": os.path.join(work, "bridge_conf.json"),
         "inputs": {k: {"source": v, "queue_size": 2} for k, v in BRIDGE_SOURCES.items()}},
    ] + ([zenoh_node(src, (robot or {}).get("robot_id") or "sim", api_port, zenoh)] if zenoh else [])}


def bridge_sources(ports):
    """BRIDGE_SOURCES with the localization's three ports and the obstacle scan taken from the assembled port table
    (profile_lib/assemble_sim.py): sim_truth's, or the module's in the loop."""
    return dict(BRIDGE_SOURCES, pose=ports["localization.pose"].source, trust=ports["localization.trust"].source,
                refine_state=ports["localization.state"].source, scan=ports["obstacle.scan"].source)


def l2_dataflow(dora_nav, src, gen, work, bridge_bin, nav_port, robot, site, layout, api_port=NAV_API_PORT,
                zenoh=None, assembly=None):
    """{"nodes": [...]}: the L2 dataflow assembled from the descriptions (nav modules P2, spec 11.3): assemble_sim's
    nodes (sim2d, sim_truth or the localization module in the loop, navcmd on nav_port / api_port, goal_resume, the
    path source, the tracker, cmd_gate), the idle sim_mission (MISSION_L2: goals, arm, estop only), the bridge, the
    optional gateway, and with a module in the loop the recorder locrec (<work>/loc_rec.navrec). assembly: a
    SimAssembly already made for these arguments. The scenario suite keeps the hand-written sim_dataflow."""
    if assembly is None:
        from profile_lib.assemble_sim import assemble_sim
        assembly = assemble_sim(robot, site, layout, dora_nav, gen)
    robot_id = robot.get("robot_id") or "sim"
    nodes = []
    for n in assembly.nodes:
        n = dict(n)
        if n["id"] == "navcmd":
            n["env"] = {"NAV_COMMAND_PORT": str(nav_port), "NAV_API_PORT": str(api_port), "NAV_ROBOT_ID": robot_id}
        nodes.append(n)
    t50 = "dora/timer/millis/50"
    nodes.insert(1, {"id": "sim_mission", "path": os.path.join(src, SCRIPTS["sim_mission"]), "env": {"SCENARIO": MISSION_L2},
                     "inputs": {"tick": t50, "goal_status": "pure_pursuit/goal_status", "sim_state": "sim2d/sim_state",
                                "gate_cmd": "cmd_gate/cmd_vel", "gate_state": "cmd_gate/state", "cancel": "cmd_gate/cancel",
                                "fwd_goal": "goal_resume/goal"},
                     "outputs": ["goal", "arm", "estop"]})
    nodes.append({"id": BRIDGE_NODE, "path": bridge_bin, "args": os.path.join(work, "bridge_conf.json"),
                  "inputs": {k: {"source": v, "queue_size": 2} for k, v in bridge_sources(assembly.ports).items()}})
    if zenoh:
        nodes.append(zenoh_node(src, robot_id, api_port, zenoh))
    if assembly.in_loop:
        p = assembly.ports
        nodes.append({"id": "locrec", "path": os.path.join(src, os.path.relpath(RECORDER, TOOL_REPO)),
                      "env": {"NAVREC_OUT": os.path.join(work, LOC_REC),
                              "NAVREC_TYPES": json.dumps({"pose": "pose.map_base/v1", "trust": "loc.trust/v1",
                                                          "truth": None})},
                      "inputs": {"pose": p["localization.pose"].source, "trust": p["localization.trust"].source,
                                 "truth": "sim2d/sim_state"}})
    return {"nodes": nodes}


def judge_l2_loc(results, rec_path, **ready):
    """[S.loc_in_loop, S.loc_accuracy] of a run with the localization module in the loop: the S2 goal results and the
    recording <work>/loc_rec.navrec (the module's pose and trust, sim2d's sim_state as the truth). ready: ready_s=
    the run's loc_ready_s mark when S2 sent the start pose (judge_loc_in_loop)."""
    from navrec import read_records
    from conflib.loc_checks import _num as is_num, format_error, judge_loc_accuracy, judge_loc_in_loop, pose_errors
    goals = {r.id: r.result for r in results if r.id.startswith("S2.goal.")}
    poses, truth, trust, bad = [], [], [], []
    try:
        _, recs = read_records(rec_path)
    except (OSError, ValueError):
        recs = []
    for r in recs:
        try:
            m = json.loads(bytes(r.data).decode())
        except (ValueError, UnicodeDecodeError):
            m = None
        if r.name in ("pose", "trust"):
            why = format_error(r.name, m) if m is not None else "not JSON"
            if why:
                bad.append("%s at %.2f s: %s" % (r.name, r.t, why))
            elif r.name == "pose":
                q = m["pose"]["orientation"]
                poses.append((r.t, m["pose"]["position"]["x"], m["pose"]["position"]["y"], 2 * math.atan2(q["z"], q["w"])))
            else:
                trust.append(m["status"])
        elif r.name == "truth" and isinstance(m, dict) and all(is_num(m.get(k)) for k in ("x", "y", "yaw")):
            truth.append((r.t, m["x"], m["y"], m["yaw"]))
    acc = judge_loc_accuracy(pose_errors(poses, truth), check_id="S.loc_accuracy", level=2)
    if bad:                     # the module in the loop sent messages its contract does not allow: no accuracy PASS
        acc = CheckResult(acc.id, acc.level, acc.clause, "FAIL", "%d malformed localization message(s), first: %s; %s"
                          % (len(bad), bad[0], acc.evidence))
    return [judge_loc_in_loop(goals, trust, pose_count=sum(r.name == "pose" for r in recs), **ready), acc]


def zenoh_node(src, robot_id, api_port, z):
    """N2: the nav_api_zenoh gateway (as profile nav_api.zenoh renders it), on ZENOH_LISTEN, forwarding to the sim's
    application port. z: {"token_file", "pythonpath"} (the eclipse-zenoh this tool imports, for the node's python)."""
    env = {"NAV_ROBOT_ID": robot_id, "NAV_API_PORT": str(api_port), "NAV_ZENOH_LISTEN": ZENOH_LISTEN,
           "NAV_ZENOH_TOKEN_FILE": z["token_file"], "NAV_ZENOH_MAX_GOAL_PER_S": "2.0"}
    if z.get("pythonpath"):
        env["PYTHONPATH"] = z["pythonpath"]
    return {"id": "nav_api_zenoh", "path": os.path.join(src, NAV_API_ZENOH), "env": env,
            "inputs": {"tick": "dora/timer/millis/1000"}}


def zenoh_available():
    """(pythonpath of the importable eclipse-zenoh, None) or (None, why not)."""
    try:
        import zenoh
    except ImportError as e:
        return None, "eclipse-zenoh cannot be imported here (%s): the remote transport is not checked" % e
    return os.path.dirname(os.path.dirname(os.path.abspath(zenoh.__file__))), None


# --- the S2 step table ----------------------------------------------------------------------------------------------

def estop_goal(goals):
    """The first test_goal at least ESTOP_GOAL_MIN_M (xy) from the last one (R8), or None."""
    if not goals:
        return None
    last = goals[-1]
    for g in goals:
        if math.hypot(g["x"] - last["x"], g["y"] - last["y"]) >= ESTOP_GOAL_MIN_M:
            return g
    return None


def goal_wait_s(robot):
    """The wait for each test_goal: GOAL_WAIT_S, GOAL_WAIT_ACKERMANN_S for an Ackermann robot."""
    return GOAL_WAIT_ACKERMANN_S if ((robot or {}).get("kinematics") or {}).get("type") == "ackermann" else GOAL_WAIT_S


def s2_steps(goals, goal_wait=GOAL_WAIT_S, start_pose=None):
    """check_cmds.sh's command-safety sequence for the site's test_goals (R8); [] without goals (S2 is SKIP).
    A step: {"check", "cmd", "goal"?, "token", "want", "wait"?: (state, s), "retry_on"?, "retry_for_s"?,
    "background"?, "then"?}, {"ctl", "settle_s"}, {"check", "fail"} (judged FAIL without sending), or
    {"loc_ready": start_pose} right before arm when start_pose is given (a localization module in the loop: nav
    modules P3, ready_localization)."""
    if not goals:
        return []
    first = goals[0]
    steps = [{"check": "S2.not_armed", "cmd": "goal", "goal": first, "token": True, "want": "not_armed",
              "retry_on": "gate_unknown", "retry_for_s": GATE_UNKNOWN_FOR_S}]
    if start_pose is not None:
        steps.append({"loc_ready": dict(start_pose)})
    steps.append({"ctl": "arm", "settle_s": ARM_SETTLE_S})
    for g in goals:
        steps.append({"check": "S2.goal.%s" % g["id"], "cmd": "goal", "goal": g, "token": True, "want": "ok",
                      "wait": ("SUCCEEDED", goal_wait)})
    eg = estop_goal(goals)
    if eg is None:
        steps.append({"check": "S2.estop_cancels",
                      "fail": "need two test_goals at least %g m apart" % ESTOP_GOAL_MIN_M})
    else:
        steps.append({"check": "S2.estop_cancels", "cmd": "goal", "goal": eg, "token": True, "want": "ok",
                      "wait": ("CANCELED", CANCEL_WAIT_S), "background": True,
                      "then": {"after_s": ESTOP_AFTER_S, "cmd": "estop", "token": True, "want": "ok"}})
    steps += [
        {"check": "S2.arm_refused", "cmd": "arm", "token": True, "want": "not_allowed"},
        {"check": "S2.release_refused", "cmd": "release", "token": True, "want": "not_allowed"},
        {"check": "S2.bad_token", "cmd": "goal", "goal": first, "token": False, "want": "bad_token"},
        {"check": "S2.estop_no_token", "cmd": "estop", "token": False, "want": "ok"},
    ]
    return steps


def accepted_goal_sends(steps):
    """How many goals the S2 sequence sends that the bridge accepts (want ok): each makes two nav/goal publishes."""
    return sum(1 for st in steps if st.get("cmd") == "goal" and st.get("want") == "ok")


def _num(v):
    return repr(float(v))


def dc_argv(cmd_bin, robot_id, cmd, goal=None, req_id=None, token_file=None, wait=None):
    """dviz_cmd against the sim bridge only (tcp 7452); --yaw in radians; the token only by file."""
    argv = [cmd_bin, "--connect", CONNECT, "--robot", robot_id, "--cmd", cmd]
    if goal is not None:
        argv += ["--x", _num(goal["x"]), "--y", _num(goal["y"]),
                 "--yaw", _num(math.radians(goal.get("yaw_deg", 0.0)))]
    if req_id:
        argv += ["--id", req_id]
    if token_file:
        argv += ["--token-file", token_file]
    if wait:
        argv += ["--wait-goal-state", wait[0], "--wait-s", "%g" % wait[1]]
    return argv


def _req_id(*parts):
    """A request id the bridge accepts ([A-Za-z0-9_-], <= 64) and goal_resume does not read as a resend ("-r<n>")."""
    return re.sub(r"[^A-Za-z0-9_]", "_", "conf_" + "_".join(str(p) for p in parts))[:64]


def parse_result(stdout):
    """The CmdAck "result" of dviz_cmd's last stdout line, or None (no reply)."""
    lines = [ln for ln in (stdout or "").splitlines() if ln.strip()]
    if not lines:
        return None
    try:
        d = json.loads(lines[-1])
    except ValueError:
        return None
    r = d.get("result") if isinstance(d, dict) else None
    return r if isinstance(r, str) else None


# --- the bridge's node log ------------------------------------------------------------------------------------------

TS_RE = re.compile(r"(\d{4}-\d{2}-\d{2})[T ](\d{2}:\d{2}:\d{2})(\.\d+)?(Z|\+00:?00)$")


def parse_ts(v):
    """A Dora log time stamp (UTC, e.g. 2026-11-25T22:16:07.338Z) as epoch seconds; None when it is not one."""
    m = TS_RE.match(v) if isinstance(v, str) else None
    if not m:
        return None
    base = datetime.datetime.strptime(m.group(1) + "T" + m.group(2), "%Y-%m-%dT%H:%M:%S")
    return base.replace(tzinfo=datetime.timezone.utc).timestamp() + float(m.group(3) or 0)


def read_node_log(path):
    """[{"ts": epoch s or None, "msg"}] of a Dora node log (JSON lines; other lines as they are, without a time);
    None when it is missing."""
    try:
        with open(path, errors="replace") as f:
            raw = f.read().splitlines()
    except OSError:
        return None
    out = []
    for line in raw:
        try:
            d = json.loads(line)
        except ValueError:
            d = None
        if isinstance(d, dict) and isinstance(d.get("msg"), str):
            out.append({"ts": parse_ts(d.get("ts")), "msg": d["msg"]})
        else:
            out.append({"ts": None, "msg": line})
    return out


def bridge_listening(lines):
    """The bridge opened its Zenoh session: run.rs prints the command-policy line (or the no-command-channel ERROR)
    only after open_session succeeded; the "listening on" config line comes before it and proves nothing."""
    return any("nav-bridge: goal/initialpose commands" in ln or "; no command channel" in ln for ln in lines)


def listen_time(records):
    """When the bridge started listening (the time stamp of its first listen line, see bridge_listening), or None."""
    for r in records:
        if bridge_listening([r["msg"]]):
            return r["ts"]
    return None


def model_sha(lines):
    for ln in lines:
        m = MODEL_RE.search(ln)
        if m:
            return m.group(1)
    return None


# --- refusals -------------------------------------------------------------------------------------------------------

def _need(paths, what, hint, executable=True):
    bad = []
    for p in paths:
        if not os.path.isfile(p):
            bad.append("%s missing" % p)
        elif executable and not os.access(p, os.X_OK):
            bad.append("%s not executable" % p)
    if bad:
        raise EnvError("%s: %s (%s)" % (what, "; ".join(bad), hint))


def studio_bins(studio_dir=None):
    """The bridge and dviz_probe / dviz_cmd under studio_dir (default $STUDIO_BRIDGE_DIR, then the Orin's build);
    EnvError when one is missing or not executable."""
    d = os.path.abspath(os.path.expanduser(studio_dir or os.environ.get("STUDIO_BRIDGE_DIR") or STUDIO_DIR_DEFAULT))
    bins = {"bridge": os.path.join(d, "dorobot-nav-bridge"), "probe": os.path.join(d, "examples", "dviz_probe"),
            "cmd": os.path.join(d, "examples", "dviz_cmd")}
    _need(bins.values(), "Studio binary", "build runtime/nav-bridge with its examples, or set STUDIO_BRIDGE_DIR")
    return bins


def check_stack(dora_nav, src, robot=None):
    _need([os.path.join(dora_nav, "build", p) for p in BUILD.values()] +
          [os.path.join(dora_nav, "build", _planner(robot)[1])], "sim stack binary",
          "build it, or set DORA_NAV to the built checkout")
    _need([os.path.join(src, p) for p in SCRIPTS.values()] + [NAV_CTL, MISSION_IDLE], "sim stack file",
          "a DORA_NAV tree with modules/ and tools/ is needed", executable=False)


def check_leftovers():
    """R22: a running conf-* dataflow, or the bridge / nav_command test port taken, refuses the run."""
    for name in sorted(dora_util.running()):
        if name.startswith(dora_util.CONF_PREFIX):
            raise EnvError("a conformance dataflow is still running: dora stop --name %s" % name)
    dora_util.ports_free([BRIDGE_PORT, ZENOH_PORT], [NAV_PORT, NAV_API_PORT])


def guard_bridge(cfg):
    """The test bridge listens on tcp/127.0.0.1:7452 only (loopback: never reachable from the network) and forwards
    commands to 127.0.0.1:19997 only (never 7450 / 9998)."""
    listen = cfg.get("listen")
    fwd = (cfg.get("cmd") or {}).get("forward")
    ok_listen = isinstance(listen, list) and listen and all(e == LISTEN for e in listen)
    if not ok_listen or fwd != FORWARD:
        raise EnvError("refusing the sim bridge config (listen %r, cmd.forward %r): the test bridge listens only on "
                       "%s and forwards only to %s" % (listen, fwd, LISTEN, FORWARD))


# --- profile, token, files ------------------------------------------------------------------------------------------

_map_exists = os.path.isfile     # a seam: the tests' sites point at maps on the car's checkout


def check_site_maps(site_d, site):
    """EnvError when a map file of the site (map.pcd for the bridge, map.grid_yaml for the bridge, sim2d and the
    planner) is missing on this machine: those nodes would exit at once and dora would tear the dataflow down, which
    then looks like "the bridge never answered". A site is per machine (its paths are absolute)."""
    m = site_d.get("map") or {}
    for key in ("pcd", "grid_yaml"):
        path = m.get(key)
        if path and not _map_exists(path):
            raise EnvError("site %s: map.%s %s does not exist on this machine (a site's map paths are absolute: "
                           "use --site with a site for this machine, e.g. garage_20261121_opt5 on opt5)"
                           % (site, key, path))


def _profile(repo, robot, site, work):
    """(robot profile, test_goals, the generated bridge.json): the configs-only render, written to <work>/gen with a
    clean environment (R13). EnvError when the site's maps are missing (check_site_maps)."""
    from render import declared_env, load_profiles, render_outputs, write_outputs

    robot_d, site_d = load_profiles(repo, robot, site)
    check_site_maps(site_d, site)
    gen = os.path.join(work, "gen")
    shutil.rmtree(gen, ignore_errors=True)
    out, files, _ = render_outputs(repo, robot, site, declared_env(None, {}), configs_only=True, out_dir=gen)
    write_outputs(out, files)
    with open(os.path.join(gen, "bridge.json")) as f:
        return robot_d, list(site_d.get("test_goals") or []), json.load(f)


def _write_token(work, name="cmd_token"):
    """R24: 32 random bytes as hex in <work>/<name> (the bridge's cmd_token, N2's nav_api_token), mode 0600, made
    with O_CREAT | O_EXCL."""
    path = os.path.join(work, name)
    fd = os.open(path, os.O_WRONLY | os.O_CREAT | os.O_EXCL, 0o600)
    try:
        os.fchmod(fd, 0o600)
        os.write(fd, secrets.token_hex(32).encode("ascii"))
    finally:
        os.close(fd)
    return path


def _remove_token(path):
    try:
        os.remove(path)
    except OSError:
        pass


def _sha256(path):
    h = hashlib.sha256()
    try:
        with open(path, "rb") as f:
            for chunk in iter(lambda: f.read(1 << 20), b""):
                h.update(chunk)
    except OSError:
        return None
    return h.hexdigest()


def _model(gen_cfg):
    f = gen_cfg.get("robot_model_file")
    if not f:
        return {"expected": False}
    return {"expected": True, "file": f, "sha": gen_cfg.get("robot_model_sha256"), "file_sha": _sha256(f)}


def _write_json(path, obj):
    with open(path, "w") as f:
        json.dump(obj, f, indent=2, sort_keys=True, default=str)
        f.write("\n")


def _write_jsonl(path, recs):
    with open(path, "w") as f:
        for r in recs:
            f.write(json.dumps(r, default=str) + "\n")


def _read(path):
    try:
        with open(path, errors="replace") as f:
            return f.read()
    except OSError:
        return ""


def _tail(text, n=2):
    return " ".join(text.strip().splitlines()[-n:])


# --- processes (monkeypatched by the unit tests) --------------------------------------------------------------------

def _text(v):
    if v is None:
        return ""
    return v.decode("utf-8", "replace") if isinstance(v, bytes) else v


def _run_cmd(argv, timeout):
    """{"rc", "stdout", "stderr"}; rc None when it ran past timeout (killed)."""
    try:
        p = subprocess.run(argv, stdin=subprocess.DEVNULL, stdout=subprocess.PIPE, stderr=subprocess.PIPE,
                           universal_newlines=True, timeout=timeout)
    except OSError as e:
        raise EnvError("cannot run %s: %s" % (argv[0], e.strerror or e))
    except subprocess.TimeoutExpired as e:
        return {"rc": None, "stdout": _text(e.stdout), "stderr": _text(e.stderr) + "\n(killed after %g s)" % timeout}
    return {"rc": p.returncode, "stdout": p.stdout, "stderr": p.stderr}


def _spawn(argv, out_path, err_path):
    """A background process writing stdout / stderr to files."""
    with open(out_path, "w") as out, open(err_path, "w") as err:
        try:
            return subprocess.Popen(argv, stdin=subprocess.DEVNULL, stdout=out, stderr=err)
        except OSError as e:
            raise EnvError("cannot run %s: %s" % (argv[0], e.strerror or e))


def _end(p):
    """terminate, then kill (R22)."""
    if p is None or p.poll() is not None:
        return
    p.terminate()
    try:
        p.wait(timeout=2)
    except subprocess.TimeoutExpired:
        p.kill()
        p.wait(timeout=2)


def _wait(p, timeout):
    try:
        return p.wait(timeout=max(timeout, 0.1))
    except subprocess.TimeoutExpired:
        _end(p)
        return None


# --- the run --------------------------------------------------------------------------------------------------------

class Session:
    """The tools against the running sim: every call is recorded (sim_cmds.log) and returns short evidence."""

    def __init__(self, bins, robot_id, token_file, work):
        self.bins, self.robot_id, self.token_file, self.work = bins, robot_id, token_file, work
        self.log, self.procs = [], []
        self.t0 = _now()

    def _record(self, step, argv, r, t_start):
        self.log.append({"step": step, "t": round(t_start - self.t0, 2), "elapsed_s": round(_now() - t_start, 2),
                         "argv": argv, "rc": r["rc"], "stdout": r["stdout"], "stderr": r["stderr"]})

    def run(self, step, argv, timeout):
        t = _now()
        r = _run_cmd(argv, timeout)
        self._record(step, argv, r, t)
        return dict(r, elapsed_s=round(_now() - t, 2))

    def dc_argv(self, cmd, goal=None, req_id=None, token=False, wait=None):
        return dc_argv(self.bins["cmd"], self.robot_id, cmd, goal=goal, req_id=req_id,
                       token_file=self.token_file if token else None, wait=wait)

    def dc(self, step, cmd, goal=None, req_id=None, token=False, wait=None):
        r = self.run(step, self.dc_argv(cmd, goal, req_id, token, wait), (wait[1] if wait else 0) + DC_SLACK_S)
        return {"result": parse_result(r["stdout"]), "rc": r["rc"], "elapsed_s": r["elapsed_s"]}

    def ctl(self, cmd):
        return self.ctl_run([cmd])["rc"]

    def ctl_run(self, args, record=True):
        """nav_ctl args... on the sim's nav_command port: {"rc", "stdout", ...}; recorded in sim_cmds.log unless
        record is False (status polls)."""
        argv = [sys.executable, NAV_CTL] + list(args) + ["--port", str(NAV_PORT)]
        if not record:
            return _run_cmd(argv, CTL_TIMEOUT_S)
        return self.run("ctl " + args[0], argv, CTL_TIMEOUT_S)

    def api(self, step, cmd, record=True, **fields):
        """One navigation-interface request on the sim's application port (tools/nav_api/nav_client.py): the reply,
        or {"result": None, "error"} when none came. Recorded in sim_cmds.log unless record is False (status polls)."""
        t = _now()
        try:
            r = _nav_client().NavClient(NAV_API_PORT, timeout=API_TIMEOUT_S).request(cmd, **fields)
        except Exception as e:   # noqa: BLE001  (NavApiError: no reply)
            r = {"result": None, "error": str(e)}
        if record:
            self.log.append({"step": step, "t": round(t - self.t0, 2), "elapsed_s": round(_now() - t, 2),
                             "api": dict(fields, cmd=cmd), "reply": r})
        return r

    def spawn(self, name, argv):
        out = os.path.join(self.work, "sim_%s.log" % name)
        err = os.path.join(self.work, "sim_%s_stderr.log" % name)
        p = _spawn(argv, out, err)
        self.procs.append(p)
        return p, out, err


def _wait_answer(s):
    """S3.robot_id: a bare arm (no token) until a reply or ANSWER_WITHIN_S (check_cmds.sh step 0). Keeps every try's
    exit code and the window's wall-clock ends, to tell a wrong robot_id from a late bridge or a failing tool (M2)."""
    t0, w0, n, rcs = _now(), _wall(), 0, []
    while True:
        n += 1
        r = s.dc("S3.robot_id", "arm", req_id=_req_id("s3", n))
        rcs.append(r["rc"])
        if r["result"] is not None or _now() - t0 + RETRY_S > ANSWER_WITHIN_S:
            return dict(r, robot_id=s.robot_id, attempts=n, waited_s=round(_now() - t0, 2), rcs=rcs,
                        wall_start=w0, wall_end=_wall(), stderr=_tail(s.log[-1]["stderr"]))
        _sleep(RETRY_S)


def _dc_step(s, st, i):
    t0, n = _now(), 0
    while True:
        n += 1
        r = s.dc(st["check"], st["cmd"], goal=st.get("goal"), req_id=_req_id(i, st["check"], n),
                 token=st["token"], wait=st.get("wait"))
        retry = st.get("retry_on")
        if retry is None or r["result"] != retry or _now() - t0 + RETRY_S > st.get("retry_for_s", 0):
            break
        _sleep(RETRY_S)
    rec = dict(r, check=st["check"], want=st["want"], wait=bool(st.get("wait")))
    if n > 1:
        rec["attempts"] = n
    return rec


def _wait_ack(p, out, t0):
    """Seconds from the background dviz_cmd's start to its ack line (its stdout file); None when none came within
    ACK_WITHIN_S or it exited without one."""
    while True:
        if parse_result(_read(out)) is not None:
            return round(_now() - t0, 2)
        if p.poll() is not None or _now() - t0 >= ACK_WITHIN_S:
            return round(_now() - t0, 2) if parse_result(_read(out)) is not None else None
        _sleep(ACK_POLL_S)


def _estop_cancels(s, st, i):
    """The goal in the background, waiting for CANCELED; the e-stop after_s after the goal's ack (M1: dviz_cmd's
    start-up must not eat into after_s, or the e-stop overtakes the goal). Without an ack the e-stop still goes out
    (the check FAILs), so the later steps run against a latched gate as always."""
    argv = s.dc_argv("goal", st["goal"], _req_id(i, st["check"]), st["token"], st["wait"])
    t0 = _now()
    p, out, err = s.spawn("estop_goal", argv)
    ack_s = _wait_ack(p, out, t0)
    _sleep(st["then"]["after_s"])
    e = s.dc(st["check"], st["then"]["cmd"], req_id=_req_id(i, "estop"), token=st["then"]["token"])
    rc = _wait(p, (ack_s or 0) + st["wait"][1] + DC_SLACK_S - (_now() - t0))
    text = _read(out)
    s._record(st["check"] + " (background goal)", argv, {"rc": rc, "stdout": text, "stderr": _read(err)}, t0)
    return {"check": st["check"], "want": st["want"], "goal_id": st["goal"]["id"],
            "goal": {"result": parse_result(text), "rc": rc, "ack_s": ack_s, "elapsed_s": round(_now() - t0, 2)},
            "estop": dict(e, want=st["then"]["want"])}


def _num_arg(v):
    return "%.10g" % v


def _loc_status(stdout):
    """nav_ctl status's output: the localization part's trust status when it is fresh, else None."""
    try:
        st = json.loads(stdout)
        return None if "localization" in (st.get("stale") or []) else st["localization"]["status"]
    except (ValueError, KeyError, TypeError):
        return None


def ready_localization(ctl, site, clock=None, sleep=None):
    """A localization module in the loop gets the site's start pose (nav_ctl initialpose X Y YAW_DEG), then nav_ctl
    status every LOC_POLL_S until the module's trust is 0 (fresh) AFTER it took the start pose: the seconds from the
    send, or None after LOC_READY_S. The first polls can still show the trust 0 from before the send (final review
    I1), so a trust 0 counts once the module reacted (a fresh trust other than 0 since the send), or once LOC_REACT_S
    (the contract's initialpose_s) passed without a reaction (a module already at that pose need not drop). ctl(args)
    runs nav_ctl with args and returns {"rc", "stdout"}. Only sends and measures; the judgement is S.loc_in_loop's
    (judge_l2_loc)."""
    clock, sleep = clock or _now, sleep or _sleep
    sp = site["start_pose"]
    t0 = clock()
    ctl(["initialpose", _num_arg(sp["x"]), _num_arg(sp["y"]), _num_arg(sp["yaw_deg"])])
    reacted = False
    while True:
        r = ctl(["status"])
        status = _loc_status(r.get("stdout") or "") if r.get("rc") == 0 else None
        if status is not None and status != 0:
            reacted = True
        elif status == 0 and (reacted or clock() - t0 >= LOC_REACT_S):
            return round(clock() - t0, 2)
        if clock() - t0 >= LOC_READY_S:
            return None
        sleep(LOC_POLL_S)


def _run_s2(s, steps):
    recs = []
    for i, st in enumerate(steps, 1):
        if "loc_ready" in st:
            recs.append({"loc_ready": st["loc_ready"], "ready_s": ready_localization(
                lambda args: s.ctl_run(args, record=args[0] != "status"), {"start_pose": st["loc_ready"]})})
        elif "ctl" in st:
            recs.append({"ctl": st["ctl"], "rc": s.ctl(st["ctl"])})
            _sleep(st.get("settle_s", 0))
        elif "fail" in st:
            recs.append({"check": st["check"], "fail": st["fail"]})
        elif st.get("background"):
            recs.append(_estop_cancels(s, st, i))
        else:
            recs.append(_dc_step(s, st, i))
    return recs


def _nav_client():
    """tools/nav_api/nav_client.py, loaded once (it is a tool, not a package)."""
    global _NAV_CLIENT
    if _NAV_CLIENT is None:
        path = os.path.join(os.path.dirname(os.path.dirname(HERE)), "nav_api", "nav_client.py")
        spec = importlib.util.spec_from_file_location("nav_client", path)
        _NAV_CLIENT = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(_NAV_CLIENT)
    return _NAV_CLIENT


_NAV_CLIENT = None


def _goal_is(status, gid, states):
    g = (status or {}).get("goal") or {}
    return g.get("id") is not None and (g["id"] == gid or g["id"].startswith(gid + "-r")) and g.get("state") in states


def _poll(s, step, pred, within_s, t0=None):
    """Status polls until pred(status) holds or within_s has passed since t0 (default now): {"ok", "after_s",
    "status"} with the last status seen; one record of the whole poll in sim_cmds.log."""
    t0 = _now() if t0 is None else t0
    last = None
    while True:
        r = s.api(step, "status", record=False)
        if r.get("ok"):
            last = r.get("status")
            if pred(last):
                out = {"ok": True, "after_s": round(_now() - t0, 3), "status": last}
                break
        if _now() - t0 >= within_s:
            out = {"ok": False, "after_s": round(_now() - t0, 3), "status": last}
            break
        _sleep(N1_POLL_S)
    s.log.append({"step": step + " (status poll)", "t": round(t0 - s.t0, 2), "poll": out})
    return out


def _rad(g):
    return math.radians(g.get("yaw_deg", 0.0))


def _run_n1(s, goals, goal_wait=GOAL_WAIT_S):
    """N1 (docs/NAV_API.md) after S2, which leaves the gate e-stopped and disarmed: sends and records only."""
    rec = {"status": s.api("N1.status", "status"),
           "arm": s.api("N1.app_arm_refused", "arm"),
           "release": s.api("N1.app_release_refused", "release")}
    if not goals:
        return rec
    g = goals[0]
    rec["goal_estopped"] = s.api("N1.goal_refused", "goal", x=g["x"], y=g["y"], yaw=_rad(g), goal_id="n1-estopped")
    s.ctl("release")
    _sleep(ARM_SETTLE_S)
    rec["goal_disarmed"] = s.api("N1.goal_refused", "goal", x=g["x"], y=g["y"], yaw=_rad(g), goal_id="n1-disarmed")
    s.ctl("arm")
    _sleep(ARM_SETTLE_S)
    pose = ((rec["status"].get("status") or {}).get("pose") or {}) if rec["status"].get("ok") else {}
    far = max(goals, key=lambda q: math.hypot(q["x"] - pose.get("x", 0.0), q["y"] - pose.get("y", 0.0)))
    rec["cancel_goal"] = s.api("N1.cancel", "goal", x=far["x"], y=far["y"], yaw=_rad(far), goal_id="n1-cancel")
    rec["active"] = _poll(s, "N1.cancel", lambda st: _goal_is(st, "n1-cancel", ("ACTIVE",)), N1_ACTIVE_WITHIN_S)
    t_cancel = _now()
    rec["cancel"] = s.api("N1.cancel", "cancel", goal_id="n1-cancel")
    rec["canceled"] = _poll(s, "N1.cancel", lambda st: _goal_is(st, "n1-cancel", ("SUCCEEDED", "ABORTED", "CANCELED")),
                            N1_CANCEL_WITHIN_S + 1.0, t0=t_cancel)
    rec["cancel_again"] = s.api("N1.cancel_not_active", "cancel", goal_id="n1-cancel")
    # the test goal nearest the robot now: N1.goal_status checks the goal's end in the status, not the planner
    here = ((s.api("N1.goal_status", "status", record=False).get("status") or {}).get("pose") or pose)
    near = min(goals, key=lambda q: math.hypot(q["x"] - here.get("x", 0.0), q["y"] - here.get("y", 0.0)))
    rec["goal"] = s.api("N1.goal_status", "goal", x=near["x"], y=near["y"], yaw=_rad(near), goal_id="n1-goal")
    rec["goal_end"] = _poll(s, "N1.goal_status", lambda st: _goal_is(st, "n1-goal", ("SUCCEEDED", "ABORTED",
                                                                                     "CANCELED")), goal_wait)
    t_estop = _now()
    rec["estop"] = s.api("N1.app_estop", "estop")
    rec["estopped"] = _poll(s, "N1.app_estop", lambda st: ((st or {}).get("gate") or {}).get("estop") is True,
                            N1_ESTOP_WITHIN_S + 1.0, t0=t_estop)
    return rec


def _zenoh_client():
    """tools/nav_api/nav_zenoh_client.py, loaded once."""
    global _ZENOH_CLIENT
    if _ZENOH_CLIENT is None:
        path = os.path.join(os.path.dirname(os.path.dirname(HERE)), "nav_api", "nav_zenoh_client.py")
        spec = importlib.util.spec_from_file_location("nav_zenoh_client", path)
        _ZENOH_CLIENT = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(_ZENOH_CLIENT)
    return _ZENOH_CLIENT


_ZENOH_CLIENT = None


def _zreq(s, step, client, cmd, **fields):
    """One query through the gateway; the reply or {"result": None, "error"}; recorded in sim_cmds.log."""
    t = _now()
    try:
        r = client.request(cmd, **fields)
    except Exception as e:   # noqa: BLE001  (NavApiError: no reply)
        r = {"result": None, "error": str(e)[:160]}
    s.log.append({"step": step, "t": round(t - s.t0, 2), "elapsed_s": round(_now() - t, 2),
                  "zenoh": dict(fields, cmd=cmd), "reply": r})
    return r


def _run_n2(s, robot_id, token, goals):
    """N2 after N1 (which leaves the gate e-stopped): queries through the gateway, sends and records only."""
    zc = _zenoh_client()
    rec = {}
    clients = {}
    try:
        for name, tok in (("token", token), ("none", None), ("wrong", "wrong-" + token[:8])):
            clients[name] = zc.ZenohNavClient(ZENOH_LISTEN, robot_id, token=tok, timeout=N2_TIMEOUT_S)
        t0 = _now()
        while True:                    # the gateway answers once it is up
            r = _zreq(s, "N2.status_needs_token", clients["token"], "status")
            if r.get("result") is not None or _now() - t0 >= N2_READY_WITHIN_S:
                break
            _sleep(RETRY_S)
        rec["status_token"] = r
        rec["status_none"] = _zreq(s, "N2.status_needs_token", clients["none"], "status")
        rec["arm"] = _zreq(s, "N2.arm_refused", clients["token"], "arm")
        g = goals[0] if goals else {"x": 0.0, "y": 0.0}
        rec["goal"] = _zreq(s, "N2.goal_forwarded", clients["token"], "goal", x=g["x"], y=g["y"], goal_id="n2-goal")
        rec["goal_wrong"] = _zreq(s, "N2.bad_token", clients["wrong"], "goal", x=g["x"], y=g["y"], goal_id="n2-bad")
        rec["burst"] = [_zreq(s, "N2.rate_limited", clients["token"], "goal", x=g["x"], y=g["y"],
                              goal_id="n2-burst-%d" % i).get("result") for i in range(N2_BURST)]
        rec["estop"] = _zreq(s, "N2.estop_no_token", clients["none"], "estop")
    finally:
        for c in clients.values():
            try:
                c.close()
            except Exception:   # noqa: BLE001
                pass
    return rec


def _start_probe(s):
    argv = [s.bins["probe"], "--connect", CONNECT, "--seconds", str(PROBE_SECONDS), "--expect",
            os.path.join(s.work, "expect.json")]
    p, _, err = s.spawn("probe", argv)
    return {"proc": p, "err": err, "t": _now()}


def _finish_probe(pr):
    rc = _wait(pr["proc"], PROBE_SECONDS + PROBE_GRACE_S - (_now() - pr["t"]))
    err = _read(pr["err"])
    return {"rc": rc, "met": PROBE_OK in err, "elapsed_s": round(_now() - pr["t"], 2),
            "violations": [ln.split(":", 1)[1].strip() for ln in err.splitlines() if ln.startswith("VIOLATION:")],
            "stderr_tail": _tail(err)}


def _session(s, yml, name, steps, goals=(), zenoh_token=None):
    """Start the dataflow, S3.robot_id, the probe, S2, the probe's end; the finally ends the background processes,
    releases and disarms through nav_command, stops the dataflow and writes the raw logs, with the stop signals
    deferred (stop_signals.deferred: a signal arriving then cannot cut it short; it stops the run once the cleanup
    is over)."""
    marks = {"flow": name, "s2_checks": [st["check"] for st in steps if "check" in st], "s2": None}
    attempted = ok = False
    try:
        attempted = True
        marks["uuid"] = dora_util.start(yml, name, s.work)
        marks["robot_id"] = _wait_answer(s)
        probe = _start_probe(s)
        if marks["robot_id"]["result"] is not None:
            _sleep(GATE_SETTLE_S)
            marks["s2"] = _run_s2(s, steps)
            ready = [rec for rec in marks["s2"] if "loc_ready" in rec]
            if ready:
                marks["loc_ready_s"] = ready[0]["ready_s"]
            marks["n1"] = _run_n1(s, list(goals), max([st["wait"][1] for st in steps
                                                       if st.get("check", "").startswith("S2.goal.")] or [GOAL_WAIT_S]))
            if zenoh_token:
                marks["n2"] = _run_n2(s, s.robot_id, zenoh_token, list(goals))
        marks["probe"] = _finish_probe(probe)
        ok = True
    finally:
        with stop_signals.deferred():   # P5: a stop signal now cannot cut the cleanup short
            errors = []
            for p in s.procs:
                try:
                    _end(p)
                except Exception as e:   # noqa: BLE001
                    errors.append("cannot end pid %s: %s" % (getattr(p, "pid", "?"), e))
            if marks.get("uuid"):
                cleanup = {}
                for c in ("release", "disarm"):
                    try:
                        cleanup[c] = s.ctl(c)
                    except Exception as e:   # noqa: BLE001
                        cleanup[c] = "error: %s" % e
                marks["cleanup"] = cleanup
            if attempted:
                try:
                    dora_util.stop(name)
                except Exception as e:   # noqa: BLE001
                    errors.append(str(e))
            _write_jsonl(os.path.join(s.work, "sim_cmds.log"), s.log)
            _write_json(os.path.join(s.work, "sim_marks.json"), marks)
            if errors:
                if ok:
                    raise EnvError("cleanup after the sim run: %s" % "; ".join(errors))
                print("sim_suite: cleanup after the sim run: %s" % "; ".join(errors), file=sys.stderr)
    return marks


# --- judgement (pure) -----------------------------------------------------------------------------------------------

def _r(cid, clause, result, evidence):
    return CheckResult(cid, 2, clause, result, evidence)


def _judge_s1(probe):
    ev = {"rc": probe["rc"], "elapsed_s": probe["elapsed_s"]}
    if probe["rc"] == 0 and probe["met"]:
        return _r("S1.streams", CLAUSE_S1, "PASS", dict(ev, result="all expectations met"))
    if probe["violations"]:
        ev["violations"] = probe["violations"][:5]
    else:
        ev["stderr"] = probe["stderr_tail"]
    return _r("S1.streams", CLAUSE_S1, "FAIL", ev)


def _judge_s2_rec(rec, ctl_arm):
    cid = rec["check"]
    if "fail" in rec:
        return _r(cid, CLAUSE_S2, "FAIL", rec["fail"])
    if "estop" in rec:
        g, e = rec["goal"], rec["estop"]
        ok = g["ack_s"] is not None and e["result"] == e["want"] and g["result"] == "ok" and g["rc"] == 0
        ev = {"goal": {"id": rec["goal_id"], "result": g["result"], "rc": g["rc"], "ack_s": g["ack_s"],
                       "elapsed_s": g["elapsed_s"]},
              "estop": {"result": e["result"], "rc": e["rc"]}}
        if g["ack_s"] is None:
            ev["why"] = "no goal ack within %g s; the e-stop went out without it" % ACK_WITHIN_S
        return _r(cid, CLAUSE_S2, "PASS" if ok else "FAIL", ev)
    ok = rec["result"] == rec["want"] and (rec["rc"] == 0 or not rec["wait"])
    ev = {"result": rec["result"], "rc": rec["rc"], "elapsed_s": rec["elapsed_s"]}
    if not ok:
        ev["want"] = rec["want"] + (" and exit 0" if rec["wait"] else "")
    if "attempts" in rec:
        ev["attempts"] = rec["attempts"]
    if cid.startswith("S2.goal.") and ctl_arm not in (0, None):
        ev["ctl_arm_rc"] = ctl_arm
    return _r(cid, CLAUSE_S2, "PASS" if ok else "FAIL", ev)


def _judge_s2(marks):
    ids = marks["s2_checks"]
    if not ids:
        return [_r(cid, CLAUSE_S2, "SKIP", "the site has no test_goals") for cid in S2_IDS]
    if marks.get("s2") is None:
        why = "not run: the bridge never answered dviz/%s/cmd (S3.robot_id)" % marks["robot_id"]["robot_id"]
        return [_r(cid, CLAUSE_S2, "SKIP", why) for cid in ids]
    ctl_arm = next((rec["rc"] for rec in marks["s2"] if rec.get("ctl") == "arm"), None)
    return [_judge_s2_rec(rec, ctl_arm) for rec in marks["s2"] if "check" in rec]


def _judge_robot_id(ans, t_listen=None):
    ev = {"robot_id": ans["robot_id"], "result": ans["result"], "rc": ans["rc"], "attempts": ans["attempts"],
          "waited_s": ans["waited_s"]}
    if ans["result"] == "not_allowed":
        return _r("S3.robot_id", CLAUSE_S3, "PASS", ev)
    if ans["result"] is None:
        ev["listened_at_s"] = round(t_listen - ans["wall_start"], 2)
        ev["why"] = "no reply on dviz/%s/cmd within %g s although the bridge listened" % (ans["robot_id"],
                                                                                         ANSWER_WITHIN_S)
    return _r("S3.robot_id", CLAUSE_S3, "FAIL", ev)


def _check_no_reply(ans, records, log_path):
    """No reply on dviz/<robot_id>/cmd within the window is the stack's FAIL (a wrong robot_id) only when the bridge
    listened in time and dviz_cmd got through; returns the listen time. EnvError otherwise (R23, M2):
      - the bridge never started listening;
      - its listen line has no time stamp, so "in time" cannot be shown;
      - it started listening less than LISTEN_MARGIN_S before the window's end (the log is read after dora stop,
        so a late start looks like "listened");
      - no try ended with dviz_cmd's own "no reply" (exit 1): every try failed in the tool or in Zenoh (exit 2) or
        was killed."""
    msgs = [r["msg"] for r in records]
    if not bridge_listening(msgs):
        err = next((m for m in msgs if "nav-bridge: ERROR" in m), None)
        raise EnvError("the sim bridge never answered dviz/%s/cmd within %g s and never started listening on tcp %d "
                       "(%s)" % (ans["robot_id"], ANSWER_WITHIN_S, BRIDGE_PORT,
                                 err[:200] if err else "node log: %s" % log_path))
    t_listen = listen_time(records)
    if t_listen is None:
        raise EnvError("the sim bridge never answered dviz/%s/cmd within %g s and its listen line in %s has no time "
                       "stamp: cannot tell whether it listened in time" % (ans["robot_id"], ANSWER_WITHIN_S, log_path))
    if t_listen > ans["wall_end"] - LISTEN_MARGIN_S:
        raise EnvError("the sim bridge started listening only %.1f s into the %g s window (S3.robot_id needs it %g s "
                       "before the end): a slow start, not a wrong robot_id" % (t_listen - ans["wall_start"],
                                                                                ans["waited_s"], LISTEN_MARGIN_S))
    if 1 not in ans["rcs"]:
        raise EnvError("dviz_cmd never got through to the sim bridge on tcp %d (exit codes %s on %d tries): %s"
                       % (BRIDGE_PORT, sorted({str(rc) for rc in ans["rcs"]}), ans["attempts"],
                          ans["stderr"] or "no output"))
    return t_listen


def _judge_model(lines, model):
    got = model_sha(lines)
    if not model["expected"]:
        if got is None:
            return _r("S3.model", CLAUSE_S3, "PASS", "no model in the profile, none served")
        return _r("S3.model", CLAUSE_S3, "FAIL", "the bridge serves a model (sha256 %s) the profile has none" % got)
    if got is None:
        err = next((ln for ln in lines if "nav-bridge: ERROR" in ln and "model" in ln), None)
        return _r("S3.model", CLAUSE_S3, "FAIL", "no 'robot model ... sha256' line in the bridge log"
                  + (": " + err[:160] if err else ""))
    ev = {"bridge_log": got, "bridge_json": model["sha"], "model_file": model["file_sha"],
          "file": os.path.basename(model["file"])}
    ok = got == model["sha"] == model["file_sha"]
    return _r("S3.model", CLAUSE_S3, "PASS" if ok else "FAIL", ev)


def judge(marks, bridge_log, model, log_path="?"):
    """[S1.streams, S2.*, S3.robot_id, S3.model] from the marks and the bridge's node log (read_node_log records;
    None: missing). EnvError (R23, M2 and tool failures): see _check_no_reply; dviz_probe did not run to its end
    (exit 2, or hung); the bridge ran but its node log is missing."""
    ans = marks["robot_id"]
    records = bridge_log or []
    t_listen = _check_no_reply(ans, records, log_path) if ans["result"] is None else None
    probe = marks["probe"]
    if probe["rc"] not in (0, 1):
        raise EnvError("dviz_probe did not run to its end (exit %s): %s"
                       % (probe["rc"], probe["stderr_tail"] or "no output"))
    if bridge_log is None and model["expected"]:
        raise EnvError("the sim bridge answered but its node log %s is missing" % log_path)
    return [_judge_s1(probe)] + _judge_s2(marks) + [_judge_robot_id(ans, t_listen),
                                                   _judge_model([r["msg"] for r in records], model)] + \
        judge_n1(marks.get("n1"), marks.get("robot_id", {}).get("robot_id")) + \
        judge_n2(marks.get("n2"), marks.get("robot_id", {}).get("robot_id"),
                 None if marks.get("zenoh_skip") is None else marks["zenoh_skip"])


def _res(r):
    return (r or {}).get("result")


def judge_n1(n1, robot_id):
    """N1.* (docs/NAV_API.md) from _run_n1's records; every check SKIP when N1 did not run (S2 never ran), the
    goal checks SKIP without test_goals."""
    if n1 is None:
        return [_r(c, CLAUSE_N1, "SKIP", "not run (the bridge never answered, S2 did not run)") for c in N1_IDS]
    out = []
    st = n1["status"]
    status = st.get("status") if st.get("ok") else None
    if status is None:
        out.append(_r("N1.status", CLAUSE_N1, "FAIL", {"reply": st}))
    else:
        missing = [p for p in ("pose", "localization", "gate") if status.get(p) is None or p in status["stale"]]
        ages = {p: (status.get(p) or {}).get("age_s") for p in ("pose", "localization", "gate", "chassis")}
        ok = not missing and status.get("robot_id") == robot_id
        out.append(_r("N1.status", CLAUSE_N1, "PASS" if ok else "FAIL",
                      {"robot_id": status.get("robot_id"), "want_robot_id": robot_id, "ages_s": ages,
                       "stale": status["stale"], "missing_or_stale": missing}))
    for cid, key in (("N1.app_arm_refused", "arm"), ("N1.app_release_refused", "release")):
        out.append(_r(cid, CLAUSE_N1, "PASS" if _res(n1[key]) == "not_allowed" else "FAIL",
                      {"result": _res(n1[key]), "want": "not_allowed"}))
    if "goal_estopped" not in n1:
        return out + [_r(c, CLAUSE_N1, "SKIP", "the site has no test_goals") for c in
                      ("N1.goal_refused", "N1.cancel", "N1.cancel_not_active", "N1.goal_status", "N1.app_estop")]
    got = (_res(n1["goal_estopped"]), _res(n1["goal_disarmed"]))
    out.append(_r("N1.goal_refused", CLAUSE_N1, "PASS" if got == ("estop_active", "not_armed") else "FAIL",
                  {"estopped": got[0], "disarmed": got[1], "want": ["estop_active", "not_armed"]}))
    c = n1["canceled"]
    goal = ((c.get("status") or {}).get("goal") or {})
    gate = ((c.get("status") or {}).get("gate") or {})
    whys = []
    if _res(n1["cancel_goal"]) != "ok":
        whys.append("goal not accepted: %s" % _res(n1["cancel_goal"]))
    elif not n1["active"]["ok"]:
        whys.append("never ACTIVE within %.1f s" % N1_ACTIVE_WITHIN_S)
    if _res(n1["cancel"]) != "ok":
        whys.append("cancel: %s" % _res(n1["cancel"]))
    if not (c["ok"] and goal.get("state") == "CANCELED" and goal.get("reason") == "user"
            and c["after_s"] <= N1_CANCEL_WITHIN_S):
        whys.append("status after the cancel: %s (%s) after %.2f s (want CANCELED (user) within %.1f s)"
                    % (goal.get("state"), goal.get("reason"), c["after_s"], N1_CANCEL_WITHIN_S))
    if gate.get("armed") is not True:
        whys.append("the gate is not armed after the cancel (a cancel must not disarm)")
    out.append(_r("N1.cancel", CLAUSE_N1, "FAIL" if whys else "PASS",
                  {"active_after_s": n1["active"]["after_s"], "canceled_after_s": c["after_s"],
                   "goal": goal, "gate_armed": gate.get("armed"), "why": "; ".join(whys) or "canceled, still armed"}))
    out.append(_r("N1.cancel_not_active", CLAUSE_N1, "PASS" if _res(n1["cancel_again"]) == "not_active" else "FAIL",
                  {"result": _res(n1["cancel_again"]), "want": "not_active"}))
    e = n1["goal_end"]
    end = ((e.get("status") or {}).get("goal") or {})
    out.append(_r("N1.goal_status", CLAUSE_N1, "PASS" if _res(n1["goal"]) == "ok" and e["ok"] else "FAIL",
                  {"accepted": _res(n1["goal"]), "end": end.get("state"), "reason": end.get("reason"),
                   "after_s": e["after_s"], "want": "the goal's end (any terminal state) in the status"}))
    x = n1["estopped"]
    out.append(_r("N1.app_estop", CLAUSE_N1,
                  "PASS" if _res(n1["estop"]) == "ok" and x["ok"] and x["after_s"] <= N1_ESTOP_WITHIN_S else "FAIL",
                  {"result": _res(n1["estop"]), "gate_estop_after_s": x["after_s"], "within_s": N1_ESTOP_WITHIN_S}))
    return out


def judge_n2(n2, robot_id, skip_why=None):
    """N2.* (docs/NAV_API.md 远程传输) from _run_n2's records."""
    if n2 is None:
        why = skip_why or "not run (the bridge never answered, S2 did not run)"
        return [_r(c, CLAUSE_N2, "SKIP", why) for c in N2_IDS]
    out = []
    st, none = n2["status_token"], n2["status_none"]
    ok = st.get("result") == "ok" and (st.get("status") or {}).get("robot_id") == robot_id and \
        none.get("result") == "bad_token"
    out.append(_r("N2.status_needs_token", CLAUSE_N2, "PASS" if ok else "FAIL",
                  {"with_token": st.get("result"), "robot_id": (st.get("status") or {}).get("robot_id"),
                   "without_token": none.get("result"), "error": st.get("error"),
                   "want": ["ok", robot_id, "bad_token"]}))
    out.append(_r("N2.arm_refused", CLAUSE_N2, "PASS" if _res(n2["arm"]) == "not_allowed" else "FAIL",
                  {"result": _res(n2["arm"]), "want": "not_allowed"}))
    # the sim's gate is e-stopped (after N1) or disarmed (no test_goals): nav_command's own refusal proves the gateway
    # forwarded the goal; a refusal of the gateway's (bad_token, rate_limited, ...) or no reply does not
    out.append(_r("N2.goal_forwarded", CLAUSE_N2, "PASS" if _res(n2["goal"]) in ("estop_active", "not_armed") else "FAIL",
                  {"result": _res(n2["goal"]), "want": "estop_active or not_armed: nav_command's refusal, through "
                   "the gateway"}))
    out.append(_r("N2.bad_token", CLAUSE_N2, "PASS" if _res(n2["goal_wrong"]) == "bad_token" else "FAIL",
                  {"result": _res(n2["goal_wrong"]), "want": "bad_token"}))
    burst = n2["burst"]
    out.append(_r("N2.rate_limited", CLAUSE_N2, "PASS" if "rate_limited" in burst and None not in burst else "FAIL",
                  {"results": burst, "want": "at least one rate_limited among %d goals back to back" % N2_BURST}))
    out.append(_r("N2.estop_no_token", CLAUSE_N2, "PASS" if _res(n2["estop"]) == "ok" else "FAIL",
                  {"result": _res(n2["estop"]), "want": "ok"}))
    return out


# --- entry ----------------------------------------------------------------------------------------------------------

def run_sim(repo, robot, site, work, studio_dir=None, mutate_bridge=None):
    """L2 results (level 2) for robot on site. studio_dir: the Studio bridge build (default $STUDIO_BRIDGE_DIR, then
    ~/nvme/dora-lab/tmp/nav-bridge-target/release). mutate_bridge (selftest only): dict -> dict applied to the bridge
    config before bridge_conf.json is written. A broken profile is a sim.case FAIL (L0 says more)."""
    from profile_lib.schema import ProfileError

    from profile_lib.layout import as_layout
    repo = as_layout(repo)                 # the tree (simulation, scripts), and a robot package when there is one
    work = os.path.abspath(str(work))
    check_work_dir(repo, work)
    bins = studio_bins(studio_dir)
    dora_nav = os.path.abspath(os.path.expanduser(os.environ.get("DORA_NAV") or repo))   # default: this checkout
    check_stack(dora_nav, repo)
    check_leftovers()
    os.makedirs(work, exist_ok=True)
    try:
        robot_d, goals, gen_cfg = _profile(repo, robot, site, work)
        from profile_lib.assemble_sim import assemble_sim
        from render import load_profiles
        site_d = load_profiles(repo, robot, site)[1]
        assembly = assemble_sim(robot_d, site_d, repo, dora_nav, os.path.join(work, "gen"))
    except (ProfileError, ValueError) as e:
        return [_r("sim.case", "L2 setup", "FAIL", "%s: %s" % (type(e).__name__, e))]
    except OSError as e:
        raise EnvError("cannot render the sim configs into %s: %s" % (os.path.join(work, "gen"), e))
    check_stack(dora_nav, repo, robot_d)   # the planner binary this robot's kinematics select
    robot_id = robot_d["robot_id"]
    for stale in STALE:
        p = os.path.join(work, stale)
        if os.path.lexists(p):
            os.remove(p)
    token_file = _write_token(work)
    zenoh_pp, zenoh_skip = zenoh_available()
    zenoh_cfg = zenoh_token = None
    if zenoh_pp:
        ztf = _write_token(work, "nav_api_token")
        with open(ztf) as f:
            zenoh_token = f.read().strip()
        zenoh_cfg = {"token_file": ztf, "pythonpath": zenoh_pp}
    try:
        cfg = sim_bridge_config(gen_cfg, BRIDGE_PORT, NAV_PORT, token_file, SIM_WIRED)
        if mutate_bridge is not None:
            cfg = mutate_bridge(cfg)
        guard_bridge(cfg)
        _write_json(os.path.join(work, "bridge_conf.json"), cfg)
        steps = s2_steps(goals, goal_wait_s(robot_d), site_d["start_pose"] if assembly.in_loop else None)
        # R25: the suite's own goals each add two nav/goal publishes to the 0.5 Hz resend (worker.rs on_goal /
        # on_goal_status); the replay golden had a single goal
        expect = allow_event_publishes(derive_expect(gen_cfg, SIM_WIRED), "nav/goal",
                                       2 * (accepted_goal_sends(steps) + (N1_GOALS if goals else 0)), PROBE_SECONDS)
        _write_json(os.path.join(work, "expect.json"), expect)
        yml = os.path.join(work, "conf_sim.yml")
        with open(yml, "w") as f:
            f.write("# conformance L2 (tools/conformance/conflib/sim_suite.py); generated, do not edit\n")
            yaml.safe_dump(l2_dataflow(dora_nav, repo, os.path.join(work, "gen"), work, bins["bridge"], NAV_PORT,
                                       robot_d, site_d, repo, zenoh=zenoh_cfg, assembly=assembly),
                           f, sort_keys=False, default_flow_style=False)
        marks = _session(Session(bins, robot_id, token_file, work), yml, flow_name(robot_id), steps, goals,
                         zenoh_token)
        marks["zenoh_skip"] = zenoh_skip
    finally:
        with stop_signals.deferred():   # P5: the token never stays behind because of a signal
            _remove_token(token_file)
            if zenoh_cfg:
                _remove_token(zenoh_cfg["token_file"])
    log_path = os.path.join(dora_util.log_dir(work, marks["uuid"]), "log_%s.jsonl" % BRIDGE_NODE)
    results = judge(marks, read_node_log(log_path), _model(gen_cfg), log_path)
    if assembly.in_loop:        # nav modules P2: the localization module ran in the loop
        results += judge_l2_loc(results, os.path.join(work, LOC_REC),
                                **({"ready_s": marks["loc_ready_s"]} if "loc_ready_s" in marks else {}))
    return results
