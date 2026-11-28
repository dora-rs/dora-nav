#!/usr/bin/env python3
"""new_kit.py <robot> [--new-driver <name>] [--repo DIR]: scaffold a robot kit (docs/ROBOT_KIT.md).

Writes robots/<robot>/robot.yaml (the Tracer Mini profile's structure and comments, every physical value TODO) and
robots/<robot>/kit.yaml (claims: 0). With --new-driver <name> it also writes
  robots/_drivers/<name>.yaml                          chassis driver description, implemented: false, with a double: block
  modules/chassis/<name>_dora/README.md                what the node must do (docs/CHASSIS_CONTRACT.md)
  modules/chassis/<name>_dora/double/fake_<name>.py    the hardware double: stdin / stdout protocol done, hardware TODO
Nothing is overwritten: when any target exists the run writes nothing and exits 2 (so does a bad name or repo).
Until every TODO is filled in, `run.py check --level 0` fails at static.profile and names the TODO fields.
Exit status: 0 written; 2 refused."""
import argparse
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.join(os.path.dirname(HERE), "profile"))

from conflib.kit import EVENTS, NOT_READY  # noqa: E402
from conflib.report import EnvError  # noqa: E402
from profile_lib.render_dataflow import ID_RE  # noqa: E402

REPO = os.path.dirname(os.path.dirname(HERE))

ROBOT_YAML = """\
# {robot}: robot profile scaffolded by tools/conformance/new_kit.py (docs/ROBOT_KIT.md). Every placeholder value is
# one you must take from the vendor's material and write HERE ONLY: tools/profile derives every node's speed caps,
# footprint, extrinsics and network settings from this file (docs/ROBOT_PROFILE.md). `run.py check --level 0` fails
# while a placeholder is left. Structure and comments follow robots/tracer_mini/robot.yaml, the reference.
# Angles in radians. All body-fixed values are in base_footprint = the point on the ground that is the body reference
# (differential robot: the turning centre; legged robot: below the body centre). Replace this sentence: say where it
# is on this robot and how you measured it.
robot: {robot}                    # must equal this directory's name
robot_id: {robot}                 # Studio / Zenoh dviz/<robot_id>/..., dataflow name prefix
# apps_dir and dataflow_name default to robot_id and <robot_id>-nav. The boot scripts are shared (apps/common/,
# NAV_APPS_DIR = apps_dir; docs/ROBOT_PROFILE.md "开机").

base:
  footprint: TODO                 # convex polygon [[x, y], ...] (>= 3 points) in base_footprint, the body outline
  base_link: TODO                 # {{xyz: [x, y, z], rpy: [0, 0, 0]}} base_link in base_footprint (or leave out)

kinematics:
  type: differential              # the only type the generator accepts
  max_linear: TODO                # m/s: the vendor's limit or the safe limit for this site (cap of controller, gate, chassis)
  max_angular: TODO               # rad/s
  min_linear: 0.0                 # walking dead band (a legged robot may need e.g. 0.2)
  rotate_to_heading: {{min_angle: 0.785}}   # rotate in place first beyond 45 deg, at max_angular
  final_heading: {{min_angular_vel: 0.15, gain: 1.5}}

chassis:
  driver: {driver}                # robots/_drivers/<driver>.yaml
  node_id: {node_id}              # id of the chassis node in the dataflow
  params: TODO                    # mapping merged into the chassis node's config, e.g. {{port: can0}}; the driver lists
                                  # the keys it requires (config.required_params)

sensors:
  lidar:
    driver: livox_mid360          # the only lidar driver the kit knows
    mount: TODO                   # {{xyz: [x, y, z], rpy: [r, p, y]}} livox_frame in base_footprint
    imu_in_lidar: {{xyz: [0.011, 0.02329, -0.04412], rpy: [0, 0, 0]}}    # Mid-360 manual
    imu_accel_unit: g
    network: {{nic: TODO, host_ip: TODO, lidar_ip: TODO}}    # the Mid-360's address and the host's

obstacles:                        # cloud_to_scan, in base_footprint
  z_band: TODO                    # [low, high] m: obstacle height range
  range: TODO                     # [near, far] m

modules:                          # tuning over each module's default file (modules/.../config/*_default.*)
  pure_pursuit:
    # Safety items: required, do not drop. The module's neutral defaults switch collision checking and the staleness
    # checks off (docs/ROBOT_PROFILE.md, "怎么加一台车"). static.rpp_safety fails without them.
    use_collision_detection: true # stop zone = footprint + 0.10 m (derived)
    stop_zone_max_points: 3
    max_allowed_time_to_collision: 1.0
    path_timeout_s: 2.5
    scan_timeout_s: 1.0
    pose_timeout_s: 0.5
    # Tuning (lookahead_dist, xy_goal_tolerance, ...): add only what differs from pure_pursuit_default.json.
    # Never write a physical value here (speed caps, footprint): it is derived from the fields above.
  astar_planner:
    inflation_radius: TODO        # m, from the footprint and the aisles; see robots/tracer_mini/robot.yaml
    goal_tolerance: TODO          # m

bringup:                          # autostart waits for a ping of sensors.lidar.network.lidar_ip and for the chassis link
  conflicting_user_units: []      # systemd user units that must not run together with this stack

# studio:                         # optional: the 3D model Studio draws (<= 4 MiB; stl, obj or glb; licence in model/NOTICE.md)
#   model:
#     file: model/{robot}.stl     # relative to this directory
#     color: [64, 64, 64, 255]
#     pose: {{xyz: [0, 0, 0], rpy: [0, 0, 0]}}   # model pose in base_footprint
"""

KIT_YAML = """\
# Conformance kit for {robot} (tools/conformance; docs/ROBOT_KIT.md). One file per robot: what level this robot
# claims and the approved deviations. The chassis double lives in the driver description
# (robots/_drivers/<driver>.yaml, double:).
kit_version: 1                    # schema version of this file
robot: {robot}                    # must equal this directory's name
stack: lio3d                      # the only stack the kit knows: LIO 3D localization + Nav2-style navigation
claims: 0                         # the level this kit asserts (0, 1, 2 or 4): a reviewer compares it with the report's
                                  # level; run.py does not enforce it. Raise it only after run.py reached that level
live:                             # L4 only (real robot, every step needs the user's go)
  max_goal_dist_m: 1.0            # `live goal` refuses a goal farther than this from the robot
exceptions: []                    # approved deviations: {{check: C7.rc_override, reason: ..., approved_by: name, date: 2026-11-25}}
                                  # An AI may propose an entry but never writes approved_by: that is the user's (or
                                  # the person the user names). An entry without approved_by counts as a FAIL.
"""

DRIVER_YAML = """\
# Chassis driver {name}, scaffolded by tools/conformance/new_kit.py (docs/ROBOT_KIT.md). NOT implemented yet.
# The node must keep docs/CHASSIS_CONTRACT.md: cmd_vel / arm / estop / tick in, odom / state out. Implement it in
# modules/chassis/{name}_dora/, then fill every placeholder value, add config: and set implemented: true.
name: {name}
kind: chassis
chassis_contract_version: 1       # docs/CHASSIS_CONTRACT.md version this driver keeps (L0 static.chassis_contract)
implemented: false
# config:                         # required once implemented: true (gen/chassis.json = default <- chassis.params <- from_profile)
#   default: modules/chassis/{name}_dora/config/{name}_default.json    # must hold cmd_timeout_s (<= 0.5), max_v, max_w
#   required_params: []           # chassis.params keys the robot profile must give
#   from_profile:                 # config key: profile field (that field is the only source)
#     max_v: kinematics.max_linear
#     max_w: kinematics.max_angular
# bringup_link_param: port        # the chassis.params key that names a network link autostart waits UP for (if any)
node:                             # the dataflow node block; its id is the profile's chassis.node_id
  path: TODO                      # e.g. ../../build/modules/chassis/{name}_dora/{name}_dora_node (relative to apps/<apps_dir>/)
  restart_policy: on-failure      # the node must come back disarmed (contract rule 1)
  restart_delay: 1.0
  max_restart_delay: 10.0
  args: "@GEN@/chassis.json"
  inputs:
    cmd_vel: cmd_gate/cmd_vel
    arm: navcmd/arm
    estop: navcmd/estop
    tick: dora/timer/millis/20
  outputs: [odom, state]
double:                           # the conformance kit's stand-in for the hardware (tools/conformance)
  program: modules/chassis/{name}_dora/double/fake_{name}.py   # relative to the repo; protocol in the program's docstring
  args: []                        # the arguments the double needs, e.g. [--iface, vcan0] ([] when none)
  bind: {{params: {{TODO: TODO}}}}   # chassis.params overrides for the test run: point the driver at the double, never at the real link
  requires: [vcan0]               # host prerequisites the runner checks first. The only value known today is vcan0 (a
                                  # SocketCAN base): for a non-CAN double (e.g. Go2 over DDS) write [] or leave it out
  events: {{{events}}}   # event: the state.reason the driver reports; base_silent is required, the others unless a C7 exception is approved
  not_ready: [{not_ready}]    # states the double can simulate in which the base reports not ready (C10). Declare at least
                                  # no_feedback (every double can: base_silent is mandatory); add low_battery only if the
                                  # hardware reports battery. Without a not_ready list C10 is SKIP and L1 is not reached,
                                  # unless an approved C10.not_ready exception exists
"""

MODULE_README = """\
# {name}_dora

Chassis node for {name} (scaffolded by tools/conformance/new_kit.py; not implemented yet).

**It must keep `docs/CHASSIS_CONTRACT.md`.** Read that file first; the L1 conformance suite (C1-C11) tests each rule
against `double/fake_{name}.py`. In short:

1. Disarmed at start and after every restart; move only after an explicit `arm`.
2. Stop on disarm, e-stop (a level signal) and command timeout (`cmd_timeout_s` <= 0.5 s), and make sure the hardware's
   last command is zero speed.
3. Disarm and report within 1.0 s when the hardware side changes (remote-control takeover, fault, link silent).
4. Disarm when the sources of `cmd_vel` / `arm` / `estop` go away (InputClosed / NodeFailed), within 1.0 s.
5. Stop before exiting on Stop, SIGTERM or SIGINT.
6. Re-arm only on a new `arm`. Refuse `arm` when the hardware is not ready (`arm_refused:<why>` in `state`).
7. `state` on every change and at least every 0.2 s: `{{"armed": bool, "reason": str, ...}}`.
8. Clamp `cmd_vel` to `max_v` / `max_w` from the config. No test-only behaviour (for example a different path when
   the link name starts with `vcan`).

Files to add: the node source, `config/{name}_default.json`, a CMake target if the node is C++, and a check of the
double against the real hardware (docs/ROBOT_KIT.md, reviewer checklist). Then complete `robots/_drivers/{name}.yaml`
and set `implemented: true`.
"""

DOUBLE_PY = '''\
#!/usr/bin/env python3
"""Hardware double for {name} (conformance kit; scaffolded by tools/conformance/new_kit.py, docs/ROBOT_KIT.md).

The test tool starts this program (robots/_drivers/{name}.yaml, double:) and sees only its stdin and stdout.
stdin, JSON lines:
  {{"cmd": "event", "name": "base_silent"|"rc_override"|"base_fault", "on": bool}}   raise / clear a hardware event
  {{"cmd": "not_ready", "name": "no_feedback"|"low_battery", "on": bool}}            the base reports not ready
  {{"cmd": "quit"}}                                                                  leave
Every command is answered with {{"kind": "ack", "cmd": <the cmd>}} AFTER it took effect.
stdout, JSON lines, each with "t": time.monotonic() (one clock for the whole host):
  {{"kind": "ready"}}                                   once, when the double is up
  {{"kind": "motion", "v": m/s, "w": rad/s}}            a motion command reached the "hardware"
  {{"kind": "mode", "mode": "command"|"standby"}}       the driver switched the hardware's mode
  {{"kind": "ack", "cmd": ...}}
The minimum a double must model: what the driver sends to the hardware (motion, mode) and the hardware events above
that the real hardware has. It must model the real hardware, not the driver: see docs/ROBOT_KIT.md. Keep FakeHardware
free of sockets and clocks so it can be unit-tested; main() does the I/O. Reference: tracer_dora_node/double/.
"""
import argparse
import json
import sys
import threading
import time

EVENTS = {events_tuple}
NOT_READY = {not_ready_tuple}


class FakeHardware:
    """Logic only. Every method returns the events (dicts without "t") to emit."""

    def __init__(self):
        self.quit = False

    def on_hardware_input(self, data, t):
        """TODO: decode what the driver sent to the hardware; return [{{"kind": "motion", "v": v, "w": w}}] for a
        motion command, [{{"kind": "mode", "mode": "command"|"standby"}}] for a mode change."""
        raise NotImplementedError("TODO: model the {name} hardware input")

    def on_command(self, cmd, t):
        if not isinstance(cmd, dict):
            return []
        kind, name, on = cmd.get("cmd"), cmd.get("name"), bool(cmd.get("on"))
        if kind == "quit":
            self.quit = True
        elif kind == "event" and name in EVENTS:
            self.set_event(name, on)
        elif kind == "not_ready" and name in NOT_READY:
            self.set_not_ready(name, on)
        return [{{"kind": "ack", "cmd": kind}}]

    def set_event(self, name, on):
        """TODO: base_silent = stop reporting; rc_override = remote control takes over; base_fault = report a fault."""
        raise NotImplementedError("TODO: model the event %s" % name)

    def set_not_ready(self, name, on):
        """TODO: no_feedback = stop reporting; low_battery = report a low battery."""
        raise NotImplementedError("TODO: model the not-ready state %s" % name)

    def periodic(self, t):
        """TODO: what the hardware sends on its own (state reports, feedback). Return the frames to send."""
        return []


def open_hardware(args):
    """TODO: open the link the driver talks to (socket, serial port, ...) and return it."""
    raise SystemExit("fake_{name}: TODO: open the hardware link (no hardware model yet)")


def main(argv=None):
    ap = argparse.ArgumentParser()
    args = ap.parse_args(argv)   # TODO: add the options robots/_drivers/{name}.yaml passes in double.args
    link = open_hardware(args)
    hw = FakeHardware()
    out_lock, lock, stop = threading.Lock(), threading.Lock(), threading.Event()

    def emit(ev):
        ev = dict(ev, t=time.monotonic())
        with out_lock:
            sys.stdout.write(json.dumps(ev) + "\\n")
            sys.stdout.flush()

    def read_stdin():
        try:
            for line in sys.stdin:
                try:
                    cmd = json.loads(line)
                except ValueError:
                    continue
                with lock:
                    evs = hw.on_command(cmd, time.monotonic())
                    quit_ = hw.quit
                for ev in evs:
                    emit(ev)
                if quit_:
                    break
        finally:
            stop.set()

    emit({{"kind": "ready"}})
    threading.Thread(target=read_stdin, daemon=True).start()
    try:
        while not stop.is_set():
            # TODO: read what the driver sent (link.recv(...)), call hw.on_hardware_input(data, t) under `lock`,
            # emit its events; send hw.periodic(t) on the link. Sleep or block briefly (<= 2 ms) per loop.
            time.sleep(0.002)
    except KeyboardInterrupt:
        pass
    return 0


if __name__ == "__main__":
    sys.exit(main())
'''


def _names(robot, driver):
    for what, n in (("robot", robot), ("driver", driver)):
        if n is not None and not ID_RE.fullmatch(n):
            raise EnvError("%s name %r: only letters, digits, _ and -, not starting with a digit or -" % (what, n))


def plan(repo, robot, driver):
    """[(path, text, executable)] for every file to write; nothing is touched."""
    _names(robot, driver)
    kw = {"robot": robot, "driver": driver or "TODO", "node_id": robot}
    files = [(os.path.join("robots", robot, "robot.yaml"), ROBOT_YAML.format(**kw), False),
             (os.path.join("robots", robot, "kit.yaml"), KIT_YAML.format(robot=robot), False)]
    if driver:
        ev = ", ".join("%s: %s" % (e, e) for e in EVENTS)
        mod = os.path.join("modules", "chassis", driver + "_dora")
        files += [
            (os.path.join("robots", "_drivers", driver + ".yaml"),
             DRIVER_YAML.format(name=driver, events=ev, not_ready="no_feedback"), False),
            (os.path.join(mod, "README.md"), MODULE_README.format(name=driver), False),
            (os.path.join(mod, "double", "fake_%s.py" % driver),
             DOUBLE_PY.format(name=driver, events_tuple=repr(tuple(EVENTS)), not_ready_tuple=repr(tuple(NOT_READY))),
             True)]
    return files


def scaffold(repo, robot, driver=None):
    """Write the kit under repo. EnvError (writes nothing) on a bad name, a missing repo or an existing target.
    Returns the written paths relative to the repo."""
    repo = os.path.abspath(str(repo))
    if not os.path.isdir(os.path.join(repo, "robots")):
        raise EnvError("--repo %s: no robots/ directory, not a DORA_NAV tree" % repo)
    files = plan(repo, robot, driver)
    targets = [os.path.join("robots", robot)]
    if driver:
        targets.append(os.path.join("modules", "chassis", driver + "_dora"))
    targets += [p for p, _, _ in files]
    for t in targets:
        if os.path.lexists(os.path.join(repo, t)):
            raise EnvError("%s already exists: nothing written (remove it first if you really mean to start over)" % t)
    written = []
    try:
        for rel, text, exe in files:
            path = os.path.join(repo, rel)
            os.makedirs(os.path.dirname(path), exist_ok=True)
            with open(path, "x") as f:
                f.write(text)
            if exe:
                os.chmod(path, 0o755)
            written.append(rel)
    except OSError as e:
        raise EnvError("cannot write %s: %s" % (rel, e.strerror or e))
    return written


def main(argv=None):
    ap = argparse.ArgumentParser(prog="new_kit.py", description="Scaffold a robot kit (docs/ROBOT_KIT.md).")
    ap.add_argument("robot", help="profile name = directory robots/<robot>/")
    ap.add_argument("--new-driver", metavar="NAME", help="also scaffold a chassis driver description, node "
                    "module README and hardware double")
    ap.add_argument("--repo", default=REPO, help="repository root (default: %(default)s)")
    args = ap.parse_args(argv)
    try:
        written = scaffold(args.repo, args.robot, args.new_driver)
    except EnvError as e:
        print("new_kit.py: %s" % e, file=sys.stderr)
        return 2
    for rel in written:
        print("wrote " + rel)
    print("next: fill every TODO, then python3 tools/conformance/run.py check --robot %s --site <site> --level 0"
          % args.robot)
    return 0


if __name__ == "__main__":
    sys.exit(main())
