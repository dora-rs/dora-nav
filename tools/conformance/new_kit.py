#!/usr/bin/env python3
"""new_kit.py <robot> [--driver <existing> | --new-driver <name>] [--kinematics differential|ackermann]
[--lidar <driver>] [--imu <driver>] [--repo DIR] [--package DIR [--lang python|cpp] ...]: scaffold a robot kit (docs/ROBOT_KIT.md, docs/INTEGRATION.md).

Two entries: --driver reuses a chassis driver that is already in robots/_drivers/ (the robot gets only its profile and
kit; its chassis.params keys come from the driver's config.required_params, and the kinematics type from what the
driver's config reads: wheelbase / max_steering_angle = ackermann, max_angular = differential; a mismatch with
--kinematics is refused); --new-driver scaffolds a new chassis driver as well (below). --imu names a separate IMU
driver (kind imu) for sensors.imu (needed when the lidar has no built-in IMU; it replaces a built-in one).

Writes robots/<robot>/robot.yaml (the structure and comments of the reference profile for the kinematics type:
robots/tracer_mini for differential, robots/hunter_se for ackermann; every physical value TODO; the sensors part from
the lidar driver: its network fields, and a separate sensors.imu block when it has no built-in IMU) and
robots/<robot>/kit.yaml (claims: 0). With --new-driver <name> it also writes
  robots/_drivers/<name>.yaml                          chassis driver description, implemented: false, with a double: block
  modules/chassis/<name>_dora/README.md                what the node must do (docs/CHASSIS_CONTRACT.md)
  modules/chassis/<name>_dora/double/fake_<name>.py    the hardware double: stdin / stdout protocol done, hardware TODO
Nothing is overwritten: when any target exists the run writes nothing and exits 2 (so does a bad name or repo).
Until every TODO is filled in, `run.py check --level 0` fails at static.profile and names the TODO fields.

--package DIR [--lang python|cpp] [--package-name NAME] [--site NAME] writes a robot package outside the tree instead
(new_kit_package.py): the same profile and kit, plus the manifest (this Dora Nav's format), the driver description
with paths relative to the package, a site placeholder, the adapter (its contract logic complete, the base's protocol
TODO), the double and tests. Without --driver / --new-driver the new driver is <robot>_base. The tree is not written.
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

# The robot profile is assembled from parts: the kinematics type (--kinematics) picks the base / kinematics / modules
# parts, the lidar driver (--lidar, a robots/_drivers/<name>.yaml of kind lidar) picks the sensors part.
ROBOT_HEAD = """\
# {robot}: robot profile scaffolded by tools/conformance/new_kit.py (docs/ROBOT_KIT.md). Every placeholder value is
# one you must take from the vendor's material and write HERE ONLY: tools/profile derives every node's speed caps,
# footprint, extrinsics and network settings from this file (docs/ROBOT_PROFILE.md). `run.py check --level 0` fails
# while a placeholder is left. Structure and comments follow {ref} ({kinematics}).
# Angles in radians. All body-fixed values are in base_footprint = the point on the ground that is the body reference,
# {origin}.
# Replace this sentence: say where it is on this robot and how you measured it.
robot: {robot}                    # must equal this directory's name
robot_id: {robot}                 # Studio / Zenoh dviz/<robot_id>/..., dataflow name prefix
# apps_dir and dataflow_name default to robot_id and <robot_id>-nav. The boot scripts are shared (apps/common/,
# NAV_APPS_DIR = apps_dir; docs/ROBOT_PROFILE.md "开机").

base:
  footprint: TODO                 # convex polygon [[x, y], ...] (>= 3 points) in base_footprint, the body outline
  base_link: TODO                 # {{xyz: [x, y, z], rpy: [0, 0, 0]}} base_link in base_footprint (or leave out)

"""

ORIGIN = {"differential": "for a differential robot the turning centre (legged robot: below the body centre)",
          "ackermann": "for an Ackermann car the rear axle centre (the car turns about a point on that line)"}
REFERENCE = {"differential": "robots/tracer_mini/robot.yaml", "ackermann": "robots/hunter_se/robot.yaml"}

KINEMATICS = {"differential": """\
kinematics:
  type: differential              # differential or ackermann (new_kit.py --kinematics)
  max_linear: TODO                # m/s: the vendor's limit or the safe limit for this site (cap of controller, gate, chassis)
  max_angular: TODO               # rad/s
  min_linear: 0.0                 # walking dead band (a legged robot may need e.g. 0.2)
  rotate_to_heading: {min_angle: 0.785}   # rotate in place first beyond 45 deg, at max_angular
  final_heading: {min_angular_vel: 0.15, gain: 1.5}

""", "ackermann": """\
kinematics:
  type: ackermann                 # differential or ackermann (new_kit.py --kinematics); the global planner is
                                  # Hybrid-A* (reverses; chosen by the type)
  wheelbase: TODO                 # m, front axle to rear axle
  max_steering_angle: TODO        # rad, the CENTRE (bicycle) angle: min turning radius = wheelbase / tan(angle). If
                                  # the base takes another angle (e.g. the inner wheel's), the driver converts
  max_linear: TODO                # m/s forward: the vendor's limit or the safe limit for this site
  max_reverse: TODO               # m/s backwards (0: never reverse)
  # max_angular left out: derived max_linear / min_turning_radius

"""}

CHASSIS = """\
chassis:
  driver: {driver}                # robots/_drivers/<driver>.yaml
  node_id: {node_id}              # id of the chassis node in the dataflow
  params: {params}{params_pad}# mapping merged into the chassis node's config, e.g. {{port: can0}}; the driver lists
                                  # the keys it requires (config.required_params){params_note}

"""

LIDAR = """\
sensors:
  lidar:
    driver: {lidar}{lidar_pad}# robots/_drivers/<driver>.yaml, kind lidar (new_kit.py --lidar)
    mount: TODO                   # {{xyz: [x, y, z], rpy: [r, p, y]}} the lidar frame in base_footprint
"""
# the Mid-360's built-in IMU, from its manual
LIDAR_IMU_KNOWN = {"livox_mid360": "{xyz: [0.011, 0.02329, -0.04412], rpy: [0, 0, 0]}    # Mid-360 manual"}
LIDAR_BUILTIN_IMU = """\
    imu_in_lidar: {imu_in_lidar}
    imu_accel_unit: g
"""
LIDAR_NETWORK = """\
    network: {{{network}}}    # the lidar's address and the host's
"""
SEPARATE_IMU = """\
  imu:                            # a separate IMU: {why}
    driver: {imu}{imu_pad}# robots/_drivers/<driver>.yaml of kind imu{imu_choices}
    mount: TODO                   # {{xyz: [x, y, z], rpy: [r, p, y]}} the IMU frame in base_footprint
    accel_unit: g                 # the unit of the driver's accel output
    params: {imu_params}{imu_params_pad}# mapping merged into the IMU driver's config, e.g. {{port: /dev/serial/by-id/...}}
"""

OBSTACLES = """
obstacles:                        # cloud_to_scan, in base_footprint
  z_band: TODO                    # [low, high] m: obstacle height range
  range: TODO                     # [near, far] m

"""

MODULES_HEAD = """\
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
"""
MODULES = {"differential": """\
  astar_planner:
    inflation_radius: TODO        # m, from the footprint and the aisles; see robots/tracer_mini/robot.yaml
    goal_tolerance: TODO          # m

""", "ackermann": """\
    # An Ackermann car ends a path on a turning-radius manoeuvre: robots/hunter_se and robots/ref_ackermann use
    # xy_goal_tolerance 0.10 and yaw_goal_tolerance 0.20 (tighter values failed final_heading in closed loop)
    xy_goal_tolerance: 0.10
    yaw_goal_tolerance: 0.20
  # the global planner is Hybrid-A* (modules.hybrid_astar, chosen by kinematics.type): its module defaults; the
  # footprint, turning radius and reverse come from the fields above

"""}

ROBOT_TAIL = """\
bringup:                          # autostart waits for a ping of sensors.lidar.network.lidar_ip and for the chassis link
  conflicting_user_units: []      # systemd user units that must not run together with this stack

# studio:                         # optional: the 3D model Studio draws (<= 4 MiB; stl, obj or glb; licence in model/NOTICE.md)
#   model:
#     file: model/{robot}.stl     # relative to this directory
#     color: [64, 64, 64, 255]
#     pose: {{xyz: [0, 0, 0], rpy: [0, 0, 0]}}   # model pose in base_footprint
"""

KINEMATICS_TYPES = ("differential", "ackermann")
DEFAULT_LIDAR = "livox_mid360"


def _drivers_of_kind(repo, kind):
    """{name: description} for every robots/_drivers/*.yaml of `kind` (unreadable files are skipped). repo: a tree
    root, or a list of roots searched in order (--package: the package, then Dora Nav; the first one wins)."""
    import yaml
    out = {}
    for root in reversed(repo if isinstance(repo, (list, tuple)) else [repo]):
        ddir = os.path.join(root, "robots", "_drivers")
        for fn in sorted(os.listdir(ddir)) if os.path.isdir(ddir) else []:
            if not fn.endswith(".yaml"):
                continue
            try:
                d = yaml.safe_load(open(os.path.join(ddir, fn)))
            except (OSError, yaml.YAMLError):
                continue
            if isinstance(d, dict) and d.get("kind") == kind and d.get("name") == fn[:-5]:
                out[d["name"]] = d
    return out


def _lidar_network_keys(desc):
    """nic, host_ip, lidar_ip (bringup pings lidar_ip) and every sensors.lidar.network.<key> the driver reads."""
    keys = ["nic", "host_ip", "lidar_ip"]
    for field in ((desc.get("config") or {}).get("from_profile") or {}).values():
        if isinstance(field, str) and field.startswith("sensors.lidar.network."):
            k = field[len("sensors.lidar.network."):]
            if k not in keys:
                keys.append(k)
    return keys


def driver_kinematics(desc):
    """The kinematics type a chassis driver description serves, from the profile fields its config reads:
    kinematics.wheelbase / max_steering_angle -> ackermann, kinematics.max_angular -> differential; None if neither
    (or both)."""
    fields = set(v for v in ((desc.get("config") or {}).get("from_profile") or {}).values() if isinstance(v, str))
    ack = bool(fields & {"kinematics.wheelbase", "kinematics.max_steering_angle"})
    diff = "kinematics.max_angular" in fields
    if ack == diff:
        return None
    return "ackermann" if ack else "differential"


def _params(desc):
    """The params mapping of a reused driver: {key: TODO} per config.required_params ({} when it needs none)."""
    req = (desc.get("config") or {}).get("required_params") or []
    return "{%s}" % ", ".join("%s: TODO" % k for k in req) if req else "{}"


def _pad(text, col=30):
    return " " * max(1, col - len(text))


def robot_yaml(repo, robot, driver, kinematics, lidar, reuse=None, imu=None):
    """The scaffolded robots/<robot>/robot.yaml. EnvError for an unknown kinematics type or lidar / IMU driver.
    reuse: the description of the existing chassis driver `driver` (--driver), None for a new or unnamed one.
    imu: a separate IMU driver name (--imu), None for none / a placeholder."""
    if kinematics not in KINEMATICS_TYPES:
        raise EnvError("--kinematics %s: one of %s" % (kinematics, ", ".join(KINEMATICS_TYPES)))
    lidars = _drivers_of_kind(repo, "lidar")
    if lidar not in lidars:
        raise EnvError("--lidar %s: no lidar driver robots/_drivers/%s.yaml (known: %s). A new lidar model needs its "
                       "driver first (docs/ROBOT_KIT.md)" % (lidar, lidar, ", ".join(sorted(lidars)) or "none"))
    desc = lidars[lidar]
    imus = _drivers_of_kind(repo, "imu")
    if imu is not None and imu not in imus:
        raise EnvError("--imu %s: no IMU driver robots/_drivers/%s.yaml (known: %s)"
                       % (imu, imu, ", ".join(sorted(imus)) or "none"))
    params = _params(reuse) if reuse is not None else "TODO"
    kw = {"robot": robot, "driver": driver or "TODO", "node_id": robot, "kinematics": kinematics,
          "ref": REFERENCE[kinematics], "origin": ORIGIN[kinematics], "params": params, "params_pad": _pad(params, 24),
          "params_note": ("\n                                  # (reused driver %s: fill its keys)" % driver)
          if reuse is not None else ""}
    text = ROBOT_HEAD.format(**kw) + KINEMATICS[kinematics] + CHASSIS.format(**kw)
    text += LIDAR.format(lidar=lidar, lidar_pad=" " * max(1, 22 - len(lidar)))
    builtin_imu = "imu" in ((desc.get("node") or {}).get("outputs") or [])
    if builtin_imu and imu is None:
        text += LIDAR_BUILTIN_IMU.format(imu_in_lidar=LIDAR_IMU_KNOWN.get(
            lidar, "TODO                  # {xyz: [x, y, z], rpy: [r, p, y]} the built-in IMU in the lidar frame"))
    text += LIDAR_NETWORK.format(network=", ".join("%s: TODO" % k for k in _lidar_network_keys(desc)))
    if imu is not None or not builtin_imu:
        name = imu or "TODO"
        imu_params = _params(imus[imu]) if imu is not None else "TODO"
        text += SEPARATE_IMU.format(
            why=("replaces %s's built-in one" % lidar) if builtin_imu else ("%s has none built in" % lidar),
            imu=name, imu_pad=_pad(name, 22), imu_params=imu_params, imu_params_pad=_pad(imu_params, 22),
            imu_choices="" if imu is not None else (" (known: %s)" % ", ".join(sorted(imus)) if imus else ""))
    text += OBSTACLES + MODULES_HEAD + MODULES[kinematics] + ROBOT_TAIL.format(**kw)
    return text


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
# The node must keep docs/CHASSIS_CONTRACT.md: cmd_vel / arm / estop / tick in, state out, odom optional. Implement it in
# modules/chassis/{name}_dora/, then fill every placeholder value, add config: and set implemented: true.
name: {name}
kind: chassis
chassis_contract_version: 1       # docs/CHASSIS_CONTRACT.md version this driver keeps (L0 static.chassis_contract)
implemented: false
# config:                         # required once implemented: true (gen/chassis.json = default <- chassis.params <- from_profile)
#   default: modules/chassis/{name}_dora/config/{name}_default.json    # must hold cmd_timeout_s (<= 0.5), {caps}
#   required_params: []           # chassis.params keys the robot profile must give
#   from_profile:                 # config key: profile field (that field is the only source)
{from_profile}# bringup_link_param: port        # the chassis.params key that names a network link autostart waits UP for (if any)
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
  outputs: {outputs}{outputs_pad}# {outputs_note}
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
7. `state` on every change and at least every 0.2 s: `{{"armed": bool, "reason": str, ...}}`; if the hardware tells
   that a person has taken over with the remote control, also `"rc": bool` (optional; leave it out otherwise).
8. {clamp}
   No test-only behaviour (for example a different path when the link name starts with `vcan`).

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


DRIVER_KIN = {
    "differential": {
        "from_profile": "#     max_v: kinematics.max_linear\n#     max_w: kinematics.max_angular\n",
        "caps": "max_v, max_w",
        "outputs": "[odom, state]",
        "outputs_note": "odom is optional: leave it out if the base reports no wheel odometry",
        "clamp": "Clamp `cmd_vel` to `max_v` / `max_w` from the config.",
    },
    "ackermann": {
        "from_profile": ("#     max_v: kinematics.max_linear\n#     max_reverse: kinematics.max_reverse\n"
                         "#     wheelbase: kinematics.wheelbase\n"
                         "#     max_steering_angle: kinematics.max_steering_angle\n"),
        "caps": "max_v, max_reverse, wheelbase, max_steering_angle",
        "outputs": "[state]",
        "outputs_note": "odom is optional: add it only if the base reports odometry",
        "clamp": ("Ackermann (contract, Ackermann section): `v` capped at `max_v` forward and `max_reverse` backwards; "
                  "steering\n   = atan(wheelbase * w / v) capped at `max_steering_angle` (C3.steer_capped); |v| ~ 0 "
                  "-> no turning in place\n   (C3.no_turn_in_place). Convert to the angle the base takes (e.g. "
                  "the inner wheel's) inside the driver."),
    },
}


def resolve(repo, new_driver=None, kinematics=None, reuse=None):
    """(kinematics type, the reused driver's description or None). EnvError: both --driver and --new-driver, an
    unknown --driver (not a chassis driver in robots/_drivers/), or a --kinematics the reused driver does not serve.
    kinematics None: the reused driver's type, else differential."""
    if reuse is not None and new_driver is not None:
        raise EnvError("--driver %s and --new-driver %s: give one (reuse an existing chassis driver, or scaffold a new "
                       "one)" % (reuse, new_driver))
    if kinematics is not None and kinematics not in KINEMATICS_TYPES:
        raise EnvError("--kinematics %s: one of %s" % (kinematics, ", ".join(KINEMATICS_TYPES)))
    desc = None
    if reuse is not None:
        chassis = _drivers_of_kind(repo, "chassis")
        if reuse not in chassis:
            raise EnvError("--driver %s: no chassis driver robots/_drivers/%s.yaml (known: %s); a new one: --new-driver"
                           % (reuse, reuse, ", ".join(sorted(chassis)) or "none"))
        desc = chassis[reuse]
        dk = driver_kinematics(desc)
        if kinematics is None:
            kinematics = dk
        elif dk is not None and dk != kinematics:
            raise EnvError("--driver %s serves %s robots (its config reads the profile's %s fields), not --kinematics "
                           "%s" % (reuse, dk, dk, kinematics))
    return kinematics or "differential", desc


def plan(repo, robot, driver, kinematics=None, lidar=DEFAULT_LIDAR, reuse=None, imu=None):
    """[(path, text, executable)] for every file to write; nothing is touched. driver: a new chassis driver to
    scaffold (--new-driver); reuse: an existing one (--driver); imu: a separate IMU driver (--imu)."""
    _names(robot, driver)
    kinematics, desc = resolve(repo, driver, kinematics, reuse)
    files = [(os.path.join("robots", robot, "robot.yaml"),
              robot_yaml(repo, robot, driver or reuse, kinematics, lidar, reuse=desc, imu=imu), False),
             (os.path.join("robots", robot, "kit.yaml"), KIT_YAML.format(robot=robot), False)]
    if driver:
        ev = ", ".join("%s: %s" % (e, e) for e in EVENTS)
        mod = os.path.join("modules", "chassis", driver + "_dora")
        files += [
            (os.path.join("robots", "_drivers", driver + ".yaml"),
             DRIVER_YAML.format(name=driver, events=ev, not_ready="no_feedback",
                                outputs_pad=" " * max(1, 30 - len(DRIVER_KIN[kinematics]["outputs"])),
                                **DRIVER_KIN[kinematics]), False),
            (os.path.join(mod, "README.md"), MODULE_README.format(name=driver, clamp=DRIVER_KIN[kinematics]["clamp"]),
             False),
            (os.path.join(mod, "double", "fake_%s.py" % driver),
             DOUBLE_PY.format(name=driver, events_tuple=repr(tuple(EVENTS)), not_ready_tuple=repr(tuple(NOT_READY))),
             True)]
    return files


def scaffold(repo, robot, driver=None, kinematics=None, lidar=DEFAULT_LIDAR, reuse=None, imu=None):
    """Write the kit under repo. EnvError (writes nothing) on a bad name, a missing repo or an existing target.
    Returns the written paths relative to the repo."""
    repo = os.path.abspath(str(repo))
    if not os.path.isdir(os.path.join(repo, "robots")):
        raise EnvError("--repo %s: no robots/ directory, not a DORA_NAV tree" % repo)
    files = plan(repo, robot, driver, kinematics, lidar, reuse, imu)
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
    ap.add_argument("--driver", metavar="NAME", help="reuse this existing chassis driver (robots/_drivers/NAME.yaml): "
                    "only the profile and kit are written")
    ap.add_argument("--new-driver", metavar="NAME", help="also scaffold a new chassis driver: description, node "
                    "module README and hardware double")
    ap.add_argument("--kinematics", choices=KINEMATICS_TYPES, default=None,
                    help="drive type: picks the kinematics, planner and driver template (default: the --driver's "
                    "type, else differential)")
    ap.add_argument("--lidar", default=DEFAULT_LIDAR, metavar="DRIVER",
                    help="lidar driver (robots/_drivers/<DRIVER>.yaml, kind lidar); one without a built-in IMU gets "
                    "a sensors.imu block (default: %(default)s)")
    ap.add_argument("--imu", metavar="DRIVER", help="separate IMU driver (robots/_drivers/<DRIVER>.yaml, kind imu) "
                    "for sensors.imu")
    ap.add_argument("--repo", default=REPO, help="repository root (default: %(default)s)")
    ap.add_argument("--package", metavar="DIR", help="scaffold a robot package outside the tree instead (a new "
                    "package if DIR is missing or empty; another robot in it if DIR is one): manifest, profile, "
                    "kit, driver description, site, adapter, double, tests (docs/INTEGRATION.md section 9)")
    ap.add_argument("--lang", choices=("python", "cpp"), help="--package: the adapter's language (default python)")
    ap.add_argument("--package-name", metavar="NAME", help="--package: the package's name (default: DIR's name)")
    ap.add_argument("--site", metavar="NAME", help="--package: the site to scaffold (default <robot>_site)")
    args = ap.parse_args(argv)
    if args.package:
        return _main_package(args)
    for opt in ("lang", "package_name", "site"):
        if getattr(args, opt) is not None:
            print("new_kit.py: --%s goes with --package" % opt.replace("_", "-"), file=sys.stderr)
            return 2
    try:
        written = scaffold(args.repo, args.robot, args.new_driver, args.kinematics, args.lidar, args.driver,
                           args.imu)
    except EnvError as e:
        print("new_kit.py: %s" % e, file=sys.stderr)
        return 2
    for rel in written:
        print("wrote " + rel)
    r = args.robot
    print("next (docs/INTEGRATION.md):\n"
          "  1. fill every TODO in the files above%s\n"
          "  2. a site: sites/<site>/site.yaml (map, start pose, test_goals)\n"
          "  3. python3 tools/conformance/run.py check --robot %s --site <site> --level 0   (then --level 1, 2)\n"
          "  4. python3 tools/profile/render.py --robot %s --site <site>"
          % ("" if not args.new_driver else ", and implement modules/chassis/%s_dora/" % args.new_driver, r, r))
    return 0


def _main_package(args):
    import new_kit_package as nkp
    try:
        written, info = nkp.scaffold(args.package, args.robot, args.new_driver, args.kinematics, args.lidar,
                                     args.driver, args.imu, args.lang or "python", args.package_name, args.site,
                                     core=args.repo)
    except EnvError as e:
        print("new_kit.py: %s" % e, file=sys.stderr)
        return 2
    pkg = os.path.abspath(args.package)
    for rel in written:
        print("wrote " + os.path.join(pkg, rel))
    r, s = args.robot, info["site"]
    if info["existing"]:
        first = ("add %s to provides.robots and %s to provides.sites in %s, then fill every TODO in the files above"
                 % (r, s, os.path.join(pkg, nkp.MANIFEST)))
    else:
        first = ("fill every TODO in robots/%s/robot.yaml, robots/_drivers/%s.yaml and sites/%s/site.yaml; write the "
                 "link (the base's protocol) and the double's hardware model; set implemented: true; "
                 "see %s" % (r, info["driver"], s, os.path.join(pkg, "README.md")))
    print("next (docs/INTEGRATION.md section 9):\n"
          "  1. %s\n"
          "  2. python3 tools/conformance/run.py check --robot %s --site %s --level 0 --package %s --workspace <ws>"
          "   (then --level 1, 2)\n"
          "  3. python3 tools/profile/render.py --robot %s --site %s --package %s --workspace <ws>"
          % (first, r, s, pkg, r, s, pkg))
    return 0


if __name__ == "__main__":
    sys.exit(main())
