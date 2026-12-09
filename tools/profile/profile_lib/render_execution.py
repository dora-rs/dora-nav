"""render.py --execution PROFILE: a robot's execution /2 render.

The nav flow of the robot and site profiles, with the explicit /2 overlay of PROFILE (execution_v2.render, which
refuses anything but a complete simulation profile: the chassis driver drives a simulated transport, never the base)
applied to its node configs and wired into
its dataflow (wiring.wire_execution_ports with the overlay, which checks the safety rules before and after). It is an
app of its own, next to the robot's /1 render and never in place of it:

  apps/<apps_dir>-execution/<dataflow_name>-execution.gen.yml   the /2 dataflow (its banner: "# render id: <id>")
  apps/<apps_dir>-execution/gen/                                every node config, /2 files included (below), bridge.json
                                                                and ports.json; no bringup.env: autostart.sh never
                                                                starts a /2 render

PROFILE is a YAML (or JSON) mapping, execution_v2's /2 profile (tests/execution_v2/profiles/ has one for an Ackermann
and one for a differential robot). Its bindings name the graph's nodes: backend navcmd, gate cmd_gate, driver the
chassis node, lidar and imu the sensor nodes (one node for a lidar with a built-in IMU, such as a Livox Mid-360),
tracker the tracker. The sensor drivers' and the chassis driver's descriptions come from the robot's own (robots/_drivers/
of a package or of this tree); the module descriptions from the nav plan (those that declare execution).

The configs: the /1 render's, then the overlay's module patches deep-merged (execution_v2.apply_overlay_files, hdl.json's
scan time offset), then each overlay file: a new one (nav_execution.json, source_manifest.json, gateway_execution.json,
source.<node>.json, binding.<node>.json) as it is, an existing one (cmd_gate.json, chassis.json, goal_resume.json)
updated with its top-level keys, as the offline /2 graphs (tests/runtime_v2/graph.py, graph_p4b.py) apply them.
"""
import copy
import hashlib
import os

import yaml

from .assemble import assemble_graph, emit_node, plan
from .execution_v2 import apply_overlay_files
from .render_configs import render_execution_configs
from .schema import ProfileError
from .wiring import wire_execution_ports

SUFFIX = "-execution"       # apps/<apps_dir>-execution/, <dataflow_name>-execution


def load_execution_profile(path):
    """(the /2 profile in the file path as a dict, the file's bytes). ProfileError "<path>: --execution: <reason>" when
    it cannot be read or is not a YAML mapping."""
    try:
        with open(path, "rb") as f:
            data = f.read()
        text = data.decode("utf-8")
    except (OSError, UnicodeDecodeError) as e:
        raise ProfileError("%s: --execution: cannot read: %s" % (path, getattr(e, "strerror", None) or e))
    try:
        value = yaml.safe_load(text)
    except yaml.YAMLError as e:
        raise ProfileError("%s: --execution: not YAML: %s" % (path, str(e).replace("\n", " ")))
    if not isinstance(value, dict):
        raise ProfileError("%s: --execution: expected a mapping (an execution /2 profile), got %s"
                           % (path, type(value).__name__))
    return value, data


def execution_robot(robot):
    """The robot as its /2 render is written: apps/<apps_dir>-execution/, dataflow <dataflow_name>-execution."""
    return dict(robot, apps_dir=robot["apps_dir"] + SUFFIX, dataflow_name=robot["dataflow_name"] + SUFFIX)


def execution_overlay(robot, layout, profile, path):
    """execution_v2's overlay of profile for this robot: its chassis and bound sensor drivers, the nav plan's modules
    that declare execution. Errors: ProfileError "<path>: execution /2: <reason>"."""
    try:
        p = plan(robot, layout, "nav")
        bindings = profile.get("bindings") if isinstance(profile.get("bindings"), dict) else {}
        sensors = {m["nodes"][0]["id"]: m for m in p.sensors.values()}
        drivers = {"chassis": p.chassis_driver()[0]}
        for slot in ("lidar", "imu"):
            node = bindings.get(slot)
            if node not in sensors:
                raise ProfileError("execution /2: bindings.%s: %r is not a sensor node of robot %s (%s)"
                                   % (slot, node, robot["robot"], ", ".join(sorted(sensors))))
            drivers[slot] = sensors[node].get("_driver") or sensors[node]
        modules = [m for _, m in p.chosen if "execution" in m]
        return render_execution_configs(profile, robot=robot, drivers=drivers, modules=modules)
    except ProfileError as e:
        raise ProfileError("%s: %s" % (path, e))


def execution_configs(raw, overlay):
    """The /1 render's node configs ({name: value}) with the overlay applied (module patches, then files)."""
    out = apply_overlay_files(raw, overlay["module_configs"])
    for name, value in overlay["files"].items():
        if name in out:
            out[name] = dict(out[name], **copy.deepcopy(value))
        else:
            out[name] = copy.deepcopy(value)
    return out


def execution_dataflow(robot, site, repo, overlay, path, profile_bytes):
    """The /2 dataflow text (without the render id): the nav flow's nodes wired with the overlay, its banner telling
    where it comes from and what it is not."""
    text, roles, ports, chassis_id = assemble_graph(robot, site, repo)
    head = text.partition("\nnodes:\n")[0]
    try:
        nodes, _ = wire_execution_ports(yaml.safe_load(text)["nodes"], roles, chassis_id, ports, execution=overlay)
    except ProfileError as e:
        raise ProfileError("%s: execution /2: %s" % (path, e))
    banner = [line.replace("  (or autostart.sh)", "") for line in head.split("\n")
              if not line.startswith("# The base is NOT armed at start")]
    banner += [
        "# The execution /2 render (nav-exec/2): the overlay of %s (sha256 %s), source manifest %s."
        % (os.path.basename(path), hashlib.sha256(profile_bytes).hexdigest()[:16], overlay["manifest_sha256"][:16]),
        "# Simulation only: the chassis drives a simulated transport, never the base. The sensor drivers are the robot's",
        "# own on its devices (lidar network, IMU port): do not start it while the robot's /1 render runs. Not started",
        "# by autostart.sh (no bringup.env); the robot's /1 render is the app without -execution.",
        "# The base is NOT armed at start: cmd_gate takes no arm input; only navcmd's execution control arms it.",
    ]
    return "\n".join(banner + ["nodes:"] + [emit_node(n) for n in nodes]) + "\n"
