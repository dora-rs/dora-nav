"""The Dora dataflow, the viz bridge config and bringup.env from a robot profile and a site profile (design 5., 8., 9.).

render_dataflow: the dataflow, assembled from the module descriptions by assemble.assemble_dataflow (spec 10; nav
  modules P1b, Task 6: no template any more), with the render id in its banner. Kept with its signature because other
  code imports it. What the assembler takes from here, so each lives in one place: the profile's names (check_names),
  the old-format drivers (load_drivers, check_implemented) and their node blocks (_node_block, _placed, node_path,
  _emit_node), the nav_api_zenoh gateway's block (nav_api_node), nav_logger's and navcmd's environment (nav_logger_path,
  nav_log_dir, nav_log_env, nav_port_env), and the graph check (_check_graph: node ids unique, every input's source an
  output of a node or a dora/ timer).
render_bridge: tools/profile/templates/bridge.json (Studio's defaults) with the robot's values; the goal channel is on
  only with NAV_VIZ_CMD_GOAL_ENABLED=1 in the declared environment.
render_bringup_env: KEY=VALUE lines that autostart.sh sources (one shell word each).

Nothing here reads os.environ; equal inputs give equal bytes.
"""
import copy
import hashlib
import json
import os
import re
import shlex

import yaml

from .layout import as_layout
from .render_configs import _robot_file, site_map
from .schema import ProfileError, is_module_description, load_driver_file
from .versions import load_versions

BRIDGE_TEMPLATE = "tools/profile/templates/bridge.json"
FLOWS = ("nav", "mapping", "localization")      # nav: the navigation dataflow; the others never move the car
NAV_LOGGER_PATH = "../common/nav_logger.py"   # @NAV_LOGGER@: nav_logger.py lives in apps/common/, and nodes run in
                                              # apps/<apps_dir>/; the nav flow of apps_dir tracer keeps the bare name
                                              # (apps/tracer/nav_logger.py links to it; the Tracer's golden dataflow)


def nav_logger_path(robot):
    """@NAV_LOGGER@ for a robot: nav_logger.py relative to apps/<apps_dir>/."""
    return "nav_logger.py" if robot["apps_dir"] == "tracer" else NAV_LOGGER_PATH


NAV_LOGGER_DEFAULT_DIR = "~/nvme/tracer_nav/dora_logs"   # apps/common/nav_logger.py's own default (no NAV_LOG_DIR)
NAV_LOG_DIR_FMT = "~/nvme/%s_nav/dora_logs"              # each robot's own: robot_id (tracer -> the default above)


def nav_log_dir(robot):
    """The directory nav_logger writes the nav (and localization) runs to for this robot, "~"-relative, one per
    robot_id so an L4 run never reads another robot's log (tools/conformance/conflib/live.py reads it the same way)."""
    return NAV_LOG_DIR_FMT % robot["robot_id"]


NAV_COMMAND_PORT_DEFAULT, NAV_API_PORT_DEFAULT = 9998, 9999   # nav_command.py's own defaults


def nav_port_env(robot):
    """navcmd's env NAV_COMMAND_PORT / NAV_API_PORT ({name: the port as a string}) from nav_api.operator_port /
    app_port, each only when it is not nav_command's default (the Tracer's dataflow stays as its golden file)."""
    n = robot["nav_api"]
    return {k: str(v) for k, v, d in (("NAV_COMMAND_PORT", n["operator_port"], NAV_COMMAND_PORT_DEFAULT),
                                      ("NAV_API_PORT", n["app_port"], NAV_API_PORT_DEFAULT)) if v != d}


def nav_log_env(log_dir):
    """nav_logger's NAV_LOG_DIR for log_dir, or None (no env) when that is the logger's own default (the Tracer's
    dataflow stays as its golden file)."""
    return None if log_dir is None or log_dir == NAV_LOGGER_DEFAULT_DIR else log_dir


GEN_DIR = "gen"                       # node configs, next to the dataflow: apps/<apps_dir>/gen/
DATAFLOW_SUFFIX = ".gen.yml"
DECLARED_ENV = ("NAV_VIZ_CMD_GOAL_ENABLED",)   # the only variables a render reads (NAV_VIZ_BRIDGE_CONFIG: autostart.sh)
MODEL_TYPES = (".stl", ".obj", ".glb")
# written by render_bridge, never in the template: "format" (contracts/versions.yaml bridge_json, which Studio's bridge
# checks: a major it does not read is refused), cmd.goal_enabled, cmd.forward
BRIDGE_GENERATED_KEYS = ("format", "cmd.goal_enabled", "cmd.forward")
BRIDGE_ROBOT_KEYS = ("robot_id", "map_yaml", "map_pcd", "footprint", "robot_model", "robot_model_file",
                     "robot_model_color", "robot_model_pose", "robot_model_sha256")

NAME_RE = re.compile(r"[A-Za-z0-9_][A-Za-z0-9_.-]*")      # a directory or file name: no "/", no leading "."
ID_RE = re.compile(r"[A-Za-z_][A-Za-z0-9_-]*")            # a Dora node id, output or input name
ENV_KEY_RE = re.compile(r"[A-Za-z_][A-Za-z0-9_]*")
TOKEN_RE = re.compile(r"[A-Za-z0-9_][A-Za-z0-9_.:@+-]*")  # a bringup.env word: nothing the shell would expand
SOURCE_RE = re.compile(r"dora/timer/(millis|secs)/[0-9]+|[A-Za-z_][A-Za-z0-9_-]*/[A-Za-z_][A-Za-z0-9_-]*")
PLACEHOLDER_RE = re.compile(r"@[A-Z_][A-Z0-9_]*@")

DRIVER_KEYS = ("execution", "name", "kind", "implemented", "config", "node", "bringup_link_param",
               "double",   # double: conformance kit only (tools/conformance/conflib/kit.py), ignored here
               "point_format",   # lidar drivers: their pointcloud wire format (render_configs: hdl input_format)
               "chassis_contract_version",   # chassis drivers: the docs/CHASSIS_CONTRACT.md version they keep
               "odom_type")      # chassis drivers: the type of their odom output (chassis.odom), default odom.wheel/v1
CHASSIS_CONTRACT_VERSIONS = (1,)   # known versions; a chassis driver that does not declare one is read as 1
NODE_KEYS = ("id", "path", "restart_policy", "restart_delay", "max_restart_delay", "args", "env", "inputs", "outputs")
RESTART_POLICIES = ("never", "on-failure", "always")
WAIT_KINDS = ("ping", "link_up")

# The robot profile's dora: block (robot_profile 1.5; P4B fixes A and B, docs/ROBOT_PROFILE.md "dora").
# A: a node's Dora `shared_memory_pool_size`: written by the renderer from the profile (assemble.apply_pools), never by
# a description or a driver (not one of their NODE_KEYS); _emit_node writes it after them.
POOL_KEY = "shared_memory_pool_size"
EMITTED_NODE_KEYS = NODE_KEYS + (POOL_KEY,)
# B: zenoh's real-time tx queue, layered onto the config Dora computes by DORA_ZENOH_CONFIG_OVERLAY. Dora's daemon takes
# that variable (and ZENOH_CONFIG, which replaces the whole config) only from its own environment, which every node it
# spawns inherits; it drops them from a node's env: with a warning (Dora 1.1 binaries/daemon/src/spawn/spawner.rs
# DEPLOYMENT_ZENOH_ENV). So the render writes the overlay file and names it in bringup.env (ZENOH_OVERLAY), where
# autostart.sh hands it to the daemon, and the dataflow's banner says how to do it by hand; a description or driver env
# naming a variable of DORA_DEPLOYMENT_ENV or DORA_CONTROL_ENV (below) is refused.
ZENOH_OVERLAY_FILE = "zenoh-overlay.json5"
ZENOH_WAIT_BEFORE_DROP_US = 1000      # P4B's overlay keeps zenoh's 1 ms wait before a drop
# Dora 1.1's spawner drops these from a node's env: with only a warning (binaries/daemon/src/spawn/spawner.rs): the
# deployment's zenoh settings (DEPLOYMENT_ZENOH_ENV) reach a node only from the daemon's own environment; the
# control-plane wiring (CONTROL_PLANE_ENV) the daemon sets for each node itself
DORA_DEPLOYMENT_ENV = ("ZENOH_CONFIG", "DORA_ZENOH_CONFIG_OVERLAY", "DORA_ZENOH_OPEN_TIMEOUT_MS")
DORA_CONTROL_ENV = ("DORA_NODE_CONFIG", "DORA_RUNTIME_CONFIG", "DORA_ZENOH_LISTEN", "DORA_ZENOH_LISTEN_EXTRA",
                    "DORA_ZENOH_CONNECT", "DORA_ZENOH_MULTICAST", "DORA_RUN_PARENT_PID")


def unknown_node_key(key):
    """The reason for a key of a description's or a driver's node block that is not in NODE_KEYS."""
    if key == POOL_KEY:
        return ("set by the robot profile's dora.%s, not by a description (docs/ROBOT_PROFILE.md \"dora\")" % POOL_KEY)
    return "unknown field (known: %s)" % ", ".join(NODE_KEYS)


def check_env_name(name, where):
    """A description's or a driver's node env variable that Dora would drop: ProfileError."""
    if name in DORA_DEPLOYMENT_ENV:
        hint = ("; the robot profile's dora.zenoh_real_time_queue gives the daemon the zenoh overlay "
                "(docs/ROBOT_PROFILE.md \"dora\")" if name in DORA_DEPLOYMENT_ENV[:2] else "")
        raise ProfileError("%s: Dora takes %s only from the daemon's environment (its spawner drops it from a node's "
                           "env)%s" % (where, name, hint))
    if name in DORA_CONTROL_ENV:
        raise ProfileError("%s: Dora sets %s for each node itself (its spawner drops it from a node's env)"
                           % (where, name))


def overlay_banner(nav, checker, start):
    """The dataflow banner's lines on the zenoh overlay (only for a profile with dora.zenoh_real_time_queue): Dora
    passes it to the nodes only from the daemon's environment, so a dataflow started by hand needs its daemon started
    with it. checker: apps/common/daemon_overlay.py as a path from the dataflow's directory; start: the banner's dora
    start command, which the check gates. The indented lines paste into a shell as they are."""
    return [
        "# Dora's zenoh overlay (gen/%s, the robot profile's dora.zenoh_real_time_queue) reaches the nodes"
        % ZENOH_OVERLAY_FILE,
        "# only through the Dora daemon's environment." + (" autostart.sh starts the daemon with it and refuses one "
                                                           "without it." if nav else ""),
        "# By hand, stop any other daemon (dora stop, dora destroy), then, from this directory, start the daemon with",
        "# it; daemon_overlay.py exits 0 only when the running daemon has it, and only then does the dataflow start:",
        "#   DORA_ZENOH_CONFIG_OVERLAY=$PWD/gen/%s dora up" % ZENOH_OVERLAY_FILE,
        "#   python3 %s $PWD/gen/%s && \\" % (checker, ZENOH_OVERLAY_FILE),
        "#     " + start,
    ]


def zenoh_overlay(robot):
    """gen/zenoh-overlay.json5 of the profile's dora.zenoh_real_time_queue (as a dict), or None without it."""
    q = (robot.get("dora") or {}).get("zenoh_real_time_queue")
    if q is None:
        return None
    return {"transport": {"link": {"tx": {"queue": {
        "size": {"real_time": q},
        "congestion_control": {"drop": {"wait_before_drop": ZENOH_WAIT_BEFORE_DROP_US}}}}}}}


# --- names ---

def _site_file(site):
    return "sites/%s/site.yaml" % site["site"]


def check_names(robot):
    """The profile's names that become directories, files, node ids and shell words."""
    rfile = _robot_file(robot)
    names = [("robot", robot["robot"], NAME_RE), ("robot_id", robot["robot_id"], NAME_RE),
             ("apps_dir", robot["apps_dir"], NAME_RE),
             ("dataflow_name", robot["dataflow_name"], NAME_RE),
             ("chassis.node_id", robot["chassis"]["node_id"], ID_RE),
             ("chassis.driver", robot["chassis"]["driver"], NAME_RE)]
    # every sensor's driver (the table's order: sensors.lidar, sensors.imu, then the others)
    names += [("sensors.%s.driver" % k, v["driver"], NAME_RE) for k, v in robot["sensors"].items() if v is not None]
    for field, value, what in names:
        if not what.fullmatch(value):
            raise ProfileError("%s: %s: %r: only letters, digits and %s, not starting with %s"
                               % (rfile, field, value, "_-" if what is ID_RE else "_.-",
                                  "a digit or -" if what is ID_RE else ". or -"))


_DRIVER_FIELDS = {"chassis": ("chassis", "driver"), "lidar": ("sensors", "lidar", "driver"),
                  "imu": ("sensors", "imu", "driver")}


def _driver(kind, robot, repo):
    """(descriptor, its file name) of the robot's chassis, lidar or (separate) IMU driver; top-level fields checked."""
    path = _DRIVER_FIELDS[kind]
    field = ".".join(path)
    name = robot
    for k in path:
        name = name[k]
    layout = as_layout(repo)
    dpath, _ = layout.driver(name)
    dfile = layout.display(dpath)        # robots/_drivers/<name>.yaml for the tree's (as before), absolute for a package's
    d = load_driver_file(dpath)
    for key in d:
        if key not in DRIVER_KEYS:
            raise ProfileError("%s: %s: unknown field (known: %s)" % (dfile, key, ", ".join(DRIVER_KEYS)))
    if d["name"] != name:
        raise ProfileError("%s: name: %r does not match the file name" % (dfile, d["name"]))
    if d["kind"] != kind:
        raise ProfileError("%s: %s: driver %s is a %s driver, not %s"
                           % (_robot_file(robot), field, name, d["kind"], kind))
    if "execution" in d:
        from .execution_v2 import declaration
        declaration(d["execution"],chassis=kind=="chassis")
    chassis_contract_version(d, dfile)
    return d, dfile


def chassis_contract_version(d, dfile):
    """(version, declared) of a driver description: chassis drivers only; not declared = 1 (the contract before the
    field existed); an unknown version, or the field on another kind of driver, is a ProfileError."""
    if "chassis_contract_version" not in d:
        return (1, False) if d.get("kind") == "chassis" else (None, False)
    v = d["chassis_contract_version"]
    if d.get("kind") != "chassis":
        raise ProfileError("%s: chassis_contract_version: only chassis drivers have one (this is a %s driver)"
                           % (dfile, d.get("kind")))
    if isinstance(v, bool) or v not in CHASSIS_CONTRACT_VERSIONS:
        raise ProfileError("%s: chassis_contract_version: %r is not a known version of docs/CHASSIS_CONTRACT.md "
                           "(known: %s)" % (dfile, v, ", ".join(map(str, CHASSIS_CONTRACT_VERSIONS))))
    return v, True


def load_drivers(robot, repo, chassis=True):
    """The robot's old-format drivers, checked as _driver does: {"lidar": (descriptor, file), "chassis": (...)}, and
    "imu" when the robot has a separate IMU (sensors.imu). sensors.lidar / sensors.imu left out or naming a new-format
    description (assemble.instances_and_bindings loads those) are not in it. chassis=False: no chassis driver (the
    mapping and localization flows have no chassis)."""
    layout = as_layout(repo)

    def old_format(kind):
        s = robot["sensors"].get(kind)
        return s is not None and not is_module_description(layout.driver(s["driver"])[0])

    kinds = (("lidar",) if old_format("lidar") else ()) + (("chassis",) if chassis else ()) + \
        (("imu",) if old_format("imu") else ())
    return {kind: _driver(kind, robot, repo) for kind in kinds}


def check_implemented(robot, drivers):
    """A dataflow runs implemented drivers only (a configs-only render takes drafts): drivers as load_drivers gives
    them, checked lidar, chassis, IMU."""
    for kind in ("lidar", "chassis", "imu"):
        if kind not in drivers:
            continue
        d, dfile = drivers[kind]
        if not d["implemented"]:
            raise ProfileError("%s: %s: driver %s is not implemented (%s: implemented: false)"
                               % (_robot_file(robot), ".".join(_DRIVER_FIELDS[kind]), d["name"], dfile))


# --- YAML text ---

def _scalar(value):
    """One YAML scalar in plain style when that reads back the same, quoted otherwise."""
    text = yaml.safe_dump(value, width=1 << 20, allow_unicode=False)
    if text.endswith("\n...\n"):
        text = text[:-len("\n...\n")]
    return text.rstrip("\n")


def _read_text(repo, rel):
    try:
        with open(os.path.join(str(repo), rel)) as f:
            return f.read()
    except OSError as e:
        raise ProfileError("%s: (file): cannot read: %s" % (rel, e.strerror))


# --- driver node blocks ---

def node_path(layout, root, path, apps_dir):
    """A driver's node.path as the rendered dataflow gets it (profile_lib.layout). Rendered into the tree: unchanged.
    Into a workspace: absolute -- a package's relative to the package root, the tree's relative to
    <tree>/apps/<apps_dir>/. Absolute paths and bare command names (no "/": dora finds them on PATH, e.g. a pip-installed
    entry point) stay as they are."""
    if os.path.isabs(path) or "/" not in path:
        return path
    if layout.in_package(root):
        return os.path.normpath(os.path.join(root, path))
    if layout.external:
        return os.path.normpath(os.path.join(layout.core, "apps", apps_dir, path))
    return path


def _placed(layout, robot, d, block):
    """A driver's node block with its path placed (node_path)."""
    _, root = layout.driver(d["name"])
    block["path"] = node_path(layout, root, block["path"], robot["apps_dir"])
    return block


NAV_API_ZENOH = "modules/interface/nav_api_zenoh/nav_api_zenoh.py"
ZENOH_ENDPOINT_RE = re.compile(r"(tcp|udp|tls|quic)/[^\s/,]+:\d{1,5}")


def nav_api_node(robot, layout):
    """@NAV_API_NODE@: the nav_api_zenoh gateway's node block for profile nav_api.zenoh, "" without it."""
    z = robot["nav_api"]["zenoh"]
    if z is None:
        return ""
    rfile = _robot_file(robot)
    if not z["listen"]:
        raise ProfileError("%s: nav_api.zenoh.listen: expected at least one Zenoh endpoint" % rfile)
    for i, e in enumerate(z["listen"]):
        if not ZENOH_ENDPOINT_RE.fullmatch(e):
            raise ProfileError("%s: nav_api.zenoh.listen[%d]: %r is not a Zenoh endpoint like tcp/0.0.0.0:7460"
                               % (rfile, i, e))
    if not z["max_goal_per_s"] > 0:
        raise ProfileError("%s: nav_api.zenoh.max_goal_per_s: expected > 0" % rfile)
    path = os.path.join(layout.core, NAV_API_ZENOH) if layout.external else "../../" + NAV_API_ZENOH
    return _emit_node({"id": "nav_api_zenoh", "path": path, "restart_policy": "on-failure", "restart_delay": 1.0,
                       "max_restart_delay": 10.0,
                       "env": {"NAV_ROBOT_ID": robot["robot_id"], "NAV_ZENOH_LISTEN": ",".join(z["listen"]),
                               "NAV_ZENOH_TOKEN_FILE": z["token_file"],
                               "NAV_ZENOH_MAX_GOAL_PER_S": str(z["max_goal_per_s"]),
                               **({"NAV_API_PORT": str(robot["nav_api"]["app_port"])}
                                  if robot["nav_api"]["app_port"] != NAV_API_PORT_DEFAULT else {})},
                       "inputs": {"tick": "dora/timer/millis/1000"}})


def _fill(value, subst, where):
    """Placeholders in one string of a driver's node block."""
    if not isinstance(value, str) or not value or "\n" in value:
        raise ProfileError("%s: expected a one-line string, got %r" % (where, value))
    for k, v in subst.items():
        value = value.replace(k, v)
    m = PLACEHOLDER_RE.search(value)
    if m:
        raise ProfileError("%s: unknown placeholder %s (known: %s)" % (where, m.group(), ", ".join(sorted(subst))))
    return value


def _number(value, where):
    if isinstance(value, bool) or not isinstance(value, (int, float)) or not value >= 0:
        raise ProfileError("%s: expected a number >= 0, got %r" % (where, value))
    return value


def _node_block(kind, d, dfile, node_id, subst):
    """The checked node of a driver: {key: value} in NODE_KEYS order, placeholders filled, id = node_id."""
    node = d["node"]
    at = lambda k: "%s: node.%s" % (dfile, k)   # noqa: E731
    for key in node:
        if key not in NODE_KEYS:
            raise ProfileError("%s: %s" % (at(key), unknown_node_key(key)))
    if kind == "chassis" and "id" in node:
        raise ProfileError("%s: the chassis node's id is the robot profile's chassis.node_id; leave it out" % at("id"))
    if "path" not in node:
        raise ProfileError("%s: missing required field" % at("path"))
    out = {"id": node_id}
    for key in NODE_KEYS[1:]:
        if key not in node:
            continue
        value = node[key]
        if key in ("path", "args"):
            out[key] = _fill(value, subst, at(key))
        elif key == "restart_policy":
            if value not in RESTART_POLICIES:
                raise ProfileError("%s: expected one of %s, got %r" % (at(key), list(RESTART_POLICIES), value))
            out[key] = value
        elif key in ("restart_delay", "max_restart_delay"):
            out[key] = _number(value, at(key))
        elif key == "env":
            if not isinstance(value, dict):
                raise ProfileError("%s: expected a mapping of variables, got %r" % (at(key), value))
            env = {}
            for k, v in value.items():
                w = at("env.%s" % k)
                if not isinstance(k, str) or not ENV_KEY_RE.fullmatch(k):
                    raise ProfileError("%s: not a variable name" % w)
                check_env_name(k, w)
                if isinstance(v, str):
                    v = _fill(v, subst, w)
                elif isinstance(v, bool) or not isinstance(v, (int, float)):
                    raise ProfileError("%s: expected a string, number or true/false, got %r" % (w, v))
                env[k] = v
            out[key] = env
        elif key == "inputs":
            if not isinstance(value, dict) or not value:
                raise ProfileError("%s: expected a mapping of inputs, got %r" % (at(key), value))
            inputs = {}
            for k, v in value.items():
                w = at("inputs.%s" % k)
                if not isinstance(k, str) or not ID_RE.fullmatch(k):
                    raise ProfileError("%s: not an input name" % w)
                src, extra = (v.get("source"), {kk: vv for kk, vv in v.items() if kk != "source"}) \
                    if isinstance(v, dict) else (v, {})
                for kk in extra:
                    if kk != "queue_size":
                        raise ProfileError("%s.%s: unknown field (known: source, queue_size)" % (w, kk))
                src = _fill(src, subst, w)
                if not SOURCE_RE.fullmatch(src):
                    raise ProfileError("%s: expected <node>/<output> or dora/timer/millis/<n>, got %r" % (w, src))
                if "queue_size" in extra:
                    q = extra["queue_size"]
                    if isinstance(q, bool) or not isinstance(q, int) or q < 1:
                        raise ProfileError("%s.queue_size: expected a whole number >= 1, got %r" % (w, q))
                    inputs[k] = {"source": src, "queue_size": q}
                else:
                    inputs[k] = src
            out[key] = inputs
        elif key == "outputs":
            if (not isinstance(value, list) or not value
                    or any(not isinstance(o, str) or not ID_RE.fullmatch(o) for o in value)
                    or len(set(value)) != len(value)):
                raise ProfileError("%s: expected a list of distinct output names, got %r" % (at(key), value))
            out[key] = list(value)
    return out


def _emit_node(node, scalar=_scalar):
    """The node as dataflow text: keys in NODE_KEYS order (then the profile's POOL_KEY), inputs and outputs in flow
    style; each scalar as `scalar` writes it (default _scalar: YAML's own quoting, as the drivers' blocks and the
    gateway are written; assemble.emit_node passes its JSON-style quoting for the description nodes)."""
    lines = ["  - id: %s" % node["id"]]
    for key in EMITTED_NODE_KEYS[1:]:
        if key not in node:
            continue
        value = node[key]
        if key == "env":
            lines.append("    env:")
            lines += ["      %s: %s" % (k, scalar(v)) for k, v in value.items()]
        elif key == "inputs":
            lines.append("    inputs:")
            for k, v in value.items():
                if isinstance(v, dict):
                    v = "{%s}" % ", ".join("%s: %s" % (kk, scalar(vv)) for kk, vv in v.items())
                else:
                    v = scalar(v)
                lines.append("      %s: %s" % (k, v))
        elif key == "outputs":
            lines.append("    outputs: [%s]" % ", ".join(value))
        else:
            lines.append("    %s: %s" % (key, scalar(value)))
    return "\n".join(lines)


# --- the dataflow ---

ASSEMBLED = "the assembled dataflow"      # _check_graph's name for a node whose id no file sets


def _check_graph(text, id_owner, node_owner, whole=ASSEMBLED):
    """Unique node ids, and every input's source is an output of a node. So that an error names the file to fix:
    id_owner = {node id: (file, field) that sets the id}, node_owner = {driver node id: its driver file}; whole names
    the rest."""
    nodes = yaml.safe_load(text)["nodes"]
    outputs = {}
    for n in nodes:
        if n["id"] in outputs:
            f, field = id_owner.get(n["id"], (whole, "nodes"))
            raise ProfileError("%s: %s: %r is already a node of the dataflow (%s)"
                               % (f, field, n["id"], ", ".join(m["id"] for m in nodes)))
        outputs[n["id"]] = set(n.get("outputs") or [])
    for n in nodes:
        for name, v in (n.get("inputs") or {}).items():
            src = v["source"] if isinstance(v, dict) else v
            node, _, output = src.partition("/")
            if node == "dora" or output in outputs.get(node, ()):
                continue
            if n["id"] in node_owner:
                raise ProfileError("%s: node.inputs.%s: %s is not an output of the dataflow"
                                   % (node_owner[n["id"]], name, src))
            if node in node_owner:
                raise ProfileError("%s: node.outputs: the dataflow's input %s.%s needs %s, which the driver's node "
                                   "does not output" % (node_owner[node], n["id"], name, src))
            raise ProfileError("%s: %s.inputs.%s: %s is not an output of any node"
                               % (whole, n["id"], name, src))


def with_render_id(text, render_id):
    """The dataflow text with "# render id: <id>" closing its banner (the last line before "nodes:")."""
    head, sep, rest = text.partition("\nnodes:\n")
    return "%s\n# render id: %s%s%s" % (head, _render_id(render_id), sep, rest)


def render_dataflow(robot, site, repo, render_id=None, flow="nav", map_dir=None, log_dir=None, map_origin=None):
    """The dataflow apps/<apps_dir>/<dataflow_name>.gen.yml as text: assemble.assemble_dataflow (its errors are this
    function's: an unimplemented driver, a bad profile, site or argument). render_id (render.py): written into the
    banner as "# render id: <id>", as RENDER_ID into bringup.env.

    flow: "nav" (the navigation dataflow, apps/<apps_dir>/<dataflow_name>.gen.yml), or "mapping" / "localization"
    (<dataflow_name>-mapping.gen.yml / -localization.gen.yml): sensors, the mapper or the localization chain, and a
    nav_logger -- no planner, no controller, and a chassis only when a module there reads its odometry, then listen-only.
    mapping: site is None (none exists before a map is made), map_dir (absolute) is where the mapper saves its map and
    nav_logger writes <map_dir>/log; map_origin = (x, y, yaw_deg) the start pose in the map being made. localization:
    log_dir (absolute, optional) is nav_logger's NAV_LOG_DIR. nav, and localization without log_dir: the robot's own
    nav_log_dir(robot)."""
    from .assemble import assemble_dataflow     # assemble imports this module
    text = assemble_dataflow(robot, site, repo, flow=flow, map_dir=map_dir, log_dir=log_dir, map_origin=map_origin)
    return text if render_id is None else with_render_id(text, render_id)


# --- bridge.json ---

def _model(robot, repo):
    """The robot_model* keys of bridge.json, from studio.model (none: robot_model null, Studio draws no model)."""
    model = robot["studio"].get("model")
    if model is None:
        return {"robot_model": None}
    rfile = _robot_file(robot)
    rel = model["file"]
    where = "%s: studio.model.file" % rfile
    if os.path.isabs(rel):
        raise ProfileError("%s: %r: expected a path relative to robots/%s/" % (where, rel, robot["robot"]))
    stem, ext = os.path.splitext(os.path.basename(rel))
    if ext.lower() not in MODEL_TYPES:
        raise ProfileError("%s: %r: expected a model file (%s)" % (where, rel, ", ".join(MODEL_TYPES)))
    _, root = as_layout(repo).robot(robot["robot"])     # the robot's directory: in a package or the tree
    path = os.path.normpath(os.path.join(root, "robots", robot["robot"], rel))
    h = hashlib.sha256()
    try:
        with open(path, "rb") as f:
            for chunk in iter(lambda: f.read(1 << 20), b""):
                h.update(chunk)
    except OSError as e:
        raise ProfileError("%s: cannot read %s: %s" % (where, path, e.strerror))
    return {
        "robot_model": stem,
        "robot_model_file": path,
        "robot_model_color": list(model["color"]),
        "robot_model_pose": {"xyz": list(model["pose"]["xyz"]), "rpy": list(model["pose"]["rpy"])},
        "robot_model_sha256": h.hexdigest(),
    }


def render_bridge(robot, site, env, repo):
    """bridge.json as a dict: the template's defaults, the robot's and the site's values. env: the declared
    environment (DECLARED_ENV); cmd.goal_enabled is true only for NAV_VIZ_CMD_GOAL_ENABLED == "1"."""
    check_names(robot)
    text = _read_text(repo, BRIDGE_TEMPLATE)
    try:
        out = json.loads(text)
    except ValueError as e:
        raise ProfileError("%s: (file): invalid JSON: %s" % (BRIDGE_TEMPLATE, e))
    if not isinstance(out, dict) or not isinstance(out.get("cmd"), dict):
        raise ProfileError("%s: cmd: expected the command channel's mapping" % BRIDGE_TEMPLATE)
    for key in BRIDGE_ROBOT_KEYS + ("format",):
        if key in out:
            raise ProfileError("%s: %s: a robot value; it comes from the profiles" % (BRIDGE_TEMPLATE, key))
    if "forward" in out["cmd"]:
        raise ProfileError("%s: cmd.forward: comes from the profile's nav_api.operator_port (nav_command's "
                           "NAV_COMMAND_PORT); do not write it in the template" % BRIDGE_TEMPLATE)
    out["_comment"] = ("Generated by tools/profile/render.py from robots/%s/robot.yaml and sites/%s/site.yaml over %s; "
                       "do not edit." % (robot["robot"], site["site"], BRIDGE_TEMPLATE))
    # the file's format version (contracts/versions.yaml bridge_json): Studio's bridge refuses a major it does not read
    out["format"] = str(load_versions(as_layout(repo).core)["interfaces"]["bridge_json"]["version"])
    out["robot_id"] = robot["robot_id"]
    from .assemble import site_grid_yaml     # assemble imports this module
    out["map_yaml"] = site_map(site, "grid_yaml", "the bridge", site_grid_yaml(robot, site, repo))
    out["map_pcd"] = site["map"].get("pcd")      # null: no point-cloud map (a site whose modules need none)
    out["footprint"] = copy.deepcopy(robot["base"]["footprint"])
    out["cmd"]["goal_enabled"] = env.get("NAV_VIZ_CMD_GOAL_ENABLED") == "1"
    # Studio's commands go to nav_command's operator port: the same rendered value as the dataflow's NAV_COMMAND_PORT
    # (nav_command listens on loopback only)
    out["cmd"]["forward"] = "127.0.0.1:%d" % robot["nav_api"]["operator_port"]
    out.update(_model(robot, repo))
    return out


# --- bringup.env ---

def _render_id(value):
    if not isinstance(value, str) or not re.fullmatch(r"[0-9a-f]{16}", value):
        raise ValueError("render id: expected 16 hex digits, got %r" % (value,))
    return value


def _token(value, rfile, field):
    if not isinstance(value, str):
        raise ProfileError("%s: %s: expected a string, got %r" % (rfile, field, value))
    if not TOKEN_RE.fullmatch(value):
        raise ProfileError("%s: %s: %r: only letters, digits and _.:@+- (it goes into bringup.env, which "
                           "autostart.sh sources)" % (rfile, field, value))
    return value


def bringup_waits(robot, driver, dfile):
    """(hosts to ping, links to wait for) before the dataflow starts (ruling R7).

    Derived: a ping of sensors.lidar.network.lidar_ip (none without sensors.lidar), and the link chassis.params.<p>
    when the chassis driver declares `bringup_link_param: <p>`. A given bringup.wait_for replaces that, but may not
    hold a second, different copy of either: each ping must be the lidar_ip and each link_up the chassis link, when
    the profile has them."""
    rfile = _robot_file(robot)
    lidar = robot["sensors"].get("lidar")
    lidar_ip = lidar["network"].get("lidar_ip") if lidar is not None else None
    if lidar_ip is not None:
        _token(lidar_ip, rfile, "sensors.lidar.network.lidar_ip")
    param, link = driver.get("bringup_link_param"), None
    if param is not None:
        if not isinstance(param, str) or not param:
            raise ProfileError("%s: bringup_link_param: expected the name of a chassis param, got %r" % (dfile, param))
        params = robot["chassis"]["params"]
        if param not in params:
            raise ProfileError("%s: chassis.params.%s: missing (driver %s waits for this link)"
                               % (rfile, param, driver["name"]))
        link = _token(params[param], rfile, "chassis.params." + param)
    given = robot["bringup"]["wait_for"]
    if given is None:
        return ([lidar_ip] if lidar_ip else []), ([link] if link else [])
    ping, links = [], []
    for i, entry in enumerate(given):
        ((kind, value),) = entry.items()
        field = "bringup.wait_for[%d].%s" % (i, kind)
        if kind not in WAIT_KINDS:
            raise ProfileError("%s: %s: unknown wait (expected %s)" % (rfile, field, " or ".join(WAIT_KINDS)))
        _token(value, rfile, field)
        if kind == "ping":
            if lidar_ip is not None and value != lidar_ip:
                raise ProfileError("%s: %s: %s differs from sensors.lidar.network.lidar_ip %s (leave bringup.wait_for "
                                   "out to derive it)" % (rfile, field, value, lidar_ip))
            ping.append(value)
        else:
            if link is not None and value != link:
                raise ProfileError("%s: %s: %s differs from chassis.params.%s %s (leave bringup.wait_for out to "
                                   "derive it)" % (rfile, field, value, param, link))
            links.append(value)
    return ping, links


def render_bringup_env(robot, repo, render_id=None):
    """bringup.env: KEY=VALUE lines, each value one shell word (lists space-separated inside quotes); with render_id
    (render.py) a last line RENDER_ID=<id>, the id the dataflow's banner carries."""
    check_names(robot)
    rfile = _robot_file(robot)
    driver, dfile = _driver("chassis", robot, repo)
    ping, links = bringup_waits(robot, driver, dfile)
    units = [_token(u, rfile, "bringup.conflicting_user_units[%d]" % i)
             for i, u in enumerate(robot["bringup"]["conflicting_user_units"])]
    values = [
        ("ROBOT_ID", robot["robot_id"]),
        ("DATAFLOW_NAME", robot["dataflow_name"]),
        ("DATAFLOW_FILE", robot["dataflow_name"] + DATAFLOW_SUFFIX),
        ("APPS_DIR", robot["apps_dir"]),
        ("CHASSIS_NODE", robot["chassis"]["node_id"]),
        ("WAIT_PING", " ".join(ping)),
        ("WAIT_LINK", " ".join(links)),
        ("CONFLICTING_USER_UNITS", " ".join(units)),
    ]
    if zenoh_overlay(robot) is not None:      # for the Dora daemon (autostart.sh); only with dora.zenoh_real_time_queue
        values.append(("ZENOH_OVERLAY", GEN_DIR + "/" + ZENOH_OVERLAY_FILE))
    if render_id is not None:
        values.append(("RENDER_ID", _render_id(render_id)))
    lines = ["# Generated by tools/profile/render.py from robots/%s/robot.yaml -- do not edit. Sourced by autostart.sh;"
             % robot["robot"],
             "# lists are space-separated."]
    lines += ["%s=%s" % (k, shlex.quote(v)) for k, v in values]
    return "\n".join(lines) + "\n"
