"""The Dora dataflow, the viz bridge config and bringup.env from a robot profile and a site profile (design 5., 8., 9.).

render_dataflow: tools/profile/templates/dataflow_common.yml holds every node but the lidar and the chassis. The node
  blocks of their drivers (robots/_drivers/<driver>.yaml, `node:`) go in at the lines @LIDAR_NODE@ / @CHASSIS_NODE@;
  @LIDAR@ / @CHASSIS@ become the two node ids, @GEN@ the directory of the generated node configs relative to the
  dataflow (gen) and @MAP_PCD@ the site's map. The template is text, so its comments stay in the result. The result is
  checked before it is returned: node ids unique, every input's source an output of a node (or a dora/ timer).
render_bridge: tools/profile/templates/bridge.json (Studio's defaults) with the robot's values; the goal channel is on
  only with NAV_VIZ_CMD_GOAL_ENABLED=1 in the declared environment.
render_bringup_env: KEY=VALUE lines that autostart.sh sources (one shell word each).

A profile the templates cannot render -- one with a pipeline:, a sensor other than sensors.lidar / sensors.imu, a
new-format sensor description, or no sensors.lidar (nav modules P1b, decisions 2-3) -- is rendered by the assembler
(assemble.assemble_dataflow); every legacy profile renders from the templates as before (assemble.is_legacy_profile).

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
from .render_configs import (DRIVERS_DIR, _robot_file, check_abs_dir, check_imu_source, check_point_format,
                             planner_for, site_map)
from .schema import ProfileError, is_module_description, load_driver_file
from .versions import load_versions

TEMPLATES = "tools/profile/templates"
DATAFLOW_TEMPLATE = TEMPLATES + "/dataflow_common.yml"
BRIDGE_TEMPLATE = TEMPLATES + "/bridge.json"
FLOWS = ("nav", "mapping", "localization")      # nav: the navigation dataflow; the others never move the car
FLOW_TEMPLATES = {"nav": DATAFLOW_TEMPLATE, "mapping": TEMPLATES + "/dataflow_mapping.yml",
                  "localization": TEMPLATES + "/dataflow_localization.yml"}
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
    """@NAV_PORT_ENV@: navcmd's NAV_COMMAND_PORT / NAV_API_PORT lines from nav_api.operator_port / app_port, each
    only when it is not nav_command's default ("" drops the line: the Tracer's dataflow stays as its golden file)."""
    n = robot["nav_api"]
    lines = ["      %s: \"%d\"" % (k, v) for k, v, d in (("NAV_COMMAND_PORT", n["operator_port"], NAV_COMMAND_PORT_DEFAULT),
                                                     ("NAV_API_PORT", n["app_port"], NAV_API_PORT_DEFAULT)) if v != d]
    return "\n".join(lines)


def nav_logger_env(log_dir):
    """@NAV_LOGGER_ENV@: nav_logger's env block, or "" (line dropped) when the logger's default is that directory
    (the Tracer's dataflow stays as its golden file)."""
    if log_dir is None or log_dir == NAV_LOGGER_DEFAULT_DIR:
        return ""
    return "    env:\n      NAV_LOG_DIR: %s" % _scalar(log_dir)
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

DRIVER_KEYS = ("name", "kind", "implemented", "config", "node", "bringup_link_param",
               "double",   # double: conformance kit only (tools/conformance/conflib/kit.py), ignored here
               "point_format",   # lidar drivers: their pointcloud wire format (render_configs: hdl input_format)
               "chassis_contract_version",   # chassis drivers: the docs/CHASSIS_CONTRACT.md version they keep
               "odom_type")      # chassis drivers: the type of their odom output (chassis.odom), default odom.wheel/v1
CHASSIS_CONTRACT_VERSIONS = (1,)   # known versions; a chassis driver that does not declare one is read as 1
NODE_KEYS = ("id", "path", "restart_policy", "restart_delay", "max_restart_delay", "args", "env", "inputs", "outputs")
RESTART_POLICIES = ("never", "on-failure", "always")
WAIT_KINDS = ("ping", "link_up")


# --- names ---

def _site_file(site):
    return "sites/%s/site.yaml" % site["site"]


def _driver_file(name):
    return "%s/%s.yaml" % (DRIVERS_DIR.replace(os.sep, "/"), name)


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

# a template node's path relative to apps/<apps_dir>/ (the tree's binaries and scripts), rewritten absolute when the
# dataflow is rendered into a workspace outside the tree
_TEMPLATE_PATH_RE = re.compile(r"^(\s*(?:-\s+)?path:\s+)\.\./\.\./(\S+)\s*$")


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


def _absolute_template_line(core, line):
    m = _TEMPLATE_PATH_RE.match(line)
    return "%s%s" % (m.group(1), os.path.join(core, m.group(2))) if m else line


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
            raise ProfileError("%s: unknown field (known: %s)" % (at(key), ", ".join(NODE_KEYS)))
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


def _emit_node(node):
    """The node as dataflow text, in the template's style (flow inputs / outputs)."""
    lines = ["  - id: %s" % node["id"]]
    for key in NODE_KEYS[1:]:
        if key not in node:
            continue
        value = node[key]
        if key == "env":
            lines.append("    env:")
            lines += ["      %s: %s" % (k, _scalar(v)) for k, v in value.items()]
        elif key == "inputs":
            lines.append("    inputs:")
            for k, v in value.items():
                if isinstance(v, dict):
                    v = "{%s}" % ", ".join("%s: %s" % (kk, _scalar(vv)) for kk, vv in v.items())
                else:
                    v = _scalar(v)
                lines.append("      %s: %s" % (k, v))
        elif key == "outputs":
            lines.append("    outputs: [%s]" % ", ".join(value))
        else:
            lines.append("    %s: %s" % (key, _scalar(value)))
    return "\n".join(lines)


# --- the dataflow ---

def _check_graph(text, id_owner, node_owner, template=DATAFLOW_TEMPLATE):
    """Unique node ids, and every input's source is an output of a node. So that an error names the file to fix:
    id_owner = {driver node id: (file, field) that sets the id}, node_owner = {driver node id: its driver file}."""
    nodes = yaml.safe_load(text)["nodes"]
    outputs = {}
    for n in nodes:
        if n["id"] in outputs:
            f, field = id_owner.get(n["id"], (template, "nodes"))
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
                               % (template, n["id"], name, src))


def _expand(repo, template, blocks, inline):
    """The template's text as lines: "##" lines dropped; a line that is alone a key of blocks becomes that block (and
    is dropped when the block is empty); the other lines get the inline placeholders filled."""
    lines, placed = [], set()
    for line in _read_text(repo, template).splitlines():
        if line.startswith("##"):
            continue                                   # notes on the template itself
        if line.strip() in blocks:
            if line.strip() in placed:
                raise ProfileError("%s: %s: more than once" % (template, line.strip()))
            placed.add(line.strip())
            if blocks[line.strip()]:
                lines.append(blocks[line.strip()])
            continue
        for k, v in inline.items():
            line = line.replace(k, v)
        m = PLACEHOLDER_RE.search(line)
        if m:
            raise ProfileError("%s: unknown placeholder %s" % (template, m.group()))
        lines.append(line)
    for k in sorted(set(blocks) - placed):
        raise ProfileError("%s: %s: missing (the line where the driver's node goes)" % (template, k))
    return lines


def render_dataflow(robot, site, repo, render_id=None, flow="nav", map_dir=None, log_dir=None, map_origin=None):
    """The dataflow apps/<apps_dir>/<dataflow_name>.gen.yml as text. ProfileError when a driver is not implemented.
    render_id (render.py): written into the banner as "# render id: <id>", as RENDER_ID into bringup.env.

    flow: "nav" (the navigation dataflow, apps/<apps_dir>/<dataflow_name>.gen.yml), or "mapping" / "localization"
    (<dataflow_name>-mapping.gen.yml / -localization.gen.yml): sensors, super_lio or the localization chain, and a
    nav_logger -- no chassis, no planner, no controller. mapping: site is None (none exists before a map is made),
    map_dir (absolute) is where super_lio saves map.pcd and nav_logger writes <map_dir>/log. localization: log_dir
    (absolute, optional) is nav_logger's NAV_LOG_DIR. nav, and localization without log_dir: the robot's own
    nav_log_dir(robot)."""
    if flow not in FLOWS:
        raise ProfileError("--flow: expected one of %s, got %r" % (", ".join(FLOWS), flow))
    from .assemble import assemble_dataflow, is_legacy_profile     # assemble imports this module
    if not is_legacy_profile(robot, repo):
        text = assemble_dataflow(robot, site, repo, flow=flow, map_dir=map_dir, log_dir=log_dir, map_origin=map_origin)
        if render_id is None:
            return text
        head, sep, rest = text.partition("\nnodes:\n")     # the render id closes the banner, as below
        return "%s\n# render id: %s%s%s" % (head, _render_id(render_id), sep, rest)
    nav = flow == "nav"
    check_names(robot)
    rfile = _robot_file(robot)
    drivers = load_drivers(robot, repo, chassis=nav)
    for kind, field in (("lidar", "sensors.lidar.driver"), ("chassis", "chassis.driver"), ("imu", "sensors.imu.driver")):
        if kind not in drivers:
            continue
        d, dfile = drivers[kind]
        if not d["implemented"]:
            raise ProfileError("%s: %s: driver %s is not implemented (%s: implemented: false)"
                               % (rfile, field, d["name"], dfile))
    if flow == "mapping":
        if site is not None:
            raise ProfileError("--site: a mapping render has no site")
        check_abs_dir(map_dir, "--map-dir")
    else:
        pcd = site_map(site, "pcd", "the localization")
        if "\n" in pcd:
            raise ProfileError("%s: map.pcd: expected a one-line path" % _site_file(site))
        if log_dir is not None:
            check_abs_dir(log_dir, "--log-dir")

    lidar, lfile = drivers["lidar"]
    check_imu_source(robot, lidar)
    check_point_format(robot, lidar)
    lidar_id = lidar["node"].get("id")
    if not isinstance(lidar_id, str) or not ID_RE.fullmatch(lidar_id):
        raise ProfileError("%s: node.id: expected the lidar node's id (letters, digits, _ and -), got %r"
                           % (lfile, lidar_id))
    chassis_id = robot["chassis"]["node_id"]
    # @IMU@: the node whose imu output super_lio and hdl read -- the lidar (its built-in IMU), or the separate IMU's
    # node (sensors.imu), whose block goes where @IMU_NODE@ is (that line is dropped without a separate IMU)
    imu_id, ifile = lidar_id, None
    if "imu" in drivers:
        imu, ifile = drivers["imu"]
        imu_id = imu["node"].get("id")
        if not isinstance(imu_id, str) or not ID_RE.fullmatch(imu_id) or imu_id in (lidar_id, chassis_id):
            raise ProfileError("%s: node.id: expected the IMU node's id (letters, digits, _ and -; not the lidar's "
                               "or the chassis's), got %r" % (ifile, imu_id))
    subst = {"@GEN@": GEN_DIR, "@LIDAR@": lidar_id, "@IMU@": imu_id}
    if nav:
        planner_config, planner_bin = planner_for(robot)
        subst.update({"@PLANNER_CONFIG@": planner_config, "@PLANNER_PATH@": "../../build/" + planner_bin,
                      "@CHASSIS@": chassis_id})
    layout = as_layout(repo)
    blocks = {
        "@IMU_NODE@": _emit_node(_placed(layout, robot, imu, _node_block("imu", imu, ifile, imu_id, subst)))
        if ifile else "",
        "@LIDAR_NODE@": _emit_node(_placed(layout, robot, lidar, _node_block("lidar", lidar, lfile, lidar_id, subst))),
    }
    if nav:
        blocks["@NAV_API_NODE@"] = nav_api_node(robot, layout)
        ackermann = robot["kinematics"]["type"] == "ackermann"
        blocks["@PLANNER_REPLAN@"] = ("      replan: pure_pursuit/replan          # the controller's replan request "
                                      "(at a cusp, at the goal)" if ackermann else "")
        blocks["@NAV_LOGGER_ACKERMANN@"] = ("      replan: pure_pursuit/replan\n      controller_phase: pure_pursuit/phase\n"
                                            "      plan_info: astar_planner/plan_info" if ackermann else "")
        chassis_d, chassis_file = drivers["chassis"]
        blocks["@CHASSIS_NODE@"] = _emit_node(_placed(layout, robot, chassis_d, _node_block(
            "chassis", chassis_d, chassis_file, chassis_id, subst)))
    inline = dict(subst)
    inline["@ROBOT_ID@"] = _scalar(robot["robot_id"])
    if nav:
        ackermann = robot["kinematics"]["type"] == "ackermann"
        inline["@PP_OUTPUTS@"] = ", replan, phase" if ackermann else ""
        inline["@PLANNER_OUTPUTS@"] = ", plan_info" if ackermann else ""
    # nav: the bare name for apps_dir tracer (its golden file), ../common/ otherwise; mapping / localization always
    # ../common/; into a workspace: absolute
    inline["@NAV_LOGGER@"] = nav_logger_path(robot) if nav else NAV_LOGGER_PATH
    if layout.external:
        inline["@NAV_LOGGER@"] = os.path.join(layout.core, "apps", "common", "nav_logger.py")
    if flow == "mapping":
        inline["@LOG_DIR@"] = _scalar(os.path.join(map_dir, "log"))
    else:
        inline["@MAP_PCD@"] = _scalar(pcd)
    if flow != "mapping":
        blocks["@NAV_LOGGER_ENV@"] = nav_logger_env(log_dir or nav_log_dir(robot))
        blocks["@NAV_PORT_ENV@"] = nav_port_env(robot)

    template = FLOW_TEMPLATES[flow]
    lines = _expand(repo, template, blocks, inline)
    if layout.external:                  # the tree's nodes, absolute: the dataflow sits outside the tree
        lines = [_absolute_template_line(layout.core, ln) for ln in lines]

    name = robot["dataflow_name"] if nav else "%s-%s" % (robot["dataflow_name"], flow)
    srcs = "robots/%s/robot.yaml and sites/%s/site.yaml" % (robot["robot"], site["site"]) if site else \
        "robots/%s/robot.yaml" % robot["robot"]
    banner = [
        "# Generated by tools/profile/render.py from %s; do not edit." % srcs,
        "# Change the profiles, the drivers (%s)" % ", ".join([lfile] + ([ifile] if ifile else [])
                                                               + ([drivers["chassis"][1]] if nav else [])),
        "# or the template (%s), then render again." % template,
        "# Run from this directory (nodes use paths relative to it): dora start %s%s --name %s  (or autostart.sh)"
        % (name, DATAFLOW_SUFFIX, name),
    ]
    if not nav:
        banner[-1] = banner[-1].replace("  (or autostart.sh)", "")
        banner.append("# The %s flow has no chassis and no planner: the car is driven by the RC remote only."
                      % flow)
    if render_id is not None:
        banner.append("# render id: %s" % _render_id(render_id))
    text = "\n".join(banner + lines) + "\n"
    owners = {lidar_id: (lfile, "node.id")}
    files = {lidar_id: lfile}
    if nav:
        owners[chassis_id], files[chassis_id] = (rfile, "chassis.node_id"), drivers["chassis"][1]
    if ifile:
        owners[imu_id], files[imu_id] = (ifile, "node.id"), ifile
    _check_graph(text, owners, files, template)
    return text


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
    if render_id is not None:
        values.append(("RENDER_ID", _render_id(render_id)))
    lines = ["# Generated by tools/profile/render.py from robots/%s/robot.yaml -- do not edit. Sourced by autostart.sh;"
             % robot["robot"],
             "# lists are space-separated."]
    lines += ["%s=%s" % (k, shlex.quote(v)) for k, v in values]
    return "\n".join(lines) + "\n"
