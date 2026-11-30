"""The Dora dataflow assembled from module descriptions (spec 10; nav modules P1a, Task 8).

assemble_dataflow gives the dataflow render_dataflow renders from its template -- the same text once comments are
stripped (decision 2) -- built from:
  - the module chosen for each role (pipeline, else default_pipeline): modules/_catalog/<name>.yaml;
  - the spine, fixed by the core: modules/_catalog/spine/{navcmd,goal_resume,cmd_gate,nav_logger}.yaml;
  - the legacy driver descriptions robots/_drivers/<name>.yaml read as modules (modules.module_from_driver): the lidar
    and the separate IMU as the sensor instances `lidar` / `imu` bound to the slots lidar3d / imu, and (nav only) the
    chassis, whose node id is chassis.node_id. Their node blocks are written as today (_node_block, _placed,
    _emit_node);
  - the nav_api_zenoh gateway's block exactly as render_dataflow.nav_api_node writes it (it has no description).
Nodes go in ORDER, by role; inside a role in the description's order. {port: ...} inputs are resolved and type-checked
(wiring), the black box (spine.logger) gets the chosen modules' `observe` inputs before its own (decision 3), then the
graph (render_dataflow._check_graph) and the safety rules (wiring.check_safety) are checked.

assemble_configs does the same for the gen/ config files (render_configs / render_mapping_configs): each module's
`config` entries (tuning name -> node, gen, default | build, derive, from_profile), the legacy drivers' configs and sim2d.

P1a: not called by render.py yet (P1b switches it); no pipeline: / sensors: table in the profile yet, so `pipeline`
is an argument. Nothing here writes a file or reads os.environ; equal inputs give equal text."""
import copy
import json
import os
from collections import namedtuple

import yaml

from .layout import as_layout
from .modules import load_module, module_from_driver
from .derive import BUILDS, run_derive
from .render_configs import (_PLANNERS, _apply, _comment, _load_driver, _merge, _parse_cfg_path, _profile_get, _read,
                             _render_driver, _render_sim2d, _robot_file, _ros_params,
                             check_abs_dir, check_imu_source, check_point_format, planner_for)
from .render_dataflow import (DATAFLOW_SUFFIX, ENV_KEY_RE, FLOWS, GEN_DIR, ID_RE, NAV_LOGGER_PATH, NODE_KEYS,
                              _absolute_template_line, _check_graph, _emit_node, _fill, _node_block, _placed, _scalar,
                              _site_file, check_names, load_drivers, nav_api_node, nav_log_dir, nav_logger_env,
                              nav_logger_path, nav_port_env, node_path)
from .schema import ProfileError
from .types import load_types
from .wiring import check_safety, collect_ports, resolve_inputs

ORDER = ("sensor", "localization", "mapper", "obstacle", "spine.navcmd", "spine.resume", "path_source", "tracker",
         "spine.gate", "chassis", "spine.logger", "spine.gateway")
FLOW_ROLES = {"nav": {"sensor", "localization", "obstacle", "spine.navcmd", "spine.resume", "path_source", "tracker",
                      "spine.gate", "chassis", "spine.logger", "spine.gateway"},
              "localization": {"sensor", "localization", "spine.navcmd", "spine.logger"},
              "mapping": {"sensor", "mapper", "spine.logger"}}
# the black box's fixed input names for the localization ports (L4 and today's logs read them)
LOGGER_ROLE_PORTS = {"localization.state": "refine_state", "localization.trust": "trust",
                     "localization.pose": "map_base"}
SPINE_MODULES = {"spine.navcmd": "navcmd", "spine.resume": "goal_resume", "spine.gate": "cmd_gate",
                 "spine.logger": "nav_logger"}
PIPELINE_ROLES = ("localization", "mapper", "obstacle", "path_source", "tracker")   # the roles a pipeline chooses
GATEWAY = "spine.gateway"
ASSEMBLED = "the assembled dataflow"      # _check_graph's name for a node no file owns (every node has an owner)
_OBSERVED_ROLES = {"localization", "mapper"}   # their modules' LOGGER_ROLE_PORTS
_DRIVER_FIELDS = (("lidar", "sensors.lidar.driver"), ("chassis", "chassis.driver"), ("imu", "sensors.imu.driver"))

# one node of the result: its node dict (checked by _check_graph / check_safety), its text, role, the file and field
# that set its id, the driver description it comes from (or None), (Module, index, raw node) of a description's node
_Entry = namedtuple("_Entry", "node text role file id_field driver described")


def default_pipeline(robot):
    """The module of each choosable role when the profile chooses none: today's dataflow. path_source by the robot's
    kinematics, as render_configs.planner_for (grid A* for differential, Hybrid A* for ackermann)."""
    return {"localization": "lio3d_hdl", "mapper": "super_lio_map", "obstacle": "cloud_to_scan",
            "path_source": _PLANNERS[robot["kinematics"]["type"]][0], "tracker": "pure_pursuit"}


# --- the legacy profile's sensors (sensors.lidar, sensors.imu) ---

def _bindings(robot, lidar_driver):
    """slot -> instance, today's rule: the imu slot is the separate IMU (sensors.imu), else the lidar's built-in one --
    which must exist (check_imu_source, today's error); the lidar's point_format must be one super_lio parses
    (check_point_format), in render_dataflow's and render_configs' order."""
    check_imu_source(robot, lidar_driver)
    check_point_format(robot, lidar_driver)
    return {"lidar3d": "lidar", "imu": "imu" if robot["sensors"]["imu"] is not None else "lidar"}


def _check_implemented(robot, drivers):
    rfile = _robot_file(robot)
    for kind, field in _DRIVER_FIELDS:
        if kind not in drivers:
            continue
        d, dfile = drivers[kind]
        if not d["implemented"]:
            raise ProfileError("%s: %s: driver %s is not implemented (%s: implemented: false)"
                               % (rfile, field, d["name"], dfile))


def _instances(robot, layout, drivers):
    """(instance name -> sensor Module, slot -> instance) from checked, implemented drivers; the node id checks and
    messages are render_dataflow's."""
    lidar, lfile = drivers["lidar"]
    bindings = _bindings(robot, lidar)
    lidar_id = lidar["node"].get("id")
    if not isinstance(lidar_id, str) or not ID_RE.fullmatch(lidar_id):
        raise ProfileError("%s: node.id: expected the lidar node's id (letters, digits, _ and -), got %r"
                           % (lfile, lidar_id))
    made = {}
    if "imu" in drivers:        # today's order: the IMU's block is built before the lidar's
        imu, ifile = drivers["imu"]
        imu_id = imu["node"].get("id")
        if not isinstance(imu_id, str) or not ID_RE.fullmatch(imu_id) or imu_id in (lidar_id,
                                                                                    robot["chassis"]["node_id"]):
            raise ProfileError("%s: node.id: expected the IMU node's id (letters, digits, _ and -; not the lidar's "
                               "or the chassis's), got %r" % (ifile, imu_id))
        made["imu"] = module_from_driver(imu, ifile, layout.driver(imu["name"])[1], "imu", imu_id)
    made["lidar"] = module_from_driver(lidar, lfile, layout.driver(lidar["name"])[1], "lidar", lidar_id)
    return {k: made[k] for k in ("lidar", "imu") if k in made}, bindings


def legacy_instances(robot, layout):
    """(instance name -> Module, slot -> instance name) of a profile with sensors.lidar and the optional sensors.imu:
    the instances `lidar` (kind lidar3d) and `imu`; slot lidar3d -> lidar, slot imu -> imu or else lidar. ProfileError
    as render_dataflow gives it: a driver not implemented, a lidar without IMU and no separate one, a bad node id."""
    layout = as_layout(layout)
    drivers = load_drivers(robot, layout, chassis=False)
    _check_implemented(robot, drivers)
    return _instances(robot, layout, drivers)


def legacy_ctx(robot, site, layout, flow="nav", map_dir=None):
    """derive.Ctx of a legacy profile: bindings as legacy_instances, drivers {instance: driver description} (lidar, and
    imu with a separate IMU). Draft drivers are fine here: node configs render without an implemented driver."""
    layout = as_layout(layout)
    lidar = _load_driver(layout, robot["sensors"]["lidar"]["driver"])[0]
    bindings = _bindings(robot, lidar)
    drivers = {"lidar": lidar}
    if robot["sensors"]["imu"] is not None:
        drivers["imu"] = _load_driver(layout, robot["sensors"]["imu"]["driver"])[0]
    return {"robot": robot, "site": site, "flow": flow, "bindings": bindings, "drivers": drivers, "map_dir": map_dir}


# --- choosing the modules ---

def _pick(layout, rfile, role, name, types):
    field = "%s: pipeline.%s" % (rfile, role)
    if not isinstance(name, str) or not ID_RE.fullmatch(name):
        raise ProfileError("%s: %r is not a module name" % (field, name))
    path, _ = layout.module(name)
    if not os.path.exists(path):
        raise ProfileError("%s: no module %s (no modules/_catalog/%s.yaml in Dora Nav%s)"
                           % (field, name, name, " or the robot package" if layout.package else ""))
    m = load_module(layout, name, types)
    if m["role"] != role and role not in (m.get("also") or []):
        also = " (also %s)" % ", ".join(m["also"]) if m.get("also") else ""
        raise ProfileError("%s: module %s is role %s%s, not %s (%s)" % (field, name, m["role"], also, role, m["_file"]))
    return m


def _select(layout, robot, flow, pipeline, bindings, types):
    """[(role, Module)] in ORDER: the flow's choosable roles (pipeline over default_pipeline) and its spine."""
    rfile = _robot_file(robot)
    names = default_pipeline(robot)
    for role, name in (pipeline or {}).items():
        if role not in PIPELINE_ROLES:
            raise ProfileError("%s: pipeline.%s: not a role a pipeline chooses (%s; the spine is fixed by the core, "
                               "the sensors and the chassis come from sensors.* and chassis.driver)"
                               % (rfile, role, ", ".join(PIPELINE_ROLES)))
        names[role] = name
    out = []
    for role in ORDER:
        if role not in FLOW_ROLES[flow] or role in ("sensor", "chassis", GATEWAY):
            continue
        if role in SPINE_MODULES:
            m = load_module(layout, SPINE_MODULES[role], types)
            if m["role"] != role:
                raise ProfileError("%s: role: the spine's %s is role %s, got %s"
                                   % (m["_file"], SPINE_MODULES[role], role, m["role"]))
            if flow not in m["flows"]:
                raise ProfileError("%s: flows: the spine's %s is in the %s flow, got [%s]"
                                   % (m["_file"], m["module"], flow, ", ".join(m["flows"])))
        else:
            m = _pick(layout, rfile, role, names[role], types)
            if flow not in m["flows"]:
                raise ProfileError("%s: pipeline.%s: module %s does not take part in the %s flow (%s: flows: [%s])"
                                   % (rfile, role, m["module"], flow, m["_file"], ", ".join(m["flows"])))
        for slot in (m.get("requires") or {}).get("slots") or []:
            if slot not in bindings:
                raise ProfileError("%s: requires.slots: no sensor of the robot is bound to slot %s (bound: %s)"
                                   % (m["_file"], slot, ", ".join(sorted(bindings))))
        if any(x["module"] == m["module"] for _, x in out):
            continue                   # one module filling two roles of this flow (`also`) runs once
        out.append((role, m))
    return out


def _chassis_module(layout, d, dfile, chassis_id, chosen, flow):
    """The chassis driver as a module. A driver without the state output: today's message (render_dataflow._check_graph
    names the first input that needs it), here the first input of the chosen modules that takes chassis.state."""
    if "state" not in (d["node"].get("outputs") or []):
        for _, m in chosen:
            for n in m["nodes"]:
                for name, v in (n.get("inputs") or {}).items():
                    if isinstance(v, dict) and v.get("port") == "chassis.state" and flow in v.get("flows", [flow]):
                        raise ProfileError("%s: node.outputs: the dataflow's input %s.%s needs %s/state, which the "
                                           "driver's node does not output" % (dfile, n["id"], name, chassis_id))
    return module_from_driver(d, dfile, layout.driver(d["name"])[1], "chassis", chassis_id)


# --- node text ---

def _plain(value):
    """Decision 2: a string plain when YAML reads it back as the same string, double-quoted (JSON) otherwise; numbers
    and true/false as YAML writes them."""
    if isinstance(value, str):
        try:
            back = yaml.safe_load(value)
        except yaml.YAMLError:
            back = None
        return value if back == value and isinstance(back, str) and "\n" not in value else json.dumps(value)
    return _scalar(value)


def emit_node(node):
    """The node as dataflow text, in render_dataflow._emit_node's style (flow inputs / outputs); strings quoted by
    decision 2 (_plain)."""
    lines = ["  - id: %s" % node["id"]]
    for key in NODE_KEYS[1:]:
        if key not in node:
            continue
        value = node[key]
        if key == "env":
            lines.append("    env:")
            lines += ["      %s: %s" % (k, _plain(v)) for k, v in value.items()]
        elif key == "inputs":
            lines.append("    inputs:")
            for k, v in value.items():
                if isinstance(v, dict):
                    v = "{%s}" % ", ".join("%s: %s" % (kk, _plain(vv)) for kk, vv in v.items())
                else:
                    v = _plain(v)
                lines.append("      %s: %s" % (k, v))
        elif key == "outputs":
            lines.append("    outputs: [%s]" % ", ".join(value))
        else:
            lines.append("    %s: %s" % (key, _plain(value)))
    return "\n".join(lines)


def _place(layout, robot, m, path):
    """A description node's path as the dataflow gets it: the core's paths relative to apps/<apps_dir>/ (../../...)
    absolute in a workspace, as the template's lines (_absolute_template_line); a package's by node_path."""
    if m.get("_core"):
        if not layout.external:
            return path
        return _absolute_template_line(layout.core, "path: " + path)[len("path: "):]
    return node_path(layout, m["_root"], path, robot["apps_dir"])


def _expand(layout, robot, m, i, node, ports, flow, subst):
    """One description node: placeholders filled, path placed, {port:} inputs resolved (wiring.resolve_inputs)."""
    at = lambda k: "%s: nodes[%d].%s" % (m["_file"], i, k)   # noqa: E731
    out = {"id": node["id"]}
    for key in NODE_KEYS[1:]:
        if key not in node:
            continue
        v = node[key]
        if key == "path":
            v = _place(layout, robot, m, _fill(v, subst, at(key)))
        elif key == "args":
            v = _fill(v, subst, at(key))
        elif key == "env":
            env = {}
            for k, x in v.items():
                if not isinstance(k, str) or not ENV_KEY_RE.fullmatch(k):
                    raise ProfileError("%s: not a variable name" % at("env.%s" % k))
                if isinstance(x, str):
                    x = _fill(x, subst, at("env.%s" % k))
                elif isinstance(x, bool) or not isinstance(x, (int, float)):
                    raise ProfileError("%s: expected a string or a number, got %r" % (at("env.%s" % k), x))
                env[k] = x
            v = env
        elif key == "inputs":
            v = resolve_inputs(m, node, ports, flow)
            if not v:
                continue
        elif key == "outputs":
            v = list(v)
        out[key] = v
    return out


def _logger_inputs(placed, logger, i, node, ports, flow):
    """The black box's inputs (decision 3): each module's `observe` in ORDER (placed: [(role, Module)]; a provided port
    resolved to its source, node/output as written), after a localization / mapping module's observe the
    LOGGER_ROLE_PORTS it provides and does not observe, then the spine logger's own inputs."""
    inputs, why = {}, {}

    def add(name, src, where):
        if name in inputs:
            raise ProfileError("%s: the black box already has an input %s (%s, from %s)"
                               % (where, name, inputs[name], why[name]))
        inputs[name], why[name] = src, where

    for _, m in placed:
        if m is None or m is logger:
            continue
        observe = m.get("observe") or {}
        provides = m.get("provides") or {}
        seen = set()
        for name, v in observe.items():
            src = provides[v]["from"] if v in provides else v
            add(name, src, "%s: observe.%s" % (m["_file"], name))
            seen.update((v, src))
        if _OBSERVED_ROLES & ({m["role"]} | set(m.get("also") or [])):
            for port, name in LOGGER_ROLE_PORTS.items():
                p = ports.get(port)
                if p is None or p.module != m["module"] or port in seen or p.source in seen:
                    continue
                add(name, p.source, "%s: provides.%s (the black box records it as %s)" % (m["_file"], port, name))
    for name, v in resolve_inputs(logger, node, ports, flow).items():
        add(name, v, "%s: nodes[%d].inputs.%s" % (logger["_file"], i, name))
    return inputs


def _check_sources(entries, flow):
    """Each plain node/output a description writes is an output of a node of the result (_check_graph would say so
    too, but could not name the description)."""
    outputs = {}
    for e in entries:
        outputs.setdefault(e.node["id"], set()).update(e.node.get("outputs") or [])
    for e in entries:
        if e.described is None:
            continue
        m, i, raw = e.described
        for name, v in (raw.get("inputs") or {}).items():
            if isinstance(v, dict) and "port" in v:
                continue
            src = v["source"] if isinstance(v, dict) else v
            node, _, out = src.partition("/")
            if node != "dora" and out not in outputs.get(node, ()):
                raise ProfileError("%s: nodes[%d].inputs.%s: %s is not an output of any node of the %s dataflow"
                                   % (m["_file"], i, name, src, flow))


# --- the dataflow ---

def assemble_dataflow(robot, site, repo, flow="nav", map_dir=None, log_dir=None, pipeline=None):
    """The dataflow of render_dataflow(robot, site, repo, flow=..., map_dir=..., log_dir=...) assembled from the module
    descriptions; pipeline {role: module} chooses modules (roles not given: default_pipeline). The same text as
    today's render once comments are stripped, and a ProfileError where today's render gives one (the same message for
    the profile, driver and argument errors render_dataflow checks)."""
    # the checks before any node, in render_dataflow's order and words
    if flow not in FLOWS:
        raise ProfileError("--flow: expected one of %s, got %r" % (", ".join(FLOWS), flow))
    nav = flow == "nav"
    check_names(robot)
    rfile = _robot_file(robot)
    layout = as_layout(repo)
    drivers = load_drivers(robot, layout, chassis=nav)
    _check_implemented(robot, drivers)
    if flow == "mapping":
        if site is not None:
            raise ProfileError("--site: a mapping render has no site")
        check_abs_dir(map_dir, "--map-dir")
    else:
        pcd = site["map"]["pcd"]
        if "\n" in pcd:
            raise ProfileError("%s: map.pcd: expected a one-line path" % _site_file(site))
        if log_dir is not None:
            check_abs_dir(log_dir, "--log-dir")

    # instances and bindings; the legacy blocks as today (_node_block's placeholders, _placed), in today's order
    instances, bindings = _instances(robot, layout, drivers)
    lidar_id = instances["lidar"]["nodes"][0]["id"]
    imu_id = instances[bindings["imu"]]["nodes"][0]["id"]
    chassis_id = robot["chassis"]["node_id"]
    subst = {"@GEN@": GEN_DIR, "@LIDAR@": lidar_id, "@IMU@": imu_id}
    if nav:
        planner_config, planner_bin = planner_for(robot)
        subst.update({"@PLANNER_CONFIG@": planner_config, "@PLANNER_PATH@": "../../build/" + planner_bin,
                      "@CHASSIS@": chassis_id})
    legacy = {}
    for inst, kind in (("imu", "imu"), ("lidar", "lidar")):
        if inst in instances:
            d, dfile = drivers[kind]
            node_id = instances[inst]["nodes"][0]["id"]
            legacy[inst] = _placed(layout, robot, d, _node_block(kind, d, dfile, node_id, subst))
    gateway = nav_api_node(robot, layout) if nav else ""
    if nav:
        chassis_d, chassis_file = drivers["chassis"]
        legacy["chassis"] = _placed(layout, robot, chassis_d, _node_block("chassis", chassis_d, chassis_file,
                                                                            chassis_id, subst))

    # the modules, the chassis, the ports
    types = load_types(layout.roots())
    chosen = _select(layout, robot, flow, pipeline, bindings, types)
    modules = [m for _, m in chosen]
    if nav:
        chassis_m = _chassis_module(layout, chassis_d, chassis_file, chassis_id, chosen, flow)
        modules.append(chassis_m)
    ports = collect_ports(modules, instances, bindings)

    # placeholders of the descriptions, as the template's: @NAV_LOGGER@ by flow, absolute into a workspace
    logger_path = nav_logger_path(robot) if nav else NAV_LOGGER_PATH
    if layout.external:
        logger_path = os.path.join(layout.core, "apps", "common", "nav_logger.py")
    dsubst = {"@GEN@": GEN_DIR, "@ROBOT_ID@": robot["robot_id"], "@NAV_LOGGER@": logger_path}
    if flow == "mapping":
        log_env = os.path.join(map_dir, "log")
    else:
        dsubst["@MAP_PCD@"] = pcd
        d = log_dir or nav_log_dir(robot)
        log_env = d if nav_logger_env(d) else None

    # every module of the flow in ORDER (the sensors in the profile's order; None: the gateway's place)
    placed = []
    for role in ORDER:
        if role not in FLOW_ROLES[flow]:
            continue
        if role == "sensor":
            placed += [(role, m) for m in instances.values()]
        elif role == "chassis":
            placed.append((role, chassis_m))
        elif role == GATEWAY:
            placed.append((role, None))
        else:
            placed += [(r, m) for r, m in chosen if r == role]

    entries = []
    for role, m in placed:
        if m is None:
            if gateway:
                g = yaml.safe_load("nodes:\n" + gateway)["nodes"][0]
                entries.append(_Entry(g, gateway, role, rfile, "nav_api.zenoh", None, None))
        elif m.get("_legacy"):
            block = legacy[m["_instance"]]
            owner = (rfile, "chassis.node_id") if role == "chassis" else (m["_file"], "node.id")
            entries.append(_Entry(block, _emit_node(block), role, owner[0], owner[1], m["_file"], None))
        else:
            for i, raw in enumerate(m["nodes"]):
                n = _expand(layout, robot, m, i, raw, ports, flow, dsubst)
                if role == "spine.navcmd":       # NAV_COMMAND_PORT / NAV_API_PORT lines (only non-default ports)
                    ports_env = dict(line.strip().split(": ", 1) for line in nav_port_env(robot).splitlines())
                    if ports_env:
                        n["env"] = dict(n.get("env") or {}, **{k: json.loads(v) for k, v in ports_env.items()})
                if role == "spine.logger":       # path (@NAV_LOGGER@) above; env and inputs here
                    if log_env is not None:
                        n["env"] = dict(n.get("env") or {}, NAV_LOG_DIR=log_env)
                    n["inputs"] = _logger_inputs(placed, m, i, raw, ports, flow)
                    if not n["inputs"]:
                        del n["inputs"]
                    n = {k: n[k] for k in NODE_KEYS if k in n}
                entries.append(_Entry(n, emit_node(n), role, m["_file"], "nodes[%d].id" % i, None, (m, i, raw)))

    # the banner: render_dataflow's, the template line replaced by the descriptions used
    name = robot["dataflow_name"] if nav else "%s-%s" % (robot["dataflow_name"], flow)
    srcs = "robots/%s/robot.yaml and sites/%s/site.yaml" % (robot["robot"], site["site"]) if site else \
        "robots/%s/robot.yaml" % robot["robot"]
    dfiles = [drivers["lidar"][1]] + ([drivers["imu"][1]] if "imu" in drivers else []) + ([chassis_file] if nav else [])
    banner = [
        "# Generated by tools/profile/render.py from %s; do not edit." % srcs,
        "# Change the profiles, the drivers (%s)" % ", ".join(dfiles),
        "# or the module descriptions (%s), then render again." % ", ".join(m["_file"] for m in modules
                                                                          if not m.get("_legacy")),
        "# Run from this directory (nodes use paths relative to it): dora start %s%s --name %s  (or autostart.sh)"
        % (name, DATAFLOW_SUFFIX, name),
    ]
    if not nav:
        banner[-1] = banner[-1].replace("  (or autostart.sh)", "")
        banner.append("# The %s flow has no chassis and no planner: the car is driven by the RC remote only." % flow)
    text = "\n".join(banner + ["nodes:"] + [e.text for e in entries]) + "\n"

    # checks: plain sources of the descriptions, today's graph check (owners: a module's node -> its description, a
    # later one over an earlier; the drivers' ids as today), the safety rules
    _check_sources(entries, flow)
    owners = {}
    for e in entries:                       # a clash is reported against the module the user can change, not the spine
        if e.driver is None and not (e.node["id"] in owners and e.role.startswith("spine.")):
            owners[e.node["id"]] = (e.file, e.id_field)
    owners.update({e.node["id"]: (e.file, e.id_field) for e in entries if e.driver is not None})
    _check_graph(text, owners, {e.node["id"]: e.driver for e in entries if e.driver is not None}, ASSEMBLED)
    nodes = [dict(e.node, _file=e.driver or e.file) for e in entries]
    check_safety(nodes, {e.node["id"]: e.role for e in entries}, chassis_id if nav else None, ports)
    return text


# --- the node configs ---

def _entry_config(m, key, e, ctx, robot, site, where):
    """(gen file, document) of one config entry of a module: the default file read, the profile's modules.<key> merged
    in with the derived keys protected (merge order default <- modules.<key> <- derive / from_profile), the derivations
    applied in order; `build:` entries (whole files) call derive.BUILDS."""
    if "build" in e:
        b = e["build"]
        name, params = (b, {}) if isinstance(b, str) else next(iter(b.items()))
        if name not in BUILDS or params:
            raise ProfileError("%s: config.%s.build: unknown build %r (known: %s)"
                               % (m["_file"], key, name, ", ".join(BUILDS)))
        return e["gen"], BUILDS[name](robot, site)
    rel = e["default"]
    doc = _read(m["_root"], rel, "module %s" % key)
    params = _ros_params(doc, rel) if e["gen"].endswith(".yaml") else doc
    derived = []
    for i, d in enumerate(e.get("derive") or []):
        derived += run_derive(d, ctx, "%s: config.%s.derive[%d]" % (m["_file"], key, i))
    targets = [(_parse_cfg_path(k, "%s: config.%s.from_profile.%s" % (m["_file"], key, k)), f)
               for k, f in sorted((e.get("from_profile") or {}).items())]
    for path, f in targets:
        derived.append((path, _profile_get(robot, f, key), f, True))
    owned = [(path, field) for path, _, field, o in derived if o]
    _merge(params, robot["modules"].get(key, {}), owned, robot, "modules." + key, rel)
    _apply(params, [(path, v, f) for path, v, f, _ in derived])
    if "_comment" in doc:
        doc["_comment"] = _comment(robot, site, rel)
    return e["gen"], doc


def _check_tuning_names(robot, chosen):
    """modules.<name> must be the tuning name of a config entry (one with a default file) of a chosen module: today's
    errors -- the other planner's name gets the planner message."""
    known = {k for _, m in chosen for k, e in (m.get("config") or {}).items() if "default" in e}
    mine = _PLANNERS[robot["kinematics"]["type"]][0]
    for name in sorted(robot["modules"]):
        if name in known:
            continue
        if name in {p for p, _ in _PLANNERS.values()} and name != mine and mine in known:
            raise ProfileError("%s: modules.%s: this robot's planner is %s (kinematics.type: %s); set modules.%s instead"
                               % (_robot_file(robot), name, mine, robot["kinematics"]["type"], mine))
        raise ProfileError("%s: modules.%s: unknown module (known: %s)"
                           % (_robot_file(robot), name, ", ".join(sorted(known))))


def assemble_configs(robot, site, env, repo, flow="nav", map_dir=None, pipeline=None):
    """The node configs {file name in gen/: dict} of render_configs(robot, site, env, repo) (nav and localization: the
    nav flow's modules, as today) or render_mapping_configs(robot, repo, map_dir) (mapping: the mapper's configs and the
    sensors'), built from the module descriptions; pipeline {role: module} as assemble_dataflow. Equal to today's render,
    and a ProfileError where today's gives one. The profile is not changed."""
    if flow not in FLOWS:
        raise ProfileError("--flow: expected one of %s, got %r" % (", ".join(FLOWS), flow))
    robot = copy.deepcopy(robot)
    mapping = flow == "mapping"
    if mapping:
        check_abs_dir(map_dir, "--map-dir")
        site = None
    layout = as_layout(repo)
    ctx = legacy_ctx(robot, site, layout, flow, map_dir)           # also check_imu_source
    chosen = _select(layout, robot, "mapping" if mapping else "nav", pipeline, ctx["bindings"],
                     load_types(layout.roots()))
    if not mapping:          # the mapping render reads only the mapper's tuning, as today
        _check_tuning_names(robot, chosen)
    files = {}
    for _, m in chosen:
        for key, e in (m.get("config") or {}).items():
            gen, doc = _entry_config(m, key, e, ctx, robot, site, "%s: config.%s" % (m["_file"], key))
            files[gen] = doc
    drivers = [] if mapping else [("chassis", robot["chassis"]["driver"], "chassis.driver")]
    drivers.append(("lidar", robot["sensors"]["lidar"]["driver"], "sensors.lidar.driver"))
    if robot["sensors"]["imu"] is not None:
        drivers.append(("imu", robot["sensors"]["imu"]["driver"], "sensors.imu.driver"))
    for kind, name, field in drivers:
        gen, doc = _render_driver(kind, name, field, robot, site, layout)
        if gen:
            files[gen] = doc
    if not mapping:
        files["sim2d.json"] = _render_sim2d(robot, site, files.get("chassis.json"), layout)
    return files
