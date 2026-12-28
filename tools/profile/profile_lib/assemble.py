"""The Dora dataflow and the node configs assembled from module descriptions (spec 10; nav modules P1a, Tasks 8-9;
P1b, Tasks 2-6): render.py's only render path. render_dataflow.render_dataflow, render_configs.render_configs and
render_mapping_configs forward here (spec 15); the old template renderer's output is the render baseline
(tests/render_baseline/<matrix.BASELINE>/), which every profile of the render matrix still renders, comments aside.

plan works out what one flow runs, for both renders (Plan): the sensor instances and slot bindings, the module of each
role, the chassis, the port table. assemble_dataflow builds the dataflow from:
  - the module chosen for each role (the profile's pipeline:, else default_pipeline): modules/_catalog/<name>.yaml;
  - the spine, fixed by the core: modules/_catalog/spine/{navcmd,goal_resume,cmd_gate,nav_logger}.yaml;
  - the sensor instances of the profile's sensors table (instances_and_bindings), bound to the slots the modules
    consume (spec 8.5): sensors.lidar / sensors.imu with an old-format driver read as modules
    (modules.module_from_driver), their node blocks written as today (_node_block, _placed, _emit_node); any instance
    with a new-format description (robots/_drivers/<driver>.yaml with module:) expanded for it (modules.expand_self);
  - (nav only) the chassis's old-format driver as a module, whose node id is chassis.node_id;
  - the nav_api_zenoh gateway's block exactly as render_dataflow.nav_api_node writes it (it has no description).
Each description is taken as the robot sees it (modules.resolve_when: its kinematics conditions). Nodes go in ORDER, by
role; inside a role in the description's order. {port: ...} inputs are resolved and type-checked (wiring) -- sensor
slot ports by the consuming module's own bindings (pipeline.bindings) --, the black box (spine.logger) gets the chosen
modules' `observe` inputs before its own, an optional one only when its port has a producer (decision 3; the rule is in
modules.py), then the graph (render_dataflow._check_graph) and the safety rules (wiring.check_safety) are checked. The
banner names the profiles, the drivers and the module descriptions the dataflow was assembled from.

assemble_configs does the same for the gen/ config files: each module's `config` entries (tuning name -> node, gen,
default | build, derive, from_profile, extra_defaults), the new-format sensors' entries, the old-format drivers' configs
and sim2d (with the profile's modules.sim2d, which tunes no module: schema.NOT_MODULE_TUNINGS).

`pipeline`, when given, replaces the profile's pipeline: (tests). Nothing here writes a file or reads os.environ; equal
inputs give equal text."""
import copy
import json
import math
import os
import re
from collections import namedtuple

import yaml

from .layout import as_layout
from .modules import (SENSOR_KINDS, expand_self, load_driver_module, load_module, module_from_driver, resolve_when,
                      sim_required_inputs, when_holds, when_text)
from .derive import BUILDS, run_derive
from .render_configs import (_PLANNERS, _apply, _check_inner_steer, _comment, _merge, _parse_cfg_path, _read,
                             _render_driver, _render_sim2d, _robot_file, _ros_params,
                             check_abs_dir, check_imu_source, check_point_format, derive_cmd_gate_safety, planner_for)
from .bundles import LEGACY_KEYS, pin_site, placeholder, resolve_site, site_needs
from .render_dataflow import (ASSEMBLED, DATAFLOW_SUFFIX, ENV_KEY_RE, FLOWS, GEN_DIR, ID_RE, NAV_LOGGER_PATH,
                              NODE_KEYS, POOL_KEY, ZENOH_OVERLAY_FILE, _check_graph, _driver, _emit_node, _fill,
                              _node_block, _placed, _scalar, _site_file, check_env_name, check_implemented,
                              check_names, load_drivers, nav_api_node, nav_log_dir, nav_log_env, nav_logger_path,
                              nav_port_env, node_path, overlay_banner, zenoh_overlay)
from .schema import NOT_MODULE_TUNINGS, PIPELINE_ROLES, ProfileError, is_module_description
from .types import load_types, type_accepts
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
GATEWAY = "spine.gateway"
_OBSERVED_ROLES = {"localization", "mapper"}   # their modules' LOGGER_ROLE_PORTS
_LEGACY_KINDS = {"lidar": "lidar3d", "imu": "imu"}   # the instances an old-format driver may fill, and their kind
_CLOUD_TYPE_RE = re.compile(r"cloud\.([A-Za-z0-9_]+)/v1")
_CORE_PATH_RE = re.compile(r"\.\./\.\./(\S+)\s*$")     # a core node's path relative to apps/<apps_dir>/

# one node of the result: its node dict (checked by _check_graph / check_safety), its text, role, the file and field
# that set its id, the driver description it comes from (or None), (Module, index, raw node) of a description's node
_Entry = namedtuple("_Entry", "node text role file id_field driver described")


def default_pipeline(robot):
    """The module of each choosable role when the profile chooses none: today's dataflow. path_source by the robot's
    kinematics, as render_configs.planner_for (grid A* for differential, Hybrid A* for ackermann)."""
    return {"localization": "lio3d_hdl", "mapper": "super_lio_map", "obstacle": "cloud_to_scan",
            "path_source": _PLANNERS[robot["kinematics"]["type"]][0], "tracker": "pure_pursuit"}


# --- the sensor instances and their slots (spec 8.4, 8.5) ---

def _pipeline_of(robot, pipeline):
    """The pipeline a flow is assembled with: the argument when given, else the profile's pipeline: ({} = today)."""
    p = robot.get("pipeline") if pipeline is None else pipeline
    if p is not None and not isinstance(p, dict):
        raise ProfileError("%s: pipeline: expected a mapping {<role>: <module>, bindings: {...}}, got %r"
                           % (_robot_file(robot), p))
    return p or {}


def _has_imu(m):
    """The instance outputs `imu` (imu/v1): an old-format lidar driver's node, or a new-format description."""
    d = m.get("_driver")
    if d is not None:
        return "imu" in ((d.get("node") if isinstance(d.get("node"), dict) else {}).get("outputs") or [])
    return "imu" in (m.get("provides") or {})


def _load_sensor(robot, layout, types, inst, s):
    """("module", Module) of a new-format description, expanded for the instance, or ("old", (driver, file, root)) of
    an old-format driver (sensors.lidar / sensors.imu only; checked by render_dataflow._driver)."""
    rfile = _robot_file(robot)
    field = "sensors.%s.driver" % inst
    path, root = layout.driver(s["driver"])
    if is_module_description(path):
        m = load_driver_module(layout, s["driver"], types)
        if m["role"] != "sensor":
            raise ProfileError("%s: %s: %s is a %s description (%s: role), not a sensor"
                               % (rfile, field, s["driver"], m["role"], m["_file"]))
        return "module", resolve_when(expand_self(m, inst, robot), robot)
    if inst in _LEGACY_KINDS:
        d, dfile = _driver(inst, robot, layout)
        return "old", (d, dfile, root)
    if os.path.isfile(path):
        try:
            with open(path) as f:
                yaml.safe_load(f)
        except yaml.YAMLError as e:      # not a file whose format can be told: say what is wrong with it
            raise ProfileError("%s: (file): invalid YAML: %s" % (layout.display(path), " ".join(str(e).split())))
    if not os.path.exists(path):
        raise ProfileError("%s: %s: no driver description %s (robots/_drivers/%s.yaml in the robot package or in "
                           "Dora Nav)" % (rfile, field, s["driver"], s["driver"]))
    raise ProfileError("%s: %s: %s (%s) is an old-format driver description, which only sensors.lidar and sensors.imu "
                       "take; describe this sensor in the new format (module:, role: sensor, kind:; "
                       "docs/NAV_MODULES.md)" % (rfile, field, s["driver"], layout.display(path)))


def _stub(d, dfile, root, inst):
    """An old-format driver that is not implemented yet as an instance: its kind and outputs for the bindings, no
    node (a draft's node block may be incomplete; only the config render takes drafts, as today)."""
    return {"module": d["name"], "role": "sensor", "kind": _LEGACY_KINDS[inst], "contract": {"sensor": 1},
            "flows": list(FLOWS), "provides": {}, "nodes": [], "_file": dfile, "_root": root, "_legacy": True,
            "_draft": True, "_instance": inst, "_driver": d}


_Binding = namedtuple("_Binding", "key module slot inst")


def _pipeline_names(robot, pipeline):
    """role -> module name: default_pipeline with the pipeline's roles over it."""
    rfile = _robot_file(robot)
    names = default_pipeline(robot)
    for role, name in pipeline.items():
        if role == "bindings":
            continue
        if role not in PIPELINE_ROLES:
            raise ProfileError("%s: pipeline.%s: not a role a pipeline chooses (%s; the spine is fixed by the core, "
                               "the sensors and the chassis come from sensors.* and chassis.driver)"
                               % (rfile, role, ", ".join(PIPELINE_ROLES)))
        names[role] = name
    return names


def _binding_entries(robot, pipeline, instances):
    """[_Binding] of pipeline.bindings {<module>.<slot>: <sensor>}, each checked: a slot, a module of the pipeline, a
    sensor of the profile of the slot's kind (imu: a sensor of kind imu, or a lidar3d with an imu output)."""
    rfile = _robot_file(robot)
    names = _pipeline_names(robot, pipeline)
    out = []
    for key, inst in (pipeline.get("bindings") or {}).items():
        field = "%s: pipeline.bindings.%s" % (rfile, key)
        if not isinstance(key, str) or key.count(".") != 1 or not isinstance(inst, str):
            raise ProfileError("%s: expected <module>.<slot>: <sensor>, got %r: %r" % (field, key, inst))
        module, _, slot = key.partition(".")
        if slot not in SENSOR_KINDS:
            raise ProfileError("%s: unknown slot %r (known: %s)" % (field, slot, ", ".join(SENSOR_KINDS)))
        if module not in names.values():
            raise ProfileError("%s: module %s is not in the pipeline (%s)"
                               % (field, module, ", ".join("%s: %s" % kv for kv in sorted(names.items()))))
        if inst not in instances:
            raise ProfileError("%s: no sensor %s (sensors: %s)" % (field, inst, ", ".join(instances) or "none"))
        kind = instances[inst]["kind"]
        if slot == "imu" and kind != "imu" and not (kind == "lidar3d" and _has_imu(instances[inst])):
            raise ProfileError("%s: sensor %s is a %s without an imu output; the imu slot takes a sensor of kind imu "
                               "or a 3D lidar's built-in IMU" % (field, inst, kind))
        separate = [i for i, x in instances.items() if x["kind"] == "imu"]
        if slot == "imu" and kind != "imu" and separate:
            # spec 8.5: with a separate IMU the imu slot takes it; the built-in IMU's pose (sensors.lidar.imu_in_lidar)
            # cannot be given next to one (load_robot), so its extrinsics would silently be the identity
            raise ProfileError("%s: %s is a 3D lidar's built-in IMU, but the robot has a separate IMU (%s): the imu "
                               "slot takes the separate one (bind %s, or drop the entry)"
                               % (field, inst, ", ".join(separate), " / ".join(separate)))
        if slot != "imu" and kind != slot:
            raise ProfileError("%s: sensor %s is a %s, not a %s" % (field, inst, kind, slot))
        out.append(_Binding(key, module, slot, inst))
    return out


def _bind(instances):
    """slot -> instance for the whole pipeline (spec 8.5): a kind with one instance binds it; the imu slot is the one
    sensor of kind imu, else the lidar3d slot's sensor when it outputs imu. A kind with several instances stays
    unbound here: each module that takes it names its own in pipeline.bindings (_module_bindings, _check_slots); an
    entry of one module never binds another's slot."""
    by_kind = {}
    for inst, m in instances.items():
        by_kind.setdefault(m["kind"], []).append(inst)
    out = {kind: insts[0] for kind, insts in by_kind.items() if len(insts) == 1 and kind != "imu"}
    imus = by_kind.get("imu", [])
    if len(imus) == 1:
        out["imu"] = imus[0]
    elif not imus and out.get("lidar3d") is not None and _has_imu(instances[out["lidar3d"]]):
        out["imu"] = out["lidar3d"]
    return out


def instances_and_bindings(robot, layout, types, pipeline):
    """(instance name -> sensor Module, slot -> instance name) of the profile's sensors table (spec 8.4, 8.5).

    Instances: sensors.lidar, sensors.imu, then the other entries in the profile's order. An old-format driver (only
    sensors.lidar: kind lidar3d, sensors.imu: kind imu) becomes a module as today (module_from_driver; a driver not
    implemented yet: only its kind and outputs); a new-format description is checked (check_module) and expanded for
    the instance (expand_self). Bindings: the pipeline-wide ones (_bind), after pipeline.bindings is checked
    (_binding_entries); a module's own entries apply to that module only (_select / _module_bindings).
    The old-format lidar bound to lidar3d keeps today's rules and messages: it needs an IMU source when the robot has
    no sensor of kind imu (check_imu_source) and a point format super_lio parses (check_point_format); then the node
    ids are checked as render_dataflow does, the IMU's block built before the lidar's."""
    layout = as_layout(layout)
    pipeline = _pipeline_of(robot, pipeline)
    loaded = {inst: _load_sensor(robot, layout, types, inst, s)
              for inst, s in robot["sensors"].items() if s is not None}
    kinds = {inst: (v if how == "module" else _stub(*v, inst)) for inst, (how, v) in loaded.items()}
    entries = _binding_entries(robot, pipeline, kinds)
    bindings = _bind(kinds)

    old = {inst: v for inst, (how, v) in loaded.items() if how == "old"}
    lidar_id = None
    if "lidar" in old:
        d, lfile, _ = old["lidar"]
        if bindings.get("lidar3d") == "lidar" or any(e.slot == "lidar3d" and e.inst == "lidar" for e in entries):
            if not any(m["kind"] == "imu" for m in kinds.values()):
                check_imu_source(robot, d)
            check_point_format(robot, d)
        if d["implemented"]:
            lidar_id = d["node"].get("id")
            if not isinstance(lidar_id, str) or not ID_RE.fullmatch(lidar_id):
                raise ProfileError("%s: node.id: expected the lidar node's id (letters, digits, _ and -), got %r"
                                   % (lfile, lidar_id))
    made = {}
    if "imu" in old and old["imu"][0]["implemented"]:
        d, ifile, root = old["imu"]
        imu_id = d["node"].get("id")
        if not isinstance(imu_id, str) or not ID_RE.fullmatch(imu_id) or imu_id in (lidar_id,
                                                                                    robot["chassis"]["node_id"]):
            raise ProfileError("%s: node.id: expected the IMU node's id (letters, digits, _ and -; not the lidar's "
                               "or the chassis's), got %r" % (ifile, imu_id))
        made["imu"] = module_from_driver(d, ifile, root, "imu", imu_id)    # today's order: the IMU's block first
    if lidar_id is not None:
        d, lfile, root = old["lidar"]
        made["lidar"] = module_from_driver(d, lfile, root, "lidar", lidar_id)
    return {inst: made.get(inst, m) for inst, m in kinds.items()}, bindings


def legacy_instances(robot, layout):
    """instances_and_bindings of a profile with sensors.lidar and the optional sensors.imu and no pipeline (the
    instances `lidar`, kind lidar3d, and `imu`; slot lidar3d -> lidar, slot imu -> imu or else lidar), with today's
    ProfileErrors first: a driver not implemented."""
    layout = as_layout(layout)
    check_implemented(robot, load_drivers(robot, layout, chassis=False))
    return instances_and_bindings(robot, layout, load_types(layout.roots()), {})


def _ctx_drivers(instances):
    """derive.Ctx "drivers": {instance: old-format driver dict}; a new-format 3D lidar as {name, point_format} from
    the type of its cloud (cloud.<format>/v1), so hdl and super_lio get its format as they get an old driver's."""
    out = {}
    for inst, m in instances.items():
        if m.get("_driver") is not None:
            out[inst] = m["_driver"]
            continue
        t = ((m.get("provides") or {}).get("cloud") or {}).get("type", "")
        f = _CLOUD_TYPE_RE.fullmatch(t) if m.get("kind") == "lidar3d" else None
        if f:
            out[inst] = {"name": m["module"], "point_format": f.group(1)}
    return out


class _LazyPorts:
    """derive.Ctx "ports": the role and slot ports with a producer in the flow being rendered, worked out on first use
    (a render that needs no port_wired derivation never builds them)."""

    def __init__(self, build):
        self._build, self._ports = build, None

    def _get(self):
        if self._ports is None:
            self._ports = set(self._build())
        return self._ports

    def __contains__(self, port):
        return port in self._get()

    def __iter__(self):
        return iter(self._get())


def _ctx(robot, site, flow, map_dir, bindings, instances, res=None, ports=()):
    """res: bundles.resolve_site's result (the pinned map bundles; grid_yaml from the site or its bundle). ports: the
    ports with a producer in this flow (port_wired)."""
    res = res or {}
    return {"robot": robot, "site": site, "flow": flow, "bindings": bindings, "drivers": _ctx_drivers(instances),
            "map_dir": map_dir, "resources": res.get("resources", {}), "grid_yaml": res.get("grid_yaml"),
            "ports": ports}


def legacy_ctx(robot, site, layout, flow="nav", map_dir=None):
    """derive.Ctx of a profile without a pipeline: bindings as instances_and_bindings, drivers {instance: driver
    description} (lidar, and imu with a separate IMU). Draft drivers are fine here: node configs render without an
    implemented driver."""
    layout = as_layout(layout)
    instances, bindings = instances_and_bindings(robot, layout, load_types(layout.roots()), {})
    return _ctx(robot, site, flow, map_dir, bindings, instances)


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
    req = sim_required_inputs(m)
    if req:
        node, inp, port = req[0]
        raise ProfileError("%s: %s runs only in the simulator (input %s.%s on %s is required) -- the conformance kit "
                           "puts it in (sim_truth)" % (field, name, node, inp, port))
    if m["role"] != role and role not in (m.get("also") or []):
        also = " (also %s)" % ", ".join(m["also"]) if m.get("also") else ""
        raise ProfileError("%s: module %s is role %s%s, not %s (%s)" % (field, name, m["role"], also, role, m["_file"]))
    return m


def _slots_used(m):
    """The slots module m takes: requires.slots and its sensor.<slot>.* port inputs (any flow)."""
    out = set((m.get("requires") or {}).get("slots") or [])
    for n in m["nodes"]:
        for v in (n.get("inputs") or {}).values():
            if isinstance(v, dict) and str(v.get("port", "")).startswith("sensor."):
                out.add(v["port"].split(".")[1])
    return out


def _needed_slots(m, flow):
    """[(slot, where)] module m needs bound in this flow: requires.slots, then its sensor.<slot>.* port inputs that are
    not optional and in the flow."""
    out = [(s, "requires.slots") for s in (m.get("requires") or {}).get("slots") or []]
    for i, n in enumerate(m["nodes"]):
        for name, v in (n.get("inputs") or {}).items():
            if (isinstance(v, dict) and str(v.get("port", "")).startswith("sensor.") and not v.get("optional")
                    and flow in v.get("flows", [flow])):
                out.append((v["port"].split(".")[1], "nodes[%d].inputs.%s" % (i, name)))
    return out


def _check_pipeline(layout, robot, pipeline, types, entries):
    """Every pipeline entry, in every flow (a typo in pipeline.mapper fails the nav render too): each chosen module
    exists and fills its role (_pick); each pipeline.bindings entry names a slot its module takes. {role: Module} of
    the roles the pipeline gives."""
    rfile = _robot_file(robot)
    names = _pipeline_names(robot, pipeline)
    picked = {role: _pick(layout, rfile, role, name, types) for role, name in pipeline.items() if role != "bindings"}
    for e in entries:
        role = next(r for r in PIPELINE_ROLES if names[r] == e.module)
        m = picked.get(role) or _pick(layout, rfile, role, e.module, types)
        if e.slot not in _slots_used(m):
            raise ProfileError("%s: pipeline.bindings.%s: module %s does not use slot %s (%s: neither requires.slots "
                               "nor an input port sensor.%s.*)" % (rfile, e.key, e.module, e.slot, m["_file"], e.slot))
    return picked


def _module_bindings(m, bindings, entries, instances, rfile):
    """The slot bindings module m runs with: the pipeline-wide ones (_bind), with m's own pipeline.bindings entries
    over them. When m binds lidar3d itself and the robot has no sensor of kind imu, its imu slot follows that lidar's
    built-in IMU."""
    own = [e for e in entries if e.module == m["module"]]
    if not own:
        return bindings
    out = dict(bindings, **{e.slot: e.inst for e in own})
    if ("lidar3d" in {e.slot for e in own} and "imu" not in {e.slot for e in own}
            and not any(x["kind"] == "imu" for x in instances.values())):
        out.pop("imu", None)
        if _has_imu(instances[out["lidar3d"]]):
            out["imu"] = out["lidar3d"]
    for e in own:
        if e.slot == "imu" and instances[e.inst]["kind"] == "lidar3d" and e.inst != out.get("lidar3d"):
            raise ProfileError("%s: pipeline.bindings.%s: %s is a 3D lidar, not the one %s's lidar3d slot is bound to "
                               "(%s); the imu slot takes a sensor of kind imu or the built-in IMU of that lidar"
                               % (rfile, e.key, e.inst, m["module"], out.get("lidar3d")))
    return out


def _check_slots(m, role, flow, bindings, instances, robot, pipeline):
    """Each slot m needs in this flow is bound to a sensor; otherwise a ProfileError saying what to write: the
    pipeline.bindings entry (several sensors of the kind), the separate IMU (check_imu_source's message for an
    old-format lidar), a sensor of the kind, or another module for a role left to its default."""
    rfile = _robot_file(robot)
    for slot, where in _needed_slots(m, flow):
        if slot in bindings:
            continue
        kind = [i for i, x in instances.items() if x["kind"] == slot]
        if len(kind) > 1:
            raise ProfileError("%s: pipeline.bindings: module %s (%s: %s) takes one %s and the robot has %d (%s); say "
                               "which: pipeline.bindings: {%s.%s: <sensor>}" % (rfile, m["module"], m["_file"], where,
                                                                                slot, len(kind), ", ".join(kind),
                                                                                m["module"], slot))
        lidar = instances.get(bindings.get("lidar3d"))
        if slot == "imu" and lidar is not None:
            if lidar.get("_driver") is not None:
                check_imu_source(robot, lidar["_driver"])
            raise ProfileError("%s: sensors: module %s (%s: %s) takes slot imu, but the robot has no sensor of kind "
                               "imu and the lidar %s (%s) has no imu output; add a separate IMU"
                               % (rfile, m["module"], m["_file"], where, bindings["lidar3d"], lidar["_file"]))
        have = ", ".join("%s (%s)" % (i, x["kind"]) for i, x in instances.items()) or "none"
        if role in PIPELINE_ROLES and role not in pipeline:
            raise ProfileError("%s: pipeline.%s: not given, and the default module %s needs a sensor of kind %s (%s: "
                               "%s), which the robot has none of (sensors: %s); choose a %s module"
                               % (rfile, role, m["module"], slot, m["_file"], where, have, role))
        raise ProfileError("%s: %s: no sensor of the robot is bound to slot %s: it has no sensor of kind %s "
                           "(sensors: %s)" % (m["_file"], where, slot, slot, have))


def _select(layout, robot, flow, pipeline, bindings, types, instances=None):
    """[(role, Module)] in ORDER: the flow's choosable roles (the pipeline over default_pipeline) and its spine, each as
    the robot sees it (modules.resolve_when). Every pipeline entry is checked first, whatever the flow
    (_check_pipeline). Each module carries the slot bindings it runs with (_bindings: _module_bindings), each slot it
    needs in the flow bound (_check_slots). instances: the profile's sensor instances (instances_and_bindings); None:
    only `bindings` is known (no pipeline.bindings)."""
    rfile = _robot_file(robot)
    pipeline = _pipeline_of(robot, pipeline)
    instances = instances if instances is not None else {}
    names = _pipeline_names(robot, pipeline)
    entries = _binding_entries(robot, pipeline, instances) if pipeline.get("bindings") else []
    picked = _check_pipeline(layout, robot, pipeline, types, entries)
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
            m = picked.get(role) or _pick(layout, rfile, role, names[role], types)
            if flow not in m["flows"]:
                raise ProfileError("%s: pipeline.%s: module %s does not take part in the %s flow (%s: flows: [%s])"
                                   % (rfile, role, m["module"], flow, m["_file"], ", ".join(m["flows"])))
        if any(x["module"] == m["module"] for _, x in out):
            continue                   # one module filling two roles of this flow (`also`) runs once
        m = resolve_when(m, robot)     # its kinematics conditions, for this robot
        m["_bindings"] = _module_bindings(m, bindings, entries, instances, rfile)
        _check_slots(m, role, flow, m["_bindings"], instances, robot, pipeline)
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


class Plan:
    """What one flow of a profile runs (spec 10 step 1), worked out once for both renders (assemble_dataflow,
    assemble_configs): the sensor instances and the pipeline-wide slot bindings (instances_and_bindings), the module of
    each of the flow's roles in ORDER, each carrying the bindings it runs with (chosen: _select), the sensors that take
    part, and whether the flow has a chassis (nav; localization and mapping only when a chosen module reads
    chassis.odom, then listen-only). The chassis's driver and module and the port table are built on first use
    (chassis_driver, chassis_module, ports): a configs-only render that wires no port never loads the chassis driver,
    and the dataflow checks the chassis's node block before the module is made from it (a bad block is reported as
    such, as before)."""

    def __init__(self, robot, layout, flow, types, pipeline, instances, bindings):
        self.robot, self.layout, self.flow = robot, layout, flow
        self.types, self.pipeline, self.instances, self.bindings = types, pipeline, instances, bindings
        self.chosen = _select(layout, robot, flow, pipeline, bindings, types, instances)
        self.listen = listens(self.chosen, flow)
        self.has_chassis = flow == "nav" or self.listen
        self.sensors = {k: m for k, m in instances.items() if flow in m["flows"]}
        self._driver = self._module = self._ports = None

    def for_flow(self, flow):
        """The plan of another flow of the same profile: the same instances and bindings, that flow's modules."""
        return Plan(self.robot, self.layout, flow, self.types, self.pipeline, self.instances, self.bindings)

    def chassis_driver(self):
        """(driver description, its file) of the chassis; None in a flow without one."""
        if self.has_chassis and self._driver is None:
            self._driver = _driver("chassis", self.robot, self.layout)
        return self._driver

    def chassis_module(self):
        """The chassis driver as a module (_chassis_module); None in a flow without one."""
        if self.has_chassis and self._module is None:
            d, dfile = self.chassis_driver()
            self._module = _chassis_module(self.layout, d, dfile, self.robot["chassis"]["node_id"], self.chosen,
                                           self.flow)
        return self._module

    def modules(self):
        """The chosen modules in ORDER, then the chassis's (the flow's non-sensor modules)."""
        return [m for _, m in self.chosen] + ([self.chassis_module()] if self.has_chassis else [])

    def ports(self):
        """{port: wiring.Port}: the role ports of modules(), the slot ports of the sensors bound in this flow."""
        if self._ports is None:
            self._ports = collect_ports(self.modules(), self.sensors, self._slots(self.bindings))
        return self._ports

    def ports_for(self, m):
        """The ports module m's inputs resolve against: ports(), its sensor slot ports by m's own bindings
        (pipeline.bindings) when it has any."""
        b = m.get("_bindings")
        if b is None or b is self.bindings:
            return self.ports()
        own = {k: v for k, v in self.ports().items() if not k.startswith("sensor.")}
        own.update(collect_ports([], self.sensors, self._slots(b)))
        return own

    def _slots(self, bindings):
        return {slot: inst for slot, inst in bindings.items() if inst in self.sensors}


def plan(robot, layout, flow, pipeline=None):
    """The Plan of one flow of a profile. pipeline: as assemble_dataflow (None: the profile's pipeline:). Every
    pipeline entry is checked whatever the flow (_select); another flow's plan: Plan.for_flow."""
    if flow not in FLOWS:
        raise ProfileError("--flow: expected one of %s, got %r" % (", ".join(FLOWS), flow))
    layout = as_layout(layout)
    types = load_types(layout.roots())
    pipeline = _pipeline_of(robot, pipeline)
    instances, bindings = instances_and_bindings(robot, layout, types, pipeline)
    return Plan(robot, layout, flow, types, pipeline, instances, bindings)


def chassis_consumers(chosen, flow):
    """The modules of `chosen` ([(role, Module)]) with an input on the port chassis.odom in this flow (an optional
    input counts: the module runs with the odometry when the chassis is there)."""
    out = []
    for role, m in chosen:
        for n in m["nodes"]:
            if any(isinstance(v, dict) and v.get("port") == "chassis.odom" and flow in v.get("flows", [flow])
                   for v in (n.get("inputs") or {}).values()):
                out.append(m)
                break
    return out


def listens(chosen, flow):
    """True when the flow (localization, mapping) carries the chassis node listen-only: a selected module consumes
    chassis.odom (spec 10; the nav flow always has its chassis)."""
    return flow != "nav" and bool(chassis_consumers(chosen, flow))


def listen_only(block):
    """A chassis node block with only its dora/ inputs (timers): nothing commands it, nothing arms it. outputs are
    unchanged."""
    out = dict(block)
    inputs = {k: v for k, v in (block.get("inputs") or {}).items()
              if (v["source"] if isinstance(v, dict) else v).startswith("dora/")}
    if inputs:
        out["inputs"] = inputs
    else:
        out.pop("inputs", None)
    return out


def origin_text(map_origin, flow):
    """@MAP_ORIGIN@: "x,y,yaw_deg" of --map-origin (the mapping start pose in the future map frame), "0,0,0" when not
    given; the option is the mapping flow's only."""
    if map_origin is None:
        return "0,0,0"
    if flow != "mapping":
        raise ProfileError("--map-origin: goes with the mapping flow only (the start pose of the map being made)")
    if not (isinstance(map_origin, (tuple, list)) and len(map_origin) == 3
            and all(isinstance(v, (int, float)) and not isinstance(v, bool) and math.isfinite(v) for v in map_origin)):
        raise ProfileError("--map-origin: expected x,y,yaw_deg (three finite numbers), got %r" % (map_origin,))
    return ",".join("%.10g" % v for v in map_origin)


def module_subst(m, flow, subst):
    """The placeholders of one module's nodes: `subst`, and for each map bundle the module declares an empty
    @MAP_<TYPE>@ in a flow where it needs none of its site (requires.site for the flow does not list it; the mapping
    flow has no site at all)."""
    out = None
    for t in m.get("bundles") or {}:
        if flow == "mapping" or t not in site_needs(m, flow):
            out = out if out is not None else dict(subst)
            out[placeholder(t)] = ""
    return subst if out is None else out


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
    """A description node as dataflow text: render_dataflow._emit_node, strings quoted by decision 2 (_plain)."""
    return _emit_node(node, _plain)


def _place(layout, robot, m, path):
    """A description node's path as the dataflow gets it: the core catalog's, relative to apps/<apps_dir>/
    (../../<path in the tree>), absolute (<core>/<path in the tree>) in a workspace, any other as written; a package's,
    and a new-format driver description's (the driver convention), by node_path."""
    if m.get("_core") and not m.get("_driver_desc"):
        g = _CORE_PATH_RE.match(path) if layout.external else None
        return os.path.join(layout.core, g.group(1)) if g else path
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
                check_env_name(k, at("env.%s" % k))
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


def apply_pools(robot, entries, flow):
    """The entries with the profile's dora.shared_memory_pool_size (robot_profile 1.5, P4B fix A) on their nodes, each
    such node's text written again as it was written (a description's by emit_node, the others by _emit_node). A named
    node the flow does not have is refused: every flow of the profile must have it."""
    sizes = (robot.get("dora") or {}).get(POOL_KEY) or {}
    ids = [e.node["id"] for e in entries]
    for name in sizes:
        if name not in ids:
            raise ProfileError("%s: dora.%s.%s: not a node of the %s dataflow (its nodes: %s)"
                               % (_robot_file(robot), POOL_KEY, name, flow, ", ".join(ids)))
    out = []
    for e in entries:
        if e.node["id"] in sizes:
            node = dict(e.node, **{POOL_KEY: sizes[e.node["id"]]})
            e = e._replace(node=node, text=emit_node(node) if e.described is not None else _emit_node(node))
        out.append(e)
    return out


# --- the dataflow ---

def gate_needs_scan(robot):
    """True when robot.safety.collision_monitor.enabled is true."""
    safety = robot.get("safety") or {}
    cm = safety.get("collision_monitor") or {}
    return bool(cm.get("enabled"))


def assemble_dataflow(robot, site, repo, flow="nav", map_dir=None, log_dir=None, pipeline=None, map_origin=None):
    """The dataflow text of assemble_graph (below)."""
    return assemble_graph(robot, site, repo, flow, map_dir, log_dir, pipeline, map_origin)[0]


def assemble_graph(robot, site, repo, flow="nav", map_dir=None, log_dir=None, pipeline=None, map_origin=None):
    """The dataflow of one flow of a profile, as (text, roles, ports, chassis_id): render_dataflow's text without the
    render id, each node's role ({node id: role}), the port table it is wired by (Plan.ports) and the chassis node's id
    (None in a flow without one): what render_execution wires the /2 overlay with. Assembled from the module
    descriptions; the profile's pipeline: (or the argument) chooses modules (roles not given: default_pipeline) and
    binds slots. Every profile of the render matrix gives the baseline's text, comments aside, and a refused case the
    message the template renderer gave (tests/pre_switch.py). Flow placeholders of the descriptions: @FLOW_MODE@ (the
    flow), @MAP_OUT@ (map_dir in the mapping flow, else ""), @MAP_ORIGIN@ (map_origin = (x, y, yaw_deg), the mapping
    start pose in the future map frame, mapping only; "0,0,0" when not given). A flow whose selected module consumes
    chassis.odom (localization, mapping) also has the chassis node, listen-only: its dora/ inputs only."""
    # the checks before any node, in the template renderer's order and words
    if flow not in FLOWS:
        raise ProfileError("--flow: expected one of %s, got %r" % (", ".join(FLOWS), flow))
    nav = flow == "nav"
    check_names(robot)
    rfile = _robot_file(robot)
    layout = as_layout(repo)
    origin = origin_text(map_origin, flow)
    check_implemented(robot, load_drivers(robot, layout, chassis=nav))
    if flow == "mapping":
        if site is not None:
            raise ProfileError("--site: a mapping render has no site")
        check_abs_dir(map_dir, "--map-dir")
    else:
        pcd = site["map"].get("pcd")        # only the modules that require it need one (checked below)
        if pcd is not None and "\n" in pcd:
            raise ProfileError("%s: map.pcd: expected a one-line path" % _site_file(site))
        if log_dir is not None:
            check_abs_dir(log_dir, "--log-dir")

    # what the flow runs (instances, bindings, the chosen modules); the old-format blocks as the template renderer
    # wrote them (_node_block's placeholders, _placed), the IMU's before the lidar's
    p = plan(robot, layout, flow, pipeline)
    instances, bindings = p.instances, p.bindings
    chassis_id = robot["chassis"]["node_id"]
    subst = {"@GEN@": GEN_DIR}
    if "lidar" in instances:                 # @LIDAR@ / @IMU@ of an old-format block: as today
        subst["@LIDAR@"] = instances["lidar"]["nodes"][0]["id"]
    if bindings.get("imu") in instances:
        subst["@IMU@"] = instances[bindings["imu"]]["nodes"][0]["id"]
    if nav:
        planner_config, planner_bin = planner_for(robot)
        subst.update({"@PLANNER_CONFIG@": planner_config, "@PLANNER_PATH@": "../../build/" + planner_bin,
                      "@CHASSIS@": chassis_id})
    legacy = {}
    for inst in ("imu", "lidar"):
        m = instances.get(inst)
        if m is not None and m.get("_legacy"):
            d = m["_driver"]
            legacy[inst] = _placed(layout, robot, d, _node_block(inst, d, m["_file"], m["nodes"][0]["id"], subst))
    gateway = nav_api_node(robot, layout) if nav else ""
    listen = p.listen                       # localization / mapping with a module on chassis.odom: a listening chassis
    if p.has_chassis:                       # its node block is checked before the module is made from it
        chassis_d, chassis_file = p.chassis_driver()
        if listen:
            check_implemented(robot, {"chassis": (chassis_d, chassis_file)})
            subst["@CHASSIS@"] = chassis_id
        block = _node_block("chassis", chassis_d, chassis_file, chassis_id, subst)
        legacy["chassis"] = _placed(layout, robot, chassis_d, listen_only(block) if listen else block)

    # the modules (the chassis's last), the sensors that take part in the flow, the site's pinned map bundles, the
    # ports (sensor slot ports by each module's own bindings: Plan.ports_for)
    roles = FLOW_ROLES[flow] | ({"chassis"} if listen else set())
    modules, sensors = p.modules(), p.sensors
    res = resolve_site(site, site and _site_file(site), modules + list(sensors.values()), flow)
    ports = p.ports()

    # placeholders of the descriptions: @NAV_LOGGER@ by flow (nav_logger_path), absolute into a workspace
    logger_path = nav_logger_path(robot) if nav else NAV_LOGGER_PATH
    if layout.external:
        logger_path = os.path.join(layout.core, "apps", "common", "nav_logger.py")
    dsubst = {"@GEN@": GEN_DIR, "@ROBOT_ID@": robot["robot_id"], "@NAV_LOGGER@": logger_path,
              "@FLOW_MODE@": flow, "@MAP_OUT@": map_dir if flow == "mapping" else "", "@MAP_ORIGIN@": origin}
    if flow == "mapping":
        log_env = os.path.join(map_dir, "log")
    else:
        if pcd is not None:
            dsubst["@MAP_PCD@"] = pcd
        dsubst.update({placeholder(t): d for t, d in res["resources"].items()})     # the pinned map bundles
        log_env = nav_log_env(log_dir or nav_log_dir(robot))

    # every module of the flow in ORDER (the sensors in the profile's order; None: the gateway's place)
    placed = []
    for role in ORDER:
        if role not in roles:
            continue
        if role == "sensor":
            placed += [(role, m) for m in sensors.values()]
        elif role == "chassis":
            placed.append((role, p.chassis_module()))
        elif role == GATEWAY:
            placed.append((role, None))
        else:
            placed += [(r, m) for r, m in p.chosen if r == role]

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
                n = _expand(layout, robot, m, i, raw, p.ports_for(m), flow, module_subst(m, flow, dsubst))
                if role == "spine.navcmd":       # NAV_COMMAND_PORT / NAV_API_PORT (only non-default ports)
                    ports_env = nav_port_env(robot)
                    if ports_env:
                        n["env"] = dict(n.get("env") or {}, **ports_env)
                if role == "spine.gate" and flow == "nav" and gate_needs_scan(robot):
                    sp = ports.get("obstacle.scan")
                    if sp is None:
                        raise ProfileError(
                            "%s: safety.collision_monitor.enabled: requires an obstacle.scan producer (scan.base/v1) "
                            "in the nav pipeline" % rfile)
                    if not type_accepts(sp.type, ["scan.base/v1"]):
                        raise ProfileError(
                            "%s: safety.collision_monitor.enabled: obstacle.scan has type %s, expected scan.base/v1"
                            % (rfile, sp.type))
                    n["inputs"] = dict(n.get("inputs") or {}, scan={"source": sp.source, "queue_size": 2})
                    n = {k: n[k] for k in NODE_KEYS if k in n}
                if role == "spine.logger":       # path (@NAV_LOGGER@) above; env and inputs here
                    if log_env is not None:
                        n["env"] = dict(n.get("env") or {}, NAV_LOG_DIR=log_env)
                    n["inputs"] = _logger_inputs(placed, m, i, raw, ports, flow)
                    if not n["inputs"]:
                        del n["inputs"]
                    n = {k: n[k] for k in NODE_KEYS if k in n}
                owner = (m["_file"], "nodes[%d].id" % i)
                raw_ids = m.get("_raw_ids") or []
                if i < len(raw_ids) and "@SELF@" in str(raw_ids[i]):
                    owner = (rfile, "sensors.%s" % m["_instance"])      # the id is the profile's instance name
                entries.append(_Entry(n, emit_node(n), role, owner[0], owner[1], None, (m, i, raw)))

    entries = apply_pools(robot, entries, flow)

    # the banner: the sources (profiles, drivers, module descriptions), how to run it, what it can move
    name = robot["dataflow_name"] if nav else "%s-%s" % (robot["dataflow_name"], flow)
    srcs = "robots/%s/robot.yaml and sites/%s/site.yaml" % (robot["robot"], site["site"]) if site else \
        "robots/%s/robot.yaml" % robot["robot"]
    dfiles = [m["_file"] for m in sensors.values()] + ([chassis_file] if p.has_chassis else [])
    banner = [
        "# Generated by tools/profile/render.py from %s; do not edit." % srcs,
        "# Change the profiles, the drivers (%s)" % ", ".join(dfiles),
        "# or the module descriptions (%s), then render again." % ", ".join(m["_file"] for m in modules
                                                                          if not m.get("_legacy")),
        "# Run from this directory (nodes use paths relative to it): dora start %s%s --name %s  (or autostart.sh)"
        % (name, DATAFLOW_SUFFIX, name),
    ]
    if nav:
        banner.append("# The base is NOT armed at start: the chassis node only listens and cmd_gate outputs zero "
                      "until a person arms both (tools/nav_ctl.py arm).")
    else:
        banner[-1] = banner[-1].replace("  (or autostart.sh)", "")
        banner.append("# The %s flow has no chassis and no planner: the car is driven by the RC remote only." % flow
                      if not listen else
                      "# The %s flow has no planner: the chassis only listens (no command, no arm); the car is driven "
                      "by the RC remote only." % flow)
    if zenoh_overlay(robot) is not None:      # the checker of the tree from a tree render; else by its absolute path
        checker = os.path.join(layout.core, "apps", "common", "daemon_overlay.py")
        if layout.workspace is None:
            checker = os.path.relpath(checker, layout.apps(robot["apps_dir"]))
        banner += overlay_banner(nav, checker, "dora start %s%s --name %s" % (name, DATAFLOW_SUFFIX, name))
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
    roles = {e.node["id"]: e.role for e in entries}
    check_safety(nodes, roles, chassis_id if p.has_chassis else None, ports)
    return text, roles, ports, chassis_id if p.has_chassis else None


def assemble_ports(robot, repo, pipeline=None):
    """gen/ports.json of a nav render, as a dict (the Studio bridge's port table, apps/common/viz_overlay.py):
    {"ports": {port: "<node>/<output>"}, "chassis": <chassis node id>}. The ports are Plan.ports() of the nav flow, the
    ones assemble_dataflow wires; the sensors' slot ports (sensor.<slot>.<output>) are in it too."""
    p = plan(robot, as_layout(repo), "nav", pipeline)
    return {"ports": {name: port.source for name, port in sorted(p.ports().items())},
            "chassis": robot["chassis"]["node_id"]}


# --- the node configs ---

def _from_profile(robot, dotted, need):
    """The profile field <dotted> a from_profile entry reads; missing: a ProfileError naming the field and the entry
    that needs it."""
    v = robot
    for k in dotted.split("."):
        if not isinstance(v, dict) or k not in v:
            raise ProfileError("%s: %s: missing (%s needs it)" % (_robot_file(robot), dotted, need))
        v = v[k]
    return v


def _entry_config(m, key, e, ctx, robot, site, where):
    """(gen file, document) of one config entry of a module: the default file read, the profile's modules.<key> merged
    in with the derived keys protected (merge order default <- extra_defaults whose `when` holds <- modules.<key> <-
    derive / from_profile), the derivations applied in order; `build:` entries (whole files) call derive.BUILDS. A key
    of an extra_defaults block whose `when` does not hold may not be named in modules.<key>. A sensor instance's
    required_params must be in its sensors.<instance>.params (as sensors.imu.params for an old-format IMU driver)."""
    if "build" in e:
        b = e["build"]
        name, params = (b, {}) if isinstance(b, str) else next(iter(b.items()))
        if name not in BUILDS or params:
            raise ProfileError("%s: config.%s.build: unknown build %r (known: %s)"
                               % (m["_file"], key, name, ", ".join(BUILDS)))
        return e["gen"], BUILDS[name](robot, site)
    rel = e["default"]
    inst = m.get("_instance") if m.get("role") == "sensor" else None
    if inst is not None:
        params = (robot["sensors"].get(inst) or {}).get("params")
        for p in e.get("required_params") or []:
            if not isinstance(params, dict) or p not in params:
                raise ProfileError("%s: sensors.%s.params.%s: missing (%s: config.%s.required_params needs it)"
                                   % (_robot_file(robot), inst, p, m["_file"], key))
    doc = _read(m["_root"], rel, "module %s" % key)
    params = _ros_params(doc, rel) if e["gen"].endswith(".yaml") else doc
    derived = []
    for i, d in enumerate(e.get("derive") or []):
        derived += run_derive(d, ctx, "%s: config.%s.derive[%d]" % (m["_file"], key, i))
    for k, f in sorted((e.get("from_profile") or {}).items()):
        at = "%s: config.%s.from_profile.%s" % (m["_file"], key, k)
        derived.append((_parse_cfg_path(k, at), _from_profile(robot, f, at), f, True))
    owned = [(path, field) for path, _, field, o in derived if o]
    safety_cfg = {}
    if m.get("role") == "spine.gate" and key == "cmd_gate":
        derive_cmd_gate_safety(robot, safety_cfg, owned)
    tuning = robot["modules"].get(key, {})
    for b in e.get("extra_defaults") or []:
        if when_holds(b["when"], robot):
            for k, v in b["values"].items():
                params.setdefault(k, copy.deepcopy(v))
        else:
            for k in sorted(set(b["values"]) & set(tuning)):
                raise ProfileError("%s: modules.%s.%s: only %s has this key"
                                   % (_robot_file(robot), key, k, when_text(b["when"])))
    _merge(params, tuning, owned, robot, "modules." + key, rel)
    _apply(params, [(path, v, f) for path, v, f, _ in derived])
    if safety_cfg:
        params.update(safety_cfg)
    _check_inner_steer(params, robot, "%s: config.%s" % (m["_file"], key))
    if "_comment" in doc:
        doc["_comment"] = _comment(robot, site, rel)
    return e["gen"], doc


def _check_tuning_names(robot, chosen):
    """modules.<name> must be the tuning name of a config entry (one with a default file) of a chosen module, or one of
    schema.NOT_MODULE_TUNINGS (modules.sim2d: the simulator's realism, read by _render_sim2d). The other planner's name
    gets the template renderer's planner message; any other name lists the chosen modules' tuning names (the template
    renderer listed every core module's, the other planner's included)."""
    known = {k for _, m in chosen for k, e in (m.get("config") or {}).items() if "default" in e}
    mine = _PLANNERS[robot["kinematics"]["type"]][0]
    for name in sorted(robot["modules"]):
        if name in known or name in NOT_MODULE_TUNINGS:
            continue
        if name in {p for p, _ in _PLANNERS.values()} and name != mine and mine in known:
            raise ProfileError("%s: modules.%s: this robot's planner is %s (kinematics.type: %s); set modules.%s instead"
                               % (_robot_file(robot), name, mine, robot["kinematics"]["type"], mine))
        raise ProfileError("%s: modules.%s: unknown module (known: %s)"
                           % (_robot_file(robot), name, ", ".join(sorted(known))))


def assemble_configs(robot, site, env, repo, flow="nav", map_dir=None, pipeline=None, map_origin=None):
    """The node configs {file name in gen/: dict} of a render (render_configs, render_mapping_configs): nav: the nav
    flow's modules; localization: the union of the modules selected in the nav and localization flows; mapping: the
    modules selected in the mapping flow; each with the sensors' and the drivers' configs. Built from the module
    descriptions' config entries, the new-format sensors' and the old-format drivers' configs; pipeline as
    assemble_dataflow. Every profile of the render matrix gives the baseline's files, and a refused case the template
    renderer's message (tests/pre_switch.py). Each module's derivations read the slots it is bound to
    (pipeline.bindings); port_wired reads the ports of the rendered flow (Plan.ports). A gen/ file written twice is an
    error. The profile is not changed."""
    if flow not in FLOWS:
        raise ProfileError("--flow: expected one of %s, got %r" % (", ".join(FLOWS), flow))
    robot = copy.deepcopy(robot)
    mapping = flow == "mapping"
    origin_text(map_origin, flow)            # --map-origin: the mapping flow's only
    if mapping:
        check_abs_dir(map_dir, "--map-dir")
        site = None
    layout = as_layout(repo)
    cfg_flows = {"nav": ["nav"], "localization": ["nav", "localization"], "mapping": ["mapping"]}[flow]
    plans = [plan(robot, layout, cfg_flows[0], pipeline)]      # (instances_and_bindings: also check_imu_source)
    plans += [plans[0].for_flow(f) for f in cfg_flows[1:]]
    instances, bindings = plans[0].instances, plans[0].bindings
    chosen = []                              # the modules of those flows, each once (the first flow's order)
    for q in plans:
        chosen += [(r, m) for r, m in q.chosen if all(m["module"] != x["module"] for _, x in chosen)]
    sensors = [("sensor", m) for m in instances.values()
               if not m.get("_legacy") and any(f in m["flows"] for f in cfg_flows)]
    listen = mapping and plans[-1].listen    # the mapping flow's listen-only chassis has its config too
    res = resolve_site(site, site and _site_file(site), [m for _, m in chosen + sensors], flow)
    if not mapping:          # the mapping render reads only the mapper's tuning, as before
        _check_tuning_names(robot, chosen + sensors)
    files, by = {}, {}
    wired = _LazyPorts(plans[-1].ports)      # the rendered flow's (the last one)

    def add(gen, doc, where):
        if gen in files:
            raise ProfileError("%s: gen/%s is also written by %s" % (where, gen, by[gen]))
        files[gen], by[gen] = doc, where

    for _, m in chosen + sensors:
        ctx = _ctx(robot, site, flow, map_dir, m.get("_bindings", bindings), instances, res, wired)
        for key, e in (m.get("config") or {}).items():
            where = "%s: config.%s" % (m["_file"], key)
            add(*_entry_config(m, key, e, ctx, robot, site, where), where)
    # in the mapping flow the listen-only chassis also writes its driver config (its node reads gen/chassis.json)
    drivers = [("chassis", robot["chassis"]["driver"], "chassis.driver")] if listen or not mapping else []
    drivers += [(inst, robot["sensors"][inst]["driver"], "sensors.%s.driver" % inst)
                for inst, m in instances.items() if m.get("_legacy")]
    for kind, name, field in drivers:
        gen, doc = _render_driver(kind, name, field, robot, site, layout)
        if gen:
            add(gen, doc, "%s: %s (%s)" % (_robot_file(robot), field, name))
    if not mapping:
        loc = next((m for r, m in chosen if r == "localization"), None)
        sim = _render_sim2d(robot, site, files.get("chassis.json"), layout, _sim_bindings(bindings, chosen),
                            res["grid_yaml"], loc=loc)
        add("sim2d.json", sim, "sim2d")
    overlay = zenoh_overlay(robot)           # every flow: the daemon that runs it takes the file (bringup.env)
    if overlay is not None:
        add(ZENOH_OVERLAY_FILE, overlay, "%s: dora.zenoh_real_time_queue" % _robot_file(robot))
    return files


def _bundle_modules(robot, layout, flows, pipeline=None):
    """The chosen modules of these flows and the new-format sensors that take part: what a map bundle is pinned for."""
    out, p = [], None
    for flow in flows:
        p = plan(robot, layout, flow, pipeline) if p is None else p.for_flow(flow)
        out += [m for _, m in p.chosen] + [m for m in p.sensors.values() if not m.get("_legacy")]
    return out


def pin_site_for(robot, site, repo, flows, pipeline=None):
    """A copy of the site with its map bundles pinned for a render of these flows (bundles.pin_site), to be handed to
    every renderer of that render so they all see one version; the site itself is unchanged. A site without a bundle
    (every legacy site) is returned as it is."""
    if site is None or not (set(site.get("map", {})) - set(LEGACY_KEYS)):
        return site
    return pin_site(site, _site_file(site), _bundle_modules(robot, as_layout(repo), flows, pipeline))


def site_grid_yaml(robot, site, repo, pipeline=None):
    """The grid map's yaml file for the nav flow: the site's own map.grid_yaml, else the file a map bundle of the
    chosen modules provides (pinned in the site when it carries pins, else on a private copy); None when neither."""
    if site.get("map", {}).get("grid_yaml") is not None:
        return site["map"]["grid_yaml"]
    mods = _bundle_modules(robot, as_layout(repo), ["nav"], pipeline)
    return resolve_site(site, _site_file(site), mods, "nav")["grid_yaml"]


def sim2d_config(robot, site, layout, module, pipeline=None):
    """gen/sim2d.json for `module` (a localization module in the nav flow, or the mapper of a simulated mapping run,
    make_sim_map; nav modules P3) on `site` as the world: its map.grid_yaml and start_pose. Unlike assemble_configs the
    site's map bundles are not resolved: the world of a mapping run need not have the map being made. The chassis
    driver's config gives cmd_timeout_s, the profile's bindings sensor_xy, as in assemble_configs."""
    layout = as_layout(layout)
    p = plan(robot, layout, "nav", pipeline)
    _, chassis_doc = _render_driver("chassis", robot["chassis"]["driver"], "chassis.driver", robot, site, layout)
    return _render_sim2d(robot, site, chassis_doc, layout, _sim_bindings(p.bindings, [(None, module)]),
                         (site.get("map") or {}).get("grid_yaml"), loc=module)


def _sim_bindings(bindings, chosen):
    """The lidar slots sim2d's sensor_xy reads: the pipeline-wide binding, else the first chosen module's own (ORDER:
    the localization module first) -- a kind with several instances is bound per module only."""
    out = dict(bindings)
    for _, m in chosen:
        for slot in ("lidar3d", "lidar2d"):
            if slot not in out and slot in m.get("_bindings", {}):
                out[slot] = m["_bindings"][slot]
    return out
