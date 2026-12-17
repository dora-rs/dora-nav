"""Node configs from a robot profile and a site profile (design 2.-5.).

Every node config is built in this order, later steps winning:
  1. the module's robot-neutral default file (modules/<...>/config/*_default.*, or a driver's default);
  2. the robot profile's tuning, modules.<module> (deep merge; a chassis driver takes chassis.params instead);
  3. the values derived from the profiles' physical fields (speed caps, footprint, extrinsics, maps, network).
An override may only name keys the default file has, with a value of the same kind, and may not touch a derived
key: that would be a second source for a physical value ("... is derived from the profile; set <field> instead").

render_configs / render_mapping_configs return {file name in gen/: dict}, built by assemble.assemble_configs from the
module descriptions (each module's config entries: its default file, modules.<tuning name>, its derive entries --
profile_lib/derive.py -- and from_profile; nav modules P1b, Task 6: no per-module code here any more); they keep their
signatures because other code imports them. What the assembler and derive.py take from here: the merge and its
protection of derived keys (_merge, _apply), the drivers' configs (_render_driver), cloud_to_scan's and sim2d's files,
the checks of the lidar (check_imu_source, check_point_format) and the small helpers. write_configs writes the files
deterministically: JSON with sorted keys, YAML (ROS parameter files) with sorted keys and lists in flow style, floats as
Python repr.
"""
import copy
import json
import math
import os

import yaml

from .geometry import ackermann_inner_angle, grow_polygon
from .schema import SIM2D_TUNING, SUPER_LIO_POINT_FORMATS, ProfileError, load_driver_file

# base.stop_zone_margin (default 0.10 m): the collision stop zone is the footprint grown by this (Nav2
# collision_monitor PolygonStop); base.plan_clearance (default 0.05 m): the planner keeps the controller's stop zone
# clear of obstacles with this much to spare (schema.ROBOT_SPEC)
IMU_ACCEL_UNITS = ("g", "mps2")   # hdl imu.acceleration_unit (config_manager.cpp)

_DELETE = object()        # a derived "value" that removes the key
_ELSEWHERE = object()     # owned by the profile but not written into this file (loc_refine map: env MAP_PCD)

_MODULES = {
    # the tuning names (profile modules.<name>) of the core's modules: (file in gen/, default file relative to the
    # repository); the module descriptions (modules/_catalog/) carry the same, planner_for reads the planner's gen file
    "hdl": ("hdl.json", "modules/localization/hdl_localization_dora/config/hdl_default.json"),
    "super_lio": ("super_lio.yaml", "modules/odometry/super_lio_dora/config/super_lio_default.yaml"),
    "loc_refine": ("loc_refine.yaml", "modules/localization/loc_refine_dora/config/loc_refine_default.yaml"),
    "loc_trust": ("loc_trust.json", "modules/localization/loc_trust_dora/config/loc_trust_default.json"),
    "goal_resume": ("goal_resume.json", "modules/interface/goal_resume_dora/config/goal_resume_default.json"),
    "astar_planner": ("astar_planner.json",
                      "modules/planner/global_planner/astar_planner_dora/config/astar_planner_config.json"),
    "hybrid_astar": ("hybrid_astar.json",
                     "modules/planner/global_planner/hybrid_astar_dora/config/hybrid_astar_default.json"),
    "pure_pursuit": ("pure_pursuit.json",
                     "modules/planner/local_planner/pure_pursuit_dora/config/pure_pursuit_default.json"),
    "cmd_gate": ("cmd_gate.json", "modules/safety/cmd_gate_dora/config/cmd_gate_default.json"),
}
_SIM2D_DEFAULT = "modules/simulation/sim2d_dora/config/sim2d_default.json"
_DRIVERS = {"chassis": "chassis.json", "lidar": "lidar.json", "imu": "imu.json"}   # driver kind -> file in gen/
DRIVERS_DIR = os.path.join("robots", "_drivers")
DRIVER_CONFIG_KEYS = ("default", "from_profile", "required_params")   # a driver description's config: section


_PLANNERS = {   # kinematics type -> (module name, node binary relative to the build directory)
    "differential": ("astar_planner", "modules/planner/global_planner/astar_planner_dora/astar_planner_dora_node"),
    "ackermann": ("hybrid_astar", "modules/planner/global_planner/hybrid_astar_dora/hybrid_astar_dora_node"),
}


def planner_for(robot):
    """(file in gen/, node binary relative to the build directory) of this robot's global planner, by kinematics."""
    name, binary = _PLANNERS[robot["kinematics"]["type"]]
    return _MODULES[name][0], binary


# --- small helpers ---

def _r(v):
    """Derived floats: 12 decimals (drops float noise such as 0.040999999999999995), no -0.0."""
    return round(float(v), 12) + 0.0


def _pose(p):
    return (tuple(p["xyz"]), tuple(p["rpy"]))


def _site_pose(site):
    sp = site["start_pose"]
    return ((sp["x"], sp["y"], 0.0), (0.0, 0.0, math.radians(sp["yaw_deg"])))


def _kind(v):
    if isinstance(v, bool):
        return "true/false"
    if isinstance(v, (int, float)):
        return "a number"
    if isinstance(v, str):
        return "a string"
    if isinstance(v, list):
        return "a list"
    if isinstance(v, dict):
        return "a mapping"
    return "null"


def _dotted(path):
    out = ""
    for k in path:
        out += "[%s]" % k if isinstance(k, int) or k == "*" else ("." if out else "") + str(k)
    return out


def _grow(footprint, d):
    """Offset a convex polygon outward by d (mitred corners), either winding."""
    return grow_polygon(footprint, d)


def derive_cmd_gate_safety(robot, cfg, owned):
    """Derive optional collision_monitor / velocity_smoother sections for gen/cmd_gate.json and register
    them in `owned` so modules.cmd_gate cannot override physical safety parameters."""
    safety = robot.get("safety") or {}
    cm = safety.get("collision_monitor")
    if cm and cm.get("enabled"):
        fp = robot["base"]["footprint"]
        zones = []
        for z in cm["zones"]:
            zo = {"name": z["name"], "action": z["action"], "min_points": z["min_points"]}
            if "radius" in z:
                zo["shape"] = "circle"
                zo["radius"] = _r(z["radius"])
            else:
                zo["shape"] = "polygon"
                margin = z.get("margin_m", 0.0)
                zo["polygon"] = [list(pt) for pt in fp] if margin == 0.0 else _grow(fp, margin)
            if z["action"] == "slowdown":
                zo["slowdown_ratio"] = _r(z["slowdown_ratio"])
            elif z["action"] == "approach":
                zo["time_before_collision_s"] = _r(z["time_before_collision_s"])
                zo["simulation_time_step_s"] = _r(z["simulation_time_step_s"])
            zones.append(zo)
        cm_out = {
            "enabled": True,
            "scan_timeout_s": _r(cm["scan_timeout_s"]),
            "min_range_m": _r(robot["obstacles"]["range"][0]),
            "max_range_m": _r(robot["obstacles"]["range"][1]),
            "zones": zones,
        }
        sf = _self_filter(robot)
        if sf is not None:
            cm_out["self_filter"] = sf
        cfg["collision_monitor"] = cm_out
        owned.append((("collision_monitor",), "safety.collision_monitor"))

    vs = safety.get("velocity_smoother")
    if vs and vs.get("enabled"):
        k = robot["kinematics"]
        max_vx = _r(k["max_linear"])
        min_vx = _r(-k["max_reverse"]) if k["max_reverse"] > 0 else 0.0
        max_wz = _r(k["max_angular"])
        vs_out = {
            "enabled": True,
            "scale_velocities": bool(vs["scale_velocities"]),
            "max_velocity": [max_vx, 0.0, max_wz],
            "min_velocity": [min_vx, 0.0, _r(-max_wz)],
            "max_accel": [_r(x) for x in vs["max_accel"]],
            "max_decel": [_r(x) for x in vs["max_decel"]],
            "deadband_velocity": [_r(x) for x in vs["deadband_velocity"]],
        }
        for opt in ("default_dt_s", "max_dt_s"):
            if opt in vs:
                vs_out[opt] = _r(vs[opt])
        cfg["velocity_smoother"] = vs_out
        owned.append((("velocity_smoother",), "safety.velocity_smoother"))


# --- the lidar checks (the assembler's, before any node) ---

def check_imu_source(robot, lidar_driver):
    """A robot whose lidar has no imu output (no built-in IMU) needs a separate IMU (sensors.imu)."""
    if robot["sensors"]["imu"] is None and "imu" not in (lidar_driver["node"].get("outputs") or []):
        name = lidar_driver["name"]
        raise ProfileError("%s: sensors.imu: missing -- %s: node.outputs has no imu (the lidar %s has no built-in "
                           "IMU), so %s/imu, which super_lio and hdl read, does not exist; a robot with this lidar "
                           "needs a separate IMU (sensors.imu)"
                           % (_robot_file(robot), os.path.join(DRIVERS_DIR, name + ".yaml"), name,
                              lidar_driver["node"].get("id")))


def check_point_format(robot, lidar_driver):
    """super_lio_dora, the odometry of every flow, parses only SUPER_LIO_POINT_FORMATS (it deskews each scan with the
    per-point time; XYZI carries none): any other declared point_format is refused here, not at run time."""
    f = lidar_driver["point_format"]
    if f not in SUPER_LIO_POINT_FORMATS:
        raise ProfileError("%s: sensors.lidar.driver: %s declares point_format %s, which super_lio_dora (the odometry "
                           "of every flow) cannot use: it needs a per-point time to deskew each scan (%s carries "
                           "none); make the lidar node output one of %s"
                           % (_robot_file(robot), lidar_driver["name"], f, f, list(SUPER_LIO_POINT_FORMATS)))


# --- merging ---

def _robot_file(robot):
    return "robots/%s/robot.yaml" % robot["robot"]


def site_map(site, key, need, value=None):
    """The site's map.<key> file (pcd, grid_yaml), or `value` when the caller has one from elsewhere (a map bundle's
    grid_yaml); neither: a ProfileError naming the field and what needs it."""
    v = value if value is not None else (site.get("map") or {}).get(key)
    if v is None:
        raise ProfileError("sites/%s/site.yaml: map.%s: missing (%s needs it%s)"
                           % (site["site"], key, need,
                              "; a module's map bundle can provide it" if key == "grid_yaml" else ""))
    return v


def _merge(base, over, owned, robot, where, default_rel, path=()):
    """Deep-merge `over` into `base` in place. owned: [(path, field)] of derived keys."""
    for key in sorted(over, key=str):
        p = path + (key,)
        name = "%s.%s" % (where, _dotted(p))
        for o_path, field in owned:
            # p at or under a derived key, or p replacing (not merging into) a mapping that holds one
            under = p[:len(o_path)] == o_path
            over_whole = o_path[:len(p)] == p and not isinstance(over[key], dict)
            if under or over_whole:
                raise ProfileError("%s: %s: is derived from the profile; set %s instead"
                                   % (_robot_file(robot), name, field))
        if not isinstance(base, dict) or key not in base:
            if isinstance(over[key], dict) and any(o[:len(p)] == p for o, _ in owned):
                # a mapping only the derivation fills (hdl transform): descend to name the derived key it touches
                _merge({}, over[key], owned, robot, where, default_rel, p)
                continue
            raise ProfileError("%s: %s: unknown key (%s has no such key)" % (_robot_file(robot), name, default_rel))
        old, new = base[key], over[key]
        if old is not None and _kind(old) != _kind(new):
            raise ProfileError("%s: %s: expected %s as in %s, got %r"
                               % (_robot_file(robot), name, _kind(old), default_rel, new))
        if isinstance(old, dict):
            _merge(old, new, owned, robot, where, default_rel, p)
        else:
            base[key] = copy.deepcopy(new)


def _apply(params, derived):
    for path, value, _ in derived:
        if value is _ELSEWHERE:
            continue
        d = params
        for k in path[:-1]:
            d = d.setdefault(k, {})
        if value is _DELETE:
            d.pop(path[-1], None)
        else:
            d[path[-1]] = copy.deepcopy(value)


def _read(repo, rel, owner):
    path = os.path.join(str(repo), rel)
    try:
        with open(path) as f:
            return json.load(f) if rel.endswith(".json") else yaml.safe_load(f)
    except (OSError, ValueError, yaml.YAMLError) as e:
        raise ProfileError("%s: cannot read the default config %s: %s" % (owner, rel, e))


def _ros_params(doc, rel):
    """The parameter mapping of a ROS parameter file: <node>: ros__parameters: {...}."""
    if isinstance(doc, dict) and len(doc) == 1:
        (top,) = doc.values()
        if isinstance(top, dict) and isinstance(top.get("ros__parameters"), dict):
            return top["ros__parameters"]
    raise ProfileError("%s: expected one '<node>: ros__parameters:' mapping" % rel)


def _comment(robot, site, source):
    if site is None:          # a mapping render: there is no site yet
        return ("Generated by tools/profile from robots/%s/robot.yaml over %s; do not edit "
                "(change the profile or the default, then render again)." % (robot["robot"], source))
    return ("Generated by tools/profile from robots/%s/robot.yaml and sites/%s/site.yaml over %s; do not edit "
            "(change the profiles or the default, then render again)." % (robot["robot"], site["site"], source))


# --- drivers: robots/_drivers/<name>.yaml, section config ---

def _parse_cfg_path(text, where):
    out = []
    for part in text.split("."):
        name, _, idx = part.partition("[")
        if not name:
            raise ProfileError("%s: bad config path %r" % (where, text))
        out.append(name)
        if idx:
            idx = idx.rstrip("]")
            if idx != "*" and not idx.isdigit():
                raise ProfileError("%s: bad list index in %r (a number or *)" % (where, text))
            out.append("*" if idx == "*" else int(idx))
    return tuple(out)


def _set_cfg(node, path, value, where):
    head, rest = path[0], path[1:]
    if head == "*" or isinstance(head, int):
        if not isinstance(node, list):
            raise ProfileError("%s: not a list in the default config" % where)
        items = node if head == "*" else node[head:head + 1]
        if not items:
            raise ProfileError("%s: no list item %s in the default config" % (where, head))
        for item in items:
            _set_cfg(item, rest, value, where)
        return
    if not isinstance(node, dict):
        raise ProfileError("%s: not a mapping in the default config" % where)
    if not rest:
        node[head] = copy.deepcopy(value)
        return
    if head not in node:
        raise ProfileError("%s: the default config has no %r" % (where, head))
    _set_cfg(node[head], rest, value, where)


def _profile_get(robot, dotted, driver):
    v = robot
    for k in dotted.split("."):
        if not isinstance(v, dict) or k not in v:
            raise ProfileError("%s: %s: missing (driver %s needs it)" % (_robot_file(robot), dotted, driver))
        v = v[k]
    return v


def _load_driver(repo, name):
    """(description, file as messages name it, the root holding it): in a robot package or the tree
    (profile_lib.layout)."""
    from .layout import as_layout
    layout = as_layout(repo)
    dpath, root = layout.driver(name)
    return load_driver_file(dpath), layout.display(dpath), root


def _render_driver(kind, name, field, robot, site, repo):
    d, dfile, root = _load_driver(repo, name)
    if d["kind"] != kind:
        raise ProfileError("%s: %s: driver %s is a %s driver, not %s" % (_robot_file(robot), field, name, d["kind"], kind))
    cfg = d.get("config")
    if cfg is None:
        if d["implemented"]:
            raise ProfileError("%s: config: missing (an implemented driver needs its config section)" % dfile)
        return None, None                 # a draft driver: no node config yet
    if not isinstance(cfg, dict) or not isinstance(cfg.get("default"), str):
        raise ProfileError("%s: config.default: expected the default config file (relative to the root holding the "
                           "description: the repository, or the robot package)" % dfile)
    for key in cfg:
        if key not in DRIVER_CONFIG_KEYS:
            raise ProfileError("%s: config.%s: unknown field" % (dfile, key))
    from_profile = cfg.get("from_profile") or {}
    required = cfg.get("required_params") or []
    if (not isinstance(from_profile, dict)
            or any(not isinstance(k, str) or not isinstance(v, str) for k, v in from_profile.items())):
        raise ProfileError("%s: config.from_profile: expected a mapping of config path: profile field" % dfile)
    if not isinstance(required, list) or any(not isinstance(k, str) for k in required):
        raise ProfileError("%s: config.required_params: expected a list of names" % dfile)

    rel = cfg["default"]
    doc = _read(root, rel, dfile)
    targets = [(_parse_cfg_path(k, "%s: config.from_profile.%s" % (dfile, k)), v) for k, v in sorted(from_profile.items())]
    if kind in ("chassis", "imu"):
        params, where = ((robot["chassis"]["params"], "chassis.params") if kind == "chassis"
                         else (robot["sensors"]["imu"]["params"], "sensors.imu.params"))
        for p in required:
            if p not in params:
                raise ProfileError("%s: %s.%s: missing (driver %s needs it)" % (_robot_file(robot), where, p, name))
        base = dict(doc)
        for p in required:
            base.setdefault(p, params[p])   # allowed although the default does not have it
        _merge(base, params, [(path, f) for path, f in targets], robot, where, rel)
        doc = base
    for path, f in targets:
        _set_cfg(doc, path, _profile_get(robot, f, name), "%s: config.from_profile.%s" % (dfile, _dotted(path)))
    if kind == "lidar":
        # the lidar config is parsed by the vendor SDK (Livox SDK2, prebuilt): nobody has checked how it treats an
        # unknown member, so the default's _comment stays out of gen/lidar.json
        doc.pop("_comment", None)
    elif "_comment" in doc:
        doc["_comment"] = _comment(robot, site, rel)
    _check_inner_steer(doc, robot, "%s: config" % dfile)
    return _DRIVERS[kind], doc


def _check_inner_steer(params, robot, at):
    """A driver config that caps the inner wheel angle (max_inner_steer, with track_width, wheelbase and the centre
    max_steering_angle) must fit that cap: the planners and the controller saturate at the centre angle, and a driver
    that refuses an over-cap command disarms (Orin P4A shakedown, 2026-12-04: 0.2636 was an inner 0.3000092 > 0.30)."""
    names = ("max_steering_angle", "wheelbase", "track_width", "max_inner_steer")
    if not isinstance(params, dict) or not all(type(params.get(n)) in (int, float) for n in names):
        return
    inner = ackermann_inner_angle(params["max_steering_angle"], params["wheelbase"], params["track_width"])
    if inner > params["max_inner_steer"]:
        raise ProfileError("%s: kinematics.max_steering_angle: centre angle %r is an inner wheel angle %.9f rad, over "
                           "the driver's max_inner_steer %r (%s)" % (_robot_file(robot), params["max_steering_angle"],
                                                                     inner, params["max_inner_steer"], at))


def _render_cloud_to_scan(robot, site):
    o = robot["obstacles"]
    # increment stays at the code default (cloud_to_scan.h); angle_min / angle_max only when the profile gives them
    # (absent: the code default +-pi, and the file is as before)
    out = {"_comment": _comment(robot, site, "the node's code defaults (cloud_to_scan.h)"),
           "z_min": o["z_band"][0], "z_max": o["z_band"][1], "range_min": o["range"][0], "range_max": o["range"][1]}
    out.update({k: o[k] for k in ("angle_min", "angle_max") if k in o})
    if "self_filter_margin" in o:
        out["self_filter"] = _self_filter(robot)
    return out


def _self_filter(robot):
    """obstacles.self_filter_margin given: the footprint grown by it (cloud_to_scan's, sim2d's scan's and the
    controller's self_filter polygon); else None."""
    m = robot["obstacles"].get("self_filter_margin")
    return None if m is None else _grow(robot["base"]["footprint"], m)


def _sensor_xy(robot, bindings):
    """sim2d's sensor_xy: the mount (x, y) of the sensor bound to slot lidar3d, else to lidar2d, else [0, 0].
    bindings None: a legacy profile's (lidar3d = sensors.lidar)."""
    if bindings is None:
        bindings = {"lidar3d": "lidar"}
    for slot in ("lidar3d", "lidar2d"):
        s = robot["sensors"].get(bindings.get(slot)) if bindings.get(slot) else None
        if s is not None:
            return [_r(v) for v in s["mount"]["xyz"][:2]]
    return [0.0, 0.0]


def sim_needs(loc):
    """(scan_sensor, odom): what sim2d must simulate for the localization module loc to run in the loop (its
    description's sim: {slots: [lidar2d], odom: true}; nav modules P2). None or no sim: (False, False). sim2d only
    simulates a 2D lidar: another slot is an error."""
    sim = (loc or {}).get("sim") or {}
    slots = sim.get("slots") or []
    for slot in slots:
        if slot != "lidar2d":
            raise ProfileError("%s: sim.slots: sim2d simulates lidar2d only, got %s" % (loc["_file"], slot))
    return "lidar2d" in slots, bool(sim.get("odom"))


def _scan_sensor_mount(robot, loc, bindings):
    """[x, y, yaw_deg] of the lidar2d sensor the module loc is bound to (its own binding, else the profile-wide one)."""
    inst = (loc.get("_bindings") or {}).get("lidar2d") or (bindings or {}).get("lidar2d")
    s = robot["sensors"].get(inst) if inst else None
    if s is None:
        raise ProfileError("%s: sim.slots: lidar2d: the profile has no lidar2d sensor" % loc["_file"])
    return [_r(s["mount"]["xyz"][0]), _r(s["mount"]["xyz"][1]), _r(math.degrees(s["mount"]["rpy"][2]))]


def _render_sim2d(robot, site, chassis_doc, repo, bindings=None, grid_yaml=None, loc=None):
    """The default, then the physical fields, then the optional realism of modules.sim2d (schema.SIM2D_SPEC: the
    actuator / pose_error keys given, as they are; absent = the ideal sim, the file as before). The sim starts at the
    site's cold-start pose (start_pose), not at the hand-written P5 origin of sim2d_garage.json. bindings: slot ->
    sensor instance (assemble.instances_and_bindings), for sensor_xy. grid_yaml: the map bundle's, when the site has none.
    loc: the chosen localization module; with sim: (sim_needs) the groups scan_sensor (the defaults, the mount of its
    lidar2d sensor, then modules.sim2d.scan_sensor) and odom (the defaults, then modules.sim2d.odom) -- nav modules P2."""
    doc = _read(repo, _SIM2D_DEFAULT, "module sim2d")
    scan_default, odom_default = doc.pop("scan_sensor_default", {}), doc.pop("odom_default", {})
    sp = site["start_pose"]
    doc["map_yaml"] = site_map(site, "grid_yaml", "sim2d", grid_yaml)
    doc["start"] = [sp["x"], sp["y"], sp["yaw_deg"]]
    doc["footprint"] = [list(p) for p in robot["base"]["footprint"]]
    k = robot["kinematics"]
    if k["type"] == "ackermann":
        doc["kinematics"] = {"type": "ackermann", "wheelbase": k["wheelbase"],
                             "max_steering_angle": k["max_steering_angle"]}
    doc["sensor_xy"] = _sensor_xy(robot, bindings)
    if chassis_doc and "cmd_timeout_s" in chassis_doc:
        doc["cmd_timeout_s"] = chassis_doc["cmd_timeout_s"]
    if _self_filter(robot) is not None:   # the sim's scan drops the body points (sim2d self_points) like cloud_to_scan
        doc.setdefault("scan", {})["self_filter"] = _self_filter(robot)
    tuning = robot["modules"].get(SIM2D_TUNING, {})
    need_scan, need_odom = sim_needs(loc)
    for group, need in (("scan_sensor", need_scan), ("odom", need_odom)):
        if group in tuning and not need:
            raise ProfileError("%s: modules.sim2d.%s: no localization module of this profile runs in the simulator with "
                               "it (its description's sim.slots / sim.odom) -- nothing to tune" % (_robot_file(robot), group))
    if need_scan:
        doc["scan_sensor"] = dict(scan_default, mount=_scan_sensor_mount(robot, loc, bindings))
    if need_odom:
        doc["odom"] = dict(odom_default)
    for group, keys in sorted(tuning.items()):
        if group in ("scan_sensor", "odom"):
            doc[group].update(keys)
        elif isinstance(keys, list):
            doc[group] = copy.deepcopy(keys)
        else:
            doc[group] = dict(keys)
    doc["_comment"] = _comment(robot, site, _SIM2D_DEFAULT)
    return doc


# --- API ---

def render_configs(robot, site, env, repo):
    """Node configs for (robot, site): {file name in gen/: dict} (assemble.assemble_configs, nav flow). robot / site as
    loaded by schema.load_robot / load_site; repo = the repository root or a layout (module descriptions and defaults,
    robots/_drivers). env is the declared environment (NAV_VIZ_*); no node config depends on it, and nothing here reads
    os.environ."""
    from .assemble import assemble_configs    # assemble imports this module
    return assemble_configs(robot, site, env, repo)


# --- the mapping flow: no site, no chassis ---

# lio.map.* of super_lio's yaml for a mapping run (the nav render keeps save_map off); they win over modules.super_lio
MAPPING_LIO_MAP = (("lio.map.save_map", True), ("lio.map.map_name", "map.pcd"), ("lio.map.if_filter", True),
                   ("lio.map.ds_size", 0.05))


def check_abs_dir(value, flag):
    """value must be an absolute one-line path (it is written into a dataflow / a node config that runs elsewhere)."""
    if not isinstance(value, str) or not os.path.isabs(value) or "\n" in value:
        raise ProfileError("%s: expected an absolute directory path, got %r" % (flag, value))
    return value


def render_mapping_configs(robot, repo, map_dir):
    """The node configs of the mapping dataflow: {file name in gen/: dict} (assemble.assemble_configs, mapping flow).
    The mapper's config (super_lio_mapping.yaml: the nav render's super_lio.yaml with lio.map.save_map on and
    lio.map.save_map_dir = map_dir; super_lio writes <map_dir>/map.pcd on a graceful stop), the sensors' as the nav
    render writes them. No site is needed: none of these depends on one."""
    from .assemble import assemble_configs    # assemble imports this module
    return assemble_configs(robot, None, {}, repo, flow="mapping", map_dir=map_dir)


class _Dumper(yaml.SafeDumper):
    def ignore_aliases(self, data):
        return True


_Dumper.add_representer(
    list, lambda d, v: d.represent_sequence("tag:yaml.org,2002:seq", v, flow_style=True))

_YAML_HEADER = "# Generated by tools/profile (robot profile); do not edit -- change the profiles, then render again.\n"


def dumps_config(name, value):
    """The bytes of one generated file (JSON or ROS parameter YAML, by the name's extension)."""
    if name.endswith((".json", ".json5")):      # .json5: the zenoh overlay (JSON is JSON5)
        return json.dumps(value, indent=2, sort_keys=True, allow_nan=False) + "\n"
    if name.endswith((".yaml", ".yml")):
        return _YAML_HEADER + yaml.dump(value, Dumper=_Dumper, sort_keys=True, default_flow_style=False,
                                        allow_unicode=False, width=120)
    raise ValueError("unknown config format: %s" % name)


def write_configs(files, out_dir):
    """Write each file into out_dir (created if needed); each file is replaced atomically."""
    out_dir = str(out_dir)
    os.makedirs(out_dir, exist_ok=True)
    for name in sorted(files):
        path = os.path.join(out_dir, name)
        tmp = path + ".tmp"
        with open(tmp, "w") as f:
            f.write(dumps_config(name, files[name]))
        os.replace(tmp, path)


def render_execution_configs(profile, *, robot=None, drivers=None, modules=None):
    """Opt-in execution overlay; no vehicle default thresholds are synthesized.

    The package/harness applies these explicit configs to the ordinary spine
    nodes and still runs check_safety on the final graph. This does not change
    render_configs() for historical robot profiles.
    """
    if profile.get('protocol')=='nav-exec/2':
        from .execution_v2 import render
        return render(profile,robot=robot,drivers=drivers,modules=modules)
    import math
    import re
    p=copy.deepcopy(profile)
    def fail(message):raise ProfileError('SDK execution profile: '+message)
    for key in ('robot_id','resource'):
        if not isinstance(p.get(key),str) or not re.fullmatch(r'[A-Za-z0-9_.:-]{1,128}',p[key]):fail('invalid '+key)
    gate=p.get('gate',{})
    durations=('lease_ns','source_max_age_ns','stop_window_ns')
    numbers=('stop_linear_m_s','stop_angular_rad_s','max_linear_m_s','max_angular_rad_s')
    required=set(durations+numbers+('localization_source','feedback_source','max_goals'))
    if set(gate)!=required:fail('explicit gate parameters required; unsupported fields rejected')
    for key in durations:
        value=gate[key]
        if not isinstance(value,str) or not re.fullmatch(r'[1-9][0-9]{0,19}',value) or int(value)>=2**64:fail('invalid '+key)
    for key in numbers:
        value=gate[key]
        if type(value) not in (int,float) or not math.isfinite(value) or value<0:fail('invalid '+key)
    for key in ('localization_source','feedback_source'):
        if not isinstance(gate[key],str) or not re.fullmatch(r'[A-Za-z0-9_.:-]{1,128}',gate[key]):fail('invalid '+key)
    if type(gate['max_goals']) is not int or not 0<gate['max_goals']<=4096:fail('invalid max_goals')
    resume=p.get('goal_resume')
    if not isinstance(resume,dict) or type(resume.get('max_resumes')) is not int or resume['max_resumes']!=0:fail('SDK goal_resume.max_resumes must be explicitly zero')
    nav=p.get('navcmd',{})
    if set(nav)!={'port','token','relay_timeout_ns','max_pending'}:fail('explicit navcmd channel configuration required')
    if type(nav['port']) is not int or not 0<=nav['port']<=65535:fail('invalid private UDP port')
    if not isinstance(nav['token'],str) or not nav['token'] or len(nav['token'])>8192:fail('private credential required')
    if type(nav['relay_timeout_ns']) is not int or nav['relay_timeout_ns']<=0:fail('relay timeout required')
    if type(nav['max_pending']) is not int or not 0<nav['max_pending']<=64:fail('invalid max_pending')
    gate.update(robot_id=p['robot_id'],resource=p['resource'])
    nav.update(robot_id=p['robot_id'],resource=p['resource'],max_goals=gate['max_goals'])
    return dict(cmd_gate=dict(execution=gate),navcmd=nav,goal_resume=resume)
