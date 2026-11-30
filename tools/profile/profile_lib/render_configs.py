"""Node configs from a robot profile and a site profile (design 2.-5.).

Every node config is built in this order, later steps winning:
  1. the module's robot-neutral default file (modules/<...>/config/*_default.*, or a driver's default);
  2. the robot profile's tuning, modules.<module> (deep merge; a chassis driver takes chassis.params instead);
  3. the values derived from the profiles' physical fields (speed caps, footprint, extrinsics, maps, network).
An override may only name keys the default file has, with a value of the same kind, and may not touch a derived
key: that would be a second source for a physical value ("... is derived from the profile; set <field> instead").

render_configs returns {file name in gen/: dict}; write_configs writes them deterministically: JSON with sorted
keys, YAML (ROS parameter files) with sorted keys and lists in flow style, floats as Python repr. A profile the legacy
renderer cannot render (assemble.is_legacy_profile: a pipeline:, another sensor, no sensors.lidar) gets its configs
from the assembler (assemble.assemble_configs).
"""
import copy
import json
import math
import os

import yaml

from .geometry import compose, inverse, quat, rot
from .schema import SUPER_LIO_POINT_FORMATS, ProfileError, load_driver, load_driver_file

# base.stop_zone_margin (default 0.10 m): the collision stop zone is the footprint grown by this (Nav2
# collision_monitor PolygonStop); base.plan_clearance (default 0.05 m): the planner keeps the controller's stop zone
# clear of obstacles with this much to spare (schema.ROBOT_SPEC)
IMU_ACCEL_UNITS = ("g", "mps2")   # hdl imu.acceleration_unit (config_manager.cpp)

_DELETE = object()        # a derived "value" that removes the key
_ELSEWHERE = object()     # owned by the profile but not written into this file (loc_refine map: env MAP_PCD)

_MODULES = {
    # profile modules.<name>: (file in gen/, default file relative to the repository)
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
# Ackermann-only keys of a module: not in its robot-neutral default file (a differential robot's file stays as it
# was), added with these values for kinematics.type ackermann before the profile's modules.<name> is merged, so an
# Ackermann profile can tune them (a differential one naming them is an error). pure_pursuit: the cusp handling and the
# replanning of the U-turn work (docs/superpowers/plans/2026-11-29-uturn.md; meanings in controller_params.h)
ACKERMANN_DEFAULTS = {
    "pure_pursuit": {"cusp_dwell_s": 0.5, "cusp_tolerance": 0.03, "cusp_latch": True, "cusp_standstill_vel": 0.03,
                     "standstill_timeout_s": 2.0, "progress_heading_rad": 0.17, "replan_at_cusp": True,
                     "replan_timeout_s": 3.0, "replan_min_move_m": 0.05, "final_heading_replans": 3,
                     "publish_phase": True, "carrot_extend": True, "feedback_tracking": True,
                     "feedback_k_heading": 3.0, "feedback_k_lateral": 4.0, "feedback_preview_s": 0.4},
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
    n = len(footprint)
    area = sum(footprint[i][0] * footprint[(i + 1) % n][1] - footprint[(i + 1) % n][0] * footprint[i][1]
               for i in range(n))
    sign = 1.0 if area < 0 else -1.0   # outward normal of edge (dx, dy): (dy, -dx) for counter-clockwise

    def normal(a, b):
        dx, dy = b[0] - a[0], b[1] - a[1]
        length = math.hypot(dx, dy)
        return (-sign * dy / length, sign * dx / length)

    out = []
    for i in range(n):
        n1 = normal(footprint[i - 1], footprint[i])
        n2 = normal(footprint[i], footprint[(i + 1) % n])
        k = d / (1.0 + n1[0] * n2[0] + n1[1] * n2[1])
        out.append([_r(footprint[i][0] + k * (n1[0] + n2[0])), _r(footprint[i][1] + k * (n1[1] + n2[1]))])
    return out


# --- derived values: [(path in the node's parameters, value, the profile field that is its source)] ---

def _imu_in_lidar(robot):
    """(pose of the IMU in the lidar frame, the profile field(s) it comes from): the lidar's built-in IMU
    (sensors.lidar.imu_in_lidar), or a separate IMU (sensors.imu.mount, in base_footprint) seen from the lidar."""
    lidar, imu = robot["sensors"]["lidar"], robot["sensors"]["imu"]
    if imu is None:
        return _pose(lidar["imu_in_lidar"]), "sensors.lidar.imu_in_lidar"
    return compose(inverse(_pose(lidar["mount"])), _pose(imu["mount"])), "sensors.lidar.mount / sensors.imu.mount"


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


def _derive_hdl(robot, site, ctx=None):
    lidar = robot["sensors"]["lidar"]
    mount = _pose(lidar["mount"])
    imu = robot["sensors"]["imu"]
    unit, unit_field = ((lidar["imu_accel_unit"], "sensors.lidar.imu_accel_unit") if imu is None
                        else (imu["accel_unit"], "sensors.imu.accel_unit"))
    if unit not in IMU_ACCEL_UNITS:
        raise ProfileError("%s: %s: expected one of %s, got %r"
                           % (_robot_file(robot), unit_field, list(IMU_ACCEL_UNITS), unit))
    l2b = inverse(mount)
    lidar_in_map = compose(_site_pose(site), mount)      # hdl's initial pose is the lidar's pose
    q = quat(lidar_in_map[1])
    return [
        (("map", "pcd_file"), site_map(site, "pcd", "hdl"), "the site's map.pcd"),
        (("initial_pose",), {
            "position": dict(zip("xyz", (_r(c) for c in lidar_in_map[0]))),
            "orientation": dict(zip("xyzw", (_r(c) for c in q))),
        }, "the site's start_pose (and sensors.lidar.mount)"),
        (("transform", "lidar_to_base_link"), dict(
            zip(("x", "y", "z", "roll", "pitch", "yaw"), (_r(c) for c in l2b[0] + l2b[1]))), "sensors.lidar.mount"),
        (("imu", "acceleration_unit"), unit, unit_field),
    ] + _input_format(ctx)


def _input_format(ctx):
    """hdl's scan_matching.input_format from the lidar driver's point_format (required in lidar drivers)."""
    d = (ctx or {}).get("lidar_driver")
    if d is None:
        return []
    return [(("scan_matching", "input_format"), d["point_format"], "the lidar driver's point_format (%s)" % d["name"])]


def _super_lio_format(ctx):
    """super_lio's lio.dora.point_format from the lidar driver's point_format. MID360 is the node's default when
    the key is absent: then it is left out, so a MID360 robot's file stays as before (Tracer golden)."""
    d = (ctx or {}).get("lidar_driver")
    if d is None:
        return []
    value = _DELETE if d["point_format"] == "MID360" else d["point_format"]
    return [(("lio.dora.point_format",), value, "the lidar driver's point_format (%s)" % d["name"])]


def _derive_super_lio(robot, site, ctx=None):
    lidar = robot["sensors"]["lidar"]
    imu, imu_field = _imu_in_lidar(robot)
    li = inverse(imu)                 # the lidar in the IMU frame: maps lidar points into the IMU frame
    R = rot(li[1])
    col_major = [R[i][j] for j in range(3) for i in range(3)]   # Eigen M3(ptr) reads column-major (param_loader.cpp)
    imu_in_base = compose(_pose(lidar["mount"]), imu)
    return [
        (("lio.extrinsic.lidar_imu",), [_r(c) for c in list(li[0]) + col_major], imu_field),
        # IMU pose in base_footprint; angles in degrees, R = Rz(yaw) Ry(pitch) Rx(roll), as param_loader.cpp:82-86
        (("lio.extrinsic.odom_robo",), [_r(c) for c in list(imu_in_base[0]) + [math.degrees(a) for a in imu_in_base[1]]],
         "sensors.lidar.mount / " + imu_field.split(" / ")[-1]),
    ] + _super_lio_format(ctx)


def _derive_loc_refine(robot, site, ctx=None):
    return [(("map_pcd",), _ELSEWHERE, "the site's map.pcd (the dataflow passes it in env MAP_PCD)")]


def _derive_astar(robot, site, ctx=None):
    return [
        (("map_yaml",), site_map(site, "grid_yaml", "the planner"), "the site's map.grid_yaml"),
        (("footprint",), copy.deepcopy(robot["base"]["footprint"]), "base.footprint"),
        # the planner prefers robot_radius (> 0) over the footprint; the profile's footprint is the robot's shape
        (("robot_radius",), _DELETE, "base.footprint"),
    ]


def _derive_hybrid(robot, site, ctx=None):
    k = robot["kinematics"]
    return [
        (("map_yaml",), site_map(site, "grid_yaml", "the planner"), "the site's map.grid_yaml"),
        # grown like the controller's stop zone (+ base.plan_clearance): the planner's collision check only rejects a
        # footprint on lethal cells, so a raw footprint could hug a wall the controller then stops in front of
        (("footprint",), _grow(robot["base"]["footprint"], robot["base"]["stop_zone_margin"]
                               + robot["base"]["plan_clearance"]),
         "base.footprint / base.stop_zone_margin / base.plan_clearance"),
        # the start escape: a start (a cusp replan) whose planning footprint is in that margin but whose stop zone is
        # clear is still planned from, leaving the margin within start_escape_m (src/hybrid_planner.h)
        (("start_escape_footprint",), _grow(robot["base"]["footprint"], robot["base"]["stop_zone_margin"]),
         "base.footprint / base.stop_zone_margin"),
        (("minimum_turning_radius",), k["min_turning_radius"], "kinematics.wheelbase / kinematics.max_steering_angle"),
        (("allow_reverse",), k["max_reverse"] > 0, "kinematics.max_reverse"),
    ]


def _derive_pure_pursuit(robot, site, ctx=None):
    k = robot["kinematics"]
    fp = robot["base"]["footprint"]
    ackermann = []
    if k["type"] == "ackermann":
        ackermann = [
            (("allow_reversing",), True, "kinematics.type"),
            (("max_reverse_vel",), k["max_reverse"], "kinematics.max_reverse"),
            (("max_curvature",), 1.0 / k["min_turning_radius"], "kinematics.wheelbase / kinematics.max_steering_angle"),
            (("use_rotate_to_heading",), False, "kinematics.type"),
            (("final_heading_in_place",), False, "kinematics.type"),
        ]
    # obstacles.self_filter_margin: the scan points of the robot's own body count for neither the stop zone nor the
    # collision sweep (cloud_to_scan already drops them; this covers a scan that did not come through it)
    own = ([(("self_filter",), _self_filter(robot), "base.footprint / obstacles.self_filter_margin")]
           if _self_filter(robot) is not None else [])
    return ackermann + [
        (("footprint",), copy.deepcopy(fp), "base.footprint"),
        (("stop_zone",), _grow(fp, robot["base"]["stop_zone_margin"]), "base.footprint / base.stop_zone_margin"),
    ] + own + [
        (("desired_linear_vel",), k["max_linear"], "kinematics.max_linear"),
        (("max_angular_vel",), k["max_angular"], "kinematics.max_angular"),
        (("min_linear_vel",), k["min_linear"], "kinematics.min_linear"),
        (("rotate_to_heading_min_angle",), k["rotate_to_heading"]["min_angle"], "kinematics.rotate_to_heading"),
        (("rotate_to_heading_angular_vel",), k["rotate_to_heading"]["angular_vel"], "kinematics.rotate_to_heading"),
        (("final_heading_min_angular_vel",), k["final_heading"]["min_angular_vel"], "kinematics.final_heading"),
        (("final_heading_gain",), k["final_heading"]["gain"], "kinematics.final_heading"),
    ]


def _derive_cmd_gate(robot, site, ctx=None):
    k = robot["kinematics"]
    # Ackermann: always; differential (W6): only when it may reverse, so a forward-only robot's file is as before
    reverse = ([(("min_vx",), -k["max_reverse"] + 0.0, "kinematics.max_reverse")]
               if k["type"] == "ackermann" or k["max_reverse"] > 0 else [])
    return [(("max_vx",), k["max_linear"], "kinematics.max_linear"),
            (("max_wz",), k["max_angular"], "kinematics.max_angular")] + reverse


def _derive_none(robot, site, ctx=None):
    return []


_DERIVE = {
    "hdl": _derive_hdl, "super_lio": _derive_super_lio, "loc_refine": _derive_loc_refine,
    "loc_trust": _derive_none, "goal_resume": _derive_none, "astar_planner": _derive_astar,
    "hybrid_astar": _derive_hybrid,
    "pure_pursuit": _derive_pure_pursuit, "cmd_gate": _derive_cmd_gate,
}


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


def _render_module(name, robot, site, repo, ctx=None):
    gen, rel = _MODULES[name]
    doc = _read(repo, rel, "module %s" % name)
    params = _ros_params(doc, rel) if gen.endswith(".yaml") else doc
    derived = _DERIVE[name](robot, site, ctx)
    owned = [(path, field) for path, _, field in derived]
    extra = ACKERMANN_DEFAULTS.get(name, {})
    if robot["kinematics"]["type"] == "ackermann":
        for key, value in extra.items():
            params.setdefault(key, copy.deepcopy(value))
    else:
        for key in sorted(set(extra) & set(robot["modules"].get(name, {}))):
            raise ProfileError("%s: modules.%s.%s: only an Ackermann robot (kinematics.type: ackermann) has this key"
                               % (_robot_file(robot), name, key))
    _merge(params, robot["modules"].get(name, {}), owned, robot, "modules." + name, rel)
    _apply(params, derived)
    if "_comment" in doc:
        doc["_comment"] = _comment(robot, site, rel)
    return gen, doc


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
    return _DRIVERS[kind], doc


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


def _render_sim2d(robot, site, chassis_doc, repo, bindings=None, grid_yaml=None):
    """The default, then the physical fields, then the optional realism of modules.sim2d (schema.SIM2D_SPEC: the
    actuator / pose_error keys given, as they are; absent = the ideal sim, the file as before). The sim starts at the
    site's cold-start pose (start_pose), not at the hand-written P5 origin of sim2d_garage.json. bindings: slot ->
    sensor instance (assemble.instances_and_bindings), for sensor_xy. grid_yaml: the map bundle's, when the site has none."""
    doc = _read(repo, _SIM2D_DEFAULT, "module sim2d")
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
    for group, keys in sorted(robot["modules"].get("sim2d", {}).items()):
        doc[group] = dict(keys)
    doc["_comment"] = _comment(robot, site, _SIM2D_DEFAULT)
    return doc


# --- API ---

def render_configs(robot, site, env, repo):
    """Node configs for (robot, site): {file name in gen/: dict}. robot / site as loaded by schema.load_robot /
    load_site; repo = the repository root (module defaults, robots/_drivers). env is the declared environment
    (NAV_VIZ_*); no node config depends on it, and nothing here reads os.environ."""
    from .assemble import assemble_configs, is_legacy_profile    # assemble imports this module
    if not is_legacy_profile(robot, repo):
        return assemble_configs(robot, site, env, repo)
    mine = _PLANNERS[robot["kinematics"]["type"]][0]
    for name in sorted(robot["modules"]):
        if name == "sim2d":            # the simulator's realism (schema.SIM2D_SPEC), read by _render_sim2d only
            continue
        if name not in _MODULES:
            raise ProfileError("%s: modules.%s: unknown module (known: %s)"
                               % (_robot_file(robot), name, ", ".join(sorted(_MODULES))))
        if name in {p for p, _ in _PLANNERS.values()} and name != mine:
            raise ProfileError("%s: modules.%s: this robot's planner is %s (kinematics.type: %s); set modules.%s instead"
                               % (_robot_file(robot), name, mine, robot["kinematics"]["type"], mine))
    files = {}
    ctx = {"lidar_driver": _load_driver(repo, robot["sensors"]["lidar"]["driver"])[0]}
    check_imu_source(robot, ctx["lidar_driver"])
    check_point_format(robot, ctx["lidar_driver"])
    other = {p for p, _ in _PLANNERS.values()} - {mine}
    for name in sorted(set(_MODULES) - other):
        gen, doc = _render_module(name, robot, site, repo, ctx)
        files[gen] = doc
    files["cloud_to_scan.json"] = _render_cloud_to_scan(robot, site)
    drivers = [("chassis", robot["chassis"]["driver"], "chassis.driver"),
               ("lidar", robot["sensors"]["lidar"]["driver"], "sensors.lidar.driver")]
    if robot["sensors"]["imu"] is not None:
        drivers.append(("imu", robot["sensors"]["imu"]["driver"], "sensors.imu.driver"))
    for kind, name, field in drivers:
        gen, doc = _render_driver(kind, name, field, robot, site, repo)
        if gen:
            files[gen] = doc
    files["sim2d.json"] = _render_sim2d(robot, site, files.get("chassis.json"), repo)
    return files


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
    """The node configs of the mapping dataflow: {file name in gen/: dict}. super_lio_mapping.yaml is the nav render's
    super_lio.yaml with lio.map.save_map on and lio.map.save_map_dir = map_dir (super_lio writes <map_dir>/map.pcd on a
    graceful stop); lidar.json and, with a separate IMU, imu.json as the nav render writes them. No site is needed:
    none of these depends on one."""
    from .assemble import assemble_configs, is_legacy_profile    # assemble imports this module
    if not is_legacy_profile(robot, repo):
        return assemble_configs(robot, None, {}, repo, flow="mapping", map_dir=map_dir)
    check_abs_dir(map_dir, "--map-dir")
    ctx = {"lidar_driver": _load_driver(repo, robot["sensors"]["lidar"]["driver"])[0]}
    check_imu_source(robot, ctx["lidar_driver"])
    check_point_format(robot, ctx["lidar_driver"])
    _, doc = _render_module("super_lio", robot, None, repo, ctx)
    params = _ros_params(doc, _MODULES["super_lio"][1])
    for key, value in MAPPING_LIO_MAP + (("lio.map.save_map_dir", map_dir),):
        params[key] = value
    files = {"super_lio_mapping.yaml": doc}
    drivers = [("lidar", robot["sensors"]["lidar"]["driver"], "sensors.lidar.driver")]
    if robot["sensors"]["imu"] is not None:
        drivers.append(("imu", robot["sensors"]["imu"]["driver"], "sensors.imu.driver"))
    for kind, name, field in drivers:
        gen, cfg = _render_driver(kind, name, field, robot, None, repo)
        if gen:
            files[gen] = cfg
    return files


class _Dumper(yaml.SafeDumper):
    def ignore_aliases(self, data):
        return True


_Dumper.add_representer(
    list, lambda d, v: d.represent_sequence("tag:yaml.org,2002:seq", v, flow_style=True))

_YAML_HEADER = "# Generated by tools/profile (robot profile); do not edit -- change the profiles, then render again.\n"


def dumps_config(name, value):
    """The bytes of one generated file (JSON or ROS parameter YAML, by the name's extension)."""
    if name.endswith(".json"):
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
