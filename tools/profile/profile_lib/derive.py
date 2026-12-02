"""Named derivations: the template renderer's per-module derivations (render_configs._DERIVE before nav modules P1b
Task 6; kept as the tests' oracle, tools/profile/tests/legacy_derive.py) split into entries a module description
references (config.<key>.derive: [name | {name: {params}}]; docs/NAV_MODULES.md). Each entry gives
(path in the node's parameters, value, the profile field that is its source -- used in errors, owned); values and source
fields are exactly what those derivations gave. The slot -> instance binding is ctx["bindings"] (the
module's own, assemble.instances_and_bindings / pipeline.bindings); a slot bound to no sensor, a sensor the profile
lacks or a field its entry does not have is a ProfileError naming the field, never a KeyError.

Ctx = {"robot", "site", "flow", "bindings": {slot: instance}, "drivers": {instance: driver dict}, "map_dir",
"resources": {resource type: pinned map bundle dir}, "grid_yaml": the site's or its map bundle's, "ports": the role and
slot ports with a producer in the flow being rendered (a set, or anything `in` works on; port_wired)}.
`owned` False: the key is overwritten at render time, not protected from modules.* (mapping_save)."""
import copy
import math

from . import render_configs as rc
from .geometry import compose, inverse, quat, rot
from .schema import ProfileError

FROM = "from"


def _path(v, where, name):
    if isinstance(v, str) and v:
        return (v,)
    if isinstance(v, (list, tuple)) and v and all(isinstance(s, str) and s for s in v):
        return tuple(v)
    raise ProfileError("%s: %s: expected a key path (a list of names), got %r" % (where, name, v))


def _instance(ctx, slot, where):
    inst = ctx.get("bindings", {}).get(slot)
    if inst is None:
        raise ProfileError("%s: slot %r is not bound to a sensor instance" % (where, slot))
    return inst


def _sensor(ctx, slot, where):
    inst = _instance(ctx, slot, where)
    s = (ctx["robot"].get("sensors") or {}).get(inst)
    if not isinstance(s, dict):
        raise ProfileError("%s: sensors.%s: missing -- slot %s is bound to it (%s)"
                           % (rc._robot_file(ctx["robot"]), inst, slot, where))
    return inst, s


def _field(ctx, inst, s, key, where, why=""):
    """sensors.<inst>.<key> of the bound sensor's entry; missing: a ProfileError naming the field."""
    if key not in s:
        raise ProfileError("%s: sensors.%s.%s: missing (%s needs it%s)"
                           % (rc._robot_file(ctx["robot"]), inst, key, where, why))
    return s[key]


def _site(ctx, name, where):
    """The site of a site-reading derivation; the mapping flow has none (assemble_configs sets it to None)."""
    if ctx.get("site") is None:
        raise ProfileError("%s: %s needs a site; the mapping flow has none" % (where, name))
    return ctx["site"]


def _map_pcd(ctx, p, where):
    return [(_path(p["key"], where, "key"), rc.site_map(_site(ctx, "map_pcd", where), "pcd", where), "the site's map.pcd", True)]


def _lidar_initial_pose(ctx, p, where):
    site = _site(ctx, "lidar_initial_pose", where)
    inst, s = _sensor(ctx, p["slot"], where)
    mount = rc._pose(_field(ctx, inst, s, "mount", where))
    lidar_in_map = compose(rc._site_pose(site), mount)      # hdl's initial pose is the lidar's pose
    q = quat(lidar_in_map[1])
    return [(_path(p["key"], where, "key"), {
        "position": dict(zip("xyz", (rc._r(c) for c in lidar_in_map[0]))),
        "orientation": dict(zip("xyzw", (rc._r(c) for c in q))),
    }, "the site's start_pose (and sensors.%s.mount)" % inst, True)]


def _lidar_to_base(ctx, p, where):
    inst, s = _sensor(ctx, p["slot"], where)
    l2b = inverse(rc._pose(_field(ctx, inst, s, "mount", where)))
    return [(_path(p["key"], where, "key"), dict(
        zip(("x", "y", "z", "roll", "pitch", "yaw"), (rc._r(c) for c in l2b[0] + l2b[1]))),
        "sensors.%s.mount" % inst, True)]


def _imu_accel_unit(ctx, p, where):
    inst, s = _sensor(ctx, p["slot"], where)
    key = "imu_accel_unit" if "imu_accel_unit" in s else "accel_unit"   # the lidar's built-in IMU, or a separate one
    unit = _field(ctx, inst, s, key, where, "; only sensors.imu and sensors.lidar have an accel unit")
    field = "sensors.%s.%s" % (inst, key)
    if unit not in rc.IMU_ACCEL_UNITS:
        raise ProfileError("%s: %s: expected one of %s, got %r"
                           % (rc._robot_file(ctx["robot"]), field, list(rc.IMU_ACCEL_UNITS), unit))
    return [(_path(p["key"], where, "key"), unit, field, True)]


def _point_format(ctx, p, where):
    d = ctx.get("drivers", {}).get(_instance(ctx, p["slot"], where))
    if d is None or "point_format" not in d:
        return []
    return [(_path(p["key"], where, "key"), d["point_format"],
             "the lidar driver's point_format (%s)" % d["name"], True)]


def _super_lio_point_format(ctx, p, where):
    """super_lio's lio.dora.point_format: MID360 is the node's default, so it is left out (_DELETE)."""
    d = ctx.get("drivers", {}).get(ctx.get("bindings", {}).get("lidar3d"))
    if d is None or "point_format" not in d:
        return []
    value = rc._DELETE if d["point_format"] == "MID360" else d["point_format"]
    return [(_path(p["key"], where, "key"), value, "the lidar driver's point_format (%s)" % d["name"], True)]


def _lio_imu_extrinsics(ctx, p, where):
    li_name, lidar = _sensor(ctx, p["lidar_slot"], where)
    im_name, imu_s = _sensor(ctx, p["imu_slot"], where)
    mount = rc._pose(_field(ctx, li_name, lidar, "mount", where))
    if im_name == li_name:        # the lidar's built-in IMU
        imu = rc._pose(_field(ctx, li_name, lidar, "imu_in_lidar", where,
                              "; the imu slot is this lidar's built-in IMU, whose pose only sensors.lidar gives"))
        imu_field = "sensors.%s.imu_in_lidar" % li_name
    else:                         # a separate IMU (pose in base_footprint) seen from the lidar
        imu = compose(inverse(mount), rc._pose(_field(ctx, im_name, imu_s, "mount", where)))
        imu_field = "sensors.%s.mount / sensors.%s.mount" % (li_name, im_name)
    li = inverse(imu)                 # the lidar in the IMU frame: maps lidar points into the IMU frame
    R = rot(li[1])
    col_major = [R[i][j] for j in range(3) for i in range(3)]   # Eigen M3(ptr) reads column-major (param_loader.cpp)
    imu_in_base = compose(mount, imu)
    return [(_path(p["lidar_imu_key"], where, "lidar_imu_key"),
             [rc._r(c) for c in list(li[0]) + col_major], imu_field, True),
            # IMU pose in base_footprint; angles in degrees, R = Rz(yaw) Ry(pitch) Rx(roll), as param_loader.cpp:82-86
            (_path(p["odom_robo_key"], where, "odom_robo_key"),
             [rc._r(c) for c in list(imu_in_base[0]) + [math.degrees(a) for a in imu_in_base[1]]],
             "sensors.%s.mount / %s" % (li_name, imu_field.split(" / ")[-1]), True)]


def _owned(ctx, p, where):
    if not isinstance(p["field"], str) or not p["field"]:
        raise ProfileError("%s: field: expected the source field text, got %r" % (where, p["field"]))
    return [(_path(p["key"], where, "key"), rc._ELSEWHERE, p["field"], True)]


def _grid_yaml(ctx, p, where):
    # the site's own grid_yaml, else the one a pinned map bundle provides (bundles.resolve_site; ctx["grid_yaml"])
    return [(_path(p["key"], where, "key"), rc.site_map(_site(ctx, "grid_yaml", where), "grid_yaml", where, ctx.get("grid_yaml")),
             "the site's map.grid_yaml", True)]


def _footprint(ctx, p, where):
    return [(_path(p["key"], where, "key"), copy.deepcopy(ctx["robot"]["base"]["footprint"]), "base.footprint", True)]


def _remove(ctx, p, where):
    if not isinstance(p["field"], str) or not p["field"]:
        raise ProfileError("%s: field: expected the source field text, got %r" % (where, p["field"]))
    return [(_path(p["key"], where, "key"), rc._DELETE, p["field"], True)]


def _footprint_stop_zone(ctx, p, where):
    fp = ctx["robot"]["base"]["footprint"]
    return [(_path(p["key"], where, "key"), rc._grow(fp, ctx["robot"]["base"]["stop_zone_margin"]),
             "base.footprint / base.stop_zone_margin", True)]


def _footprint_plan_zone(ctx, p, where):
    b = ctx["robot"]["base"]
    return [(_path(p["key"], where, "key"), rc._grow(b["footprint"], b["stop_zone_margin"] + b["plan_clearance"]),
             "base.footprint / base.stop_zone_margin / base.plan_clearance", True)]


def _footprint_self_filter(ctx, p, where):
    """The footprint grown by obstacles.self_filter_margin: the polygon whose scan points are the robot's own body (one
    source, render_configs._self_filter, for every file that carries it). Nothing when the profile has no
    self_filter_margin, so the key is neither written nor owned."""
    poly = rc._self_filter(ctx["robot"])
    if poly is None:
        return []
    return [(_path(p["key"], where, "key"), poly, "base.footprint / obstacles.self_filter_margin", True)]


def _min_turning_radius(ctx, p, where):
    return [(_path(p["key"], where, "key"), ctx["robot"]["kinematics"]["min_turning_radius"],
             "kinematics.wheelbase / kinematics.max_steering_angle", True)]


def _allow_reverse(ctx, p, where):
    return [(_path(p["key"], where, "key"), ctx["robot"]["kinematics"]["max_reverse"] > 0,
             "kinematics.max_reverse", True)]


def _ackermann_rpp(ctx, p, where):
    k = ctx["robot"]["kinematics"]
    if k["type"] != "ackermann":
        return []
    return [(("allow_reversing",), True, "kinematics.type", True),
            (("max_reverse_vel",), k["max_reverse"], "kinematics.max_reverse", True),
            (("max_curvature",), 1.0 / k["min_turning_radius"],
             "kinematics.wheelbase / kinematics.max_steering_angle", True),
            (("use_rotate_to_heading",), False, "kinematics.type", True),
            (("final_heading_in_place",), False, "kinematics.type", True)]


def _kinematics(ctx, p, where):
    src = p[FROM]
    if not isinstance(src, str) or not src:
        raise ProfileError("%s: from: expected a kinematics field (e.g. max_linear, rotate_to_heading.min_angle), got %r"
                           % (where, src))
    v = ctx["robot"]["kinematics"]
    for seg in src.split("."):
        if not isinstance(v, dict) or seg not in v:
            raise ProfileError("%s: from: kinematics has no field %s" % (where, src))
        v = v[seg]
    return [(_path(p["key"], where, "key"), v, "kinematics." + src.split(".")[0], True)]


def _reverse_cap(ctx, p, where):
    k = ctx["robot"]["kinematics"]
    if k["type"] != "ackermann" and not k["max_reverse"] > 0:     # Ackermann: always; differential (W6): when it may reverse
        return []
    return [(_path(p["key"], where, "key"), -k["max_reverse"] + 0.0, "kinematics.max_reverse", True)]


def _mapping_save(ctx, p, where):
    out = [((key,), value, "the mapping flow", False) for key, value in rc.MAPPING_LIO_MAP]
    out.append((_path(p["dir_key"], where, "dir_key"), ctx["map_dir"], "the mapping flow (--map-dir)", False))
    return out


def _sensor_mount(ctx, p, where):
    inst, s = _sensor(ctx, p["slot"], where)
    m = _field(ctx, inst, s, "mount", where)
    return [(_path(p["key"], where, "key"), {"xyz": list(m["xyz"]), "rpy": list(m["rpy"])},
             "sensors.%s.mount" % inst, True)]


def _sensor_params(ctx, p, where):
    inst, s = _sensor(ctx, p["slot"], where)
    return [(_path(p["key"], where, "key"), copy.deepcopy(s.get("params") or {}), "sensors.%s.params" % inst, True)]


def _port_wired(ctx, p, where):
    """Whether the role port has a producer in the flow being rendered (ctx["ports"]): the module's switch for an
    optional input, e.g. use_odom for chassis.odom."""
    port = p["port"]      # evaluated against the ports of the flow being rendered (ctx["ports"])
    if not isinstance(port, str) or not port:
        raise ProfileError("%s: port: expected a role port name, got %r" % (where, port))
    return [(_path(p["key"], where, "key"), port in ctx.get("ports", ()), "whether %s is wired in the %s flow"
             % (port, ctx.get("flow")), True)]


def _entry(fn, *params):
    return (fn, frozenset(params))


DERIVES = {
    "map_pcd": _entry(_map_pcd, "key"),
    "lidar_initial_pose": _entry(_lidar_initial_pose, "key", "slot"),
    "lidar_to_base": _entry(_lidar_to_base, "key", "slot"),
    "imu_accel_unit": _entry(_imu_accel_unit, "key", "slot"),
    "point_format": _entry(_point_format, "key", "slot"),
    "super_lio_point_format": _entry(_super_lio_point_format, "key"),
    "lio_imu_extrinsics": _entry(_lio_imu_extrinsics, "lidar_imu_key", "odom_robo_key", "lidar_slot", "imu_slot"),
    "owned": _entry(_owned, "key", "field"),
    "grid_yaml": _entry(_grid_yaml, "key"),
    "footprint": _entry(_footprint, "key"),
    "remove": _entry(_remove, "key", "field"),
    "footprint_stop_zone": _entry(_footprint_stop_zone, "key"),
    "footprint_plan_zone": _entry(_footprint_plan_zone, "key"),
    "footprint_self_filter": _entry(_footprint_self_filter, "key"),
    "min_turning_radius": _entry(_min_turning_radius, "key"),
    "allow_reverse": _entry(_allow_reverse, "key"),
    "ackermann_rpp": _entry(_ackermann_rpp),
    "kinematics": _entry(_kinematics, "key", FROM),
    "reverse_cap": _entry(_reverse_cap, "key"),
    "mapping_save": _entry(_mapping_save, "dir_key"),
    "sensor_mount": _entry(_sensor_mount, "slot", "key"),
    "sensor_params": _entry(_sensor_params, "slot", "key"),
    "port_wired": _entry(_port_wired, "port", "key"),
}

# whole generated files (config.<key>.build): name -> function(robot, site)
BUILDS = {"cloud_to_scan": rc._render_cloud_to_scan}


def check_entry(entry, where):
    """(name, params) of a derive entry; errors name the derivation and what is allowed. `where` = "<file>: <field>"."""
    if isinstance(entry, str):
        name, params = entry, {}
    else:
        (name, params), = entry.items()
    if name not in DERIVES:
        raise ProfileError("%s: unknown derivation %s (known: %s)" % (where, name, ", ".join(DERIVES)))
    allowed = DERIVES[name][1]
    for k in params:
        if k not in allowed:
            raise ProfileError("%s: unknown parameter %s for %s (allowed: %s)"
                               % (where, k, name, ", ".join(sorted(allowed)) or "none"))
    return name, params


def run_derive(entry, ctx, where):
    """[(path tuple, value, source field, owned)] of one derive entry (a name or {name: {params}})."""
    name, params = check_entry(entry, where)
    missing = sorted(DERIVES[name][1] - set(params))
    if missing:
        raise ProfileError("%s: derivation %s: missing parameter %s" % (where, name, ", ".join(missing)))
    return DERIVES[name][0](ctx, params, where)
