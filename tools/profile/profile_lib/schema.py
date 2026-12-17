"""Declarative validation of robot / site / driver profiles.

A spec node is either a dict (nested mapping of field -> node) or a Field.
Errors read "<file>: <dotted.field.path>: <reason>".
"""
import math
import os
import re

import yaml


class ProfileError(Exception):
    pass


class _Fail(Exception):
    """Raised by checkers; the caller adds file + path."""

    def __init__(self, reason, sub=None):
        super().__init__(reason)
        self.reason, self.sub = reason, sub


_MISSING = object()


class Field:
    def __init__(self, check, required=False, default=_MISSING):
        self.check, self.required, self.default = check, required, default


def _num(v):
    if isinstance(v, bool) or not isinstance(v, (int, float)):
        raise _Fail("expected a number, got %r" % (v,))
    if not math.isfinite(v):
        raise _Fail("expected a finite number, got %r" % (v,))
    return float(v)


def string(v):
    if not isinstance(v, str) or not v:
        raise _Fail("expected a non-empty string, got %r" % (v,))
    return v


def boolean(v):
    if not isinstance(v, bool):
        raise _Fail("expected true/false, got %r" % (v,))
    return v


def mapping(v):
    if not isinstance(v, dict):
        raise _Fail("expected a mapping, got %r" % (v,))
    return v


def num_list(n=None, min_len=0):
    def chk(v):
        if not isinstance(v, list):
            raise _Fail("expected a list of numbers, got %r" % (v,))
        if n is not None and len(v) != n:
            raise _Fail("expected %d numbers, got %d" % (n, len(v)))
        if len(v) < min_len:
            raise _Fail("expected at least %d numbers, got %d" % (min_len, len(v)))
        return [_num(x) for x in v]
    return chk


def color(v):
    if (not isinstance(v, list) or len(v) != 4
            or any(isinstance(x, bool) or not isinstance(x, int) or not 0 <= x <= 255 for x in v)):
        raise _Fail("expected [r, g, b, a] integers 0..255, got %r" % (v,))
    return list(v)


def points(v, min_len=3):
    if not isinstance(v, list):
        raise _Fail("expected a list of [x, y] points, got %r" % (v,))
    if len(v) < min_len:
        raise _Fail("need at least %d point%s, got %d" % (min_len, "" if min_len == 1 else "s", len(v)))
    out = []
    for i, p in enumerate(v):
        try:
            out.append(num_list(2)(p))
        except _Fail as e:
            raise _Fail(e.reason, "[%d]" % i)
    return out


def string_list(v):
    if not isinstance(v, list) or any(not isinstance(x, str) for x in v):
        raise _Fail("expected a list of strings, got %r" % (v,))
    return list(v)


def single_key_list(v):
    if (not isinstance(v, list) or any(not isinstance(x, dict) or len(x) != 1 for x in v)):
        raise _Fail("expected a list of single-key mappings like {ping: host}, got %r" % (v,))
    return list(v)


MODULE_KEY_RE = re.compile(r"[A-Za-z_][A-Za-z0-9_-]*")      # a module name (modules.py checks module: with this rule)


def replay_table(v):
    """site.replay (nav modules P4): {<module name>: <dataset file>}, the L1-loc dataset this site gives a localization
    module, used before the module's own replay.dataset. load_site makes each path absolute, like map:."""
    if v is None:                     # replay: with every entry commented out, like an empty map:
        return {}
    if not isinstance(v, dict):
        raise _Fail("expected a mapping of dataset files by module name, got %r" % (v,))
    for name, path in v.items():
        if not isinstance(name, str) or not MODULE_KEY_RE.fullmatch(name):
            raise _Fail("not a module name (a letter or _, then letters, digits, _ or -; a module description's "
                        "module:)", ".%s" % (name,))
        if not isinstance(path, str) or not path:
            raise _Fail("expected a dataset file (a path), got %r" % (path,), ".%s" % name)
    return dict(v)


def goal_list(v):
    if not isinstance(v, list):
        raise _Fail("expected a list of {id, x, y, yaw_deg}, got %r" % (v,))
    out, seen = [], set()
    for i, g in enumerate(v):
        sub = "[%d]" % i
        if not isinstance(g, dict):
            raise _Fail("expected a mapping {id, x, y, yaw_deg}, got %r" % (g,), sub)
        for key in g:
            if key not in ("id", "x", "y", "yaw_deg"):
                raise _Fail("unknown field", "%s.%s" % (sub, key))
        for key in ("id", "x", "y"):
            if key not in g:
                raise _Fail("missing required field", "%s.%s" % (sub, key))
        try:
            gid = string(g["id"])
        except _Fail as e:
            raise _Fail(e.reason, sub + ".id")
        if gid in seen:
            raise _Fail("duplicate id %r" % gid, sub + ".id")
        seen.add(gid)
        item = {"id": gid}
        for key, default in (("x", None), ("y", None), ("yaw_deg", 0.0)):
            try:
                item[key] = _num(g[key]) if key in g else default
            except _Fail as e:
                raise _Fail(e.reason, "%s.%s" % (sub, key))
        out.append(item)
    return out


def module_map(v):
    mapping(v)
    for k, m in v.items():
        if not isinstance(m, dict):
            raise _Fail("expected a mapping of overrides, got %r" % (m,), "." + str(k))
    return v


KINEMATICS_TYPES = ("differential", "ackermann")    # kinematics.type; a description's when: {kinematics: [...]} too
DRIVER_KINDS = ("chassis", "lidar", "imu")


def kinematics_type(v):
    string(v)
    if v not in KINEMATICS_TYPES:
        raise _Fail("kinematics type %r is not implemented (expected 'differential' or 'ackermann')" % v)
    return v


def _pose_spec():
    return {"xyz": Field(num_list(3), required=True), "rpy": Field(num_list(3), default=[0.0] * 3)}


def _pose(required, default_identity):
    return _PoseNode(required, default_identity)


class _PoseNode:
    def __init__(self, required, default_identity):
        self.required, self.default_identity = required, default_identity


class _OpenTable:
    """A table with named keys (validated by `named`) and any other key a resource type: a string value."""
    def __init__(self, named):
        self.named = named


class _Optional:
    """A section that may be left out: None when absent, else validated against `spec`."""
    def __init__(self, spec):
        self.spec = spec


def _port(v):
    if isinstance(v, bool) or not isinstance(v, int) or not 1 <= v <= 65535:
        raise _Fail("expected a UDP port number 1..65535, got %r" % (v,))
    return v


# the roles a profile's pipeline: chooses a module for (nav modules P1b; assemble.default_pipeline gives the rest)
PIPELINE_ROLES = ("localization", "mapper", "obstacle", "path_source", "tracker")
MAP_TYPE_RE = re.compile(r"[a-z][a-z0-9_.-]*")      # a site resource type (map.<type>): becomes @MAP_<TYPE>@
RESERVED_MAP_TYPES = ("out", "origin")   # their @MAP_<TYPE>@ is the flow placeholder @MAP_OUT@ / @MAP_ORIGIN@


def reserved_map_type(t):
    """True when the resource type's placeholder (the type upper-cased, `.` and `-` made `_`) is a flow placeholder."""
    return t.upper().replace(".", "_").replace("-", "_") in [r.upper() for r in RESERVED_MAP_TYPES]


SENSOR_NAME_RE = re.compile(r"[A-Za-z_][A-Za-z0-9_-]*")   # an instance name becomes a node id (@SELF@) and a file name


def pipeline_map(v):
    """pipeline: {<role>: <module>, bindings: {<module>.<slot>: <sensor>}} -- the shape; the modules, slots and
    sensors are checked when a flow is assembled (assemble.py), in every flow."""
    if not isinstance(v, dict):
        raise _Fail("expected a mapping {<role>: <module>, bindings: {...}}, got %r" % (v,))
    for k, x in v.items():
        if k == "bindings":
            if not isinstance(x, dict):
                raise _Fail("expected a mapping {<module>.<slot>: <sensor>}, got %r" % (x,), ".bindings")
            for bk, bv in x.items():
                parts = bk.split(".") if isinstance(bk, str) else []
                if len(parts) != 2 or not all(parts):
                    raise _Fail("expected a key <module>.<slot> (e.g. lio3d_hdl.lidar3d)", ".bindings.%s" % (bk,))
                if not isinstance(bv, str) or not bv:
                    raise _Fail("expected a sensor name (a key of sensors), got %r" % (bv,), ".bindings.%s" % bk)
        elif k in PIPELINE_ROLES:
            if not isinstance(x, str) or not x:
                raise _Fail("expected a module name, got %r" % (x,), ".%s" % k)
        else:
            raise _Fail("not a role a pipeline chooses (%s; the spine is fixed by the core, the sensors and the "
                        "chassis come from sensors.* and chassis.driver), nor bindings" % ", ".join(PIPELINE_ROLES),
                        ".%s" % (k,))
    return v


# robot.dora (robot_profile 1.5): Dora's delivery settings for this robot, P4B's fixes A and B (user decisions
# 2026-12-06; tests/runtime_v2/graph_p4b.py). Left out: Dora's defaults, as before the block existed.
DORA_POOL_MIB = (8, 256)       # shared_memory_pool_size per node: Dora's default 8 MiB up to 256 MiB
DORA_QUEUE = (2, 16)           # zenoh's real-time tx queue (batches per link): its default 2 up to its maximum 16
_MIB_RE = re.compile(r"([1-9][0-9]*)MiB")


def _pool_table(v):
    """dora.shared_memory_pool_size: {<node id>: "<N>MiB"} -> {<node id>: bytes}. Which node ids the flow has is checked
    when it is assembled (assemble.apply_pools)."""
    if not isinstance(v, dict):
        raise _Fail("expected a mapping of sizes by node id, like {rslidar: 64MiB}, got %r" % (v,))
    out = {}
    for name, size in v.items():
        if not isinstance(name, str) or not SENSOR_NAME_RE.fullmatch(name):
            raise _Fail("not a node id (a letter or _, then letters, digits, _ or -)", ".%s" % (name,))
        m = _MIB_RE.fullmatch(size) if isinstance(size, str) else None
        if m is None:
            raise _Fail("expected a size like 64MiB (whole MiB, %d to %d), got %r" % (DORA_POOL_MIB + (size,)),
                        ".%s" % name)
        mib = int(m.group(1))
        if not DORA_POOL_MIB[0] <= mib <= DORA_POOL_MIB[1]:
            raise _Fail("expected %d to %d MiB, got %r" % (DORA_POOL_MIB + (size,)), ".%s" % name)
        out[name] = mib * 1024 * 1024
    return out


def _real_time_queue(v):
    if isinstance(v, bool) or not isinstance(v, int) or not DORA_QUEUE[0] <= v <= DORA_QUEUE[1]:
        # checked here: an overlay leaf skips zenoh's own queue-size validation, so 17 would be taken
        raise _Fail("expected a whole number of batches, %d to %d, got %r" % (DORA_QUEUE + (v,)))
    return v


class _SensorsTable:
    """sensors: the robot's sensor instances by name (nav modules P1b, decision 2). The keys lidar and imu keep
    today's entries (their fields below; None when left out), every other key is a generic {driver, mount, params}.
    Normalized: lidar, imu first, then the other keys in the profile's order."""
    def __init__(self, named, generic):
        self.named, self.generic = named, generic


def _nonneg(v):
    v = _num(v)
    if v < 0:
        raise _Fail("expected a number >= 0, got %g" % v)
    return v


def _positive(v):
    v = _num(v)
    if v <= 0:
        raise _Fail("expected a number > 0, got %g" % v)
    return v


def _probability(v):
    v = _num(v)
    if not 0 <= v < 1:
        raise _Fail("expected a probability 0 <= p < 1, got %g" % v)
    return v


def _point_list(v):
    return points(v, min_len=1)


def _seed(v):
    if isinstance(v, bool) or not isinstance(v, int) or not 0 <= v < 2 ** 32:
        raise _Fail("expected an integer 0 .. 2^32-1, got %r" % (v,))
    return v


def _positive_int(v):
    if isinstance(v, bool) or not isinstance(v, int) or v < 1:
        raise _Fail("expected an integer >= 1, got %r" % (v,))
    return v


COLLISION_ACTIONS = ("stop", "slowdown", "approach")


def _nonneg_vec3(v):
    vals = num_list(3)(v)
    for i, x in enumerate(vals):
        if x < 0:
            raise _Fail("expected a number >= 0, got %g" % x, "[%d]" % i)
    return vals


def _nonpos_vec3(v):
    vals = num_list(3)(v)
    for i, x in enumerate(vals):
        if x > 0:
            raise _Fail("expected a number <= 0, got %g" % x, "[%d]" % i)
    return vals


def _collision_zones(v):
    if not isinstance(v, list):
        raise _Fail("expected a list of collision zone mappings, got %r" % (v,))
    out, seen = [], set()
    allowed_base = {"name", "action", "margin_m", "radius", "min_points"}
    allowed_by_action = {
        "stop": allowed_base,
        "slowdown": allowed_base | {"slowdown_ratio"},
        "approach": allowed_base | {"time_before_collision_s", "simulation_time_step_s"},
    }
    for i, z in enumerate(v):
        sub = "[%d]" % i
        if not isinstance(z, dict):
            raise _Fail("expected a mapping, got %r" % (z,), sub)
        if "name" not in z:
            raise _Fail("missing required field", sub + ".name")
        try:
            name = string(z["name"])
        except _Fail as e:
            raise _Fail(e.reason, sub + ".name")
        if name in seen:
            raise _Fail("duplicate zone name %r" % name, sub + ".name")
        seen.add(name)
        if "action" not in z:
            raise _Fail("missing required field", sub + ".action")
        try:
            action = _one_of(z["action"], COLLISION_ACTIONS)
        except _Fail as e:
            raise _Fail(e.reason, sub + ".action")
        for k in z:
            if k not in allowed_by_action[action]:
                raise _Fail("unknown field for action %r" % action, "%s.%s" % (sub, k))
        has_margin, has_radius = "margin_m" in z, "radius" in z
        if has_margin and has_radius:
            raise _Fail("specify either margin_m or radius, not both", sub)
        if action in ("stop", "slowdown") and not (has_margin or has_radius):
            raise _Fail("expected margin_m (polygon) or radius (circle)", sub)
        item = {"name": name, "action": action}
        if has_margin:
            try:
                item["margin_m"] = _nonneg(z["margin_m"])
            except _Fail as e:
                raise _Fail(e.reason, sub + ".margin_m")
        if has_radius:
            try:
                item["radius"] = _positive(z["radius"])
            except _Fail as e:
                raise _Fail(e.reason, sub + ".radius")
        try:
            item["min_points"] = _positive_int(z["min_points"]) if "min_points" in z else 4
        except _Fail as e:
            raise _Fail(e.reason, sub + ".min_points")
        if action == "slowdown":
            try:
                ratio = _num(z["slowdown_ratio"]) if "slowdown_ratio" in z else 0.5
            except _Fail as e:
                raise _Fail(e.reason, sub + ".slowdown_ratio")
            if not 0.0 < ratio < 1.0:
                raise _Fail("expected 0 < slowdown_ratio < 1, got %g" % ratio, sub + ".slowdown_ratio")
            item["slowdown_ratio"] = ratio
        elif action == "approach":
            for fld, default in (("time_before_collision_s", 1.0), ("simulation_time_step_s", 0.1)):
                try:
                    val = _positive(z[fld]) if fld in z else default
                except _Fail as e:
                    raise _Fail(e.reason, "%s.%s" % (sub, fld))
                if val < 1e-3:
                    raise _Fail("expected >= 0.001, got %g" % val, "%s.%s" % (sub, fld))
                item[fld] = val
            if math.ceil(item["time_before_collision_s"] / item["simulation_time_step_s"]) > 1000:
                raise _Fail("approach simulation steps (time_before_collision_s / simulation_time_step_s) must be <= 1000", sub)
        out.append(item)
    return out


def _sim2d_boxes(v):
    if not isinstance(v, list):
        raise _Fail("expected a list of dynamic box mappings, got %r" % (v,))
    allowed = {"x", "y", "w", "h", "yaw_deg", "t_on", "t_off", "trigger_dist"}
    out = []
    for i, b in enumerate(v):
        sub = "[%d]" % i
        if not isinstance(b, dict):
            raise _Fail("expected a mapping, got %r" % (b,), sub)
        for k in b:
            if k not in allowed:
                raise _Fail("unknown field", "%s.%s" % (sub, k))
        for k in ("x", "y", "w", "h"):
            if k not in b:
                raise _Fail("missing required field", "%s.%s" % (sub, k))
        item = {}
        for k in ("x", "y"):
            try:
                item[k] = _num(b[k])
            except _Fail as e:
                raise _Fail(e.reason, "%s.%s" % (sub, k))
        for k in ("w", "h"):
            try:
                item[k] = _positive(b[k])
            except _Fail as e:
                raise _Fail(e.reason, "%s.%s" % (sub, k))
        if "yaw_deg" in b:
            try:
                item["yaw_deg"] = _num(b["yaw_deg"])
            except _Fail as e:
                raise _Fail(e.reason, sub + ".yaw_deg")
        t_on = 0.0
        if "t_on" in b:
            try:
                t_on = _nonneg(b["t_on"])
            except _Fail as e:
                raise _Fail(e.reason, sub + ".t_on")
            item["t_on"] = t_on
        if "t_off" in b:
            try:
                t_off = _num(b["t_off"])
            except _Fail as e:
                raise _Fail(e.reason, sub + ".t_off")
            if t_off <= t_on:
                raise _Fail("expected t_off > t_on (%g), got %g" % (t_on, t_off), sub + ".t_off")
            item["t_off"] = t_off
        if "trigger_dist" in b:
            try:
                item["trigger_dist"] = _nonneg(b["trigger_dist"])
            except _Fail as e:
                raise _Fail(e.reason, sub + ".trigger_dist")
        out.append(item)
    return out


ROBOT_SPEC = {
    "robot": Field(string, required=True),
    "robot_id": Field(string, required=True),
    "apps_dir": Field(string, default=None),        # derived: robot_id
    "dataflow_name": Field(string, default=None),   # derived: <robot_id>-nav
    "base": {
        "footprint": Field(points, required=True),
        "base_link": _pose(False, True),
        # m: the controller's stop zone is the footprint grown by stop_zone_margin; the Ackermann planner keeps it clear
        # by plan_clearance more (render_configs; defaults as before the fields existed)
        "stop_zone_margin": Field(_num, default=0.10),
        "plan_clearance": Field(_num, default=0.05),
    },
    "kinematics": {
        "type": Field(kinematics_type, required=True),
        "max_linear": Field(_num, required=True),
        # required for a differential robot; an Ackermann robot may leave it out (derived: max_linear / min_turning_radius)
        "max_angular": Field(_num, default=None),
        # Ackermann only (a differential robot giving one is an error); min_turning_radius is derived at load
        "wheelbase": Field(_num, default=None),
        "max_steering_angle": Field(_num, default=None),     # rad, 0 < a < pi/2
        "max_reverse": Field(_num, default=None),            # m/s, 0 <= v <= max_linear; default 0 (no reversing)
        "min_linear": Field(_num, default=0.0),
        "rotate_to_heading": {
            "min_angle": Field(_num, default=0.785),
            "angular_vel": Field(_num, default=None),  # derived: max_angular
        },
        "final_heading": {
            "min_angular_vel": Field(_num, default=0.15),
            "gain": Field(_num, default=1.5),
        },
    },
    "chassis": {
        "driver": Field(string, required=True),
        "node_id": Field(string, required=True),
        "params": Field(mapping, default={}),
    },
    "sensors": _SensorsTable({
        # the 3D lidar of today's profiles (an old-format lidar driver, or a new-format description)
        "lidar": _Optional({
            "driver": Field(string, required=True),
            "mount": _pose(True, False),
            "imu_in_lidar": _pose(False, True),
            "imu_accel_unit": Field(string, default="g"),
            "network": Field(mapping, default={}),
        }),
        # a separate IMU (not the lidar's built-in one); then sensors.lidar.imu_in_lidar must not be given
        "imu": _Optional({
            "driver": Field(string, required=True),
            "mount": _pose(True, False),                # in base_footprint
            "accel_unit": Field(string, default="g"),
            "params": Field(mapping, default={}),       # merged into the IMU driver's config (like chassis.params)
        }),
    }, {
        # any other instance: a new-format description (robots/_drivers/<driver>.yaml with module:), which reads its
        # own fields as self.mount / self.params.<p> (docs/NAV_MODULES.md)
        "driver": Field(string, required=True),
        "mount": _pose(True, False),                    # in base_footprint
        "params": Field(mapping, default={}),
    }),
    # a module per role (roles left out: assemble.default_pipeline) and slot bindings; {} = today's dataflow
    "pipeline": Field(pipeline_map, default={}),
    "obstacles": {
        "z_band": Field(num_list(2), default=[0.10, 0.60]),
        "range": Field(num_list(2), default=[0.15, 8.0]),
        # rad, in base_footprint (x forward, CCW): the sector cloud_to_scan keeps; left out = +-pi (and not written)
        "angle_min": Field(_num, default=_MISSING),
        "angle_max": Field(_num, default=_MISSING),
        # m, >= 0 and < base.stop_zone_margin: cloud_to_scan (and sim2d's scan, and the controller as a second line)
        # drops points inside the footprint grown by this -- the robot's own body seen by its lidar (the Hunter SE's
        # rear edge, 2026-11-29). Left out = no self-filter (and nothing written)
        "self_filter_margin": Field(_num, default=_MISSING),
    },
    "modules": Field(module_map, default={}),
    "bringup": {
        "wait_for": Field(single_key_list, default=None),   # None: derived (render_dataflow.bringup_waits)
        "conflicting_user_units": Field(string_list, default=[]),
    },
    "studio": {
        "model": Field(mapping, default=_MISSING),
    },
    # the navigation interface's remote transport (docs/NAV_API.md "远程传输"): with nav_api.zenoh the nav dataflow
    # gets the nav_api_zenoh gateway node; without it nothing changes
    "nav_api": {
        # nav_command's UDP ports on 127.0.0.1 (docs/NAV_API.md): operator (every command; Studio's bridge forwards
        # here, cmd.forward of bridge.json) and app (applications, the Zenoh gateway). Rendered into the dataflow
        # (NAV_COMMAND_PORT / NAV_API_PORT) and bridge.json from this one value; the defaults are not written.
        "operator_port": Field(_port, default=9998),
        "app_port": Field(_port, default=9999),
        "zenoh": _Optional({
            "listen": Field(string_list, required=True),   # Zenoh endpoints, e.g. [tcp/0.0.0.0:7460]
            "token_file": Field(string, default="~/.config/dora-nav/nav_api_token"),
            "max_goal_per_s": Field(_num, default=2.0),     # goal + initialpose rate limit (token bucket, burst 2)
        }),
    },
    # Dora's delivery settings (robot_profile 1.5, docs/ROBOT_PROFILE.md "dora"); left out: Dora's defaults
    "dora": _Optional({
        # A: {<node id>: <N>MiB}, the node's `shared_memory_pool_size` in every flow that has the node
        "shared_memory_pool_size": Field(_pool_table, default={}),
        # B: zenoh's real-time tx queue; renders gen/zenoh-overlay.json5 for the Dora daemon (bringup.env ZENOH_OVERLAY)
        "zenoh_real_time_queue": Field(_real_time_queue, default=None),
    }),
    # Spine-level safety pipeline (robot_profile 1.6, docs/ROBOT_PROFILE.md "safety"); left out: disabled
    "safety": _Optional({
        "collision_monitor": _Optional({
            "enabled": Field(boolean, default=False),
            "scan_timeout_s": Field(_nonneg, default=1.0),
            "zones": Field(_collision_zones, default=[]),
        }),
        "velocity_smoother": _Optional({
            "enabled": Field(boolean, default=False),
            "scale_velocities": Field(boolean, default=False),
            "default_dt_s": Field(_positive, default=_MISSING),
            "max_dt_s": Field(_positive, default=_MISSING),
            "max_accel": Field(_nonneg_vec3, default=[1.0, 0.0, 2.0]),
            "max_decel": Field(_nonpos_vec3, default=[-1.0, 0.0, -2.0]),
            "deadband_velocity": Field(_nonneg_vec3, default=[0.0, 0.0, 0.0]),
        }),
    }),
}

SIM2D_TUNING = "sim2d"      # modules.sim2d: the simulator's realism (SIM2D_SPEC), read by render_configs._render_sim2d

# modules.sim2d (optional): realism of the 2D simulator used by L2 (sim2d_dora, SimConfig in sim2d.h). Both groups
# absent = the ideal sim (exact pose, instant actuators), as every robot had before; only the keys given are written
# into gen/sim2d.json. Not a tuning of anything on the robot: it only makes the simulated base and localization
# behave more like a measured one (the Hunter's calibrated values: tools/conformance/scenarios/hunter_uturn.yaml).
SIM2D_SPEC = {
    "actuator": _Optional({
        "latency_s": Field(_nonneg, default=_MISSING),        # command -> base
        "start_delay_s": Field(_nonneg, default=_MISSING),    # from rest (and after a reversal) until it moves
        "accel": Field(_nonneg, default=_MISSING),            # m/s^2 speeding up, 0 = instant
        "decel": Field(_nonneg, default=_MISSING),            # m/s^2 slowing down, 0 = instant
        "steer_rate": Field(_nonneg, default=_MISSING),       # rad/s (Ackermann), 0 = instant
        "steer_zero_at_stop": Field(boolean, default=_MISSING),
        "v_gain": Field(_positive, default=_MISSING),         # achieved / commanded speed
    }),
    "pose_error": _Optional({
        "white_xy": Field(_nonneg, default=_MISSING),         # m, sigma per published pose
        "white_yaw": Field(_nonneg, default=_MISSING),        # rad
        "drift_xy": Field(_nonneg, default=_MISSING),         # m, stationary sigma of the AR(1) drift
        "drift_yaw": Field(_nonneg, default=_MISSING),        # rad
        "tau_s": Field(_positive, default=_MISSING),          # s, the drift's time constant (while moving)
        "seed": Field(_seed, default=_MISSING),
    }),
    # the robot's own body in the scan (base_footprint [x, y]; the Hunter's rear edge: hunter_uturn.yaml), each point
    # left out of a scan with probability dropout; the scan's self-filter (obstacles.self_filter_margin) drops them
    "self_points": _Optional({
        "points": Field(_point_list, required=True),
        "dropout": Field(_probability, default=_MISSING),
    }),
    # nav modules P2: the simulated 2D lidar and wheel odometry of a localization module that runs in the sim (its
    # description's sim: {slots: [lidar2d], odom: true}); the mount comes from the profile's lidar2d sensor
    "scan_sensor": _Optional({
        "n": Field(_positive_int, default=_MISSING),
        "range_min": Field(_nonneg, default=_MISSING),
        "range_max": Field(_positive, default=_MISSING),
        "noise_sigma": Field(_nonneg, default=_MISSING),     # m, Gaussian range noise
        "dropout": Field(_probability, default=_MISSING),    # P3 (robot_profile 1.3): a hit reads no return
        "period_ticks": Field(_positive_int, default=_MISSING),   # one scan every N ticks of 50 ms
    }),
    "odom": _Optional({
        "w_gain": Field(_positive, default=_MISSING),         # reported / true turning rate (a tracked base > 1)
        "sigma_v": Field(_nonneg, default=_MISSING),         # m/s
        "sigma_w": Field(_nonneg, default=_MISSING),         # rad/s
        "seed": Field(_seed, default=_MISSING),
    }),
    # Dynamic obstacle boxes (robot_profile 1.6; sim2d.h): [{x, y, w, h, yaw_deg?, t_on?, t_off?, trigger_dist?}]
    "boxes": Field(_sim2d_boxes, default=_MISSING),
}


def validate_sim2d(value, fail):
    """modules.sim2d (SIM2D_SPEC) -> {group: {given keys}} without the absent groups; fail(field, reason) as _load's,
    the field relative to modules.sim2d."""
    if not isinstance(value, dict):
        fail("", "expected a mapping, got %r" % (value,))
    if isinstance(value.get("scan_sensor"), dict) and "mount" in value["scan_sensor"]:
        fail("scan_sensor.mount", "is derived from the profile; set the lidar2d sensor's mount (sensors.<name>.mount) "
                                  "instead")
    out = _validate(SIM2D_SPEC, value, "", fail)
    return {k: v for k, v in out.items() if v is not None}


# modules.<name> entries that tune no module: name -> its validator (value, fail) -> the value load_robot keeps. The
# assembler skips them as tunings (assemble._check_tuning_names); load_robot validates them.
NOT_MODULE_TUNINGS = {SIM2D_TUNING: validate_sim2d}


# studio.model is validated by its own sub-spec, applied only when present
STUDIO_MODEL_SPEC = {
    "file": Field(string, required=True),
    "color": Field(color, default=[64, 64, 64, 255]),
    "pose": _pose(False, True),
}

SITE_SPEC = {
    "site": Field(string, required=True),
    # the site's resource table: pcd / grid_yaml (the legacy files) and any resource type a module description
    # declares (a versioned map bundle: <map dir>/current); each is needed only when a selected module requires it
    "map": _OpenTable({
        "pcd": Field(string),
        "grid_yaml": Field(string),
    }),
    "start_pose": {
        "x": Field(_num, required=True),
        "y": Field(_num, required=True),
        "yaw_deg": Field(_num, default=0.0),
    },
    "test_goals": Field(goal_list, default=[]),    # conformance sim goals: [{id, x, y, yaw_deg}] in the map frame
    "replay": Field(replay_table, default={}),     # L1-loc datasets by module name (nav modules P4; robot_profile 1.4)
}

DRIVER_SPEC = {
    "name": Field(string, required=True),
    "kind": Field(lambda v: _one_of(v, DRIVER_KINDS), required=True),
    "implemented": Field(boolean, required=True),
    "node": Field(mapping, required=True),
    # lidar drivers (required there, refused elsewhere): the point cloud wire format of their pointcloud output;
    # rendered into hdl's scan_matching.input_format and super_lio's lio.dora.point_format
    "point_format": Field(lambda v: _one_of(v, POINT_FORMATS), default=_MISSING),
    # chassis drivers (optional, refused elsewhere): the type of the odom output, the chassis.odom port
    # (docs/SENSOR_CONTRACT.md); odom.wheel/v2 adds header.stamp_mono. Left out: odom.wheel/v1
    "odom_type": Field(lambda v: _one_of(v, ODOM_TYPES), default=_MISSING),
}
ODOM_TYPES = ("odom.wheel/v1", "odom.wheel/v2")
# The one list of point cloud wire formats a lidar driver may declare (DORA_NAV conventions):
#   MID360  : Livox, 20-byte header + 24 B/point (x, y, z, intensity, u32 offset ns, tag, line)
#   XYZITRR : FLIO v1 (rslidar_sdk), 40-byte header + 24 B/point (x, y, z, intensity, f32 time s, u16 ring)
#   XYZI    : f64 stamp, u32 N, N x (x, y, z, intensity): no per-point time
# hdl reads all of them (config_manager.cpp getScanInputFormat); the consumers' accepted sets are checked against
# the C++ sources by tools/profile/tests/test_point_formats.py.
POINT_FORMATS = ("MID360", "XYZITRR", "XYZI")
# super_lio_dora (the odometry of every flow) deskews each scan with the per-point time, which XYZI does not carry:
# a lidar declaring XYZI is refused when the profile is checked / rendered (render_configs.check_point_format)
SUPER_LIO_POINT_FORMATS = ("MID360", "XYZITRR")                       # super_lio param_loader.cpp kPointFormats
# Driver files may carry further free-form sections validated by later tasks (open_ended).


def _one_of(v, allowed):
    if v not in allowed:
        raise _Fail("expected one of %s, got %r" % (list(allowed), v))
    return v


def _join(path, key):
    return key if not path else path + "." + key


def _validate(spec, value, path, fail, open_ended=False):
    """Validate mapping `value` against `spec`; returns a new normalized dict."""
    out = {}
    for key in value:
        if key not in spec and not open_ended:
            fail(_join(path, str(key)), "unknown field")
    for key, node in spec.items():
        p = _join(path, key)
        present = key in value
        if isinstance(node, dict):
            sub = value.get(key) if present else {}
            if present and not isinstance(sub, dict):
                fail(p, "expected a mapping, got %r" % (sub,))
            if sub is None:
                sub = {}
            out[key] = _validate(node, sub, p, fail)
        elif isinstance(node, _SensorsTable):
            sub = value.get(key) if present else None
            if sub is None:
                sub = {}
            if not isinstance(sub, dict):
                fail(p, "expected a mapping of sensors by name, got %r" % (sub,))
            out[key] = _validate(node.named, {k: x for k, x in sub.items() if k in node.named}, p, fail)
            for name, entry in sub.items():
                q = _join(p, str(name))
                if name in node.named:
                    continue
                if not isinstance(name, str) or not SENSOR_NAME_RE.fullmatch(name):
                    fail(q, "not a sensor name: letters, digits, _ and -, not starting with a digit or - (it becomes "
                            "a node id and a file name)")
                if not isinstance(entry, dict):
                    fail(q, "expected a mapping {driver, mount, params}, got %r" % (entry,))
                out[key][name] = _validate(node.generic, entry, q, fail)
        elif isinstance(node, _OpenTable):
            sub = value.get(key) if present else None
            if sub is None:
                sub = {}
            if not isinstance(sub, dict):
                fail(p, "expected a mapping of resources by type, got %r" % (sub,))
            out[key] = _validate(node.named, {k: x for k, x in sub.items() if k in node.named}, p, fail)
            for name, entry in sub.items():
                if name in node.named:
                    continue
                q = _join(p, str(name))
                if not isinstance(name, str) or not MAP_TYPE_RE.fullmatch(name):
                    fail(q, "not a resource type: lower-case letters, digits, _ . - (it becomes @MAP_<TYPE>@)")
                if not isinstance(entry, str) or not entry:
                    fail(q, "expected a path (a bundle's <map dir>/current), got %r" % (entry,))
                if reserved_map_type(name):
                    fail(q, "reserved: @MAP_%s@ is a flow placeholder (not a resource type; known flow placeholders: "
                            "%s)" % (name.upper().replace(".", "_").replace("-", "_"),
                                     ", ".join("@MAP_%s@" % r.upper() for r in RESERVED_MAP_TYPES)))
                out[key][name] = entry
        elif isinstance(node, _Optional):
            if not present or value[key] is None:
                out[key] = None
            elif not isinstance(value[key], dict):
                fail(p, "expected a mapping, got %r" % (value[key],))
            else:
                out[key] = _validate(node.spec, value[key], p, fail)
        elif isinstance(node, _PoseNode):
            if not present:
                if node.required:
                    fail(p, "missing required field")
                out[key] = {"xyz": [0.0] * 3, "rpy": [0.0] * 3}
            else:
                if not isinstance(value[key], dict):
                    fail(p, "expected a mapping with xyz/rpy, got %r" % (value[key],))
                out[key] = _validate(_pose_spec(), value[key], p, fail)
        else:
            if not present:
                if node.required:
                    fail(p, "missing required field")
                if node.default is not _MISSING:
                    d = node.default
                    out[key] = list(d) if isinstance(d, list) else dict(d) if isinstance(d, dict) else d
                continue
            try:
                out[key] = node.check(value[key])
            except _Fail as e:
                fail(p + (e.sub or ""), e.reason)
    if open_ended:
        for key in value:
            if key not in spec:
                out[key] = value[key]
    return out


def _find_duplicate(node, path=""):
    """Return the dotted path of the first duplicate mapping key in a composed YAML node."""
    if isinstance(node, yaml.MappingNode):
        seen = set()
        for k, v in node.value:
            key = k.value if isinstance(k, yaml.ScalarNode) else None
            p = _join(path, str(key))
            if key in seen:
                return p
            seen.add(key)
            d = _find_duplicate(v, p)
            if d:
                return d
    elif isinstance(node, yaml.SequenceNode):
        for i, v in enumerate(node.value):
            d = _find_duplicate(v, "%s[%d]" % (path, i))
            if d:
                return d
    return None


def _load(path, spec, open_ended=False, with_raw=False):
    path = str(path)

    def fail(field, reason):
        raise ProfileError("%s: %s: %s" % (path, field, reason))

    try:
        with open(path) as f:
            text = f.read()
        dup = _find_duplicate(yaml.compose(text, Loader=yaml.SafeLoader))
        if dup:
            fail(dup, "duplicate key")
        data = yaml.safe_load(text)
    except OSError as e:
        fail("(file)", "cannot read: %s" % e.strerror)
    except yaml.YAMLError as e:
        fail("(file)", "invalid YAML: %s" % str(e).replace("\n", " "))
    if not isinstance(data, dict):
        fail("(file)", "top level must be a mapping")
    out = _validate(spec, data, "", fail, open_ended)
    return (out, fail, data) if with_raw else (out, fail)


def load_robot(path):
    p, fail, raw = _load(path, ROBOT_SPEC, with_raw=True)
    # an IMU source is either the lidar's built-in one (sensors.lidar.imu_in_lidar, identity when left out) or a
    # separate one (sensors.imu); writing both would leave two sources for the same extrinsic
    raw_lidar = ((raw.get("sensors") or {}).get("lidar") or {})
    if p["sensors"]["imu"] is not None and isinstance(raw_lidar, dict) and "imu_in_lidar" in raw_lidar:
        fail("sensors.imu", "a separate IMU and sensors.lidar.imu_in_lidar (the lidar's built-in IMU) are both "
             "given: keep the one the robot uses")
    if p["apps_dir"] is None:
        p["apps_dir"] = p["robot_id"]
    if p["dataflow_name"] is None:
        p["dataflow_name"] = p["robot_id"] + "-nav"
    k = p["kinematics"]
    if k["max_linear"] <= 0:
        fail("kinematics.max_linear", "must be positive")
    if k["type"] == "differential":
        for f in ("wheelbase", "max_steering_angle"):
            if k[f] is not None:
                fail("kinematics." + f, "only an Ackermann robot (kinematics.type: ackermann) has this field")
        if k["max_angular"] is None:
            fail("kinematics.max_angular", "missing required field")
        k["min_turning_radius"] = None
    else:
        for f in ("wheelbase", "max_steering_angle"):
            if k[f] is None:
                fail("kinematics." + f, "missing required field (kinematics.type: ackermann)")
        if k["wheelbase"] <= 0:
            fail("kinematics.wheelbase", "must be positive")
        if not 0 < k["max_steering_angle"] < math.pi / 2:
            fail("kinematics.max_steering_angle", "expected an angle in (0, pi/2) rad, got %g" % k["max_steering_angle"])
        # the one place the minimum turning radius is computed
        k["min_turning_radius"] = k["wheelbase"] / math.tan(k["max_steering_angle"])
        if k["max_angular"] is None:
            k["max_angular"] = k["max_linear"] / k["min_turning_radius"]
    if k["max_angular"] <= 0:
        fail("kinematics.max_angular", "must be positive")
    # both kinds (W6: a differential robot may reverse too); default 0 = no reversing
    if k["max_reverse"] is None:
        k["max_reverse"] = 0.0
    if not 0 <= k["max_reverse"] <= k["max_linear"]:
        fail("kinematics.max_reverse", "expected 0 <= max_reverse <= kinematics.max_linear (%g), got %g"
             % (k["max_linear"], k["max_reverse"]))
    for f in ("stop_zone_margin", "plan_clearance"):
        if p["base"][f] < 0:
            fail("base." + f, "expected >= 0 m, got %g" % p["base"][f])
    if k["rotate_to_heading"]["angular_vel"] is None:
        k["rotate_to_heading"]["angular_vel"] = k["max_angular"]
    if k["min_linear"] > k["max_linear"]:
        fail("kinematics.min_linear", "%g exceeds kinematics.max_linear %g"
             % (k["min_linear"], k["max_linear"]))
    if p["nav_api"]["operator_port"] == p["nav_api"]["app_port"]:
        fail("nav_api.app_port", "the same port as nav_api.operator_port (%d)" % p["nav_api"]["app_port"])
    o = p["obstacles"]
    a_min, a_max = o.get("angle_min", -math.pi), o.get("angle_max", math.pi)
    if not -math.pi <= a_min < a_max <= math.pi:
        fail("obstacles.angle_min" if not -math.pi <= a_min else "obstacles.angle_max",
             "expected -pi <= angle_min < angle_max <= pi (rad), got angle_min %g, angle_max %g" % (a_min, a_max))
    if "self_filter_margin" in o:
        m, zone = o["self_filter_margin"], p["base"]["stop_zone_margin"]
        if not 0 <= m < zone:
            # the self-filter must leave a ring of the stop zone (stop_zone_margin - self_filter_margin wide) where a
            # real obstacle next to the body still stops the robot
            fail("obstacles.self_filter_margin", "expected 0 <= self_filter_margin < base.stop_zone_margin (%g m), got %g"
                 % (zone, m))
    safety = p.get("safety")
    if safety is not None:
        cm = safety.get("collision_monitor")
        if cm is not None and "self_filter_margin" in o:
            sf = o["self_filter_margin"]
            for i, z in enumerate(cm["zones"]):
                if z["action"] in ("stop", "slowdown") and "margin_m" in z and z["margin_m"] <= sf:
                    fail("safety.collision_monitor.zones[%d].margin_m" % i,
                         "expected margin_m > obstacles.self_filter_margin (%g m), got %g" % (sf, z["margin_m"]))
        vs = safety.get("velocity_smoother")
        if vs is not None:
            for i in range(3):
                if (vs["max_accel"][i] == 0.0) != (vs["max_decel"][i] == 0.0):
                    fail("safety.velocity_smoother.max_decel[%d]" % i,
                         "max_accel[%d] and max_decel[%d] must either both be 0 or both be non-zero" % (i, i))
            if "default_dt_s" in vs and "max_dt_s" in vs and vs["default_dt_s"] > vs["max_dt_s"]:
                fail("safety.velocity_smoother.default_dt_s",
                     "expected default_dt_s <= max_dt_s (%g), got %g" % (vs["max_dt_s"], vs["default_dt_s"]))
    for name, validate in NOT_MODULE_TUNINGS.items():
        if name in p["modules"]:
            def sfail(field, reason, name=name):
                fail("modules.%s%s" % (name, "." + field if field else ""), reason)
            p["modules"][name] = validate(p["modules"][name], sfail)
    model = p["studio"].get("model")
    if model is not None:
        def mfail(field, reason):
            fail("studio.model." + field, reason)
        p["studio"]["model"] = _validate(STUDIO_MODEL_SPEC, model, "", mfail)
    return p


def load_site(path):
    """The site. map.<resource> (pcd, grid_yaml, a bundle's <dir>/current) and replay.<module> (an L1-loc dataset, nav
    modules P4): absolute, or relative to the site's own directory (sites/<site>/); a relative one is made absolute
    here, so every consumer (renderer, conformance, Studio bridge) gets an absolute path (the nodes run in
    apps/<apps_dir>/, where a relative path would resolve to the wrong place)."""
    s, fail = _load(path, SITE_SPEC)
    here = os.path.dirname(os.path.abspath(str(path)))
    s["replay"] = dict(s["replay"])        # never the shared default
    for table in ("map", "replay"):
        for key, v in list(s[table].items()):
            if not os.path.isabs(v):
                if v.startswith("~") or "\n" in v:
                    fail("%s.%s" % (table, key), "expected an absolute path or one relative to the site directory, "
                                                 "got %r" % v)
                s[table][key] = os.path.normpath(os.path.join(here, v))
    return s


def load_driver(name, drivers_dir):
    return load_driver_file(os.path.join(str(drivers_dir), name + ".yaml"))


def load_driver_file(path):
    """A driver description by its file (profile_lib.layout finds it in a robot package or the tree)."""
    d, fail = _load(path, DRIVER_SPEC, open_ended=True)
    if d["kind"] == "lidar" and "point_format" not in d:
        fail("point_format", "missing required field (a lidar driver declares the wire format of its pointcloud "
                             "output: one of %s, see docs/ROBOT_PROFILE.md)" % list(POINT_FORMATS))
    if d["kind"] != "lidar" and "point_format" in d:
        fail("point_format", "only lidar drivers have one (this is a %s driver)" % d["kind"])
    if d["kind"] != "chassis" and "odom_type" in d:
        fail("odom_type", "only chassis drivers have one (this is a %s driver)" % d["kind"])
    return d


def is_module_description(path):
    """True when the file at path is a new-format description (a mapping with a top-level `module:` key, nav modules
    P1b decision 3); False otherwise, also when it cannot be read (the old-format loader then names the problem)."""
    try:
        with open(str(path)) as f:
            doc = yaml.safe_load(f)
    except (OSError, yaml.YAMLError):
        return False
    return isinstance(doc, dict) and "module" in doc
