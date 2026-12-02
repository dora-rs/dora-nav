"""The per-module derivations of the template renderer's render_configs (before nav modules P1b, Task 6), kept
verbatim as the oracle the module descriptions' derive entries are tested against (test_derive, test_assemble_configs,
test_separate_imu): each gives [(path in the node's parameters, value, the profile field that is its source)].
No renderer calls them; the assembler derives through profile_lib/derive.py.

Copied from render_configs at c8a3328 (base db066e4); brought to feature/hunter-se 1bdb95d (nav modules C1) by copying
verbatim what 1bdb95d's render_configs changed in them: _derive_hybrid's start_escape_footprint, _derive_pure_pursuit's
self_filter and the _self_filter helper they use. (The other lines differ from 1bdb95d's text only where the branch
had changed them before the switch: site_map for the site's map files, P1b Task 3.)
Brought on to feature/hunter-se 131b7fe (nav modules C3): 131b7fe's render_configs changed none of these functions
(only ACKERMANN_DEFAULTS), so none was recopied. Brought on to feature/hunter-se 90c80de (nav modules C4): 90c80de's
render_configs changed none of them either (ACKERMANN_DEFAULTS gained the near-goal feedback_* keys, _render_driver's
config keys became DRIVER_CONFIG_KEYS), so none was recopied."""
import copy
import math

from profile_lib.geometry import compose, inverse, quat, rot
from profile_lib.render_configs import (_DELETE, _ELSEWHERE, IMU_ACCEL_UNITS, _grow, _pose, _r, _robot_file,
                                        _site_pose, site_map)
from profile_lib.schema import ProfileError


def _imu_in_lidar(robot):
    """(pose of the IMU in the lidar frame, the profile field(s) it comes from): the lidar's built-in IMU
    (sensors.lidar.imu_in_lidar), or a separate IMU (sensors.imu.mount, in base_footprint) seen from the lidar."""
    lidar, imu = robot["sensors"]["lidar"], robot["sensors"]["imu"]
    if imu is None:
        return _pose(lidar["imu_in_lidar"]), "sensors.lidar.imu_in_lidar"
    return compose(inverse(_pose(lidar["mount"])), _pose(imu["mount"])), "sensors.lidar.mount / sensors.imu.mount"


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


def _self_filter(robot):
    """obstacles.self_filter_margin given: the footprint grown by it (cloud_to_scan's, sim2d's scan's and the
    controller's self_filter polygon); else None."""
    m = robot["obstacles"].get("self_filter_margin")
    return None if m is None else _grow(robot["base"]["footprint"], m)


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
