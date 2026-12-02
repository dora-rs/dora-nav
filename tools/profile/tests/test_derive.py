"""Named derivations (profile_lib/derive.py): they reproduce the per-module _DERIVE of the template renderer's
render_configs exactly (kept as the oracle in legacy_derive.py)."""
import copy
import os

import pytest

import legacy_derive
from profile_lib import render_configs as rc
from profile_lib.derive import BUILDS, DERIVES, run_derive
from profile_lib.modules import check_module
from profile_lib.schema import ProfileError
from profile_lib.types import load_types
from render import load_profiles
from test_modules import good

REPO = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", "..", ".."))
TYPES = load_types([REPO])
PROFILES = [("tracer_mini", "garage_20261121"), ("hunter_se", "area_3p2x4p6_20261127"),
            ("ref_ackermann", "sim_box_3p2x4p6")]

L = {"slot": "lidar3d"}
I = {"slot": "imu"}
KIN = lambda key, src: {"kinematics": {"key": [key], "from": src}}

# the derivation list of each legacy module: what Task 7 copies into the module descriptions
ENTRIES = {
    "hdl": [{"map_pcd": {"key": ["map", "pcd_file"]}},
            {"lidar_initial_pose": dict(key=["initial_pose"], **L)},
            {"lidar_to_base": dict(key=["transform", "lidar_to_base_link"], **L)},
            {"imu_accel_unit": dict(key=["imu", "acceleration_unit"], slot="imu")},
            {"point_format": dict(key=["scan_matching", "input_format"], **L)}],
    "super_lio": [{"lio_imu_extrinsics": {"lidar_imu_key": ["lio.extrinsic.lidar_imu"],
                                          "odom_robo_key": ["lio.extrinsic.odom_robo"],
                                          "lidar_slot": "lidar3d", "imu_slot": "imu"}},
                  {"super_lio_point_format": {"key": ["lio.dora.point_format"]}}],
    "loc_refine": [{"owned": {"key": ["map_pcd"],
                              "field": "the site's map.pcd (the dataflow passes it in env MAP_PCD)"}}],
    "loc_trust": [],
    "goal_resume": [],
    "astar_planner": [{"grid_yaml": {"key": ["map_yaml"]}}, {"footprint": {"key": ["footprint"]}},
                      {"remove": {"key": ["robot_radius"], "field": "base.footprint"}}],
    "hybrid_astar": [{"grid_yaml": {"key": ["map_yaml"]}}, {"footprint_plan_zone": {"key": ["footprint"]}},
                     {"footprint_stop_zone": {"key": ["start_escape_footprint"]}},
                     {"min_turning_radius": {"key": ["minimum_turning_radius"]}},
                     {"allow_reverse": {"key": ["allow_reverse"]}}],
    "pure_pursuit": ["ackermann_rpp", {"footprint": {"key": ["footprint"]}},
                     {"footprint_stop_zone": {"key": ["stop_zone"]}},
                     {"footprint_self_filter": {"key": ["self_filter"]}},
                     KIN("desired_linear_vel", "max_linear"), KIN("max_angular_vel", "max_angular"),
                     KIN("min_linear_vel", "min_linear"),
                     KIN("rotate_to_heading_min_angle", "rotate_to_heading.min_angle"),
                     KIN("rotate_to_heading_angular_vel", "rotate_to_heading.angular_vel"),
                     KIN("final_heading_min_angular_vel", "final_heading.min_angular_vel"),
                     KIN("final_heading_gain", "final_heading.gain")],
    "cmd_gate": [KIN("max_vx", "max_linear"), KIN("max_wz", "max_angular"), {"reverse_cap": {"key": ["min_vx"]}}],
}


def legacy_ctx(robot, site, repo, map_dir="/nav-baseline/map"):
    drv = rc._load_driver(repo, robot["sensors"]["lidar"]["driver"])[0]
    imu = "imu" if robot["sensors"]["imu"] is not None else "lidar"
    return {"robot": robot, "site": site, "flow": "nav", "bindings": {"lidar3d": "lidar", "imu": imu},
            "drivers": {"lidar": drv}, "map_dir": map_dir}


@pytest.mark.parametrize("margin", [None, 0.05], ids=["as-committed", "self-filter-margin-0.05"])
@pytest.mark.parametrize("robot,site", PROFILES)
def test_named_derivations_reproduce_todays_lists(robot, site, margin):
    r, s = load_profiles(REPO, robot, site)
    if margin is not None:           # obstacles.self_filter_margin (1bdb95d): pure_pursuit's self_filter
        r["obstacles"]["self_filter_margin"] = margin
    ctx = legacy_ctx(r, s, REPO)
    want = {name: fn(r, s, {"lidar_driver": ctx["drivers"]["lidar"]}) for name, fn in legacy_derive._DERIVE.items()}
    assert set(ENTRIES) == set(want)
    got = {name: [(p, v, f) for p, v, f, _ in sum((run_derive(e, ctx, name) for e in ENTRIES[name]), [])]
           for name in want}
    assert got == want
    assert all(o for name in want for e in ENTRIES[name] for *_, o in run_derive(e, ctx, name))


def ctx0(robot="hunter_se", site="area_3p2x4p6_20261127"):
    r, s = load_profiles(REPO, robot, site)
    return legacy_ctx(r, s, REPO)


def test_kinematics_field_names_the_top_level_field():
    ctx = ctx0("tracer_mini", "garage_20261121")
    (path, value, field, owned), = run_derive(KIN("a", "rotate_to_heading.min_angle"), ctx, "w")
    assert (path, field) == (("a",), "kinematics.rotate_to_heading")
    assert value == ctx["robot"]["kinematics"]["rotate_to_heading"]["min_angle"]
    (_, _, field, _), = run_derive(KIN("a", "max_linear"), ctx, "w")
    assert field == "kinematics.max_linear"


def test_mapping_save_is_not_owned():
    ctx = ctx0()
    out = run_derive({"mapping_save": {"dir_key": ["lio.map.save_map_dir"]}}, ctx, "w")
    assert [(p, v) for p, v, _, _ in out] == [((k,), v) for k, v in rc.MAPPING_LIO_MAP] + \
        [(("lio.map.save_map_dir",), "/nav-baseline/map")]
    assert not any(o for *_, o in out)


def test_ackermann_only_derivations_are_empty_for_differential():
    ctx = ctx0("tracer_mini", "garage_20261121")
    assert run_derive("ackermann_rpp", ctx, "w") == []
    assert run_derive({"reverse_cap": {"key": ["min_vx"]}}, ctx, "w") == []


def test_sensor_mount_follows_the_binding():
    ctx = ctx0()
    (path, v, field, owned), = run_derive({"sensor_mount": {"slot": "lidar3d", "key": ["ext", "lidar"]}}, ctx, "w")
    m = ctx["robot"]["sensors"]["lidar"]["mount"]
    assert (path, v, field, owned) == (("ext", "lidar"), {"xyz": list(m["xyz"]), "rpy": list(m["rpy"])},
                                       "sensors.lidar.mount", True)
    ctx["bindings"]["lidar3d"] = "imu"
    (_, v, field, _), = run_derive({"sensor_mount": {"slot": "lidar3d", "key": ["k"]}}, ctx, "w")
    assert field == "sensors.imu.mount"
    with pytest.raises(ProfileError, match="slot 'camera' is not bound"):
        run_derive({"sensor_mount": {"slot": "camera", "key": ["k"]}}, ctx, "w")


def test_sensor_params():
    ctx = ctx0()
    ctx["robot"]["sensors"]["imu"]["params"] = {"baud": 230400}
    (path, v, field, _), = run_derive({"sensor_params": {"slot": "imu", "key": ["p"]}}, ctx, "w")
    assert (path, v, field) == (("p",), {"baud": 230400}, "sensors.imu.params")


def test_bad_accel_unit_is_the_profile_error():
    ctx = ctx0()
    ctx["robot"]["sensors"]["imu"]["accel_unit"] = "furlongs"
    with pytest.raises(ProfileError, match=r"sensors.imu.accel_unit: expected one of \['g', 'mps2'\]"):
        run_derive({"imu_accel_unit": {"key": ["u"], "slot": "imu"}}, ctx, "w")


def test_unknown_derive_or_param_is_an_error():
    ctx = ctx0()
    with pytest.raises(ProfileError, match=r"w: unknown derivation nope \(known: map_pcd, "):
        run_derive("nope", ctx, "w")
    with pytest.raises(ProfileError, match=r"unknown parameter bogus for footprint \(allowed: key\)"):
        run_derive({"footprint": {"key": ["f"], "bogus": 1}}, ctx, "w")
    with pytest.raises(ProfileError, match="missing parameter key"):
        run_derive({"footprint": {}}, ctx, "w")


@pytest.mark.parametrize("derive,msg", [
    (["nope"], "demo_loc.yaml: config.a.derive[0]: unknown derivation nope (known: map_pcd, "),
    (["footprint_stop_zone", {"footprint": {"key": ["f"], "bogus": 1}}],
     "config.a.derive[1]: unknown parameter bogus for footprint (allowed: key)"),
])
def test_check_module_checks_derive_names_and_params(derive, msg):
    m = good()
    m["config"] = {"a": {"node": "a", "gen": "a.json", "default": "d.json", "derive": derive}}
    with pytest.raises(ProfileError) as e:
        check_module(m, os.path.join("modules", "_catalog", "demo_loc.yaml"), TYPES)
    assert msg in str(e.value)


def test_check_module_accepts_every_entry_of_the_legacy_lists():
    m = good()
    m["config"] = {"a": {"node": "a", "gen": "a.json", "default": "d.json",
                         "derive": [e for es in ENTRIES.values() for e in es]}}
    check_module(m, "x.yaml", TYPES)


LIO = {"lio_imu_extrinsics": {"lidar_imu_key": ["a"], "odom_robo_key": ["b"],
                              "lidar_slot": "lidar3d", "imu_slot": "imu"}}


def test_lio_extrinsics_follow_the_imu_binding():
    ctx = ctx0()
    base = run_derive(LIO, ctx, "w")
    imu2 = copy.deepcopy(ctx["robot"]["sensors"]["imu"])
    imu2["mount"]["xyz"] = [c + 0.123 for c in imu2["mount"]["xyz"]]
    ctx["robot"]["sensors"]["imu2"] = imu2
    ctx["bindings"]["imu"] = "imu2"
    moved = run_derive(LIO, ctx, "w")
    assert [f for *_, f, _ in moved] == ["sensors.lidar.mount / sensors.imu2.mount"] * 2
    assert moved[0][1] != base[0][1] and moved[1][1] != base[1][1]
    # odom_robo is the IMU pose in base_footprint: exactly imu2's mount
    want = [rc._r(c) for c in imu2["mount"]["xyz"]]
    assert moved[1][1][:3] == want


def test_lio_extrinsics_builtin_imu_fields():
    ctx = ctx0("tracer_mini", "garage_20261121")
    assert ctx["bindings"]["imu"] == "lidar"
    assert [f for *_, f, _ in run_derive(LIO, ctx, "w")] == \
        ["sensors.lidar.imu_in_lidar", "sensors.lidar.mount / sensors.lidar.imu_in_lidar"]


def test_imu_accel_unit_by_structure_not_by_name():
    ctx = ctx0()
    ctx["robot"]["sensors"]["imu2"] = dict(ctx["robot"]["sensors"]["imu"], accel_unit="mps2")
    ctx["bindings"]["imu"] = "imu2"
    (_, unit, field, _), = run_derive({"imu_accel_unit": {"key": ["u"], "slot": "imu"}}, ctx, "w")
    assert (unit, field) == ("mps2", "sensors.imu2.accel_unit")
    ctx["robot"]["sensors"]["imu2"]["accel_unit"] = "furlongs"
    with pytest.raises(ProfileError, match=r"sensors.imu2.accel_unit: expected one of \['g', 'mps2'\], got 'furlongs'"):
        run_derive({"imu_accel_unit": {"key": ["u"], "slot": "imu"}}, ctx, "w")


def test_builds():
    assert BUILDS["cloud_to_scan"] is rc._render_cloud_to_scan
    assert len(DERIVES) == 23          # port_wired joined (P1b Task 4), footprint_self_filter (C1, 1bdb95d)


def test_super_lio_point_format_leaves_the_default_out():
    ctx = ctx0("tracer_mini", "garage_20261121")
    (path, v, field, owned), = run_derive({"super_lio_point_format": {"key": ["lio.dora.point_format"]}}, ctx, "w")
    assert (path, v, owned) == (("lio.dora.point_format",), rc._DELETE, True)
    assert field == "the lidar driver's point_format (%s)" % ctx["drivers"]["lidar"]["name"]
    ctx = ctx0()
    (_, v, _, _), = run_derive({"super_lio_point_format": {"key": ["lio.dora.point_format"]}}, ctx, "w")
    assert v == ctx["drivers"]["lidar"]["point_format"] != "MID360"


def test_reverse_cap_of_a_differential_car_that_may_reverse():
    ctx = ctx0("tracer_mini", "garage_20261121")
    ctx["robot"]["kinematics"]["max_reverse"] = 0.2
    assert [(p, v) for p, v, _, _ in run_derive({"reverse_cap": {"key": ["min_vx"]}}, ctx, "w")] == [(("min_vx",), -0.2)]


def test_stop_zone_and_plan_zone_follow_the_profile_margins():
    ctx = ctx0()
    ctx["robot"]["base"].update(stop_zone_margin=0.3, plan_clearance=0.2)
    (_, stop, f1, _), = run_derive({"footprint_stop_zone": {"key": ["z"]}}, ctx, "w")
    (_, plan, f2, _), = run_derive({"footprint_plan_zone": {"key": ["z"]}}, ctx, "w")
    fp = ctx["robot"]["base"]["footprint"]
    assert stop == rc._grow(fp, 0.3) and plan == rc._grow(fp, 0.5)
    assert f1 == "base.footprint / base.stop_zone_margin"
    assert f2 == "base.footprint / base.stop_zone_margin / base.plan_clearance"


def test_footprint_self_filter_only_with_a_margin():
    # 1bdb95d's self filter polygon: the footprint grown by obstacles.self_filter_margin, with 1bdb95d's source fields;
    # nothing at all without the margin (as reverse_cap writes nothing for a forward-only differential robot)
    entry = {"footprint_self_filter": {"key": ["self_filter"]}}
    ctx = ctx0()
    fp = ctx["robot"]["base"]["footprint"]
    assert ctx["robot"]["obstacles"]["self_filter_margin"] == 0.05            # the Hunter as committed
    assert run_derive(entry, ctx, "w") == \
        [(("self_filter",), rc._grow(fp, 0.05), "base.footprint / obstacles.self_filter_margin", True)]
    assert run_derive(entry, ctx, "w")[0][1] == [[0.72, 0.37], [0.72, -0.37], [-0.2, -0.37], [-0.2, 0.37]]
    del ctx["robot"]["obstacles"]["self_filter_margin"]
    assert run_derive(entry, ctx, "w") == []
    tracer = ctx0("tracer_mini", "garage_20261121")
    assert "self_filter_margin" not in tracer["robot"]["obstacles"] and run_derive(entry, tracer, "w") == []
    tracer["robot"]["obstacles"]["self_filter_margin"] = 0.0                  # 0: the footprint itself
    assert run_derive(entry, tracer, "w")[0][1] == rc._grow(tracer["robot"]["base"]["footprint"], 0.0)


def test_start_escape_footprint_is_the_stop_zone():
    # 1bdb95d's start_escape_footprint is the footprint grown by base.stop_zone_margin, source "base.footprint /
    # base.stop_zone_margin": exactly footprint_stop_zone, which hybrid_astar's description references for it
    ctx = ctx0()
    want = legacy_derive._derive_hybrid(ctx["robot"], ctx["site"])
    (got,) = run_derive({"footprint_stop_zone": {"key": ["start_escape_footprint"]}}, ctx, "w")
    assert [(p, v, f) for p, v, f in want if p == ("start_escape_footprint",)] == [got[:3]] and got[3] is True


# --- the frozen oracles follow feature/hunter-se 90c80de (C1: 1bdb95d, C3: 131b7fe, C4: 90c80de) ---

ORACLE_BASE = "90c80de"
# the lines legacy_derive had changed before the switch (P1b Task 3: site_map for the site's map files)
_SITE_MAP = {'site["map"]["grid_yaml"]': 'site_map(site, "grid_yaml", "the planner")',
             'site["map"]["pcd"]': 'site_map(site, "pcd", "hdl")'}


def test_the_oracles_say_90c80de():
    import package_oracle
    import pre_switch
    from profile_lib.matrix import BASELINE
    assert BASELINE == ORACLE_BASE
    for mod in (legacy_derive, pre_switch, package_oracle):
        assert ORACLE_BASE in mod.__doc__ or "<BASELINE>" in mod.__doc__, mod.__name__
    assert "feature/hunter-se 90c80de" in legacy_derive.__doc__ and "feature/hunter-se 90c80de" in pre_switch.__doc__


def test_legacy_derive_is_90c80de_verbatim():
    # every function of the oracle is ORACLE_BASE's render_configs text (the start escape and self filter included),
    # apart from the site_map lines it had before
    import inspect
    import subprocess
    r = subprocess.run(["git", "-C", REPO, "show", ORACLE_BASE + ":tools/profile/profile_lib/render_configs.py"],
                       capture_output=True, text=True)
    if r.returncode != 0:
        pytest.skip("git cannot show %s's render_configs.py here: %s" % (ORACLE_BASE, r.stderr.strip()))
    src = r.stdout
    for a, b in _SITE_MAP.items():
        src = src.replace(a, b)
    names = [n for n, f in vars(legacy_derive).items()
             if inspect.isfunction(f) and f.__module__ == legacy_derive.__name__]
    assert {"_derive_hybrid", "_derive_pure_pursuit", "_self_filter"} <= set(names)
    for name in names:
        i = src.index("\ndef %s(" % name) + 1
        theirs = src[i:src.index("\n\n\n", i)] + "\n"
        assert inspect.getsource(getattr(legacy_derive, name)) == theirs, name
    i = src.index("\n_DERIVE = {")
    assert src[i:src.index("}\n", i) + 2] in inspect.getsource(legacy_derive)


def test_pre_switch_ackermann_defaults_are_90c80de_s():
    # pre_switch.ACKERMANN_DEFAULTS (what pure_pursuit.yaml's extra_defaults are pinned to) equals ORACLE_BASE's own
    # render_configs.ACKERMANN_DEFAULTS, carrot_extend and the near-goal feedback_* keys included
    import ast
    import subprocess
    import pre_switch
    r = subprocess.run(["git", "-C", REPO, "show", ORACLE_BASE + ":tools/profile/profile_lib/render_configs.py"],
                       capture_output=True, text=True)
    if r.returncode != 0:
        pytest.skip("git cannot show %s's render_configs.py here: %s" % (ORACLE_BASE, r.stderr.strip()))
    node = [n for n in ast.parse(r.stdout).body if isinstance(n, ast.Assign)
            and any(getattr(t, "id", None) == "ACKERMANN_DEFAULTS" for t in n.targets)][0]
    theirs = ast.literal_eval(node.value)
    assert pre_switch.ACKERMANN_DEFAULTS == theirs
    assert list(pre_switch.ACKERMANN_DEFAULTS["pure_pursuit"]) == list(theirs["pure_pursuit"])
    assert pre_switch.ACKERMANN_DEFAULTS["pure_pursuit"]["carrot_extend"] is True
    assert list(pre_switch.ACKERMANN_DEFAULTS["pure_pursuit"])[-4:] == [
        "feedback_tracking", "feedback_k_heading", "feedback_k_lateral", "feedback_preview_s"]
