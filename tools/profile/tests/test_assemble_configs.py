"""Node configs assembled from module descriptions (profile_lib/assemble.py assemble_configs, nav modules P1a
Task 9): for every robot, site and flow of the render matrix they equal render_configs / render_mapping_configs, an
error where today's render gives one, and every derived key stays protected from modules.<tuning name>."""
import copy
import os

import pytest

import test_golden_configs as golden
from profile_lib import derive
from profile_lib.assemble import _select, assemble_configs, default_pipeline, legacy_ctx
from profile_lib.layout import Layout
from profile_lib.matrix import MAP_DIR, package_cases, tree_cases
from profile_lib.render_configs import _DERIVE, _MODULES, _PLANNERS, dumps_config, render_configs, \
    render_mapping_configs
from profile_lib.schema import ProfileError, load_robot, load_site
from profile_lib.types import load_types
from render import load_profiles

REPO = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", "..", ".."))
TREE = sorted({(c.robot, c.site) for c in tree_cases() if c.flow == "nav"})


def _cases():
    d = os.environ.get("NAV_TEST_PACKAGES_DIR")
    return tree_cases() + (package_cases(d) if d else [])


def _layout(case):
    d = os.environ.get("NAV_TEST_PACKAGES_DIR")
    package = os.path.join(os.path.expanduser(d), case.package) if case.package else None
    return Layout(REPO, package, "/nonexistent-workspace" if package else None)


def _call(fn, *args, **kw):
    try:
        return fn(*args, **kw)
    except ProfileError as e:
        return e


def today(robot, site, layout, flow):
    if flow == "mapping":
        return _call(render_mapping_configs, robot, layout, MAP_DIR)
    return _call(render_configs, robot, site, {}, layout)


def assembled(robot, site, layout, flow, **kw):
    return _call(assemble_configs, robot, site, {}, layout, flow=flow,
                 map_dir=MAP_DIR if flow == "mapping" else None, **kw)


def both(layout, robot, site, flow, **kw):
    return (today(copy.deepcopy(robot), copy.deepcopy(site), layout, flow),
            assembled(copy.deepcopy(robot), copy.deepcopy(site), layout, flow, **kw))


def _same(want, got):
    if isinstance(want, ProfileError):
        assert isinstance(got, ProfileError), "today's render refuses (%s); the assembler gave %s" % (want, sorted(got))
        return
    assert not isinstance(got, ProfileError), "today's render works; the assembler refuses: %s" % got
    assert sorted(got) == sorted(want)
    for name in want:
        assert dumps_config(name, got[name]) == dumps_config(name, want[name]), name


@pytest.mark.parametrize("case", _cases(), ids=str)
def test_assembled_configs_equal_render_configs(case):
    layout = _layout(case)
    robot, site = load_profiles(layout, case.robot, None if case.flow == "mapping" else case.site)
    _same(*both(layout, robot, site, case.flow))


def test_matrix_covers_all_three_flows():
    assert {c.flow for c in tree_cases()} == {"nav", "localization", "mapping"}


def test_localization_configs_are_the_nav_configs():
    robot, site = load_profiles(REPO, "tracer_mini", "garage_20261121")
    nav = assemble_configs(copy.deepcopy(robot), site, {}, REPO, flow="nav")
    loc = assemble_configs(copy.deepcopy(robot), site, {}, REPO, flow="localization")
    assert nav == loc and "sim2d.json" in nav and "chassis.json" in nav


def test_mapping_configs_are_the_mapper_and_the_sensors():
    robot, _ = load_profiles(REPO, "sensor_rig_helios_wit", None)
    got = assemble_configs(robot, None, {}, REPO, flow="mapping", map_dir=MAP_DIR)
    assert sorted(got) == ["imu.json", "lidar.json", "super_lio_mapping.yaml"]


# --- error parity ---

def _patched(robot_name, site_name, patch):
    robot, site = load_profiles(REPO, robot_name, site_name)
    patch(robot)
    return robot, site


def test_lidar_without_imu_needs_separate_imu():
    def no_imu(r):
        r["sensors"]["imu"] = None
    for flow in ("nav", "localization", "mapping"):
        robot, site = _patched("sensor_rig_helios_wit", None if flow == "mapping" else "garage_20261121", no_imu)
        want, got = both(REPO, robot, site, flow)
        assert isinstance(want, ProfileError) and isinstance(got, ProfileError)
        assert str(got) == str(want)


def test_mapping_needs_an_absolute_map_dir():
    robot, _ = load_profiles(REPO, "tracer_mini", None)
    for bad in (None, "relative/dir", "/a\nb"):
        want = _call(render_mapping_configs, copy.deepcopy(robot), REPO, bad)
        got = _call(assemble_configs, copy.deepcopy(robot), None, {}, REPO, flow="mapping", map_dir=bad)
        assert isinstance(want, ProfileError) and isinstance(got, ProfileError) and str(got) == str(want), bad


def test_mapping_ignores_tuning_of_modules_it_does_not_run():
    # today's mapping render reads only modules.super_lio; the other keys are not looked at
    def tune(r):
        r["modules"]["pure_pursuit"] = {"lookahead_dist": 0.7}
        r["modules"]["nope"] = {"x": 1}
    robot, _ = _patched("tracer_mini", None, tune)
    want, got = both(REPO, robot, None, "mapping")
    _same(want, got)
    assert not isinstance(got, ProfileError)


def test_unknown_flow_is_an_error():
    robot, site = load_profiles(REPO, "tracer_mini", "garage_20261121")
    with pytest.raises(ProfileError, match="--flow"):
        assemble_configs(robot, site, {}, REPO, flow="sideways")


# --- protection ---

def nested(path, value):
    for k in reversed(path):
        value = {k: value}
    return value


def owned_keys(layout, robot, site):
    """(tuning name, path, field) of every owned derived key of the modules the nav flow runs."""
    ctx = legacy_ctx(robot, site, layout, "nav")
    chosen = _select(layout, robot, "nav", None, ctx["bindings"], load_types(layout.roots()))
    out = []
    for _, m in chosen:
        for key, e in (m.get("config") or {}).items():
            for i, d in enumerate(e.get("derive") or []):
                for path, _, field, owned in derive.run_derive(d, ctx, "%s: config.%s.derive[%d]" % (m["_file"], key, i)):
                    if owned:
                        out.append((key, path, field))
    return out


def test_derived_keys_are_today_s_derived_keys():
    """The descriptions derive exactly the keys render_configs._DERIVE protects, with the same source fields."""
    layout = Layout(REPO)
    for robot_name, site_name in TREE:
        robot, site = load_profiles(REPO, robot_name, site_name)
        ctx = {"lidar_driver": legacy_ctx(robot, site, layout)["drivers"]["lidar"]}
        want = []
        for name in _MODULES:
            if name in {p for p, _ in _PLANNERS.values()} - {_PLANNERS[robot["kinematics"]["type"]][0]}:
                continue
            want += [(name, path, field) for path, _, field in _DERIVE[name](robot, site, ctx)]
        assert sorted(owned_keys(layout, robot, site), key=repr) == sorted(want, key=repr), robot_name


@pytest.mark.parametrize("robot_name,site_name", TREE, ids=[r for r, _ in TREE])
def test_every_derived_key_is_protected(robot_name, site_name):
    robot, site = load_profiles(REPO, robot_name, site_name)
    keys = owned_keys(Layout(REPO), robot, site)
    assert {k for k, _, _ in keys} >= {"hdl", "super_lio", "loc_refine", "cmd_gate", "pure_pursuit"}
    for key, path, field in keys:
        r = copy.deepcopy(robot)
        r["modules"][key] = nested(path, 0.123)
        with pytest.raises(ProfileError, match="is derived from the profile; set") as e:
            assemble_configs(r, site, {}, REPO)
        assert "modules.%s" % key in str(e.value) and field in str(e.value), (key, path, str(e.value))


def test_ackermann_protects_its_own_keys():
    robot, site = load_profiles(REPO, "hunter_se", "area_3p2x4p6_20261127")
    keys = {(k, p) for k, p, _ in owned_keys(Layout(REPO), robot, site)}
    assert ("hybrid_astar", ("minimum_turning_radius",)) in keys and ("cmd_gate", ("min_vx",)) in keys
    assert ("pure_pursuit", ("max_curvature",)) in keys


PINNED = [(p, f, i) for p, f, i in [
    ({"modules__pure_pursuit": {"max_angular_vel": 1.0}}, "modules.pure_pursuit.max_angular_vel",
     "kinematics.max_angular"),
    ({"modules__cmd_gate": {"max_vx": 0.5}}, "modules.cmd_gate.max_vx", "kinematics.max_linear"),
    ({"modules__hdl": {"transform": {"lidar_to_base_link": {"x": 0.1}}}},
     "modules.hdl.transform.lidar_to_base_link", "sensors.lidar.mount"),
    ({"modules__super_lio": {"lio.extrinsic.odom_robo": [0, 0, 0, 0, 0, 0]}},
     "modules.super_lio.lio.extrinsic.odom_robo", "sensors.lidar"),
    ({"modules__astar_planner": {"robot_radius": 0.3}}, "modules.astar_planner.robot_radius", "base.footprint"),
    ({"modules__loc_refine": {"map_pcd": "/x.pcd"}}, "modules.loc_refine.map_pcd", "map.pcd"),
    ({"chassis__params": {"port": "can0", "max_v": 1.0}}, "chassis.params.max_v", "kinematics.max_linear"),
]]


@pytest.mark.parametrize("patch,field,instead", PINNED)
def test_pinned_override_messages(patch, field, instead):
    robot = golden.tracer_with(**patch)
    site = load_site(golden.SITE)
    with pytest.raises(ProfileError) as e:
        assemble_configs(robot, site, {}, REPO)
    msg = str(e.value)
    assert "robots/tracer_mini/robot.yaml" in msg and field in msg, msg
    assert "is derived from the profile; set" in msg and instead in msg, msg
    # and it is today's message
    with pytest.raises(ProfileError) as t:
        render_configs(golden.tracer_with(**patch), site, {}, REPO)
    assert msg == str(t.value)


@pytest.mark.parametrize("patch,field", [
    ({"modules__pure_pursit": {"lookahead_dist": 0.7}}, "modules.pure_pursit"),
    ({"modules__pure_pursuit": {"lookahed_dist": 0.7}}, "modules.pure_pursuit.lookahed_dist"),
    ({"modules__pure_pursuit": {"lookahead_dist": "far"}}, "modules.pure_pursuit.lookahead_dist"),
    ({"modules__hdl": {"ndt": 1.0}}, "modules.hdl.ndt"),
    ({"modules__cloud_to_scan": {"z_min": 0.2}}, "modules.cloud_to_scan"),
    ({"chassis__params": {"port": "can0", "prot": "can0"}}, "chassis.params.prot"),
    ({"chassis__params": {}}, "chassis.params.port"),
    ({"sensors__lidar__imu_accel_unit": "furlongs"}, "sensors.lidar.imu_accel_unit"),
    ({"sensors__lidar__network": {"host_ip": "10.0.0.1"}}, "sensors.lidar.network.lidar_ip"),
])
def test_bad_override_names_the_field(patch, field):
    site = load_site(golden.SITE)
    with pytest.raises(ProfileError) as e:
        assemble_configs(golden.tracer_with(**patch), site, {}, REPO)
    assert field in str(e.value), str(e.value)
    assert isinstance(_call(render_configs, golden.tracer_with(**patch), site, {}, REPO), ProfileError)


def test_unknown_module_lists_the_selected_modules_tuning_names():
    site = load_site(golden.SITE)
    with pytest.raises(ProfileError, match=r"modules\.nope: unknown module \(known: ") as e:
        assemble_configs(golden.tracer_with(modules__nope={"a": 1}), site, {}, REPO)
    known = str(e.value).split("known: ")[1].rstrip(")").split(", ")
    assert known == sorted(known)
    assert set(known) == set(_MODULES) - {"hybrid_astar"}      # tracer_mini is differential


def test_tuning_the_other_planner_is_the_planner_message():
    site = load_site(golden.SITE)
    with pytest.raises(ProfileError, match="this robot's planner is astar_planner") as e:
        assemble_configs(golden.tracer_with(modules__hybrid_astar={"x": 1}), site, {}, REPO)
    with pytest.raises(ProfileError) as t:
        render_configs(golden.tracer_with(modules__hybrid_astar={"x": 1}), site, {}, REPO)
    assert str(e.value) == str(t.value)
    robot, site2 = load_profiles(REPO, "hunter_se", "area_3p2x4p6_20261127")
    robot["modules"]["astar_planner"] = {"x": 1}
    with pytest.raises(ProfileError, match="this robot's planner is hybrid_astar"):
        assemble_configs(robot, site2, {}, REPO)


def test_pipeline_choice_selects_the_configs():
    robot, site = load_profiles(REPO, "tracer_mini", "garage_20261121")
    robot["modules"].pop("astar_planner", None)       # the profile's tuning of the planner the pipeline replaces
    got = assemble_configs(robot, site, {}, REPO, pipeline={"path_source": "hybrid_astar"})
    assert "hybrid_astar.json" in got and "astar_planner.json" not in got
    assert default_pipeline(robot)["path_source"] == "astar_planner"


def test_assembling_does_not_mutate_the_profile():
    robot, site = load_profiles(REPO, "tracer_mini", "garage_20261121")
    before = copy.deepcopy(robot)
    assemble_configs(robot, site, {}, REPO)
    assert robot == before


# --- plan 4 (fac091d): the profile fields it added ---

def _merge(dst, patch):
    for k, v in patch.items():
        if isinstance(v, dict) and isinstance(dst.get(k), dict):
            _merge(dst[k], v)
        else:
            dst[k] = copy.deepcopy(v)


@pytest.mark.parametrize("robot,site", [("tracer_mini", "garage_20261121"), ("hunter_se", "area_3p2x4p6_20261127")])
@pytest.mark.parametrize("patch", [
    {"base": {"stop_zone_margin": 0.2, "plan_clearance": 0.1}},
    {"kinematics": {"max_reverse": 0.2}},                                  # a differential car's min_vx (W6)
    {"obstacles": {"angle_min": -2.0, "angle_max": 2.0}},
], ids=["margins", "max-reverse", "obstacle-angles"])
@pytest.mark.parametrize("flow", ["nav", "localization"])
def test_plan4_config_fields(robot, site, patch, flow):
    r, s = load_profiles(REPO, robot, site)
    _merge(r, patch)
    want, got = both(REPO, r, s, flow)
    assert not isinstance(want, ProfileError), want
    _same(want, got)


def test_xyzi_lidar_is_refused_like_today(tmp_path):
    from test_point_formats import _xyzi_package
    layout, robot = _xyzi_package(tmp_path)
    site = load_site(os.path.join(REPO, "sites", "garage_20261121", "site.yaml"))
    for flow in ("nav", "mapping"):
        s = None if flow == "mapping" else site
        want, got = both(layout, robot, s, flow)
        assert isinstance(want, ProfileError) and "declares point_format XYZI" in str(want), want
        assert isinstance(got, ProfileError) and str(got) == str(want), (str(got), str(want))


# --- the U-turn (db066e4): Ackermann-only defaults, modules.sim2d, the planner's tuning ---

def _block_values(m, key):
    """The values of the config entry's extra_defaults blocks, by their kinematics condition."""
    return {tuple(b["when"]["kinematics"]): b["values"] for b in m["config"][key].get("extra_defaults") or []}


def test_ackermann_defaults_are_render_configs_copy():
    # U6: the pure_pursuit description carries ACKERMANN_DEFAULTS["pure_pursuit"] verbatim (until Task 6 makes
    # render_configs a forward and the copy in render_configs goes)
    from profile_lib.modules import load_module
    from profile_lib.render_configs import ACKERMANN_DEFAULTS
    m = load_module(Layout(REPO), "pure_pursuit", load_types([REPO]))
    got = _block_values(m, "pure_pursuit")
    want = ACKERMANN_DEFAULTS["pure_pursuit"]
    assert list(got) == [("ackermann",)]
    assert got[("ackermann",)] == want
    assert {k: type(v) for k, v in got[("ackermann",)].items()} == {k: type(v) for k, v in want.items()}
    assert set(ACKERMANN_DEFAULTS) == {"pure_pursuit"}      # no other module has Ackermann-only keys to copy


@pytest.mark.parametrize("flow", ["nav", "localization"])
def test_ackermann_keys_tunable_through_the_assembler(flow):
    robot, site = load_profiles(REPO, "hunter_se", "area_3p2x4p6_20261127")
    robot["modules"]["pure_pursuit"] = dict(robot["modules"].get("pure_pursuit") or {}, cusp_dwell_s=0.8,
                                            replan_at_cusp=False, final_heading_replans=1)
    want, got = both(REPO, robot, site, flow)
    _same(want, got)
    pp = got["pure_pursuit.json"]
    assert (pp["cusp_dwell_s"], pp["replan_at_cusp"], pp["final_heading_replans"], pp["publish_phase"]) == \
        (0.8, False, 1, True)
    robot["modules"]["pure_pursuit"]["cusp_latch"] = 1          # a number where the default is true/false
    want, got = both(REPO, robot, site, flow)
    assert isinstance(got, ProfileError) and str(got) == str(want), (got, want)
    assert "modules.pure_pursuit.cusp_latch: expected true/false" in str(got)


@pytest.mark.parametrize("key", ["replan_at_cusp", "publish_phase", "cusp_dwell_s"])
def test_differential_naming_an_ackermann_key_is_refused_by_the_assembler(key):
    robot, site = load_profiles(REPO, "tracer_mini", "garage_20261121")
    robot["modules"]["pure_pursuit"] = dict(robot["modules"].get("pure_pursuit") or {}, **{key: True})
    want, got = both(REPO, robot, site, "nav")
    assert isinstance(got, ProfileError), sorted(got)
    assert str(got) == "%s: modules.pure_pursuit.%s: only an Ackermann robot (kinematics.type: ackermann) has this " \
                       "key" % ("robots/tracer_mini/robot.yaml", key)
    assert str(got) == str(want)


def test_differential_configs_have_no_ackermann_keys():
    from profile_lib.render_configs import ACKERMANN_DEFAULTS
    robot, site = load_profiles(REPO, "tracer_mini", "garage_20261121")
    pp = assemble_configs(robot, site, {}, REPO)["pure_pursuit.json"]
    assert not set(ACKERMANN_DEFAULTS["pure_pursuit"]) & set(pp)


def test_hunter_change_penalty_flows_through_modules_hybrid_astar():
    robot, site = load_profiles(REPO, "hunter_se", "area_3p2x4p6_20261127")
    assert robot["modules"]["hybrid_astar"]["change_penalty"] == 3.0
    assert assemble_configs(robot, site, {}, REPO)["hybrid_astar.json"]["change_penalty"] == 3.0


SIM2D_REALISM = {"actuator": {"latency_s": 0.1, "steer_zero_at_stop": True, "v_gain": 0.9},
                 "pose_error": {"drift_xy": 0.025, "tau_s": 1.0, "seed": 3}}


@pytest.mark.parametrize("robot,site", TREE)
def test_sim2d_realism_equal_through_the_assembler(robot, site):
    r, s = load_profiles(REPO, robot, site)
    r["modules"]["sim2d"] = copy.deepcopy(SIM2D_REALISM)
    want, got = both(REPO, r, s, "nav")
    _same(want, got)
    assert {k: got["sim2d.json"][k] for k in SIM2D_REALISM} == SIM2D_REALISM


def test_new_format_profile_keeps_its_sim2d_realism(tmp_path):
    from test_sensors_pipeline import make_pkg, render_files
    import json
    import yaml as _yaml

    def realism(doc):
        doc["modules"]["sim2d"] = _yaml.safe_load("actuator: {latency_s: 0.1, steer_zero_at_stop: true, v_gain: 0.9}\n"
                                                  "pose_error: {drift_xy: 0.025, tau_s: 1, seed: 3}")
    layout = make_pkg(tmp_path, None, {"localization": "lio3d_hdl", "mapper": "super_lio_map"}, robot="tracer_p",
                      patch=realism)
    robot, site = load_profiles(layout, "tracer_p", "garage_20261121")
    from profile_lib.assemble import is_legacy_profile
    assert not is_legacy_profile(robot, layout)
    sim = assemble_configs(robot, site, {}, layout)["sim2d.json"]
    assert {k: sim[k] for k in SIM2D_REALISM} == SIM2D_REALISM
    assert json.loads(render_files(layout, "tracer_p")["gen/sim2d.json"])["pose_error"] == SIM2D_REALISM["pose_error"]
