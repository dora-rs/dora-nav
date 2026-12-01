"""Node configs assembled from module descriptions (profile_lib/assemble.py assemble_configs, nav modules P1a
Task 9, P1b Task 6): for every robot, site and flow of the render matrix they equal the render baseline
tests/render_baseline/<BASELINE>/ (made by the template renderer's render_configs / render_mapping_configs at 90c80de),
a profile variant changes them exactly as it did then, a refused case gets the message it got then (pre_switch.py),
and every derived key stays protected from modules.<tuning name>. With NAV_TEST_PACKAGES_DIR the package cases are held
to their committed oracle (package_oracle.py), or skipped with the reason."""
import copy
import difflib
import os

import pytest

import package_oracle
import pre_switch
import test_golden_configs as golden
from legacy_derive import _DERIVE
from profile_lib import derive
from profile_lib.assemble import _select, assemble_configs, default_pipeline, legacy_ctx
from profile_lib.layout import Layout
from profile_lib.matrix import BASELINE, MAP_DIR, case_dirname, normalize_text, tree_cases
from profile_lib.render_configs import _MODULES, _PLANNERS, _grow, dumps_config, render_configs
from profile_lib.schema import ProfileError, load_robot, load_site
from profile_lib.types import load_types
from render import load_profiles

REPO = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", "..", ".."))
TREE = sorted({(c.robot, c.site) for c in tree_cases() if c.flow == "nav"})
BASELINE_DIR = os.path.join(REPO, "tests", "render_baseline", BASELINE)
NOT_CONFIGS = {"bridge.json", "bringup.env", "ports.json"}      # gen/ files of a render that render_bridge / render_bringup_env write


def _cases():
    """The tree's cases, and with NAV_TEST_PACKAGES_DIR the package cases (their oracle: package_oracle)."""
    return tree_cases() + package_oracle.cases()


def _layout(case):
    package = os.path.join(package_oracle.packages_dir(), case.package) if case.package else None
    return Layout(REPO, package, "/nonexistent-workspace" if package else None)


def _call(fn, *args, **kw):
    try:
        return fn(*args, **kw)
    except ProfileError as e:
        return e


def assembled(robot, site, layout, flow, **kw):
    return _call(assemble_configs, robot, site, {}, layout, flow=flow,
                 map_dir=MAP_DIR if flow == "mapping" else None, **kw)


def texts(files, layout):
    """{gen/ file: its bytes as render.py writes them, roots as matrix.normalize_text writes them}."""
    roots = {"@CORE@": REPO, "@PKG@": layout.package}
    return {name: normalize_text(dumps_config(name, doc), roots) for name, doc in files.items()}


def baseline_configs(case):
    """{gen/ file: text} of a case in the baseline, without bridge.json and bringup.env."""
    case_dir = package_oracle.oracle_dir(case) if case.package else os.path.join(BASELINE_DIR, case_dirname(case))
    d = os.path.join(case_dir, "gen")
    out = {}
    for name in sorted(set(os.listdir(d)) - NOT_CONFIGS):
        with open(os.path.join(d, name)) as f:
            out[name] = f.read()
    return out


def _same(want, got):
    assert not isinstance(got, ProfileError), "the baseline renders; the assembler refuses: %s" % got
    assert sorted(got) == sorted(want)
    for name in want:
        assert got[name] == want[name], name


def delta(a, b):
    return [ln for ln in difflib.unified_diff(a.splitlines(), b.splitlines(), lineterm="", n=0)
            if not ln.startswith(("---", "+++"))]


@pytest.mark.parametrize("case", _cases(), ids=str)
def test_assembled_configs_equal_baseline(case):
    if case.package and package_oracle.skip_reason(case):
        pytest.skip(package_oracle.skip_reason(case))
    layout = _layout(case)
    robot, site = load_profiles(layout, case.robot, None if case.flow == "mapping" else case.site)
    got = assembled(robot, site, layout, case.flow)
    _same(baseline_configs(case), got if isinstance(got, ProfileError) else texts(got, layout))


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
        got = assembled(robot, site, REPO, flow)
        assert isinstance(got, ProfileError), sorted(got)
        assert str(got) == pre_switch.CONFIG_ERRORS["rig without imu %s" % flow]


def test_mapping_needs_an_absolute_map_dir():
    robot, _ = load_profiles(REPO, "tracer_mini", None)
    for bad in (None, "relative/dir", "/a\nb"):
        got = _call(assemble_configs, copy.deepcopy(robot), None, {}, REPO, flow="mapping", map_dir=bad)
        assert isinstance(got, ProfileError) and str(got) == pre_switch.CONFIG_ERRORS["mapping map_dir %r" % bad], bad


def test_mapping_ignores_tuning_of_modules_it_does_not_run():
    # the mapping render reads only modules.super_lio (as the template renderer did); the other keys are not looked at
    def tune(r):
        r["modules"]["pure_pursuit"] = {"lookahead_dist": 0.7}
        r["modules"]["nope"] = {"x": 1}
    robot, _ = _patched("tracer_mini", None, tune)
    got = assembled(robot, None, REPO, "mapping")
    case = [c for c in tree_cases() if c.robot == "tracer_mini" and c.flow == "mapping"][0]
    _same(baseline_configs(case), got if isinstance(got, ProfileError) else texts(got, Layout(REPO)))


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
    """The descriptions derive exactly the keys the template renderer's _DERIVE (legacy_derive) protected, with the
    same source fields."""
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
    # and it is the template renderer's message
    assert msg == pre_switch.CONFIG_ERRORS["override %s" % field]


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
    assert str(e.value) == pre_switch.CONFIG_ERRORS["other planner tracer"]
    robot, site2 = load_profiles(REPO, "hunter_se", "area_3p2x4p6_20261127")
    robot["modules"]["astar_planner"] = {"x": 1}
    with pytest.raises(ProfileError, match="this robot's planner is hybrid_astar") as e:
        assemble_configs(robot, site2, {}, REPO)
    assert str(e.value) == pre_switch.CONFIG_ERRORS["other planner hunter"]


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
@pytest.mark.parametrize("pid,patch", [
    ("margins", {"base": {"stop_zone_margin": 0.2, "plan_clearance": 0.1}}),
    ("max-reverse", {"kinematics": {"max_reverse": 0.2}}),                 # a differential car's min_vx (W6)
    ("obstacle-angles", {"obstacles": {"angle_min": -2.0, "angle_max": 2.0}}),
], ids=["margins", "max-reverse", "obstacle-angles"])
@pytest.mark.parametrize("flow", ["nav", "localization"])
def test_plan4_config_fields(robot, site, pid, patch, flow):
    # the variant changes the baseline case's files exactly as the template renderer's render_configs did
    case = [c for c in tree_cases() if c.robot == robot and c.flow == flow][0]
    r, s = load_profiles(REPO, robot, site)
    base = texts(assembled(copy.deepcopy(r), s, REPO, flow), Layout(REPO))
    _same(baseline_configs(case), base)
    _merge(r, patch)
    got = assembled(r, s, REPO, flow)
    assert not isinstance(got, ProfileError), got
    got = texts(got, Layout(REPO))
    assert sorted(got) == sorted(base)
    assert {k: delta(base[k], got[k]) for k in sorted(base) if base[k] != got[k]} == \
        pre_switch.CONFIG_DELTAS["%s %s %s" % (robot, pid, flow)]


def test_xyzi_lidar_is_refused_like_today(tmp_path):
    from test_point_formats import _xyzi_package
    layout, robot = _xyzi_package(tmp_path)
    site = load_site(os.path.join(REPO, "sites", "garage_20261121", "site.yaml"))
    for flow in ("nav", "mapping"):
        s = None if flow == "mapping" else site
        got = assembled(copy.deepcopy(robot), s, layout, flow)
        assert isinstance(got, ProfileError) and "declares point_format XYZI" in str(got), got
        assert str(got) == pre_switch.CONFIG_ERRORS["xyzi %s" % flow], str(got)


# --- the U-turn (db066e4): Ackermann-only defaults, modules.sim2d, the planner's tuning ---

def _block_values(m, key):
    """The values of the config entry's extra_defaults blocks, by their kinematics condition."""
    return {tuple(b["when"]["kinematics"]): b["values"] for b in m["config"][key].get("extra_defaults") or []}


def _case_of(robot, flow):
    return [c for c in tree_cases() if c.robot == robot and c.flow == flow][0]


def test_ackermann_defaults_are_the_template_renderers():
    # U6: the pure_pursuit description is the one source of the Ackermann-only keys; they are the template renderer's
    # render_configs.ACKERMANN_DEFAULTS (pre_switch), values and Python types alike, and no other description has any
    from profile_lib.modules import load_module
    types = load_types([REPO])
    m = load_module(Layout(REPO), "pure_pursuit", types)
    got = _block_values(m, "pure_pursuit")
    want = pre_switch.ACKERMANN_DEFAULTS["pure_pursuit"]
    assert list(got) == [("ackermann",)]
    assert got[("ackermann",)] == want
    assert {k: type(v) for k, v in got[("ackermann",)].items()} == {k: type(v) for k, v in want.items()}
    catalog = os.path.join(REPO, "modules", "_catalog")
    names = [os.path.splitext(f)[0] for d in (catalog, os.path.join(catalog, "spine")) for f in sorted(os.listdir(d))
             if f.endswith(".yaml")]
    configs = {n: load_module(Layout(REPO), n, types).get("config") or {} for n in names}
    with_extra = {n for n, c in configs.items() if any(e.get("extra_defaults") for e in c.values())}
    assert with_extra == set(pre_switch.ACKERMANN_DEFAULTS) == {"pure_pursuit"}


@pytest.mark.parametrize("flow", ["nav", "localization"])
def test_ackermann_keys_tunable_through_the_assembler(flow):
    robot, site = load_profiles(REPO, "hunter_se", "area_3p2x4p6_20261127")
    base = texts(assembled(copy.deepcopy(robot), site, REPO, flow), Layout(REPO))
    _same(baseline_configs(_case_of("hunter_se", flow)), base)
    robot["modules"]["pure_pursuit"] = dict(robot["modules"].get("pure_pursuit") or {}, cusp_dwell_s=0.8,
                                            replan_at_cusp=False, final_heading_replans=1)
    got = assembled(copy.deepcopy(robot), site, REPO, flow)
    assert not isinstance(got, ProfileError), got
    pp = got["pure_pursuit.json"]
    assert (pp["cusp_dwell_s"], pp["replan_at_cusp"], pp["final_heading_replans"], pp["publish_phase"]) == \
        (0.8, False, 1, True)
    got = texts(got, Layout(REPO))       # and the files change exactly as the template renderer's did
    assert {k: delta(base[k], got[k]) for k in sorted(base) if base[k] != got[k]} == \
        pre_switch.CONFIG_DELTAS["hunter_se ackermann-tuning %s" % flow]
    robot["modules"]["pure_pursuit"]["cusp_latch"] = 1          # a number where the default is true/false
    got = assembled(robot, site, REPO, flow)
    assert isinstance(got, ProfileError), got
    assert str(got) == pre_switch.CONFIG_ERRORS["hunter_se ackermann key of another kind %s" % flow]
    assert "modules.pure_pursuit.cusp_latch: expected true/false" in str(got)


@pytest.mark.parametrize("key", ["replan_at_cusp", "publish_phase", "cusp_dwell_s"])
def test_differential_naming_an_ackermann_key_is_refused_by_the_assembler(key):
    robot, site = load_profiles(REPO, "tracer_mini", "garage_20261121")
    robot["modules"]["pure_pursuit"] = dict(robot["modules"].get("pure_pursuit") or {}, **{key: True})
    got = assembled(robot, site, REPO, "nav")
    assert isinstance(got, ProfileError), sorted(got)
    assert str(got) == "%s: modules.pure_pursuit.%s: only an Ackermann robot (kinematics.type: ackermann) has this " \
                       "key" % ("robots/tracer_mini/robot.yaml", key)
    assert str(got) == pre_switch.CONFIG_ERRORS["ackermann key on a differential robot %s" % key]


def test_differential_configs_have_no_ackermann_keys():
    robot, site = load_profiles(REPO, "tracer_mini", "garage_20261121")
    pp = assemble_configs(robot, site, {}, REPO)["pure_pursuit.json"]
    assert not set(pre_switch.ACKERMANN_DEFAULTS["pure_pursuit"]) & set(pp)


def test_hunter_change_penalty_flows_through_modules_hybrid_astar():
    robot, site = load_profiles(REPO, "hunter_se", "area_3p2x4p6_20261127")
    assert robot["modules"]["hybrid_astar"]["change_penalty"] == 3.0
    assert assemble_configs(robot, site, {}, REPO)["hybrid_astar.json"]["change_penalty"] == 3.0


SIM2D_REALISM = {"actuator": {"latency_s": 0.1, "steer_zero_at_stop": True, "v_gain": 0.9},
                 "pose_error": {"drift_xy": 0.025, "tau_s": 1.0, "seed": 3}}


@pytest.mark.parametrize("robot,site", TREE)
def test_sim2d_realism_equal_through_the_assembler(robot, site):
    # the realism groups change sim2d.json exactly as the template renderer's render_configs did, nothing else
    r, s = load_profiles(REPO, robot, site)
    base = texts(assembled(copy.deepcopy(r), s, REPO, "nav"), Layout(REPO))
    _same(baseline_configs(_case_of(robot, "nav")), base)
    r["modules"]["sim2d"] = copy.deepcopy(SIM2D_REALISM)
    got = assembled(r, s, REPO, "nav")
    assert not isinstance(got, ProfileError), got
    assert {k: got["sim2d.json"][k] for k in SIM2D_REALISM} == SIM2D_REALISM
    got = texts(got, Layout(REPO))
    assert {k: delta(base[k], got[k]) for k in sorted(base) if base[k] != got[k]} == \
        pre_switch.CONFIG_DELTAS["%s sim2d-realism nav" % robot]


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
    assert robot["pipeline"]                  # a profile with a pipeline:, not one of the baseline's
    sim = assemble_configs(robot, site, {}, layout)["sim2d.json"]
    assert {k: sim[k] for k in SIM2D_REALISM} == SIM2D_REALISM
    assert json.loads(render_files(layout, "tracer_p")["gen/sim2d.json"])["pose_error"] == SIM2D_REALISM["pose_error"]


# --- feature/hunter-se 1bdb95d: the scan self filter and the planner's start escape ---

HUNTER = ("hunter_se", "area_3p2x4p6_20261127")
TRACER = ("tracer_mini", "garage_20261121")
POLY = [[0.1, 0.1], [0.1, -0.1], [-0.1, 0.0]]       # test_p4_params.test_start_escape_tunable_but_its_footprint_derived


def _set_margin(margin):
    return lambda r: r["obstacles"].__setitem__("self_filter_margin", margin)


def _drop_margin(r):
    r["obstacles"].pop("self_filter_margin")


@pytest.mark.parametrize("robot,site,patch", [
    HUNTER + (None,), HUNTER + (_drop_margin,), TRACER + (None,), TRACER + (_set_margin(0.05),),
    ("ref_ackermann", "sim_box_3p2x4p6", None),
], ids=["hunter_se", "hunter_se-without-margin", "tracer_mini", "tracer_mini-margin-0.05", "ref_ackermann"])
def test_self_filter_only_with_a_margin_and_before_desired_linear_vel(robot, site, patch):
    # pure_pursuit's self_filter is derived (the footprint grown by obstacles.self_filter_margin) only when the profile
    # gives the margin; in the description's derive list it comes after stop_zone and before desired_linear_vel, as in
    # 1bdb95d's _derive_pure_pursuit
    r, s = load_profiles(REPO, robot, site)
    if patch:
        patch(r)
    pp = assemble_configs(copy.deepcopy(r), s, {}, REPO)["pure_pursuit.json"]
    paths = [p for k, p, _ in owned_keys(Layout(REPO), r, s) if k == "pure_pursuit"]
    margin = r["obstacles"].get("self_filter_margin")
    if margin is None:
        assert "self_filter" not in pp and ("self_filter",) not in paths
        return
    assert pp["self_filter"] == _grow(r["base"]["footprint"], margin)
    i = paths.index(("self_filter",))
    assert paths[i - 1] == ("stop_zone",) and paths[i + 1] == ("desired_linear_vel",), paths


def test_start_escape_footprint_in_every_hybrid_astar_render():
    # every hybrid_astar.json the matrix renders (the tree's, and the packages' with NAV_TEST_PACKAGES_DIR) has the
    # start escape: start_escape_footprint = the footprint grown by base.stop_zone_margin; start_escape_m tunable
    seen = set()
    for case in _cases():
        if case.flow == "mapping" or (case.package and package_oracle.skip_reason(case)):
            continue
        layout = _layout(case)
        robot, site = load_profiles(layout, case.robot, case.site)
        got = assembled(robot, site, layout, case.flow)
        assert not isinstance(got, ProfileError), got
        if "hybrid_astar.json" in got:
            ha = got["hybrid_astar.json"]
            assert ha["start_escape_footprint"] == _grow(robot["base"]["footprint"], robot["base"]["stop_zone_margin"])
            assert ha["start_escape_m"] == 1.0
            seen.add(case.robot)
    assert {"hunter_se", "ref_ackermann"} <= seen
    # a differential robot whose pipeline chooses the Hybrid-A* planner: the same derivation
    robot, site = load_profiles(REPO, *TRACER)
    robot["modules"].pop("astar_planner", None)
    ha = assemble_configs(robot, site, {}, REPO, pipeline={"path_source": "hybrid_astar"})["hybrid_astar.json"]
    assert ha["start_escape_footprint"] == _grow(robot["base"]["footprint"], 0.10)


def _tune(**modules):
    return lambda r: _merge(r, {"modules": modules})


def _both(*patches):
    return lambda r: [p(r) for p in patches]


SET_ESCAPE = _tune(hybrid_astar={"start_escape_footprint": POLY})
SET_FILTER = _tune(pure_pursuit={"self_filter": POLY})
# the refused case (pre_switch.CONFIG_ERRORS, captured from 1bdb95d) -> (robot, site, patch, derived): a derived key
# gets "is derived from the profile; set <field> instead"; self_filter without the margin is not derived and not in
# pure_pursuit's default file, so it is an "unknown key"
REFUSED = {
    "hunter_se modules.hybrid_astar.start_escape_footprint": HUNTER + (SET_ESCAPE, True),
    "ref_ackermann modules.hybrid_astar.start_escape_footprint": ("ref_ackermann", "sim_box_3p2x4p6", SET_ESCAPE, True),
    "hunter_se modules.pure_pursuit.self_filter": HUNTER + (SET_FILTER, True),
    "tracer_mini with self_filter_margin modules.pure_pursuit.self_filter":
        TRACER + (_both(_set_margin(0.05), SET_FILTER), True),
    "hunter_se without self_filter_margin modules.pure_pursuit.self_filter":
        HUNTER + (_both(_drop_margin, SET_FILTER), False),
    "tracer_mini modules.pure_pursuit.self_filter": TRACER + (SET_FILTER, False),
}


@pytest.mark.parametrize("key", sorted(REFUSED))
@pytest.mark.parametrize("flow", ["nav", "localization"])
def test_a_profile_cannot_set_the_self_filter_or_the_start_escape_footprint(key, flow):
    robot, site, patch, derived = REFUSED[key]
    r, s = load_profiles(REPO, robot, site)
    patch(r)
    got = assembled(r, s, REPO, flow)
    assert isinstance(got, ProfileError), sorted(got)
    assert str(got) == pre_switch.CONFIG_ERRORS[key]          # 1bdb95d's message, byte for byte
    assert ("is derived from the profile; set base.footprint / " in str(got)) is derived
    assert ("unknown key" in str(got)) is not derived


SELF_FILTER_VARIANTS = {   # the variant (pre_switch.CONFIG_DELTAS, captured from the base renderer) -> (robot, site, patch)
    "tracer_mini self-filter-margin nav": TRACER + (_set_margin(0.05),),
    "hunter_se no-self-filter-margin nav": HUNTER + (_drop_margin,),
    "hunter_se sim2d-self-points nav":
        HUNTER + (lambda r: r["modules"].__setitem__("sim2d", {"self_points": {"points": [[-0.16, -0.08]],
                                                                               "dropout": 0.5}}),),
    "hunter_se start-escape-off nav": HUNTER + (_tune(hybrid_astar={"start_escape_m": 0.0}),),
}


@pytest.mark.parametrize("key", sorted(SELF_FILTER_VARIANTS))
def test_self_filter_and_start_escape_variants_change_the_files_as_the_base_did(key):
    # the baseline case renders the baseline; the variant changes its files exactly as 1bdb95d's render_configs did
    robot, site, patch = SELF_FILTER_VARIANTS[key]
    r, s = load_profiles(REPO, robot, site)
    base = texts(assembled(copy.deepcopy(r), s, REPO, "nav"), Layout(REPO))
    _same(baseline_configs(_case_of(robot, "nav")), base)
    patch(r)
    got = assembled(r, s, REPO, "nav")
    assert not isinstance(got, ProfileError), got
    got = texts(got, Layout(REPO))
    assert sorted(got) == sorted(base)
    assert {k: delta(base[k], got[k]) for k in sorted(base) if base[k] != got[k]} == pre_switch.CONFIG_DELTAS[key]


def test_new_format_profile_with_self_points_and_a_self_filter_margin(tmp_path):
    # modules.sim2d.self_points (a sim2d group, schema.NOT_MODULE_TUNINGS) and obstacles.self_filter_margin in a
    # profile with a pipeline: gen/sim2d.json has both self_points and scan.self_filter, and every self-filter file
    # equals the same profile's without a pipeline (old-format)
    from test_sensors_pipeline import make_pkg, render_files
    import json

    def body(doc):
        doc["modules"]["sim2d"] = {"self_points": {"points": [[-0.16, -0.08]], "dropout": 0.5}}
        doc.setdefault("obstacles", {})["self_filter_margin"] = 0.05
    new = make_pkg(tmp_path / "new", None, {"localization": "lio3d_hdl", "mapper": "super_lio_map"},
                   robot="tracer_p", patch=body)
    old = make_pkg(tmp_path / "old", None, None, robot="tracer_p", patch=body)
    robot, site = load_profiles(new, "tracer_p", "garage_20261121")
    assert robot["pipeline"] and robot["modules"]["sim2d"]["self_points"]["dropout"] == 0.5
    got = assemble_configs(robot, site, {}, new)
    want = _grow(robot["base"]["footprint"], 0.05)
    assert got["sim2d.json"]["self_points"] == {"points": [[-0.16, -0.08]], "dropout": 0.5}
    assert got["sim2d.json"]["scan"] == {"self_filter": want}
    assert got["cloud_to_scan.json"]["self_filter"] == want and got["pure_pursuit.json"]["self_filter"] == want
    legacy_robot, legacy_site = load_profiles(old, "tracer_p", "garage_20261121")
    assert not legacy_robot.get("pipeline")                  # old-format: sensors.lidar / sensors.imu, no pipeline
    legacy = assemble_configs(legacy_robot, legacy_site, {}, old)
    for name in ("sim2d.json", "cloud_to_scan.json", "pure_pursuit.json"):
        assert got[name] == legacy[name], name
    sim = json.loads(render_files(new, "tracer_p")["gen/sim2d.json"])        # and through render.py
    assert (sim["self_points"], sim["scan"]) == (got["sim2d.json"]["self_points"], {"self_filter": want})
