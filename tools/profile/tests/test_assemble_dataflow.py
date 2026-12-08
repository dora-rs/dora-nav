"""The dataflow assembled from module descriptions (profile_lib/assemble.py, nav modules P1a Task 8, P1b Task 6): for
every robot, site and flow of the render matrix it equals the render baseline tests/render_baseline/<BASELINE>/ (made by
the template renderer of feature/hunter-se 90c80de) once comments are stripped (decision 2); a profile variant outside
the baseline differs from its baseline case exactly as the template renderer's did, and a refused case gets the
template renderer's message (pre_switch.py). With NAV_TEST_PACKAGES_DIR the package cases are held to their committed
oracle (package_oracle.py), or skipped with the reason."""
import builtins
import copy
import difflib
import os
import shutil

import pytest
import yaml

import package_oracle
import pre_switch
import test_golden_dataflow as golden
from profile_lib.assemble import (FLOW_ROLES, LOGGER_ROLE_PORTS, ORDER, assemble_dataflow, default_pipeline,
                                  legacy_ctx, legacy_instances, plan)
from profile_lib.layout import Layout
from profile_lib.matrix import BASELINE, MAP_DIR, case_dirname, normalize_text, strip_comments, tree_cases
from profile_lib.render_dataflow import NAV_LOGGER_PATH, nav_logger_path
from profile_lib.schema import ProfileError, load_robot, load_site
from render import load_profiles

REPO = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", "..", ".."))
TREE_ROBOTS = sorted({c.robot for c in tree_cases()})
BASELINE_DIR = os.path.join(REPO, "tests", "render_baseline", BASELINE)


def _cases():
    """The tree's cases, and with NAV_TEST_PACKAGES_DIR the package cases (their oracle: package_oracle)."""
    return tree_cases() + package_oracle.cases()


def _layout(core, case, workspace):
    """The layout render_case builds (matrix.py): the case's package, a workspace; workspace None: the tree alone."""
    package = os.path.join(package_oracle.packages_dir(), case.package) if case.package else None
    return Layout(core, package, workspace)


def _call(fn, *args, **kw):
    try:
        return fn(*args, **kw)
    except ProfileError as e:
        return e


def baseline_dataflow(case):
    """The dataflow of a case in the baseline (comments stripped; workspace paths as @CORE@ / @PKG@ / @WS@)."""
    d = package_oracle.oracle_dir(case) if case.package else os.path.join(BASELINE_DIR, case_dirname(case))
    (name,) = [f for f in os.listdir(d) if f.endswith(".gen.yml")]
    with open(os.path.join(d, name)) as f:
        return strip_comments(f.read())


def in_tree(text, robot, flow):
    """A workspace render's text as the render into the tree gives it: the tree's node paths relative to
    apps/<apps_dir>/ (../../..., render_dataflow.node_path) and nav_logger as nav_logger_path / NAV_LOGGER_PATH."""
    logger = nav_logger_path(robot) if flow == "nav" else NAV_LOGGER_PATH
    return text.replace("    path: @CORE@/apps/common/nav_logger.py", "    path: " + logger) \
        .replace("    path: @CORE@/", "    path: ../../")


def assembled(repo, case, tmp_path, workspace=True, robot_patch=None, **kw):
    """(robot, assemble_dataflow of one case, comments stripped, roots as matrix.normalize_text writes them), or
    (robot, the ProfileError raised)."""
    ws = str(tmp_path / "ws") if workspace else None
    layout = _layout(repo, case, ws)
    robot, site = load_profiles(layout, case.robot, None if case.flow == "mapping" else case.site)
    if robot_patch:
        robot_patch(robot)
    kw = dict(dict(flow=case.flow, map_dir=MAP_DIR if case.flow == "mapping" else None), **kw)
    got = _call(assemble_dataflow, copy.deepcopy(robot), copy.deepcopy(site), layout, **kw)
    if isinstance(got, ProfileError):
        return robot, got
    roots = {"@CORE@": repo, "@PKG@": layout.package, "@WS@": ws}
    return robot, strip_comments(normalize_text(got, roots))


def _diff(want, got):
    return "".join(difflib.unified_diff(want.splitlines(True), got.splitlines(True), "baseline", "assemble_dataflow"))


def _same(want, got):
    assert not isinstance(got, ProfileError), "the baseline renders; the assembler refuses: %s" % got
    assert got == want, "\n" + _diff(want, got)


def delta(a, b):
    """The unified diff from text a to text b, no context lines, without the file header (pre_switch's deltas)."""
    return [ln for ln in difflib.unified_diff(a.splitlines(), b.splitlines(), lineterm="", n=0)
            if not ln.startswith(("---", "+++"))]


def nodes(text):
    return {n["id"]: n for n in yaml.safe_load(text)["nodes"]}


def _case(robot, flow):
    return [c for c in tree_cases() if c.robot == robot and c.flow == flow][0]


def _assemble(robot, flow, **kw):
    c = _case(robot, flow)
    r, s = load_profiles(REPO, c.robot, None if flow == "mapping" else c.site)
    return assemble_dataflow(r, s, REPO, flow=flow, map_dir=MAP_DIR if flow == "mapping" else None, **kw)


# --- the matrix ---

@pytest.mark.parametrize("case", _cases(), ids=str)
def test_assembled_equals_baseline(case, tmp_path):
    if case.package and package_oracle.skip_reason(case):
        pytest.skip(package_oracle.skip_reason(case))
    # into a workspace (as the baseline was rendered: absolute node paths); a tree robot also into the tree (relative)
    want = baseline_dataflow(case)
    for workspace in (True, False) if case.package is None else (True,):
        robot, got = assembled(REPO, case, tmp_path, workspace=workspace)
        _same(want if workspace else in_tree(want, robot, case.flow), got)


# --- single cases ---

def test_lidar_without_imu_needs_separate_imu(tmp_path):
    def no_imu(robot):
        robot["sensors"]["imu"] = None
    for flow in ("nav", "localization", "mapping"):
        _, got = assembled(REPO, _case("sensor_rig_helios_wit", flow), tmp_path, workspace=False, robot_patch=no_imu)
        assert isinstance(got, ProfileError), got
        assert str(got) == pre_switch.DATAFLOW_ERRORS["rig without imu %s" % flow]
        assert "sensors.imu" in str(got) and "rslidar_helios16p" in str(got)


def test_mapping_super_lio_has_no_restart_policy():
    for robot in TREE_ROBOTS:
        n = nodes(_assemble(robot, "mapping"))
        assert "restart_policy" not in n["super_lio"], robot
        assert n["super_lio"]["args"] == "gen/super_lio_mapping.yaml"
        assert "navcmd" not in n


def test_localization_navcmd_has_only_status_inputs():
    for robot in TREE_ROBOTS:
        assert list(nodes(_assemble(robot, "localization"))["navcmd"]["inputs"]) == ["tick", "pose", "trust"], robot


def test_unknown_pipeline_module_is_an_error():
    with pytest.raises(ProfileError) as e:
        _assemble("tracer_mini", "nav", pipeline={"localization": "nope"})
    assert "pipeline.localization" in str(e.value) and "nope" in str(e.value), str(e.value)


def test_wrong_role_in_pipeline_is_an_error():
    with pytest.raises(ProfileError) as e:
        _assemble("tracer_mini", "nav", pipeline={"localization": "pure_pursuit"})
    msg = str(e.value)
    assert "pipeline.localization" in msg and "pure_pursuit" in msg and "tracker" in msg, msg


def test_assembler_writes_nothing(tmp_path, monkeypatch):
    case = _case("hunter_se", "nav")
    layout = _layout(REPO, case, str(tmp_path / "ws"))
    robot, site = load_profiles(layout, case.robot, case.site)
    first = assemble_dataflow(robot, site, layout)

    class NoEnv(dict):
        def _boom(self, *a, **k):
            raise AssertionError("the assembler read os.environ")
        __getitem__ = get = __contains__ = __iter__ = keys = items = values = __len__ = _boom

    real_open = builtins.open

    def read_only_open(file, mode="r", *a, **k):
        if any(c in mode for c in "wax+"):
            raise AssertionError("the assembler opened %s for writing" % file)
        return real_open(file, mode, *a, **k)

    with monkeypatch.context() as m:
        m.setattr(os, "environ", NoEnv())
        m.setattr(builtins, "open", read_only_open)
        again = assemble_dataflow(robot, site, layout)
    assert again == first
    assert not os.path.exists(str(tmp_path / "ws"))     # nothing written into the workspace either


# --- more of today's renders: the gateway, --log-dir, another chassis id ---

def _zenoh(robot):
    robot["nav_api"]["zenoh"] = {"listen": ["tcp/0.0.0.0:7460", "tcp/127.0.0.1:7460"],
                                 "token_file": "~/.config/dora-nav/nav_api_token", "max_goal_per_s": 2.0}


def _chassis_base(robot):
    robot["chassis"]["node_id"] = "base"


def same_variant(key, case, tmp_path, patch, **kw):
    """The variant's render differs from its baseline case exactly by pre_switch.DATAFLOW_DELTAS[key] (in the tree:
    with the tree's paths), and the unchanged profile renders as the baseline."""
    want = baseline_dataflow(case)
    for workspace in (True, False):
        robot, base = assembled(REPO, case, tmp_path, workspace=workspace)
        _, got = assembled(REPO, case, tmp_path, workspace=workspace, robot_patch=patch, **kw)
        assert not isinstance(got, ProfileError), got
        expect = pre_switch.DATAFLOW_DELTAS[key]
        if not workspace:
            want, expect = in_tree(want, robot, case.flow), [in_tree(ln, robot, case.flow) for ln in expect]
        _same(want, base)
        assert delta(base, got) == expect, (key, workspace)
    return got


@pytest.mark.parametrize("key,robot,flow,patch,kw", [
    ("gateway", "hunter_se", "nav", _zenoh, {}),
    ("chassis-id", "tracer_mini", "nav", _chassis_base, {}),
    ("tracer-log-dir", "tracer_mini", "localization", None, {"log_dir": "/data/logs/loc"}),
    ("rig-log-dir", "sensor_rig_helios_wit", "localization", None, {"log_dir": "/data/logs/loc"}),
    ("nav-log-dir", "go2_mid360", "nav", None, {"log_dir": "/data/logs/nav"}),
], ids=["gateway", "chassis-id", "tracer-log-dir", "rig-log-dir", "nav-log-dir"])
def test_variants_differ_from_the_baseline_as_before(key, robot, flow, patch, kw, tmp_path):
    same_variant(key, _case(robot, flow), tmp_path, patch, **kw)


def test_gateway_block_is_todays_text():
    r, s = load_profiles(REPO, "hunter_se", "area_3p2x4p6_20261127")
    _zenoh(r)
    text = assemble_dataflow(r, s, REPO)
    assert "    env:\n      NAV_ROBOT_ID: hunter\n" in text and "NAV_ZENOH_MAX_GOAL_PER_S: '2.0'" in text
    assert list(nodes(text))[-1] == "nav_api_zenoh"


# --- the errors today's tests pin: the same message from the assembler ---

@pytest.fixture
def scratch(tmp_path):
    """test_golden_dataflow's scratch copy of the inputs (robots, sites, templates), plus what the assembler reads:
    the module descriptions and the type registry."""
    root = tmp_path / "repo"
    for rel in ("robots", "sites", os.path.join("tools", "profile", "templates"), os.path.join("modules", "_catalog"),
                "types"):
        shutil.copytree(os.path.join(REPO, rel), str(root / rel))
    return root


def _params(test):
    (mark,) = [m for m in test.pytestmark if m.name == "parametrize"]
    return mark.args[1]


def _refuses_as_before(robot, repo, key):
    got = _call(assemble_dataflow, copy.deepcopy(robot), golden.site(), str(repo))
    assert isinstance(got, ProfileError), got
    # /2 adds one optional descriptor field; old validation still rejects the
    # same input at the same field. Keep the pre-switch snapshot immutable.
    expected = pre_switch.DATAFLOW_ERRORS[key].replace(
        '(known: name, kind, implemented, config, node,',
        '(known: execution, name, kind, implemented, config, node,')
    assert str(got) == expected


@pytest.mark.parametrize("name,path,value,field", _params(golden.test_bad_driver_node_block_names_file_and_field))
def test_bad_driver_node_block_same_error(scratch, name, path, value, field):
    golden.edit_yaml(golden.driver_file(scratch, name), golden._set(path, value))
    _refuses_as_before(golden.tracer(), scratch, "driver %s %s=%r" % (name, ".".join(path), value))


@pytest.mark.parametrize("kind,name,field", _params(golden.test_unimplemented_driver_refuses_dataflow))
def test_unimplemented_driver_same_error(scratch, kind, name, field):
    golden.edit_yaml(golden.driver_file(scratch, name), lambda d: d.update(implemented=False))
    _refuses_as_before(golden.tracer(), scratch, "unimplemented %s" % name)


@pytest.mark.parametrize("patch,field", _params(golden.test_bad_dataflow_names_are_errors))
def test_bad_names_same_error(patch, field):
    _refuses_as_before(golden.tracer_with(**patch), REPO, "names %r" % sorted(patch.items()))


def test_flow_and_dir_arguments_same_error():
    r, s = load_profiles(REPO, "tracer_mini", "garage_20261121")
    for key, kw, site in (("flow sim", {"flow": "sim"}, s),
                          ("mapping relative map_dir", {"flow": "mapping", "map_dir": "rel/dir"}, None),
                          ("mapping with a site", {"flow": "mapping", "map_dir": MAP_DIR}, s),
                          ("localization relative log_dir", {"flow": "localization", "log_dir": "x"}, s)):
        got = _call(assemble_dataflow, r, site, REPO, **kw)
        assert isinstance(got, ProfileError) and str(got) == pre_switch.DATAFLOW_ERRORS[key], (kw, got)


# --- descriptions other than the catalog's (scratch copies of the tree) ---

def _variant(root, base, name, fn):
    """modules/_catalog/<name>.yaml in the scratch tree: the catalog's <base> renamed, then changed by fn."""
    with open(os.path.join(REPO, "modules", "_catalog", base + ".yaml")) as f:
        doc = yaml.safe_load(f)
    doc["module"] = name
    fn(doc)
    with open(str(root / "modules" / "_catalog" / (name + ".yaml")), "w") as f:
        yaml.safe_dump(doc, f, sort_keys=False)


def _scratch_assemble(root, robot="tracer_mini", flow="nav", **kw):
    c = _case(robot, flow)
    r, s = load_profiles(str(root), c.robot, None if flow == "mapping" else c.site)
    return assemble_dataflow(r, s, str(root), flow=flow, map_dir=MAP_DIR if flow == "mapping" else None, **kw)


def test_logger_gets_the_role_ports_a_module_does_not_observe(scratch):
    _variant(scratch, "lio3d_hdl", "lio_quiet", lambda d: d.pop("observe"))
    inputs = nodes(_scratch_assemble(scratch, pipeline={"localization": "lio_quiet"}))["nav_logger"]["inputs"]
    assert list(inputs)[:4] == ["refine_state", "trust", "map_base", "gate_state"]
    assert inputs["refine_state"] == "loc_refine/state" and inputs["map_base"] == "pose_fuser/map_base"
    loc = nodes(_scratch_assemble(scratch, flow="localization", pipeline={"localization": "lio_quiet"}))
    assert loc["nav_logger"]["inputs"] == {"refine_state": "loc_refine/state", "trust": "loc_trust/status",
                                           "map_base": "pose_fuser/map_base", "cmd_initialpose": "navcmd/initialpose"}


def test_observe_listing_a_role_port_by_source_is_not_doubled(scratch):
    def by_source(d):
        d["observe"] = {"refine_state": "loc_refine/state", "lio_odom": "super_lio/odom"}
    _variant(scratch, "lio3d_hdl", "lio_src", by_source)
    inputs = nodes(_scratch_assemble(scratch, pipeline={"localization": "lio_src"}))["nav_logger"]["inputs"]
    assert list(inputs)[:4] == ["refine_state", "lio_odom", "trust", "map_base"]


@pytest.mark.parametrize("base,role,fn,words", [
    ("lio3d_hdl", "localization", lambda d: d.update(flows=["nav"]), ["pipeline.localization", "localization flow"]),
    ("cloud_to_scan", "obstacle", lambda d: d.update(requires={"slots": ["lidar2d"]}),
     ["requires.slots", "lidar2d"]),
    ("lio3d_hdl", "localization", lambda d: d["observe"].update(gate_state="hdl/pose"),
     ["observe.gate_state", "already has an input gate_state"]),
    ("lio3d_hdl", "localization", lambda d: d["observe"].update(refine_state="hdl/pose"),
     ["provides.localization.state", "already has an input refine_state"]),
    ("cloud_to_scan", "obstacle", lambda d: d["nodes"][0]["inputs"].update(extra="loc_refine/nope"),
     ["modules/_catalog/c2s_x.yaml", "nodes[0].inputs.extra", "loc_refine/nope"]),
], ids=["flows", "slot", "observe-name", "role-port-name", "plain-source"])
def test_description_errors_name_the_file_and_field(scratch, base, role, fn, words):
    name = {"lio3d_hdl": "lio_x", "cloud_to_scan": "c2s_x"}[base]
    _variant(scratch, base, name, fn)
    with pytest.raises(ProfileError) as e:
        _scratch_assemble(scratch, flow="localization" if words[1] == "localization flow" else "nav",
                          pipeline={role: name})
    for w in words:
        assert w in str(e.value), str(e.value)


@pytest.mark.parametrize("pipeline", [{"spine.gate": "cmd_gate"}, {"chassis": "x"}, {"sensor": "x"}])
def test_pipeline_cannot_choose_the_spine_sensors_or_chassis(pipeline):
    with pytest.raises(ProfileError, match="not a role a pipeline chooses"):
        _assemble("tracer_mini", "nav", pipeline=pipeline)


def test_chassis_without_state_names_the_first_consumer(scratch):
    golden.edit_yaml(golden.driver_file(scratch, "tracer_agilex"), golden._set(("node", "outputs"), ["odom"]))
    with pytest.raises(ProfileError) as e:
        _scratch_assemble(scratch)
    assert str(e.value) == ("robots/_drivers/tracer_agilex.yaml: node.outputs: the dataflow's input navcmd.chassis "
                            "needs tracer/state, which the driver's node does not output")


# --- the pieces ---

def test_order_and_flow_roles():
    assert ORDER[0] == "sensor" and ORDER[-1] == "spine.gateway"
    for flow, roles in FLOW_ROLES.items():
        assert roles <= set(ORDER), flow
    assert "chassis" not in FLOW_ROLES["localization"] | FLOW_ROLES["mapping"]
    assert set(LOGGER_ROLE_PORTS.values()) == {"refine_state", "trust", "map_base"}


def test_default_pipeline_by_kinematics():
    tracer = load_robot(os.path.join(REPO, "robots", "tracer_mini", "robot.yaml"))
    hunter = load_robot(os.path.join(REPO, "robots", "hunter_se", "robot.yaml"))
    assert default_pipeline(tracer) == {"localization": "lio3d_hdl", "mapper": "super_lio_map",
                                        "obstacle": "cloud_to_scan", "path_source": "astar_planner",
                                        "tracker": "pure_pursuit"}
    assert default_pipeline(hunter)["path_source"] == "hybrid_astar"


@pytest.mark.parametrize("kinematics", ["differential", "ackermann"])
def test_planner_table_agrees_with_the_descriptions(kinematics):
    # render_configs._PLANNERS / planner_for (default_pipeline, conformance sim_suite) name the planner's binary and gen
    # file once more: they must be the description's node path (../../build/<binary>) and its config entry's gen file
    from profile_lib.modules import load_module
    from profile_lib.render_configs import _PLANNERS, planner_for
    from profile_lib.types import load_types
    name, binary = _PLANNERS[kinematics]
    m = load_module(Layout(REPO), name, load_types([REPO]))
    (node,) = m["nodes"]
    assert node["path"] == "../../build/" + binary
    assert planner_for({"kinematics": {"type": kinematics}}) == (m["config"][name]["gen"], binary)


def test_legacy_instances_and_bindings():
    tracer = load_robot(os.path.join(REPO, "robots", "tracer_mini", "robot.yaml"))
    inst, bind = legacy_instances(tracer, Layout(REPO))
    assert list(inst) == ["lidar"] and bind == {"lidar3d": "lidar", "imu": "lidar"}
    assert inst["lidar"]["provides"]["imu"]["from"] == "livox/imu"
    rig = load_robot(os.path.join(REPO, "robots", "sensor_rig_helios_wit", "robot.yaml"))
    inst, bind = legacy_instances(rig, Layout(REPO))
    assert list(inst) == ["lidar", "imu"] and bind == {"lidar3d": "lidar", "imu": "imu"}
    assert inst["imu"]["kind"] == "imu" and inst["lidar"]["provides"]["cloud"]["type"] == "cloud.XYZITRR/v1"


def test_legacy_ctx():
    rig = load_robot(os.path.join(REPO, "robots", "sensor_rig_helios_wit", "robot.yaml"))
    site = load_site(os.path.join(REPO, "sites", "garage_20261121", "site.yaml"))
    ctx = legacy_ctx(rig, site, Layout(REPO))
    assert set(ctx) == {"robot", "site", "flow", "bindings", "drivers", "map_dir", "resources", "grid_yaml",
                       "ports"}
    assert ctx["flow"] == "nav" and ctx["map_dir"] is None and ctx["bindings"] == {"lidar3d": "lidar", "imu": "imu"}
    assert ctx["drivers"]["lidar"]["name"] == "rslidar_helios16p" and ctx["drivers"]["imu"]["name"] == "wit_hwt9073"
    m = legacy_ctx(rig, None, Layout(REPO), flow="mapping", map_dir=MAP_DIR)
    assert m["flow"] == "mapping" and m["map_dir"] == MAP_DIR and m["site"] is None


def test_plan_of_a_flow():
    # what assemble_dataflow and assemble_configs both start from: the modules of the flow, the sensors, the ports
    r, _ = load_profiles(REPO, "tracer_mini", None)
    p = plan(r, Layout(REPO), "nav")
    assert [(role, m["module"]) for role, m in p.chosen] == [
        ("localization", "lio3d_hdl"), ("obstacle", "cloud_to_scan"), ("spine.navcmd", "navcmd"),
        ("spine.resume", "goal_resume"), ("path_source", "astar_planner"), ("tracker", "pure_pursuit"),
        ("spine.gate", "cmd_gate"), ("spine.logger", "nav_logger")]
    assert list(p.sensors) == ["lidar"] and p.bindings == {"lidar3d": "lidar", "imu": "lidar"}
    assert p.has_chassis and not p.listen and p.chassis_driver()[1] == "robots/_drivers/tracer_agilex.yaml"
    assert [m["module"] for m in p.modules()][-1] == "tracer_agilex"          # the chassis, after the chosen modules
    ports = p.ports()
    assert ports["chassis.state"].source == "tracer/state"
    assert ports["sensor.lidar3d.cloud"].source == "livox/pointcloud"
    assert ports["localization.pose"].source == "pose_fuser/map_base"
    loc = p.for_flow("localization")
    assert loc.instances is p.instances and loc.bindings is p.bindings       # the sensors are worked out once
    assert [m["module"] for _, m in loc.chosen] == ["lio3d_hdl", "navcmd", "nav_logger"]
    assert not loc.has_chassis and loc.chassis_driver() is None and "chassis.state" not in loc.ports()
    assert [m["module"] for _, m in plan(r, Layout(REPO), "mapping").chosen] == ["super_lio_map", "nav_logger"]


def test_banner_names_the_descriptions():
    text = _assemble("tracer_mini", "nav")
    head = [ln for ln in text.splitlines() if ln.startswith("#")]
    assert "modules/_catalog/lio3d_hdl.yaml" in head[2] and "modules/_catalog/spine/nav_logger.yaml" in head[2]
    assert "template" not in head[2]


def test_tracer_nav_equals_the_golden_render_parsed():
    r, s = load_profiles(REPO, "tracer_mini", "garage_20261121")
    assert yaml.safe_load(assemble_dataflow(r, s, REPO)) == {"nodes": golden.expected_nodes()}


# --- the type / safety / single-producer / namespace checks run through assemble_dataflow ---

def _expect_refused(scratch, base, name, fn, role, words, **kw):
    _variant(scratch, base, name, fn)
    with pytest.raises(ProfileError) as e:
        _scratch_assemble(scratch, pipeline={role: name}, **kw)
    for w in words:
        assert w in str(e.value), str(e.value)


def test_type_mismatch_is_refused(scratch):
    _expect_refused(scratch, "lio3d_hdl", "lio_t",
                    lambda d: d["nodes"][0]["inputs"]["pointcloud"].update(accepts=["cloud.XYZI/v1"]),
                    "localization", ["accepts only", "cloud.MID360/v1"])


def test_tracker_consuming_navcmd_arm_is_refused(scratch):
    _expect_refused(scratch, "pure_pursuit", "pp_arm", lambda d: d["nodes"][0]["inputs"].update(arm="navcmd/arm"),
                    "tracker", ["safety rule 2"])


def test_tracker_consuming_gate_cmd_vel_is_refused(scratch):
    _expect_refused(scratch, "pure_pursuit", "pp_g", lambda d: d["nodes"][0]["inputs"].update(g="cmd_gate/cmd_vel"),
                    "tracker", ["safety rule 1"])


def test_obstacle_providing_a_localization_port_is_refused(scratch):
    _expect_refused(scratch, "cloud_to_scan", "c2s_p",
                    lambda d: d["provides"].update({"localization.pose": {"from": "cloud_to_scan/scan",
                                                                          "type": "pose.map_base/v1"}}),
                    "obstacle", ["belong to role localization"])


def test_second_producer_of_a_port_is_refused(scratch):
    _expect_refused(scratch, "cloud_to_scan", "c2s_d",
                    lambda d: d["provides"].update({"odom.lio": {"from": "cloud_to_scan/scan", "type": "odom.lio/v1"}}),
                    "obstacle", ["at most one producer"])


def test_module_node_named_navcmd_is_refused_against_the_module_file(scratch):
    def f(d):
        d["nodes"][0]["id"] = "navcmd"
        d["provides"] = {"obstacle.scan": {"from": "navcmd/scan", "type": "scan.base/v1"}}
        d["config"]["cloud_to_scan"]["node"] = "navcmd"
    _expect_refused(scratch, "cloud_to_scan", "c2s_n", f, "obstacle", ["navcmd", "modules/_catalog/c2s_n.yaml"])


# --- plan 4 (fac091d): nav ports, the gateway's app port, the point-format check ---

def _merge(dst, patch):
    for k, v in patch.items():
        if isinstance(v, dict) and isinstance(dst.get(k), dict):
            _merge(dst[k], v)
        else:
            dst[k] = copy.deepcopy(v)


_ZENOH = {"token_file": "~/.config/dora-nav/nav_api_token", "max_goal_per_s": 2.0}


@pytest.mark.parametrize("robot", ["tracer_mini", "hunter_se"])
@pytest.mark.parametrize("pid,patch", [
    ("both-ports", {"nav_api": {"operator_port": 19998, "app_port": 19999}}),        # navcmd's two port lines
    ("operator-port", {"nav_api": {"operator_port": 19998}}),                        # one line
    ("gateway-app-port", {"nav_api": {"app_port": 19999, "zenoh": dict(_ZENOH, listen=["tcp/0.0.0.0:7460"])}}),
], ids=["both-ports", "operator-port", "gateway-app-port"])                           # (the gateway's NAV_API_PORT)
def test_plan4_dataflow_fields(robot, pid, patch, tmp_path):
    got = same_variant("plan4 %s %s" % (robot, pid), _case(robot, "nav"), tmp_path, lambda r: _merge(r, patch))
    assert "NAV_API_PORT" in got if "app_port" in patch["nav_api"] else "NAV_COMMAND_PORT" in got


def test_xyzi_lidar_is_refused_like_today(tmp_path):
    from test_point_formats import _xyzi_package
    layout, robot = _xyzi_package(tmp_path)
    site = load_site(os.path.join(REPO, "sites", "garage_20261121", "site.yaml"))
    for key, kw in (("nav", {}), ("localization", {"flow": "localization"}),
                    ("mapping", {"flow": "mapping", "map_dir": MAP_DIR})):
        s = None if key == "mapping" else site
        got = _call(assemble_dataflow, copy.deepcopy(robot), s, layout, **kw)
        assert isinstance(got, ProfileError) and "declares point_format XYZI" in str(got), got
        assert str(got) == pre_switch.DATAFLOW_ERRORS["xyzi %s" % key], (kw, str(got))


# --- the U-turn (db066e4): kinematics conditions (when:) and the black box's optional role-port inputs ---

UTURN_LOGGER = {"replan": "pure_pursuit/replan", "controller_phase": "pure_pursuit/phase",
                "plan_info": "astar_planner/plan_info"}


def _kinematics(robot):
    return load_profiles(REPO, robot, None)[0]["kinematics"]["type"]


@pytest.mark.parametrize("robot", TREE_ROBOTS)
def test_uturn_ports_ackermann_only(robot):
    n = nodes(_assemble(robot, "nav"))
    plan, pp = n["astar_planner"], n["pure_pursuit"]
    if _kinematics(robot) == "ackermann":
        assert plan["inputs"]["replan"] == "pure_pursuit/replan" and list(plan["inputs"])[-1] == "replan"
        assert plan["outputs"] == ["path", "costmap", "plan_info"]
        assert pp["outputs"] == ["cmd_vel", "goal_status", "replan", "phase"]
    else:
        assert "replan" not in plan["inputs"] and plan["outputs"] == ["path", "costmap"]
        assert pp["outputs"] == ["cmd_vel", "goal_status"]
        assert not set(UTURN_LOGGER) & set(n["nav_logger"]["inputs"])


@pytest.mark.parametrize("robot", TREE_ROBOTS)
def test_logger_uturn_inputs_named_and_after_navcmd(robot):
    # the logger's controller_phase is the tracker's phase port; the Ackermann entries follow navcmd's cmd_* inputs
    names = list(nodes(_assemble(robot, "nav"))["nav_logger"]["inputs"].items())
    k = [i for i, (name, _) in enumerate(names) if name == "cmd_initialpose"][0]
    if _kinematics(robot) == "ackermann":
        assert names[k + 1:] == list(UTURN_LOGGER.items())
    else:
        assert names[k + 1:] == []
    for flow in ("localization", "mapping"):
        assert not set(UTURN_LOGGER) & set(nodes(_assemble(robot, flow))["nav_logger"]["inputs"]), (robot, flow)


def test_differential_robot_with_the_hybrid_planner_has_no_uturn_ports():
    # the planner's side of the U-turn wiring is conditional on its own (when:), not on the tracker
    n = nodes(_assemble("tracer_mini", "nav", pipeline={"path_source": "hybrid_astar"}))
    assert n["astar_planner"]["path"].endswith("hybrid_astar_dora_node")
    assert "replan" not in n["astar_planner"]["inputs"] and n["astar_planner"]["outputs"] == ["path", "costmap"]
    assert not set(UTURN_LOGGER) & set(n["nav_logger"]["inputs"])


def test_uturn_ports_wired_by_type():
    got = {}
    for robot in ("hunter_se", "tracer_mini"):
        r, _ = load_profiles(REPO, robot, None)
        ports = plan(r, Layout(REPO), "nav").ports()
        got[robot] = {p: (ports[p].source, ports[p].type) for p in
                      ("tracker.replan", "tracker.phase", "path_source.plan_info") if p in ports}
    assert got["hunter_se"] == {"tracker.replan": ("pure_pursuit/replan", "replan_request/v1"),
                                "tracker.phase": ("pure_pursuit/phase", "tracker.phase/v1"),
                                "path_source.plan_info": ("astar_planner/plan_info", "plan_info/v1")}
    assert got["tracer_mini"] == {}
