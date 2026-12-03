"""The named sensors table, pipeline:, new-format sensor driver descriptions and the chassis odom_type (nav modules P1b,
Task 2; spec 8.3-8.5, 9.1): a profile names any sensor instances, pipeline: chooses a module per role and binds slots
to instances, a new-format description (an RPLIDAR) renders with @SELF@ / self.* expanded to its instance -- and every
existing profile renders as before (the render matrix against tests/render_baseline/<BASELINE>/)."""
import copy
import math
import json
import os

import pytest
import yaml

from profile_lib import derive
from profile_lib.assemble import assemble_configs, assemble_dataflow, expand_self, instances_and_bindings
from profile_lib.layout import PACKAGE_MANIFEST, Layout
from profile_lib.matrix import MAP_DIR, package_cases, strip_comments, tree_cases
from profile_lib.modules import check_module, module_from_driver
from profile_lib.schema import ProfileError, is_module_description, load_driver_file, load_robot, load_site
from profile_lib.types import load_types
from render import load_profiles, render_outputs

REPO = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", "..", ".."))
TYPES = load_types([REPO])
SITE = "garage_20261121"
TRACER = os.path.join(REPO, "robots", "tracer_mini", "robot.yaml")
RIG = os.path.join(REPO, "robots", "sensor_rig_helios_wit", "robot.yaml")

# robots/_drivers/rplidar_a2m8.yaml of the tracer-mini-dora-node package (fe5eb75), verbatim
RPLIDAR = """\
# RPLIDAR A2M8 (Slamtec, USB CP210x serial, 115200 baud, ~10 Hz) as a Dora Nav sensor driver, new description format
# (Dora Nav docs/NAV_MODULES.md): @SELF@ = the profile's instance name, self.params.port = that instance's serial device.
# drivers/rplidar/ builds the node (drivers/rplidar/build.sh -> build/rplidar/rplidar_dora_node); paths are relative to
# this package's root.
module: rplidar_a2m8
role: sensor
kind: lidar2d
contract: {sensor: 1}
flows: [nav, localization, mapping]
provides:
  scan: {from: "@SELF@/scan", type: scan.sensor/v1}
nodes:
  - id: "@SELF@"
    path: build/rplidar/rplidar_dora_node        # relative to the package root
    restart_policy: on-failure
    restart_delay: 1.0
    max_restart_delay: 10.0
    args: "@GEN@/@SELF@.json"
    outputs: [scan]
config:
  rplidar: {node: "@SELF@", gen: "@SELF@.json", default: drivers/rplidar/config/rplidar_a2m8_default.json,
            from_profile: {port: self.params.port, mask_deg: self.params.mask_deg},
            required_params: [port, mask_deg]}   # every installation states its blocked sectors ([] if none)
"""
# its drivers/rplidar/config/rplidar_a2m8_default.json, verbatim
RPLIDAR_DEFAULT = ('{"port": null, "baud": 115200, "n_bins": 720, "angle_offset_deg": 180.0, "range_min": 0.15, '
                   '"range_max": 12.0, "mask_deg": [], "scan_mode": "Typical", "grab_timeout_s": 2.0}\n')

# a localization module of the test package: a 2D scan in; the localization ports and the body cloud cloud_to_scan
# (the default obstacle) reads out; the scan's mount by slot (sensor_mount) and a profile field (from_profile)
TEST_LOC = {
    "module": "test_loc", "role": "localization", "contract": {"localization": 1}, "flows": ["nav", "localization"],
    "requires": {"slots": ["lidar2d"]},
    "provides": {"localization.pose": {"from": "test_loc/pose", "type": "pose.map_base/v1"},
                 "localization.trust": {"from": "test_loc/trust", "type": "loc.trust/v1"},
                 "localization.state": {"from": "test_loc/state", "type": "loc.state/v1"},
                 "cloud.body": {"from": "test_loc/cloud", "type": "cloud.XYZI/v1"}},
    "nodes": [{"id": "test_loc", "path": "build/test_loc", "args": "@GEN@/test_loc.json",
               "inputs": {"scan": {"port": "sensor.lidar2d.scan", "accepts": ["scan.sensor/v1"], "queue_size": 4},
                          "tick": "dora/timer/millis/100"},
               "outputs": ["pose", "trust", "state", "cloud"]}],
    "config": {"test_loc": {"node": "test_loc", "gen": "test_loc.json", "default": "config/test_loc_default.json",
                            "derive": [{"sensor_mount": {"slot": "lidar2d", "key": ["lidar_mount"]}}],
                            "from_profile": {"max_speed": "kinematics.max_linear"}}},
}
TEST_LOC_DEFAULT = {"lidar_mount": None, "max_speed": 0.0, "window": 5}

# a second 3D lidar in the new format (no built-in IMU)
TEST_LIDAR3D = {
    "module": "test_lidar3d", "role": "sensor", "kind": "lidar3d", "contract": {"sensor": 1},
    "flows": ["nav", "localization", "mapping"],
    "provides": {"cloud": {"from": "@SELF@/pointcloud", "type": "cloud.XYZITRR/v1"}},
    "nodes": [{"id": "@SELF@", "path": "build/test_lidar3d", "env": {"LIDAR_NAME": "@SELF@"},
               "outputs": ["pointcloud"]}],
}

FRONT = {"driver": "rplidar_a2m8", "mount": {"xyz": [0.12, -0.03, 0.2], "rpy": [0, 0, 3.14159]},
         "params": {"port": "/dev/null", "mask_deg": []}}
REAR = {"driver": "rplidar_a2m8", "mount": {"xyz": [-0.25, 0.04, 0.18], "rpy": [0, 0, 0]},
        "params": {"port": "/dev/null", "mask_deg": [[-65, 65]]}}


def manifest(package, extra=""):
    """A package manifest in format 1.1 (the format with depends and provides.modules, docs/INTEGRATION.md section 9)
    requiring what the test packages use: a new-format profile, new-format descriptions and core port types."""
    return ('manifest_version: "1.1"\npackage: %s\nrequires: {robot_profile: ">=1.1,<2", driver_description: '
            '">=1.1,<2", module_description: ">=1.0,<2", port_types: ">=1.0,<2"}\n%s' % (package, extra))


def make_pkg(tmp_path, sensors, pipeline=None, base=TRACER, robot="twod_bot", patch=None, modules=(), drivers=()):
    """A robot package in tmp_path: the RPLIDAR description and its default, test_loc, test_lidar3d (and more
    modules / drivers: [(name, dict)]), and robots/<robot>/robot.yaml = <base> with sensors / pipeline replaced."""
    pkg = tmp_path / "pkg"
    (pkg / "robots" / "_drivers").mkdir(parents=True)
    (pkg / PACKAGE_MANIFEST).write_text(manifest("test-pkg"))
    (pkg / "robots" / "_drivers" / "rplidar_a2m8.yaml").write_text(RPLIDAR)
    (pkg / "drivers" / "rplidar" / "config").mkdir(parents=True)
    (pkg / "drivers" / "rplidar" / "config" / "rplidar_a2m8_default.json").write_text(RPLIDAR_DEFAULT)
    (pkg / "modules" / "_catalog").mkdir(parents=True)
    (pkg / "config").mkdir()
    (pkg / "config" / "test_loc_default.json").write_text(json.dumps(TEST_LOC_DEFAULT))
    for name, doc in [("test_loc", TEST_LOC)] + list(modules):
        (pkg / "modules" / "_catalog" / (name + ".yaml")).write_text(yaml.safe_dump(doc, sort_keys=False))
    for name, doc in [("test_lidar3d", TEST_LIDAR3D)] + list(drivers):
        (pkg / "robots" / "_drivers" / (name + ".yaml")).write_text(yaml.safe_dump(doc, sort_keys=False))
    with open(base) as f:
        doc = yaml.safe_load(f)
    doc.pop("studio", None)
    doc["robot"] = robot
    if sensors is not None:
        doc["sensors"] = copy.deepcopy(sensors)
        if "lidar" not in sensors:          # no 3D lidar: super_lio does not run, its tuning would be refused
            doc["modules"].pop("super_lio", None)
    if pipeline is not None:
        doc["pipeline"] = copy.deepcopy(pipeline)
    if patch:
        patch(doc)
    (pkg / "robots" / robot).mkdir()
    (pkg / "robots" / robot / "robot.yaml").write_text(yaml.safe_dump(doc, sort_keys=False))
    return Layout(REPO, str(pkg), str(tmp_path / "ws"))


def twod(tmp_path, **kw):
    return make_pkg(tmp_path, {"lidar2d": FRONT}, {"localization": "test_loc"}, **kw)


def profiles(layout, robot="twod_bot", flow="nav"):
    return load_profiles(layout, robot, None if flow == "mapping" else SITE)


def nodes(text):
    return {n["id"]: n for n in yaml.safe_load(text)["nodes"]}


def render_files(layout, robot="twod_bot", flow="nav"):
    """render_outputs of one case: {path relative to apps/<apps_dir>/: text}."""
    _, files, _ = render_outputs(layout, robot, None if flow == "mapping" else SITE, {}, flow=flow,
                                 map_dir=MAP_DIR if flow == "mapping" else None)
    app = layout.apps("tracer")
    return {os.path.relpath(p, app): text for p, text in files}


def bringup(text):
    return dict(line.split("=", 1) for line in text.splitlines() if line and not line.startswith("#"))


# --- every existing profile: unchanged, and rendered as before ---

def test_legacy_profiles_unchanged():
    # every robot of the render matrix is still an old-format profile (sensors.lidar [+ sensors.imu], their drivers
    # old-format, no pipeline): nothing in them had to change for the assembler, which renders them as the template
    # renderer did -- the bytes are pinned by test_render_matrix.test_render_outputs_equal_baseline against
    # tests/render_baseline/<BASELINE>/ (and by test_package_renders_are_snapshotted with NAV_TEST_PACKAGES_DIR)
    d = os.environ.get("NAV_TEST_PACKAGES_DIR")
    for c in tree_cases() + (package_cases(d) if d else []):
        layout = Layout(REPO, os.path.join(d, c.package), "/nonexistent-ws") if c.package else Layout(REPO)
        robot, _ = load_profiles(layout, c.robot, None)
        assert robot["pipeline"] == {} and set(robot["sensors"]) == {"lidar", "imu"}, c
        for k in ("lidar", "imu"):
            if robot["sensors"][k] is not None:
                assert not is_module_description(layout.driver(robot["sensors"][k]["driver"])[0]), (c, k)


# --- a profile without sensors.lidar ---

def test_profile_without_lidar_renders_every_file(tmp_path):
    layout = twod(tmp_path)
    files = render_files(layout)
    assert {"tracer-nav.gen.yml", "gen/bridge.json", "gen/bringup.env", "gen/sim2d.json", "gen/lidar2d.json",
            "gen/test_loc.json", "gen/chassis.json", "gen/astar_planner.json", "gen/pure_pursuit.json",
            "gen/cmd_gate.json", "gen/goal_resume.json", "gen/cloud_to_scan.json"} <= set(files)
    assert not {"gen/lidar.json", "gen/hdl.json", "gen/super_lio.yaml"} & set(files)
    n = nodes(files["tracer-nav.gen.yml"])
    assert "lidar2d" in n and "test_loc" in n and not {"livox", "super_lio", "hdl"} & set(n)
    assert bringup(files["gen/bringup.env"])["WAIT_PING"] == "''"       # no lidar to ping
    assert bringup(files["gen/bringup.env"])["WAIT_LINK"] == "can_usb"
    assert json.loads(files["gen/sim2d.json"])["sensor_xy"] == [0.12, -0.03]    # the lidar2d's mount
    bridge = json.loads(files["gen/bridge.json"])
    assert bridge["robot_id"] == "tracer" and bridge["map_pcd"]
    loc = render_files(layout, flow="localization")
    assert "lidar2d" in nodes(loc["tracer-nav-localization.gen.yml"])


def test_profile_without_any_lidar_has_sim_sensor_at_the_origin(tmp_path):
    layout = make_pkg(tmp_path, {}, {"localization": "test_loc"})
    with pytest.raises(ProfileError) as e:         # test_loc needs a lidar2d
        render_files(layout)
    assert "lidar2d" in str(e.value) and "test_loc" in str(e.value), str(e.value)
    robot, site = profiles(layout)
    from profile_lib.render_configs import _render_sim2d
    assert _render_sim2d(robot, site, None, layout, bindings={})["sensor_xy"] == [0.0, 0.0]


def test_default_localization_without_a_3d_lidar_says_so(tmp_path):
    layout = make_pkg(tmp_path, {"lidar2d": FRONT})
    robot, site = profiles(layout)
    with pytest.raises(ProfileError) as e:
        assemble_dataflow(robot, site, layout)
    msg = str(e.value)
    assert "pipeline.localization" in msg and "lio3d_hdl" in msg and "lidar3d" in msg, msg


# --- @SELF@ and self.* ---

def test_self_expands_to_the_instance(tmp_path):
    layout = twod(tmp_path)
    robot, site = profiles(layout)
    n = nodes(assemble_dataflow(robot, site, layout))
    assert n["lidar2d"]["args"] == "gen/lidar2d.json"
    assert n["lidar2d"]["path"] == os.path.join(layout.package, "build", "rplidar", "rplidar_dora_node")
    assert n["lidar2d"]["outputs"] == ["scan"]
    assert n["test_loc"]["inputs"]["scan"] == {"source": "lidar2d/scan", "queue_size": 4}
    cfg = assemble_configs(robot, site, {}, layout)
    assert cfg["lidar2d.json"]["port"] == "/dev/null" and cfg["lidar2d.json"]["mask_deg"] == []
    assert cfg["lidar2d.json"]["baud"] == 115200
    # the function itself: a copy, every @SELF@ and every self.* of from_profile
    m = check_module(dict(yaml.safe_load(RPLIDAR), _root=layout.package), "rplidar_a2m8.yaml", TYPES)
    e = expand_self(m, "front", dict(robot, sensors=dict(robot["sensors"], front=FRONT)))
    assert e["nodes"][0]["id"] == "front" and e["nodes"][0]["args"] == "@GEN@/front.json"
    assert e["provides"]["scan"]["from"] == "front/scan"
    assert e["config"]["rplidar"]["node"] == "front" and e["config"]["rplidar"]["gen"] == "front.json"
    assert e["config"]["rplidar"]["from_profile"] == {"port": "sensors.front.params.port",
                                                      "mask_deg": "sensors.front.params.mask_deg"}
    assert e["_instance"] == "front"
    assert m["nodes"][0]["id"] == "@SELF@"                    # not changed


def test_sensor_required_params_and_protection(tmp_path):
    def no_mask(doc):
        del doc["sensors"]["lidar2d"]["params"]["mask_deg"]
    layout = twod(tmp_path / "a", patch=no_mask)
    robot, site = profiles(layout)
    with pytest.raises(ProfileError) as e:
        assemble_configs(robot, site, {}, layout)
    msg = str(e.value)
    assert msg.startswith("robots/twod_bot/robot.yaml: sensors.lidar2d.params.mask_deg: missing"), msg
    assert "rplidar_a2m8.yaml: config.rplidar.required_params" in msg and "(driver " not in msg, msg

    def tune_port(doc):
        doc["modules"]["rplidar"] = {"port": "/dev/ttyS9"}
    layout = twod(tmp_path / "b", patch=tune_port)
    robot, site = profiles(layout)
    with pytest.raises(ProfileError) as e:
        assemble_configs(robot, site, {}, layout)
    assert "modules.rplidar.port: is derived from the profile; set sensors.lidar2d.params.port instead" in str(e.value)

    def tune_mode(doc):
        doc["modules"]["rplidar"] = {"scan_mode": "Boost"}
    layout = twod(tmp_path / "c", patch=tune_mode)
    robot, site = profiles(layout)
    assert assemble_configs(robot, site, {}, layout)["lidar2d.json"]["scan_mode"] == "Boost"


def test_old_format_driver_only_under_lidar_or_imu(tmp_path):
    layout = make_pkg(tmp_path, {"lidar2d": FRONT, "front3d": {"driver": "livox_mid360", "mount": {"xyz": [0, 0, 0]}}},
                      {"localization": "test_loc"})
    robot, site = profiles(layout)
    with pytest.raises(ProfileError) as e:
        assemble_dataflow(robot, site, layout)
    msg = str(e.value)
    assert "sensors.front3d.driver" in msg and "livox_mid360" in msg and "new format" in msg, msg


def test_new_format_driver_with_a_yaml_error_reports_the_yaml_error(tmp_path):
    layout = make_pkg(tmp_path, {"lidar2d": FRONT, "front3d": {"driver": "broken_scan", "mount": {"xyz": [0, 0, 0]}}},
                      {"localization": "test_loc"})
    path = os.path.join(layout.package, "robots", "_drivers", "broken_scan.yaml")
    with open(path, "w") as f:
        f.write("module: broken_scan\nrole: sensor\nnodes: [unclosed\n")
    robot, site = profiles(layout)
    with pytest.raises(ProfileError) as e:
        assemble_dataflow(robot, site, layout)
    msg = str(e.value)
    assert msg.startswith(path + ": (file): invalid YAML: ") and "old-format" not in msg, msg


def test_instance_name_clashing_with_a_node_or_a_gen_file_names_the_profile(tmp_path):
    layout = make_pkg(tmp_path / "a", {"navcmd": FRONT}, {"localization": "test_loc"})
    robot, site = profiles(layout)
    with pytest.raises(ProfileError) as e:
        assemble_dataflow(robot, site, layout)
    msg = str(e.value)
    assert msg.startswith("robots/twod_bot/robot.yaml: sensors.navcmd: 'navcmd' is already a node"), msg
    layout = make_pkg(tmp_path / "b", {"chassis": FRONT}, {"localization": "test_loc"})   # gen/chassis.json twice
    robot, site = profiles(layout)
    with pytest.raises(ProfileError) as e:
        assemble_configs(robot, site, {}, layout)
    assert "gen/chassis.json is also written by" in str(e.value) and "rplidar_a2m8.yaml" in str(e.value), str(e.value)


# --- slots and bindings ---

def _rig_with_rear(tmp_path, pipeline=None):
    return make_pkg(tmp_path, None, pipeline, base=RIG, robot="rig3",
                    patch=lambda d: d["sensors"].update(rear={"driver": "test_lidar3d",
                                                              "mount": {"xyz": [-0.4, 0.0, 0.5]}}))


def test_two_lidar3d_need_bindings(tmp_path):
    layout = _rig_with_rear(tmp_path / "a")
    robot, site = load_profiles(layout, "rig3", SITE)
    for fn in (lambda: assemble_dataflow(robot, site, layout), lambda: assemble_configs(robot, site, {}, layout),
               lambda: render_outputs(layout, "rig3", SITE, {})):
        with pytest.raises(ProfileError) as e:
            fn()
        msg = str(e.value)
        assert "pipeline.bindings" in msg and "lio3d_hdl.lidar3d" in msg and "lidar, rear" in msg, msg
    # bound for lio3d_hdl only: the other lidar feeds super_lio and hdl; the separate IMU stays the imu slot. The
    # pipeline-wide bindings keep lidar3d unbound (two of the kind): the entry is lio3d_hdl's, nobody else's
    layout = _rig_with_rear(tmp_path / "b", {"bindings": {"lio3d_hdl.lidar3d": "rear"}})
    robot, site = load_profiles(layout, "rig3", SITE)
    inst, bind = instances_and_bindings(robot, layout, load_types(layout.roots()), robot["pipeline"])
    assert list(inst) == ["lidar", "imu", "rear"] and bind == {"imu": "imu"}
    n = nodes(assemble_dataflow(robot, site, layout))
    assert n["super_lio"]["inputs"]["pointcloud"] == {"source": "rear/pointcloud", "queue_size": 4}
    assert n["hdl"]["inputs"]["imu"] == {"source": "imu/imu", "queue_size": 400}
    assert n["rear"]["env"] == {"LIDAR_NAME": "rear"}
    cfg = assemble_configs(robot, site, {}, layout)
    assert cfg["hdl.json"]["transform"]["lidar_to_base_link"]["x"] == 0.4          # rear's mount, inverted
    assert cfg["hdl.json"]["scan_matching"]["input_format"] == "XYZITRR"           # from rear's cloud type
    assert cfg["sim2d.json"]["sensor_xy"] == [-0.4, 0.0]       # the localization module's lidar
    # the mapping flow's mapper takes lidar3d too, and has no entry of its own
    robot, _ = load_profiles(layout, "rig3", None)
    with pytest.raises(ProfileError) as e:
        assemble_dataflow(robot, None, layout, flow="mapping", map_dir=MAP_DIR)
    assert "super_lio_map.lidar3d" in str(e.value) and "lidar, rear" in str(e.value), str(e.value)
    layout = _rig_with_rear(tmp_path / "c", {"bindings": {"lio3d_hdl.lidar3d": "rear",
                                                           "super_lio_map.lidar3d": "lidar"}})
    robot, _ = load_profiles(layout, "rig3", None)
    n = nodes(assemble_dataflow(robot, None, layout, flow="mapping", map_dir=MAP_DIR))
    assert n["super_lio"]["inputs"]["pointcloud"] == {"source": "rslidar/pointcloud", "queue_size": 4}


# an obstacle module of the test package reading a 2D scan
SCAN_OBST = {
    "module": "scan_obst", "role": "obstacle", "contract": {"sensor": 1}, "flows": ["nav"],
    "provides": {"obstacle.scan": {"from": "scan_obst/scan", "type": "scan.base/v1"}},
    "nodes": [{"id": "scan_obst", "path": "build/scan_obst",
               "inputs": {"scan": {"port": "sensor.lidar2d.scan", "accepts": ["scan.sensor/v1"], "queue_size": 2}},
               "outputs": ["scan"]}],
}


def test_a_binding_is_the_modules_own(tmp_path):
    # two lidar2d, an entry for test_loc only: scan_obst, which takes lidar2d too, must say which -- the entry of one
    # module never wires another
    sensors = {"front": FRONT, "rear": REAR}
    layout = make_pkg(tmp_path / "a", sensors, {"localization": "test_loc", "obstacle": "scan_obst",
                                                "bindings": {"test_loc.lidar2d": "front"}},
                      modules=[("scan_obst", SCAN_OBST)])
    robot, site = profiles(layout)
    for fn in (lambda: assemble_dataflow(robot, site, layout), lambda: assemble_configs(robot, site, {}, layout)):
        with pytest.raises(ProfileError) as e:
            fn()
        msg = str(e.value)
        assert "pipeline.bindings" in msg and "scan_obst.lidar2d" in msg and "front, rear" in msg, msg
    # each with its own entry: each its own scan
    layout = make_pkg(tmp_path / "b", sensors, {"localization": "test_loc", "obstacle": "scan_obst",
                                                "bindings": {"test_loc.lidar2d": "front", "scan_obst.lidar2d": "rear"}},
                      modules=[("scan_obst", SCAN_OBST)])
    robot, site = profiles(layout)
    n = nodes(assemble_dataflow(robot, site, layout))
    assert n["test_loc"]["inputs"]["scan"] == {"source": "front/scan", "queue_size": 4}
    assert n["scan_obst"]["inputs"]["scan"] == {"source": "rear/scan", "queue_size": 2}
    cfg = assemble_configs(robot, site, {}, layout)
    assert cfg["test_loc.json"]["lidar_mount"]["xyz"] == FRONT["mount"]["xyz"]
    assert cfg["sim2d.json"]["sensor_xy"] == FRONT["mount"]["xyz"][:2]      # the localization module's lidar


def test_built_in_imu_is_refused_next_to_a_separate_imu(tmp_path):
    # spec 8.5: with a separate IMU the imu slot takes it; the lidar's built-in IMU has no pose then (load_robot refuses
    # sensors.lidar.imu_in_lidar next to sensors.imu), so binding it would give identity extrinsics
    def wit(doc):
        del doc["sensors"]["lidar"]["imu_in_lidar"]
        doc["sensors"]["imu"] = {"driver": "wit_hwt9073", "mount": {"xyz": [0.0, 0.0, 0.3]},
                                 "params": {"port": "/dev/null"}}
    layout = make_pkg(tmp_path, None, {"bindings": {"lio3d_hdl.imu": "lidar"}}, robot="tracer_wit", patch=wit)
    for flow in ("nav", "localization", "mapping"):
        robot, site = profiles(layout, "tracer_wit", flow)
        kw = dict(flow=flow, map_dir=MAP_DIR if flow == "mapping" else None)
        for fn in (lambda: assemble_dataflow(robot, site, layout, **kw),
                   lambda: assemble_configs(robot, site, {}, layout, **kw)):
            with pytest.raises(ProfileError) as e:
                fn()
            msg = str(e.value)
            assert "pipeline.bindings.lio3d_hdl.imu" in msg and "separate IMU" in msg and "imu" in msg, (flow, msg)


def test_bindings_move_extrinsics_with_the_scan(tmp_path):
    sensors = {"front": FRONT, "rear": REAR}
    for inst, other in (("rear", "front"), ("front", "rear")):
        layout = make_pkg(tmp_path / inst, sensors, {"localization": "test_loc",
                                                     "bindings": {"test_loc.lidar2d": inst}})
        robot, site = profiles(layout)
        n = nodes(assemble_dataflow(robot, site, layout))
        assert n["test_loc"]["inputs"]["scan"] == {"source": "%s/scan" % inst, "queue_size": 4}
        assert {"front", "rear"} <= set(n)          # both sensors run
        cfg = assemble_configs(robot, site, {}, layout)
        assert cfg["test_loc.json"]["lidar_mount"] == {"xyz": sensors[inst]["mount"]["xyz"],
                                                       "rpy": sensors[inst]["mount"]["rpy"]}
        assert cfg["%s.json" % inst]["mask_deg"] == sensors[inst]["params"]["mask_deg"]
        assert cfg["%s.json" % other]["mask_deg"] == sensors[other]["params"]["mask_deg"]
        assert cfg["sim2d.json"]["sensor_xy"] == sensors[inst]["mount"]["xyz"][:2]
    layout = make_pkg(tmp_path / "none", sensors, {"localization": "test_loc"})
    robot, site = profiles(layout)
    with pytest.raises(ProfileError) as e:
        assemble_dataflow(robot, site, layout)
    assert "pipeline.bindings" in str(e.value) and "test_loc.lidar2d" in str(e.value), str(e.value)


@pytest.mark.parametrize("bindings,words", [
    ({"test_loc.lidar2d": "ghost"}, ["pipeline.bindings.test_loc.lidar2d", "no sensor ghost", "front, rear"]),
    ({"test_loc.lidar3d": "front"}, ["pipeline.bindings.test_loc.lidar3d", "front is a lidar2d"]),
    ({"test_loc.radar": "front"}, ["pipeline.bindings.test_loc.radar", "unknown slot"]),
    ({"pure_pursuit.lidar2d": "front"}, ["pipeline.bindings.pure_pursuit.lidar2d", "does not use slot lidar2d"]),
    ({"loc9.lidar2d": "front"}, ["pipeline.bindings.loc9.lidar2d", "not in the pipeline"]),
], ids=["no-instance", "wrong-kind", "unknown-slot", "unused-slot", "module-not-chosen"])
def test_bad_binding_is_refused_in_every_flow(tmp_path, bindings, words):
    layout = make_pkg(tmp_path, {"front": FRONT, "rear": REAR}, {"localization": "test_loc", "bindings": bindings})
    for flow in ("nav", "localization", "mapping"):
        robot, site = profiles(layout, flow=flow)
        for fn in (lambda: assemble_dataflow(robot, site, layout, flow=flow,
                                             map_dir=MAP_DIR if flow == "mapping" else None),
                   lambda: assemble_configs(robot, site, {}, layout, flow=flow,
                                            map_dir=MAP_DIR if flow == "mapping" else None)):
            with pytest.raises(ProfileError) as e:
                fn()
            for w in words:
                assert w in str(e.value), (flow, str(e.value))


def test_pipeline_typo_fails_in_every_flow(tmp_path):
    layout = make_pkg(tmp_path, None, {"mapper": "super_lio_mpa"}, robot="tracer_typo")
    for flow in ("nav", "localization", "mapping"):
        robot, site = profiles(layout, "tracer_typo", flow)
        kw = dict(flow=flow, map_dir=MAP_DIR if flow == "mapping" else None)
        for fn in (lambda: assemble_dataflow(robot, site, layout, **kw),
                   lambda: assemble_configs(robot, site, {}, layout, **kw),
                   lambda: render_files(layout, "tracer_typo", flow)):
            with pytest.raises(ProfileError) as e:
                fn()
            assert "pipeline.mapper" in str(e.value) and "super_lio_mpa" in str(e.value), (flow, str(e.value))
    # a wrong role is refused in a flow the role is not in, too
    layout = make_pkg(tmp_path / "role", None, {"mapper": "pure_pursuit"}, robot="tracer_role")
    robot, site = profiles(layout, "tracer_role")
    with pytest.raises(ProfileError) as e:
        assemble_dataflow(robot, site, layout)
    assert "pipeline.mapper" in str(e.value) and "tracker" in str(e.value), str(e.value)


def test_profile_pipeline_equal_to_the_defaults_renders_as_today(tmp_path):
    layout = make_pkg(tmp_path, None, {"localization": "lio3d_hdl", "mapper": "super_lio_map"}, robot="tracer_p")
    assert profiles(layout, "tracer_p")[0]["pipeline"]          # a pipeline: given, equal to the defaults
    want = render_files(Layout(REPO, None, str(tmp_path / "ws0")), "tracer_mini")
    got = render_files(layout, "tracer_p")
    assert sorted(got) == sorted(want)
    def plain(text):           # comments (the banner, the render id) aside
        return strip_comments("".join(ln for ln in text.splitlines(True) if not ln.startswith("RENDER_ID=")))
    for name in sorted(set(want) - {"gen/bridge.json"}):      # bridge.json: the copy has no studio.model
        assert plain(got[name].replace("tracer_p", "tracer_mini")) == plain(want[name]), name


def test_missing_bound_instance_is_a_profile_error():
    robot, site = load_profiles(REPO, "tracer_mini", SITE)
    base = {"robot": robot, "site": site, "flow": "nav", "drivers": {}, "map_dir": None}
    cases = [({"lidar3d": "ghost"}, {"sensor_mount": {"slot": "lidar3d", "key": ["m"]}}, "sensors.ghost"),
             ({"imu": "imu"}, {"imu_accel_unit": {"slot": "imu", "key": ["u"]}}, "sensors.imu"),   # sensors.imu: None
             ({}, {"sensor_params": {"slot": "lidar2d", "key": ["p"]}}, "lidar2d")]
    for bindings, entry, word in cases:
        with pytest.raises(ProfileError) as e:
            derive.run_derive(entry, dict(base, bindings=bindings), "m.yaml: config.x.derive[0]")
        assert word in str(e.value) and "m.yaml" in str(e.value), str(e.value)
    # a bound generic sensor lacks the legacy lidar's / IMU's fields
    r = copy.deepcopy(robot)
    r["sensors"]["rear"] = {"driver": "x", "mount": {"xyz": [0.0] * 3, "rpy": [0.0] * 3}, "params": {}}
    for bindings, entry, word in [
            ({"imu": "rear"}, {"imu_accel_unit": {"slot": "imu", "key": ["u"]}}, "sensors.rear.accel_unit"),
            ({"lidar3d": "rear", "imu": "rear"},
             {"lio_imu_extrinsics": {"lidar_imu_key": ["a"], "odom_robo_key": ["b"], "lidar_slot": "lidar3d",
                                     "imu_slot": "imu"}}, "sensors.rear.imu_in_lidar")]:
        with pytest.raises(ProfileError) as e:
            derive.run_derive(entry, dict(base, robot=r, bindings=bindings), "m.yaml: config.x.derive[0]")
        assert word in str(e.value), str(e.value)


# --- the chassis driver's odom_type ---

def _chassis_driver(tmp_path, **fields):
    with open(os.path.join(REPO, "robots", "_drivers", "tracer_agilex.yaml")) as f:
        d = yaml.safe_load(f)
    d.update(name="tracer_v2odom", **fields)
    d["config"]["default"] = os.path.join(REPO, d["config"]["default"])
    p = tmp_path / "tracer_v2odom.yaml"
    p.write_text(yaml.safe_dump(d, sort_keys=False))
    return d, str(p)


def test_chassis_odom_type_v2(tmp_path):
    d, path = _chassis_driver(tmp_path, odom_type="odom.wheel/v2")
    m = module_from_driver(load_driver_file(path), path, REPO, "chassis", "tracer")
    assert m["provides"]["chassis.odom"] == {"from": "tracer/odom", "type": "odom.wheel/v2"}
    (tmp_path / "v1").mkdir()
    d1, path1 = _chassis_driver(tmp_path / "v1")                            # no odom_type: v1 as today
    assert module_from_driver(load_driver_file(path1), path1, REPO, "chassis", "tracer")[
        "provides"]["chassis.odom"]["type"] == "odom.wheel/v1"
    # through the assembler: a module that takes only v2 odometry gets the chassis's odom
    odom_loc = copy.deepcopy(TEST_LOC)
    odom_loc["module"] = "odom_loc"
    odom_loc["nodes"][0]["inputs"]["odom"] = {"port": "chassis.odom", "accepts": ["odom.wheel/v2"], "queue_size": 100}
    for odom_type, ok in (("odom.wheel/v2", True), ("odom.wheel/v1", False)):
        drv = yaml.safe_load(open(path))
        drv["odom_type"] = odom_type
        layout = make_pkg(tmp_path / odom_type.replace("/", "_"), {"lidar2d": FRONT}, {"localization": "odom_loc"},
                          patch=lambda doc: doc["chassis"].update(driver="tracer_v2odom"),
                          modules=[("odom_loc", odom_loc)], drivers=[("tracer_v2odom", drv)])
        robot, site = profiles(layout)
        if ok:
            assert nodes(assemble_dataflow(robot, site, layout))["test_loc"]["inputs"]["odom"] == {
                "source": "tracer/odom", "queue_size": 100}
        else:
            with pytest.raises(ProfileError, match="accepts only odom.wheel/v2"):
                assemble_dataflow(robot, site, layout)


@pytest.mark.parametrize("fields,words", [
    ({"odom_type": "odom.wheel/v3"}, ["odom_type", "odom.wheel/v3"]),
    ({"odom_type": "odom.wheel/v2", "kind": "imu"}, ["odom_type", "only chassis drivers"]),
])
def test_bad_odom_type_is_refused(tmp_path, fields, words):
    _, path = _chassis_driver(tmp_path, **fields)
    with pytest.raises(ProfileError) as e:
        load_driver_file(path)
    for w in words:
        assert w in str(e.value), str(e.value)


def test_odom_type_without_odom_output_is_refused(tmp_path):
    _, path = _chassis_driver(tmp_path, odom_type="odom.wheel/v2")
    d = load_driver_file(path)
    d["node"]["outputs"] = ["state"]
    with pytest.raises(ProfileError) as e:
        module_from_driver(d, path, REPO, "chassis", "tracer")
    assert "odom_type" in str(e.value) and "odom" in str(e.value), str(e.value)


# --- from_profile in a module's config entry (P1a final review) ---

def test_module_from_profile_entry(tmp_path):
    layout = twod(tmp_path / "a")
    robot, site = profiles(layout)
    cfg = assemble_configs(robot, site, {}, layout)
    assert cfg["test_loc.json"]["max_speed"] == 0.2 and cfg["test_loc.json"]["window"] == 5
    # tunable keys tune, the from_profile key is protected
    layout = twod(tmp_path / "b", patch=lambda d: d["modules"].update(test_loc={"window": 9}))
    robot, site = profiles(layout)
    assert assemble_configs(robot, site, {}, layout)["test_loc.json"]["window"] == 9
    layout = twod(tmp_path / "c", patch=lambda d: d["modules"].update(test_loc={"max_speed": 0.5}))
    robot, site = profiles(layout)
    with pytest.raises(ProfileError) as e:
        assemble_configs(robot, site, {}, layout)
    assert str(e.value) == ("robots/twod_bot/robot.yaml: modules.test_loc.max_speed: is derived from the profile; "
                            "set kinematics.max_linear instead")
    # a missing profile field names the module's entry, not a driver
    bad = copy.deepcopy(TEST_LOC)
    bad["module"] = "test_loc_bad"
    bad["config"]["test_loc"]["from_profile"] = {"max_speed": "kinematics.top_speed"}
    layout = make_pkg(tmp_path / "d", {"lidar2d": FRONT}, {"localization": "test_loc_bad"},
                      modules=[("test_loc_bad", bad)])
    robot, site = profiles(layout)
    with pytest.raises(ProfileError) as e:
        assemble_configs(robot, site, {}, layout)
    msg = str(e.value)
    assert msg.startswith("robots/twod_bot/robot.yaml: kinematics.top_speed: missing"), msg
    assert "test_loc_bad.yaml: config.test_loc.from_profile.max_speed needs it)" in msg and "(driver " not in msg, msg


# --- nav modules P2: a module with a required sim.* input runs only in the simulator ---

def _loc_with_truth(name, optional):
    doc = copy.deepcopy(TEST_LOC)
    doc["module"] = name
    for k, v in list(doc["provides"].items()):
        doc["provides"][k] = dict(v, **{"from": v["from"].replace("test_loc/", name + "/")})
    node = doc["nodes"][0]
    node["id"] = name
    truth = {"port": "sim.truth", "accepts": ["pose.map_base/v1"]}
    if optional:
        truth["optional"] = True
    node["inputs"]["truth"] = truth
    doc["config"] = {name: dict(doc["config"]["test_loc"], node=name, gen=name + ".json")}
    node["args"] = "@GEN@/%s.json" % name
    return doc


def test_a_required_sim_input_makes_the_module_sim_only(tmp_path):
    layout = make_pkg(tmp_path, {"lidar2d": FRONT}, {"localization": "sim_loc"},
                      modules=[("sim_loc", _loc_with_truth("sim_loc", optional=False))])
    robot, site = profiles(layout)
    with pytest.raises(ProfileError) as e:
        assemble_dataflow(robot, site, layout)
    msg = str(e.value)
    assert "pipeline.localization" in msg and "sim_loc" in msg and "runs only in the simulator" in msg, msg
    assert "sim_loc.truth" in msg and "sim.truth" in msg, msg


def test_an_optional_sim_input_is_left_out_of_the_render(tmp_path):
    plain = make_pkg(tmp_path / "a", {"lidar2d": FRONT}, {"localization": "test_loc"})
    opt = make_pkg(tmp_path / "b", {"lidar2d": FRONT}, {"localization": "opt_loc"},
                   modules=[("opt_loc", _loc_with_truth("opt_loc", optional=True))])
    a = nodes(assemble_dataflow(*profiles(plain), plain))["test_loc"]
    b = nodes(assemble_dataflow(*profiles(opt), opt))["opt_loc"]
    assert "truth" not in b["inputs"]
    assert b["inputs"] == a["inputs"] and b["outputs"] == a["outputs"]


# --- nav modules P2: sim2d gets a scan sensor and wheel odometry for a module that runs in the sim ---

SIM_LOC = dict(TEST_LOC, sim={"slots": ["lidar2d"], "odom": True})


def _sim2d(layout):
    robot, site = profiles(layout)
    return assemble_configs(robot, site, {}, layout)["sim2d.json"]


def _mount(s):
    return [s["mount"]["xyz"][0], s["mount"]["xyz"][1], pytest.approx(math.degrees(s["mount"]["rpy"][2]), abs=1e-6)]


def test_sim2d_gets_a_scan_sensor_for_a_sim_capable_localization(tmp_path):
    sim = _sim2d(make_pkg(tmp_path, {"lidar2d": FRONT}, {"localization": "test_loc"}, modules=[("test_loc", SIM_LOC)]))
    assert sim["scan_sensor"] == {"mount": _mount(FRONT), "n": 720, "range_min": 0.15, "range_max": 12.0,
                                  "noise_sigma": 0.0, "period_ticks": 2}
    assert sim["odom"] == {"w_gain": 1.0, "sigma_v": 0.0, "sigma_w": 0.0, "seed": 1}
    assert "scan_sensor_default" not in sim and "odom_default" not in sim


def test_sim2d_scan_sensor_uses_the_bound_instance(tmp_path):   # Review Focus 2
    pipeline = {"localization": "test_loc", "bindings": {"test_loc.lidar2d": "rear"}}
    sim = _sim2d(make_pkg(tmp_path, {"front": FRONT, "rear": REAR}, pipeline, modules=[("test_loc", SIM_LOC)]))
    assert sim["scan_sensor"]["mount"] == _mount(REAR)


def _odd_loc(slots):
    doc = copy.deepcopy(TEST_LOC)
    doc.pop("requires")
    doc["nodes"][0]["inputs"].pop("scan")
    doc["config"]["test_loc"].pop("derive")
    doc["sim"] = {"slots": slots}
    return doc


def _no_super_lio(doc):
    doc["modules"].pop("super_lio", None)      # the base's tuning of a module this pipeline does not choose


def test_sim_slot_without_a_sensor_is_an_error(tmp_path):   # Review Focus 1
    layout = make_pkg(tmp_path, None, {"localization": "test_loc"}, modules=[("test_loc", _odd_loc(["lidar2d"]))],
                      patch=_no_super_lio)
    with pytest.raises(ProfileError) as e:
        _sim2d(layout)
    msg = str(e.value)
    assert "test_loc.yaml" in msg and "sim.slots" in msg and "the profile has no lidar2d sensor" in msg, msg


def test_sim2d_simulates_lidar2d_only(tmp_path):
    layout = make_pkg(tmp_path, None, {"localization": "test_loc"}, modules=[("test_loc", _odd_loc(["lidar3d"]))],
                      patch=_no_super_lio)
    with pytest.raises(ProfileError) as e:
        _sim2d(layout)
    assert "sim2d simulates lidar2d only, got lidar3d" in str(e.value), str(e.value)


def _tune(sim2d):
    return lambda doc: doc.setdefault("modules", {}).__setitem__("sim2d", sim2d)


def test_sim2d_tuning_of_scan_sensor_and_odom(tmp_path):
    sim = _sim2d(make_pkg(tmp_path, {"lidar2d": FRONT}, {"localization": "test_loc"}, modules=[("test_loc", SIM_LOC)],
                          patch=_tune({"scan_sensor": {"n": 360, "noise_sigma": 0.01}, "odom": {"w_gain": 1.136}})))
    assert sim["scan_sensor"]["n"] == 360 and sim["scan_sensor"]["noise_sigma"] == 0.01
    assert sim["scan_sensor"]["mount"] == _mount(FRONT) and sim["scan_sensor"]["range_max"] == 12.0
    assert sim["odom"]["w_gain"] == 1.136 and sim["odom"]["seed"] == 1


def test_sim2d_scan_sensor_mount_cannot_be_tuned(tmp_path):
    layout = make_pkg(tmp_path, {"lidar2d": FRONT}, {"localization": "test_loc"}, modules=[("test_loc", SIM_LOC)],
                      patch=_tune({"scan_sensor": {"mount": [0, 0, 0]}}))
    with pytest.raises(ProfileError) as e:
        _sim2d(layout)
    assert "modules.sim2d.scan_sensor.mount" in str(e.value) and "derived from the profile" in str(e.value), str(e.value)


def test_sim2d_tuning_without_a_module_in_the_sim_is_an_error(tmp_path):
    layout = make_pkg(tmp_path, {"lidar2d": FRONT}, {"localization": "test_loc"},
                      patch=_tune({"scan_sensor": {"n": 360}}))
    with pytest.raises(ProfileError) as e:
        _sim2d(layout)
    assert "modules.sim2d.scan_sensor" in str(e.value) and "sim.slots" in str(e.value), str(e.value)


def test_sim2d_unchanged_without_sim(tmp_path):
    sim = _sim2d(twod(tmp_path))
    assert "scan_sensor" not in sim and "odom" not in sim


# --- P2 final review fix 6: sim: and replay: have defined keys (module_description 1.1) ---

@pytest.mark.parametrize("field,value,words", [
    ("sim", {"slots": "lidar2d"}, "sim.slots"),                       # a string, not a list
    ("sim", {"slot": ["lidar2d"]}, "sim.slot: unknown key"),
    ("sim", {"slots": ["lidar9"]}, "sim.slots"),
    ("sim", {"slots": ["lidar2d"], "odom": "yes"}, "sim.odom"),
    ("replay", {"datset": "d.navrec"}, "replay.datset: unknown key"),
    ("replay", {}, "replay.dataset"),
    ("replay", {"dataset": ""}, "replay.dataset"),
])
def test_sim_and_replay_keys_are_checked(field, value, words):
    doc = dict(copy.deepcopy(TEST_LOC), **{field: value})
    with pytest.raises(ProfileError) as e:
        check_module(doc, "modules/_catalog/test_loc.yaml", TYPES)
    assert words in str(e.value), str(e.value)


def test_valid_sim_and_replay_pass():
    doc = dict(copy.deepcopy(TEST_LOC), sim={"slots": ["lidar2d"], "odom": True}, replay={"dataset": "d/x.navrec"})
    check_module(doc, "modules/_catalog/test_loc.yaml", TYPES)


# --- nav modules P3: scan dropout (robot_profile 1.3) ---

def test_scan_sensor_dropout_reaches_sim2d_json(tmp_path):
    sim = _sim2d(make_pkg(tmp_path, {"lidar2d": FRONT}, {"localization": "test_loc"}, modules=[("test_loc", SIM_LOC)],
                          patch=_tune({"scan_sensor": {"dropout": 0.05}})))
    assert sim["scan_sensor"]["dropout"] == 0.05


def test_scan_sensor_without_dropout_renders_as_before(tmp_path):
    sim = _sim2d(make_pkg(tmp_path, {"lidar2d": FRONT}, {"localization": "test_loc"}, modules=[("test_loc", SIM_LOC)]))
    assert "dropout" not in sim["scan_sensor"]


@pytest.mark.parametrize("bad", [-0.1, 1.0, "x", True])
def test_scan_sensor_dropout_out_of_range_is_refused(tmp_path, bad):   # Review Focus 5
    layout = make_pkg(tmp_path, {"lidar2d": FRONT}, {"localization": "test_loc"}, modules=[("test_loc", SIM_LOC)],
                      patch=_tune({"scan_sensor": {"dropout": bad}}))
    with pytest.raises(ProfileError) as e:
        _sim2d(layout)
    msg = str(e.value)
    assert "modules.sim2d.scan_sensor.dropout" in msg and "unknown" not in msg, msg   # refused for its value, not its name
