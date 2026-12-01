"""Module descriptions: format, loader, legacy driver compatibility (profile_lib/modules.py; spec 8.3, 8.4)."""
import copy
import os

import pytest
import yaml

from profile_lib.layout import PACKAGE_MANIFEST, Layout
from profile_lib.modules import (CONTRACTS, ROLES, SPINE_ROLES, check_module, load_module, module_from_driver)
from profile_lib.schema import ProfileError, load_driver_file
from profile_lib.types import load_types
from test_sensors_pipeline import manifest

REPO = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", "..", ".."))
TYPES = load_types([REPO])


def good():
    return {
        "module": "demo_loc", "role": "localization", "contract": {"localization": 1}, "flows": ["nav"],
        "requires": {"slots": ["lidar3d", "imu"], "site": ["pcd"]},
        "provides": {"localization.pose": {"from": "a/pose", "type": "pose.map_base/v1"}},
        "observe": {"refine_state": "localization.pose", "raw": "a/pose"},
        "nodes": [{"id": "a", "path": "bin/a", "args": "@GEN@/a.json", "outputs": ["pose"],
                   "inputs": {"cloud": {"port": "sensor.lidar3d.cloud", "accepts": ["cloud.MID360/v1"], "queue_size": 4},
                              "tick": "dora/timer/millis/100", "q": {"source": "x/y", "queue_size": 2}}}],
        "config": {"a": {"node": "a", "gen": "a.json", "default": "d.json", "from_profile": {"k": "kinematics.max_linear"},
                         "derive": ["footprint_stop_zone", {"sensor_mount": {"slot": "lidar3d"}}]}},
    }


def write(root, name, desc, sub="_catalog"):
    d = os.path.join(str(root), "modules", sub)
    os.makedirs(d, exist_ok=True)
    with open(os.path.join(d, name + ".yaml"), "w") as f:
        yaml.safe_dump(desc, f, sort_keys=False)


def tree(tmp_path):
    """A scratch Dora Nav tree: its interface versions (contracts/versions.yaml: a package's manifest is checked
    against them first) and the module descriptions a test writes."""
    core = tmp_path / "core"
    (core / "contracts").mkdir(parents=True, exist_ok=True)
    (core / "contracts" / "versions.yaml").write_text(open(os.path.join(REPO, "contracts", "versions.yaml")).read())
    return core


def test_constants():
    assert "tracker" in ROLES and "spine.gate" in SPINE_ROLES and CONTRACTS["chassis"] == (1,)


def test_good_description_loads(tmp_path):
    core = tree(tmp_path)
    write(core, "demo_loc", good())
    m = load_module(Layout(core), "demo_loc", TYPES)
    assert m["_file"] == os.path.join("modules", "_catalog", "demo_loc.yaml")
    assert m["_root"] == str(core)
    assert m["provides"]["localization.pose"]["type"] == "pose.map_base/v1"


def test_good_spine_description_in_core_loads(tmp_path):
    core = tree(tmp_path)
    d = {"module": "cmd_gate", "role": "spine.gate", "fixed": True, "flows": ["nav"],
         "nodes": [{"id": "cmd_gate", "path": "bin/g", "outputs": ["cmd_vel"]}],
         "provides": {"gate.cmd_vel": {"from": "cmd_gate/cmd_vel", "type": "cmd_vel/v1"}}}
    write(core, "cmd_gate", d, sub=os.path.join("_catalog", "spine"))
    assert load_module(Layout(core), "cmd_gate", TYPES)["fixed"] is True


def test_spine_in_a_package_is_an_error(tmp_path):
    core = tree(tmp_path)
    pkg = tmp_path / "pkg"
    pkg.mkdir()
    (pkg / PACKAGE_MANIFEST).write_text(manifest("p"))
    d = {"module": "mygate", "role": "spine.gate", "fixed": True, "flows": ["nav"],
         "nodes": [{"id": "g", "path": "bin/g", "outputs": ["o"]}], "provides": {}}
    write(pkg, "mygate", d)
    with pytest.raises(ProfileError, match="core"):
        load_module(Layout(core, pkg, tmp_path / "ws"), "mygate", TYPES)


@pytest.mark.parametrize("patch,msg", [
    ({"role": "planner"}, "role"),
    ({"contract": {"localization": 9}}, "contract"),
    ({"provides": {"localization.pose": {"from": "x/y", "type": "pose.map_base/v1"}}}, "provides.localization.pose.from"),
    ({"nodes": [{"id": "a", "path": "p", "inputs": {"s": {"port": "sensor.lidar3d.cloud"}}}]}, "accepts"),
    ({"nodes": [{"id": "a", "path": "p", "inputs": {"s": {"port": "x", "accepts": ["cloud.*"]}}}]}, "wildcard"),
    ({"config": {"a": {"node": "a", "gen": "a.json", "default": "d.json",
                       "from_profile": {"k": "sensors.lidar.mount"}}}}, "slot"),
    ({"provides": {"tracker.arm": {"from": "a/arm", "type": "arm/v1"}}}, "arm"),
    ({"role": "spine.gate"}, "fixed"),
    ({"bogus": 1}, "unknown field"),
    ({"kind": "lidar3d"}, "kind"),
    ({"fixed": True}, "fixed"),
    ({"flows": ["warp"]}, "flows"),
    ({"provides": {"localization.pose": {"from": "a/pose", "type": "pose.nope/v1"}}}, "provides.localization.pose.type"),
    ({"provides": {"localization.pose": {"from": "a/nothing", "type": "pose.map_base/v1"}}}, "provides.localization.pose.from"),
    ({"nodes": [{"id": "a", "path": "p", "bogus": 1}]}, "nodes[0].bogus"),
    ({"nodes": [{"id": "a", "path": "p", "outputs": ["pose"]}, {"id": "a", "path": "p"}]}, "duplicate"),
    ({"nodes": [{"id": "a", "path": "p", "outputs": ["pose"], "inputs": {"s": 7}}]}, "nodes[0].inputs.s"),
    ({"config": {"a": {"node": "zz", "gen": "a.json", "default": "d.json"}}}, "config.a.node"),
    ({"config": {"a": {"node": "a", "gen": "a.json"}}}, "default"),
    ({"config": {"a": {"node": "a", "gen": "a.json", "default": "d.json", "build": "b"}}}, "build"),
    ({"config": {"a": {"node": "a", "gen": "a.json", "default": "d.json", "derive": [3]}}}, "derive"),
    ({"config": {"a": {"node": "a", "gen": "a.json", "default": "d.json",
                       "derive": [{"sensor_mount": {"slot": "sensors.lidar"}}]}}}, "slot"),
    ({"config": {"a": {"node": "a", "gen": "a.json", "default": "d.json", "derive": [{"x": 1, "y": 2}]}}}, "derive"),
    ({"observe": {"o": "nowhere"}}, "observe.o"),
])
def test_bad_description_names_file_and_field(tmp_path, patch, msg):
    core = tree(tmp_path)
    d = good()
    d.update(copy.deepcopy(patch))
    write(core, "demo_loc", d)
    with pytest.raises(ProfileError) as e:
        load_module(Layout(core), "demo_loc", TYPES)
    text = str(e.value)
    assert os.path.join("modules", "_catalog", "demo_loc.yaml") in text
    assert msg in text


def test_name_must_match_file(tmp_path):
    core = tree(tmp_path)
    d = good()
    d["module"] = "other"
    write(core, "demo_loc", d)
    with pytest.raises(ProfileError, match="module"):
        load_module(Layout(core), "demo_loc", TYPES)


def test_missing_description_is_an_error(tmp_path):
    with pytest.raises(ProfileError, match="nope"):
        load_module(Layout(tree(tmp_path)), "nope", TYPES)


def sensor():
    return {"module": "rplidar_a1", "role": "sensor", "kind": "lidar2d", "contract": {"sensor": 1}, "flows": ["nav"],
            "provides": {"scan": {"from": "@SELF@/scan", "type": "scan.sensor/v1"}},
            "nodes": [{"id": "@SELF@", "path": "bin/rp", "args": "@GEN@/@SELF@.json", "outputs": ["scan"],
                       "env": {"X": "@SELF@"}}],
            "config": {"rplidar": {"node": "@SELF@", "gen": "@SELF@.json", "default": "d.json",
                                   "from_profile": {"serial_port": "self.params.port"}}}}


def test_new_sensor_description_may_use_self(tmp_path):
    core = tree(tmp_path)
    write(core, "rplidar_a1", sensor())
    m = load_module(Layout(core), "rplidar_a1", TYPES)
    assert m["nodes"][0]["id"] == "@SELF@"


def test_self_outside_a_sensor_is_an_error(tmp_path):
    core = tree(tmp_path)
    d = good()
    d["config"]["a"]["from_profile"] = {"port": "self.params.port"}
    write(core, "demo_loc", d)
    with pytest.raises(ProfileError, match="self"):
        load_module(Layout(core), "demo_loc", TYPES)


def test_self_placeholder_outside_a_sensor_is_an_error(tmp_path):
    core = tree(tmp_path)
    d = good()
    d["nodes"][0]["env"] = {"X": "@SELF@"}
    write(core, "demo_loc", d)
    with pytest.raises(ProfileError, match="@SELF@"):
        load_module(Layout(core), "demo_loc", TYPES)


def test_sensor_needs_a_known_kind(tmp_path):
    core = tree(tmp_path)
    d = sensor()
    d["kind"] = "radar"
    write(core, "rplidar_a1", d)
    with pytest.raises(ProfileError, match="kind"):
        load_module(Layout(core), "rplidar_a1", TYPES)


def legacy(name):
    path = os.path.join(REPO, "robots", "_drivers", name + ".yaml")
    return load_driver_file(path), "robots/_drivers/%s.yaml" % name


def test_legacy_lidar_becomes_sensor_module():
    d, f = legacy("livox_mid360")
    m = module_from_driver(d, f, REPO, "lidar", "livox")
    assert m["role"] == "sensor" and m["kind"] == "lidar3d"
    assert m["provides"]["cloud"] == {"from": "livox/pointcloud", "type": "cloud.MID360/v1"}
    assert m["provides"]["imu"] == {"from": "livox/imu", "type": "imu/v1"}
    assert m["_file"] == f and m["_root"] == REPO
    check_module(m, f, TYPES)   # a legacy description passes the format check too (sensors.* is allowed in it)
    assert m["nodes"][0]["id"] == "livox"
    assert "@GEN@/lidar.json" in m["nodes"][0]["env"]["LIVOX_CONFIG"]


def test_legacy_lidar_without_imu_output():
    d, f = legacy("rslidar_helios16p")
    m = module_from_driver(d, f, REPO, "lidar", "rslidar")
    assert list(m["provides"]) == ["cloud"] and m["provides"]["cloud"]["type"] == "cloud.XYZITRR/v1"


def test_legacy_lidar_without_point_format_is_an_error():
    d, f = legacy("livox_mid360")
    del d["point_format"]
    with pytest.raises(ProfileError) as e:
        module_from_driver(d, f, REPO, "lidar", "livox")
    assert str(e.value) == "%s: point_format: missing (the type of the pointcloud output)" % f


def test_legacy_imu():
    d, f = legacy("wit_hwt9073")
    m = module_from_driver(d, f, REPO, "imu", "wit")
    assert m["kind"] == "imu" and m["provides"] == {"imu": {"from": "wit/imu", "type": "imu/v1"}}
    check_module(m, f, TYPES)


def test_legacy_chassis_with_odom():
    d, f = legacy("tracer_agilex")
    m = module_from_driver(d, f, REPO, "chassis", "chassis")
    assert m["role"] == "chassis"
    assert m["provides"]["chassis.state"] == {"from": "chassis/state", "type": "chassis.state/v1"}
    assert m["provides"]["chassis.odom"] == {"from": "chassis/odom", "type": "odom.wheel/v1"}
    check_module(m, f, TYPES)


def test_legacy_chassis_without_odom_provides_state_only():
    d, f = legacy("hunter_v2")
    m = module_from_driver(d, f, REPO, "chassis", "chassis")
    assert list(m["provides"]) == ["chassis.state"]
    assert m["nodes"][0]["id"] == "chassis" and m["nodes"][0]["args"] == "@GEN@/chassis.json"


def test_legacy_node_errors_come_from_the_node_block_check():
    d, f = legacy("hunter_v2")
    d["node"]["bogus"] = 1
    with pytest.raises(ProfileError, match="node.bogus"):
        module_from_driver(d, f, REPO, "chassis", "chassis")


def test_package_module_shadowing_core_is_an_error(tmp_path):
    core = tree(tmp_path)
    pkg = tmp_path / "pkg"
    pkg.mkdir()
    (pkg / PACKAGE_MANIFEST).write_text(manifest("p"))
    write(core, "demo_loc", good())
    write(pkg, "demo_loc", good())
    with pytest.raises(ProfileError, match="shadow"):
        load_module(Layout(core, pkg, tmp_path / "ws"), "demo_loc", TYPES)


def test_module_in_both_catalog_and_spine_is_an_error(tmp_path):
    core = tree(tmp_path)
    write(core, "demo_loc", good())
    write(core, "demo_loc", good(), sub=os.path.join("_catalog", "spine"))
    with pytest.raises(ProfileError, match="demo_loc"):
        Layout(core).module("demo_loc")


def test_package_module_is_found_with_its_root(tmp_path):
    core = tree(tmp_path)
    pkg = tmp_path / "pkg"
    pkg.mkdir()
    (pkg / PACKAGE_MANIFEST).write_text(manifest("p"))
    write(pkg, "demo_loc", good())
    m = load_module(Layout(core, pkg, tmp_path / "ws"), "demo_loc", TYPES)
    assert m["_root"] == str(pkg)


def test_file_may_not_set_underscore_fields(tmp_path):
    core = tree(tmp_path)
    d = good()
    d["_legacy"] = True
    d["config"]["a"]["from_profile"] = {"k": "sensors.lidar.mount"}
    write(core, "demo_loc", d)
    with pytest.raises(ProfileError, match="_legacy: reserved field"):
        load_module(Layout(core), "demo_loc", TYPES)


def role_desc(role, contract):
    d = good()
    d["role"] = role
    d.pop("contract")
    if contract is not None:
        d["contract"] = contract
    return d


@pytest.mark.parametrize("role,contract", [("mapper", {"localization": 1}), ("obstacle", {"sensor": 1}),
                                           ("tracker", None), ("tracker", {}), ("path_source", None),
                                           ("world_model", None)])
def test_contract_by_role_loads(tmp_path, role, contract):
    core = tree(tmp_path)
    write(core, "demo_loc", role_desc(role, contract))
    load_module(Layout(core), "demo_loc", TYPES)


@pytest.mark.parametrize("role,contract", [("chassis", {"localization": 1}), ("localization", None),
                                           ("obstacle", {"localization": 1}), ("tracker", {"sensor": 1}),
                                           ("localization", {"localization": 1, "sensor": 1})])
def test_contract_by_role_errors(tmp_path, role, contract):
    core = tree(tmp_path)
    write(core, "demo_loc", role_desc(role, contract))
    with pytest.raises(ProfileError, match="contract"):
        load_module(Layout(core), "demo_loc", TYPES)


# --- kinematics conditions (when:) and extra config defaults (the U-turn, db066e4) ---

ACK = {"kinematics": ["ackermann"]}


def conditional():
    """good() with a `when` on an input, an output, an observe entry and an extra_defaults block."""
    d = good()
    n = d["nodes"][0]
    n["outputs"] = ["pose", {"name": "extra", "when": ACK}]
    n["inputs"]["hint"] = {"port": "tracker.replan", "accepts": ["replan_request/v1"], "when": ACK}
    n["inputs"]["raw"] = {"source": "x/z", "when": {"kinematics": ["differential", "ackermann"]}}
    d["observe"]["extra_seen"] = {"from": "a/extra", "when": ACK}
    d["config"]["a"]["extra_defaults"] = [{"when": ACK, "values": {"k2": 0.5, "flag": True}}]
    return d


def test_when_on_inputs_outputs_observe_and_defaults_loads(tmp_path):
    core = tree(tmp_path)
    write(core, "demo_loc", conditional())
    m = load_module(Layout(core), "demo_loc", TYPES)
    assert m["nodes"][0]["outputs"][1] == {"name": "extra", "when": ACK}
    assert m["config"]["a"]["extra_defaults"][0]["values"] == {"k2": 0.5, "flag": True}


def _resolved(kinematics):
    from profile_lib.modules import resolve_when
    m = check_module(conditional(), "pkg/m.yaml", TYPES)
    m["provides"]["extra.port"] = {"from": "a/extra", "type": "pose.map_base/v1"}
    m["observe"]["via_port"] = "extra.port"
    return resolve_when(m, {"robot": "r", "kinematics": {"type": kinematics}})


def test_resolve_when_keeps_what_holds_and_drops_the_rest():
    ack, diff = _resolved("ackermann"), _resolved("differential")
    assert ack["nodes"][0]["outputs"] == ["pose", "extra"] and diff["nodes"][0]["outputs"] == ["pose"]
    assert ack["nodes"][0]["inputs"]["hint"] == {"port": "tracker.replan", "accepts": ["replan_request/v1"]}
    assert "hint" not in diff["nodes"][0]["inputs"]
    assert ack["nodes"][0]["inputs"]["raw"] == diff["nodes"][0]["inputs"]["raw"] == "x/z"   # {source} alone: the string
    assert ack["observe"]["extra_seen"] == "a/extra" and "extra_seen" not in diff["observe"]
    # a provided port, and an observe entry, whose output a `when` leaves out go with it
    assert "extra.port" in ack["provides"] and "extra.port" not in diff["provides"]
    assert ack["observe"]["via_port"] == "extra.port" and "via_port" not in diff["observe"]
    assert diff["config"] == ack["config"]           # the blocks stay: assemble_configs needs both sides


@pytest.mark.parametrize("where,when,field,words", [
    ("output", {"robot": ["hunter_se"]}, "nodes[0].outputs[1].when.robot", "unknown condition"),
    ("output", {"kinematics": ["omni"]}, "nodes[0].outputs[1].when.kinematics", "unknown kinematics type 'omni'"),
    ("input", {"kinematics": "ackermann"}, "nodes[0].inputs.hint.when.kinematics", "list"),
    ("input", {}, "nodes[0].inputs.hint.when", "kinematics"),
    ("input", ["ackermann"], "nodes[0].inputs.hint.when", "mapping"),
    ("source", {"flow": ["nav"]}, "nodes[0].inputs.raw.when.flow", "unknown condition"),
    ("observe", {"kinematics": []}, "observe.extra_seen.when.kinematics", "list"),
    ("defaults", {"kinematics": ["ackermann"], "site": ["x"]}, "config.a.extra_defaults[0].when.site",
     "unknown condition"),
])
def test_bad_when_is_a_description_error(where, when, field, words):
    d = conditional()
    n = d["nodes"][0]
    target = {"output": n["outputs"][1], "input": n["inputs"]["hint"], "source": n["inputs"]["raw"],
              "observe": d["observe"]["extra_seen"], "defaults": d["config"]["a"]["extra_defaults"][0]}[where]
    target["when"] = when
    with pytest.raises(ProfileError) as e:
        check_module(d, "pkg/m.yaml", TYPES)
    assert str(e.value).startswith("pkg/m.yaml: %s: " % field) and words in str(e.value), str(e.value)


@pytest.mark.parametrize("patch,field,words", [
    (lambda d: d["nodes"][0].update(outputs=["pose", {"name": "extra"}]), "nodes[0].outputs[1]", "when"),
    (lambda d: d["nodes"][0].update(outputs=["pose", {"name": "pose", "when": ACK}]), "nodes[0].outputs", "distinct"),
    (lambda d: d["nodes"][0].update(outputs=["pose", {"name": "x", "when": ACK, "q": 1}]), "nodes[0].outputs[1].q",
     "unknown field"),
    (lambda d: d["observe"].update(extra_seen={"from": "a/extra"}), "observe.extra_seen", "when"),
    (lambda d: d["observe"].update(extra_seen={"from": "nowhere", "when": ACK}), "observe.extra_seen", "neither"),
    (lambda d: d["config"]["a"].update(extra_defaults=[{"values": {"k2": 1}}]), "config.a.extra_defaults[0].when",
     "missing"),
    (lambda d: d["config"]["a"].update(extra_defaults=[{"when": ACK, "values": {}}]),
     "config.a.extra_defaults[0].values", "non-empty mapping"),
    (lambda d: d["config"]["a"].update(extra_defaults=[{"when": ACK, "values": {"k2": 1}, "x": 1}]),
     "config.a.extra_defaults[0].x", "unknown field"),
    (lambda d: d["config"]["a"].update(extra_defaults=[{"when": ACK, "values": {"k2": 1}},
                                                       {"when": {"kinematics": ["differential"]}, "values": {"k2": 2}}]),
     "config.a.extra_defaults[1].values.k2", "also in extra_defaults[0]"),
    (lambda d: d["config"]["a"].update(extra_defaults={"when": ACK}), "config.a.extra_defaults", "list"),
    (lambda d: d["config"].update(b={"node": "a", "gen": "b.json", "build": "cloud_to_scan",
                                     "extra_defaults": [{"when": ACK, "values": {"k": 1}}]}),
     "config.b.extra_defaults", "default"),
])
def test_bad_conditional_entry_is_a_description_error(patch, field, words):
    d = conditional()
    patch(d)
    with pytest.raises(ProfileError) as e:
        check_module(d, "pkg/m.yaml", TYPES)
    assert str(e.value).startswith("pkg/m.yaml: %s: " % field) and words in str(e.value), str(e.value)


# --- the required-key tables are what the check enforces (nav modules C4 review I2): the module_description
# fingerprint covers them (test_versions.test_a_required_key_or_name_pattern_change_is_seen), so a key the check makes
# required changes the fingerprint ---

@pytest.mark.parametrize("table,key,base,patch,field", [
    ("TOP_REQUIRED", "requires", conditional, lambda d: d.pop("requires"), "requires"),
    ("NOT_SPINE_REQUIRED", "writes_maps", conditional, None, "writes_maps"),
    ("SENSOR_REQUIRED", "observe", sensor, None, "observe"),
    ("NODE_REQUIRED", "outputs", conditional, lambda d: d["nodes"].append({"id": "b", "path": "bin/b"}),
     "nodes[1].outputs"),
    ("INPUT_PORT_REQUIRED", "optional", conditional, None, "nodes[0].inputs.cloud.optional"),
    ("INPUT_SOURCE_REQUIRED", "queue_size", conditional, None, "nodes[0].inputs.raw.queue_size"),
    ("CONFIG_REQUIRED", "required_params", conditional, None, "config.a.required_params"),
])
def test_a_key_made_required_in_its_table_is_required(monkeypatch, table, key, base, patch, field):
    from profile_lib import modules
    d = base()
    if patch:
        patch(d)
    check_module(copy.deepcopy(d), "pkg/m.yaml", TYPES)                # loads as it is
    monkeypatch.setattr(modules, table, getattr(modules, table) + (key,))
    with pytest.raises(ProfileError) as e:
        check_module(d, "pkg/m.yaml", TYPES)
    assert str(e.value).startswith("pkg/m.yaml: %s: " % field) and "missing required field" in str(e.value), \
        str(e.value)


def test_a_bundle_key_made_required_in_its_table_is_required(monkeypatch):
    from profile_lib import bundles
    d = conditional()
    d["bundles"] = {"x_map": {"files": ["m.bin"]}}
    check_module(copy.deepcopy(d), "pkg/m.yaml", TYPES)
    monkeypatch.setattr(bundles, "SPEC_REQUIRED", bundles.SPEC_REQUIRED + ("provides",))
    with pytest.raises(ProfileError, match=r"^pkg/m\.yaml: bundles\.x_map: provides: missing required field"):
        check_module(d, "pkg/m.yaml", TYPES)
