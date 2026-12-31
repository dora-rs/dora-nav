"""FAST-LIO opts into existing roles; physical values still come from profiles."""
import copy
from pathlib import Path

import pytest
import yaml

from profile_lib.assemble import assemble_configs, assemble_dataflow, default_pipeline
from profile_lib.layout import Layout
from profile_lib.modules import load_module
from profile_lib.schema import ProfileError
from profile_lib.types import load_types
from render import load_profiles

ROOT = str(Path(__file__).resolve().parents[3])
CASES = [("tracer_mini", "garage_20261121", "MID360"),
         ("hunter_se", "area_3p2x4p6_20261127", "XYZITRR")]


def selected(name, site):
    robot, place = load_profiles(ROOT, name, site)
    robot = copy.deepcopy(robot)
    # An opt-in profile replaces the LIO tuning along with its selected module.
    robot["modules"].pop("super_lio", None)
    robot["pipeline"] = {"localization": "fast_lio_hdl", "mapper": "fast_lio_map"}
    return robot, place


@pytest.mark.parametrize("module,role", [("fast_lio_hdl", "localization"), ("fast_lio_map", "mapper")])
def test_descriptions_implement_existing_roles(module, role):
    desc = load_module(Layout(ROOT), module, load_types([ROOT]))
    assert desc["role"] == role
    assert desc["contract"] == {"localization": 1}
    assert "execution" not in desc


@pytest.mark.parametrize("name,site,fmt", CASES)
@pytest.mark.parametrize("flow", ["nav", "localization", "mapping"])
def test_selected_flows_wire_real_algorithm_and_preserve_safety(name, site, fmt, flow):
    robot, place = selected(name, site)
    kw = {"flow": flow}
    if flow == "mapping":
        place = None
        kw.update(map_dir="/tmp/fast-lio-test-map", map_origin=(1.25, -2.5, 90))
    nodes = {n["id"]: n for n in yaml.safe_load(assemble_dataflow(robot, place, ROOT, **kw))["nodes"]}
    node = nodes["fast_lio"]
    assert node["path"] == "../../build/modules/odometry/fast_lio_dora/fast_lio_dora_node"
    assert "super_lio" not in nodes
    assert set(node["outputs"]) == {"odom", "cloud_body", "cloud_world"}
    assert node["inputs"]["imu"]["queue_size"] == 400
    if flow == "mapping":
        assert "restart_policy" not in node
        assert node["env"] == {"NAV_MAP_OUT": "/tmp/fast-lio-test-map", "NAV_MAP_ORIGIN": "1.25,-2.5,90"}
        assert "hdl" not in nodes and "cmd_gate" not in nodes
        assert nodes["nav_logger"]["inputs"]["lio_odom"] == "fast_lio/odom"
    else:
        assert node["restart_policy"] == "on-failure"
        assert node["restart_delay"] == 1.0
        assert node["max_restart_delay"] == 10.0
        assert nodes["pose_fuser"]["inputs"]["odom"]["source"] == "fast_lio/odom"
        assert nodes["loc_refine"]["inputs"]["cloud_body"]["source"] == "fast_lio/cloud_body"
        assert nodes["loc_trust"]["inputs"]["odom"]["source"] == "fast_lio/odom"
        assert "hdl" in nodes
        if flow == "nav":
            chassis = nodes[robot["chassis"]["node_id"]]
            assert chassis["inputs"]["cmd_vel"] == "cmd_gate/cmd_vel"
            assert nodes["cmd_gate"]["inputs"]["cmd_vel"] == "pure_pursuit/cmd_vel"
    configs = assemble_configs(robot, place, {}, ROOT, **kw)
    cfg = configs["fast_lio.json"]
    assert cfg["point_format"] == fmt and cfg["imu_accel_unit"] == "g"
    assert cfg["n_scans"] is None
    assert len(cfg["lidar_imu"]) == 12 and len(cfg["imu_in_base"]) == 6
    assert "super_lio.yaml" not in configs and "super_lio_mapping.yaml" not in configs


def test_physical_mounts_are_derived_and_follow_imu_changes():
    robot, site = selected("tracer_mini", "garage_20261121")
    def cfg():
        return assemble_configs(robot, site, {}, ROOT)["fast_lio.json"]
    first = cfg()
    assert first["lidar_imu"] == pytest.approx([-.011, -.02329, .04412, 1, 0, 0, 0, 1, 0, 0, 0, 1])
    assert first["imu_in_base"] == pytest.approx([.041, .02329, .36988, 0, 0, 0])
    robot["sensors"]["lidar"]["imu_in_lidar"]["xyz"][0] = .05
    assert cfg()["lidar_imu"][0] == -.05
    assert cfg()["imu_in_base"][0] == .08


def test_mapping_uses_only_selected_mapper_tuning_like_existing_mappers():
    robot, _ = load_profiles(ROOT, "tracer_mini", "garage_20261121")
    robot["pipeline"] = {"mapper": "fast_lio_map"}
    old_tuning = copy.deepcopy(robot["modules"]["super_lio"])
    cfg = assemble_configs(robot, None, {}, ROOT, flow="mapping", map_dir="/tmp/fast-lio-test-map")
    assert robot["modules"]["super_lio"] == old_tuning
    assert "super_lio_mapping.yaml" not in cfg
    assert cfg["fast_lio.json"]["filter_size_surf"] == .5
    assert not any(key.startswith("lio.") for key in cfg["fast_lio.json"])


@pytest.mark.parametrize("key,value", [("point_format", "XYZITRR"), ("imu_accel_unit", "mps2"),
                                      ("lidar_imu", [0.] * 12), ("imu_in_base", [0.] * 6)])
def test_tuning_cannot_override_profile_owned_values(key, value):
    robot, site = selected("tracer_mini", "garage_20261121")
    robot["modules"]["fast_lio"] = {key: value}
    with pytest.raises(ProfileError, match="derived from the profile"):
        assemble_configs(robot, site, {}, ROOT)


@pytest.mark.parametrize("name,site,fmt", CASES)
def test_existing_defaults_keep_their_original_nodes(name, site, fmt):
    robot, place = load_profiles(ROOT, name, site)
    assert default_pipeline(robot)["localization"] == "lio3d_hdl"
    assert default_pipeline(robot)["mapper"] == "super_lio_map"
    nodes = yaml.safe_load(assemble_dataflow(robot, place, ROOT))["nodes"]
    assert "super_lio" in {n["id"] for n in nodes}
    assert "fast_lio" not in {n["id"] for n in nodes}


@pytest.mark.parametrize("count", [32, 64, 128])
def test_explicit_scan_capacity_overrides_automatic_default(count):
    robot, site = selected("tracer_mini", "garage_20261121")
    robot["modules"]["fast_lio"] = {"n_scans": count}
    cfg = assemble_configs(robot, site, {}, ROOT)["fast_lio.json"]
    assert cfg["n_scans"] == count
