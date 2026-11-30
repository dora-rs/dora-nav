"""A separate IMU (sensors.imu), the lidar driver's point_format, and @IMU@ in the dataflow template (Hunter SE plan 1,
Task 1.2). Profiles are the Tracer's robot.yaml with fields changed, written to tmp_path; derivations are checked
through the template renderer's _derive_* functions (legacy_derive.py, the oracle of profile_lib/derive.py) and through
render_configs end to end."""
import math
import os

import pytest
import yaml

from profile_lib.geometry import compose, inverse
from legacy_derive import _derive_hdl, _derive_super_lio
from profile_lib.render_configs import render_configs
from profile_lib.render_dataflow import render_dataflow
from profile_lib.schema import ProfileError, load_driver, load_robot, load_site

REPO = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", "..", ".."))
TRACER = os.path.join(REPO, "robots", "tracer_mini", "robot.yaml")
SITE = os.path.join(REPO, "sites", "garage_20261121", "site.yaml")


def _tracer_doc():
    with open(TRACER) as f:
        doc = yaml.safe_load(f)
    doc.pop("studio", None)          # the model path is relative to robots/tracer_mini
    return doc


def _write(tmp_path, doc, name="imu_test_bot"):
    doc = dict(doc, robot=name)
    d = tmp_path / "robots" / name
    d.mkdir(parents=True)
    p = d / "robot.yaml"
    p.write_text(yaml.safe_dump(doc))
    return str(p)


def _separate(lidar_mount, imu_mount, accel_unit=None):
    doc = _tracer_doc()
    lidar = doc["sensors"]["lidar"]
    lidar.pop("imu_in_lidar")
    lidar["mount"] = lidar_mount
    imu = {"driver": "wit_hwt9073", "mount": imu_mount}
    if accel_unit:
        imu["accel_unit"] = accel_unit
    doc["sensors"]["imu"] = imu
    return doc


def _derived(entries):
    return {path: value for path, value, _src in entries}


def _pose(p):
    return (list(p["xyz"]), list(p.get("rpy", [0.0, 0.0, 0.0])))


def test_tracer_has_no_separate_imu():
    assert load_robot(TRACER)["sensors"]["imu"] is None


def test_separate_imu_loads(tmp_path):
    p = load_robot(_write(tmp_path, _separate({"xyz": [0.1, 0, 0.6]}, {"xyz": [0.0, 0.05, 0.4]})))
    imu = p["sensors"]["imu"]
    assert imu["driver"] == "wit_hwt9073"
    assert imu["mount"] == {"xyz": [0.0, 0.05, 0.4], "rpy": [0.0, 0.0, 0.0]}
    assert imu["accel_unit"] == "g" and imu["params"] == {}


def test_both_imu_sources_is_an_error(tmp_path):            # Review Focus 5 (both written)
    doc = _tracer_doc()                                        # has sensors.lidar.imu_in_lidar
    doc["sensors"]["imu"] = {"driver": "wit_hwt9073", "mount": {"xyz": [0.0, 0.05, 0.4]}}
    with pytest.raises(ProfileError) as e:
        load_robot(_write(tmp_path, doc))
    assert "sensors.imu" in str(e.value) and "sensors.lidar.imu_in_lidar" in str(e.value)


def test_separate_imu_super_lio_extrinsics(tmp_path):
    robot = load_robot(_write(tmp_path, _separate({"xyz": [0.10, 0.0, 0.60]}, {"xyz": [0.0, 0.05, 0.40]})))
    d = _derived(_derive_super_lio(robot, load_site(SITE)))
    lidar_imu = d[("lio.extrinsic.lidar_imu",)]
    assert lidar_imu[:3] == pytest.approx([0.10, -0.05, 0.20])          # the lidar in the IMU frame
    assert lidar_imu[3:] == pytest.approx([1, 0, 0, 0, 1, 0, 0, 0, 1])
    assert d[("lio.extrinsic.odom_robo",)] == pytest.approx([0.0, 0.05, 0.40, 0.0, 0.0, 0.0])


def test_separate_imu_matches_equivalent_imu_in_lidar(tmp_path):
    lidar_mount = {"xyz": [0.10, 0.0, 0.60], "rpy": [0.0, 0.1, 0.0]}
    imu_mount = {"xyz": [0.02, 0.05, 0.40], "rpy": [0.0, 0.0, 1.5708]}
    sep = load_robot(_write(tmp_path, _separate(lidar_mount, imu_mount), "sep_bot"))
    eq = _tracer_doc()
    t, r = compose(inverse(_pose(lidar_mount)), _pose(imu_mount))
    eq["sensors"]["lidar"]["mount"] = lidar_mount
    eq["sensors"]["lidar"]["imu_in_lidar"] = {"xyz": list(t), "rpy": list(r)}
    same = load_robot(_write(tmp_path, eq, "eq_bot"))
    site = load_site(SITE)
    for derive in (_derive_super_lio, _derive_hdl):
        a, b = _derived(derive(sep, site)), _derived(derive(same, site))
        assert a.keys() == b.keys()
        for k in a:
            if isinstance(a[k], list):
                assert a[k] == pytest.approx(b[k], abs=1e-6), k
            elif isinstance(a[k], dict):
                for kk in a[k]:
                    if isinstance(a[k][kk], dict):
                        assert a[k][kk] == pytest.approx(b[k][kk], abs=1e-6), (k, kk)
                    else:
                        assert a[k][kk] == pytest.approx(b[k][kk], abs=1e-6), (k, kk)
            else:
                assert a[k] == b[k], k


def test_hdl_accel_unit_from_separate_imu(tmp_path):
    robot = load_robot(_write(tmp_path, _separate({"xyz": [0.1, 0, 0.6]}, {"xyz": [0.0, 0.05, 0.4]}, "mps2")))
    assert _derived(_derive_hdl(robot, load_site(SITE)))[("imu", "acceleration_unit")] == "mps2"


def test_point_format_derives_hdl_input_format():
    livox = load_driver("livox_mid360", os.path.join(REPO, "robots", "_drivers"))
    d = _derived(_derive_hdl(load_robot(TRACER), load_site(SITE), {"lidar_driver": livox}))
    assert d[("scan_matching", "input_format")] == "MID360"          # livox_mid360.yaml point_format
    assert ("scan_matching", "input_format") not in _derived(_derive_hdl(load_robot(TRACER), load_site(SITE)))
    hdl = render_configs(load_robot(TRACER), load_site(SITE), {}, REPO)["hdl.json"]
    assert hdl["scan_matching"]["input_format"] == "MID360"


def test_driver_point_format_checked(tmp_path):
    d = tmp_path / "drivers"
    d.mkdir()
    (d / "bad_lidar.yaml").write_text(yaml.safe_dump(
        {"name": "bad_lidar", "kind": "lidar", "implemented": True, "point_format": "PCD", "node": {"path": "x"}}))
    with pytest.raises(ProfileError) as e:
        load_driver("bad_lidar", str(d))
    assert "point_format" in str(e.value)


def test_tracer_dataflow_imu_wiring_unchanged():
    text = render_dataflow(load_robot(TRACER), load_site(SITE), REPO)
    assert text.count("imu: {source: livox/imu, queue_size: 400}") == 2
    assert "@IMU" not in text


# --- the Helios-16P driver (Task 1.3) ---

HELIOS_NET = {"nic": "eno1", "host_ip": "192.168.2.50", "lidar_ip": "192.168.2.200", "msop_port": 6699,
              "difop_port": 7788}


def _helios(with_imu=True):
    doc = _separate({"xyz": [0.10, 0.0, 0.60]}, {"xyz": [0.0, 0.05, 0.40]})
    doc["sensors"]["lidar"]["driver"] = "rslidar_helios16p"
    doc["sensors"]["lidar"]["network"] = dict(HELIOS_NET)
    doc["sensors"]["imu"]["params"] = {"port": "/dev/serial/by-id/usb-FTDI_test-if00-port0"}   # wit_hwt9073 needs it
    if not with_imu:
        doc["sensors"].pop("imu")
    return doc


def test_helios_lidar_config(tmp_path):
    files = render_configs(load_robot(_write(tmp_path, _helios())), load_site(SITE), {}, REPO)
    cfg = files["lidar.json"]
    d = cfg["lidar"][0]["driver"]
    assert d["lidar_type"] == "RSHELIOS_16P" and d["host_address"] == "192.168.2.50"
    assert d["msop_port"] == 6699 and d["difop_port"] == 7788 and d["imu_port"] == 0
    assert d["use_lidar_clock"] is False and d["ts_first_point"] is True
    assert cfg["common"] == {"msg_source": 1, "send_point_cloud_dora": True}
    assert "_comment" not in cfg


def test_helios_hdl_input_format_xyzitrr(tmp_path):
    files = render_configs(load_robot(_write(tmp_path, _helios())), load_site(SITE), {}, REPO)
    assert files["hdl.json"]["scan_matching"]["input_format"] == "XYZITRR"


def test_lidar_without_imu_needs_separate_imu(tmp_path):    # Review Focus 5 (neither, for a lidar with no IMU)
    robot = load_robot(_write(tmp_path, _helios(with_imu=False)))
    for render in (lambda: render_configs(robot, load_site(SITE), {}, REPO),
                   lambda: render_dataflow(robot, load_site(SITE), REPO)):
        with pytest.raises(ProfileError) as e:
            render()
        assert "sensors.imu" in str(e.value) and "rslidar_helios16p" in str(e.value)


# --- the IMU driver wit_hwt9073: gen/imu.json and the IMU node in the dataflow (Task 1.4) ---

IMU_PORT = "/dev/serial/by-id/usb-FTDI_test-if00-port0"


def _helios_wit(params=None):
    doc = _helios()
    doc["sensors"]["imu"]["params"] = {"port": IMU_PORT} if params is None else params
    return doc


def test_imu_config_rendered(tmp_path):
    files = render_configs(load_robot(_write(tmp_path, _helios_wit({"port": IMU_PORT, "baud": 230400}))),
                           load_site(SITE), {}, REPO)
    imu = dict(files["imu.json"])
    assert imu.pop("_comment")
    assert imu == {"port": IMU_PORT, "baud": 230400, "slave_id": 80, "timeout_ms": 8, "frame_id": "imu"}


def test_imu_port_required(tmp_path):
    with pytest.raises(ProfileError) as e:
        render_configs(load_robot(_write(tmp_path, _helios_wit({}))), load_site(SITE), {}, REPO)
    assert "sensors.imu.params.port" in str(e.value)


def test_imu_unknown_param_rejected(tmp_path):
    with pytest.raises(ProfileError) as e:
        render_configs(load_robot(_write(tmp_path, _helios_wit({"port": IMU_PORT, "speed": 1}))),
                       load_site(SITE), {}, REPO)
    assert "sensors.imu.params.speed" in str(e.value)


def test_dataflow_with_separate_imu(tmp_path):
    text = render_dataflow(load_robot(_write(tmp_path, _helios_wit())), load_site(SITE), REPO)
    assert "@IMU" not in text
    nodes = {n["id"]: n for n in yaml.safe_load(text)["nodes"]}
    assert nodes["rslidar"]["args"] == "gen/lidar.json"
    assert nodes["rslidar"]["env"]["POINT_CLOUD_FORMAT"] == "XYZITRR"
    imu = nodes["imu"]
    assert imu["path"] == "../../build/modules/drivers/wit_imu_dora/wit_imu_dora_node"
    assert imu["args"] == "gen/imu.json" and imu["outputs"] == ["imu"]
    assert imu["inputs"]["tick"] == {"source": "dora/timer/millis/5", "queue_size": 1}
    for consumer in ("super_lio", "hdl"):
        assert nodes[consumer]["inputs"]["imu"]["source"] == "imu/imu"
        assert nodes[consumer]["inputs"]["pointcloud"]["source"] == "rslidar/pointcloud"


# --- the phase 1-2 sensor profile robots/sensor_rig_helios_wit (Task 1.7) ---

RIG = os.path.join(REPO, "robots", "sensor_rig_helios_wit", "robot.yaml")


def test_sensor_rig_renders():
    robot = load_robot(RIG)
    files = render_configs(robot, load_site(SITE), {}, REPO)
    for name in ("lidar.json", "imu.json", "super_lio.yaml", "hdl.json"):
        assert name in files, name
    assert files["imu.json"]["port"] == robot["sensors"]["imu"]["params"]["port"]
    assert files["lidar.json"]["lidar"][0]["driver"]["lidar_type"] == "RSHELIOS_16P"
    assert files["hdl.json"]["scan_matching"]["input_format"] == "XYZITRR"
    text = render_dataflow(robot, load_site(SITE), REPO)
    nodes = {n["id"] for n in yaml.safe_load(text)["nodes"]}
    assert {"rslidar", "imu", "super_lio", "hdl"} <= nodes
