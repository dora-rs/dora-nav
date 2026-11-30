"""A separate IMU (sensors.imu), the lidar driver's point_format, and the IMU's wiring in the dataflow (Hunter SE plan
1, Task 1.2). Profiles are the Tracer's robot.yaml with fields changed, written to tmp_path. The derived extrinsics,
initial pose and units are checked in what the render writes (render_configs -> the assembler: gen/super_lio.yaml,
gen/hdl.json; source "render"), and the same assertions hold for the template renderer's derivations
(legacy_derive.py, source "oracle"), which the render must agree with (test_render_agrees_with_the_oracle)."""
import math
import os

import pytest
import yaml

from profile_lib.geometry import compose, inverse
from legacy_derive import _derive_hdl, _derive_super_lio
from profile_lib.render_configs import _ros_params, render_configs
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


def _separate(lidar_mount, imu_mount, accel_unit=None, params=None):
    doc = _tracer_doc()
    lidar = doc["sensors"]["lidar"]
    lidar.pop("imu_in_lidar")
    lidar["mount"] = lidar_mount
    imu = {"driver": "wit_hwt9073", "mount": imu_mount}
    if accel_unit:
        imu["accel_unit"] = accel_unit
    if params is not None:
        imu["params"] = params
    doc["sensors"]["imu"] = imu
    return doc


RENDERABLE = {"port": "/dev/serial/by-id/usb-FTDI_test-if00-port0"}    # wit_hwt9073's required param, for a render


def _derived(entries):
    return {path: value for path, value, _src in entries}


SUPER_LIO_KEYS = (("lio.extrinsic.lidar_imu",), ("lio.extrinsic.odom_robo",))
HDL_KEYS = (("map", "pcd_file"), ("initial_pose",), ("transform", "lidar_to_base_link"),
            ("imu", "acceleration_unit"))


def _at(doc, path):
    for k in path:
        doc = doc[k]
    return doc


def _rendered(robot, site):
    """The derived keys as the render writes them: gen/super_lio.yaml's parameters and gen/hdl.json."""
    files = render_configs(robot, site, {}, REPO)
    lio = _ros_params(files["super_lio.yaml"], "super_lio.yaml")
    return {"super_lio": {p: _at(lio, p) for p in SUPER_LIO_KEYS},
            "hdl": {p: _at(files["hdl.json"], p) for p in HDL_KEYS}}


def _oracle(robot, site):
    """The same keys from the template renderer's _derive_super_lio / _derive_hdl (legacy_derive)."""
    lio, hdl = _derived(_derive_super_lio(robot, site)), _derived(_derive_hdl(robot, site))
    return {"super_lio": {p: lio[p] for p in SUPER_LIO_KEYS}, "hdl": {p: hdl[p] for p in HDL_KEYS}}


SOURCES = {"render": _rendered, "oracle": _oracle}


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


@pytest.mark.parametrize("source", sorted(SOURCES))
def test_separate_imu_super_lio_extrinsics(tmp_path, source):
    robot = load_robot(_write(tmp_path, _separate({"xyz": [0.10, 0.0, 0.60]}, {"xyz": [0.0, 0.05, 0.40]},
                                                  params=RENDERABLE)))
    d = SOURCES[source](robot, load_site(SITE))["super_lio"]
    lidar_imu = d[("lio.extrinsic.lidar_imu",)]
    assert lidar_imu[:3] == pytest.approx([0.10, -0.05, 0.20])          # the lidar in the IMU frame
    assert lidar_imu[3:] == pytest.approx([1, 0, 0, 0, 1, 0, 0, 0, 1])
    assert d[("lio.extrinsic.odom_robo",)] == pytest.approx([0.0, 0.05, 0.40, 0.0, 0.0, 0.0])


LIDAR_PITCHED = {"xyz": [0.10, 0.0, 0.60], "rpy": [0.0, 0.1, 0.0]}
IMU_YAWED = {"xyz": [0.02, 0.05, 0.40], "rpy": [0.0, 0.0, 1.5708]}


def _sep_and_equivalent(tmp_path):
    """A pitched lidar with a yawed separate IMU, and the same IMU as the lidar's built-in one (imu_in_lidar)."""
    sep = load_robot(_write(tmp_path, _separate(LIDAR_PITCHED, IMU_YAWED, params=RENDERABLE), "sep_bot"))
    eq = _tracer_doc()
    t, r = compose(inverse(_pose(LIDAR_PITCHED)), _pose(IMU_YAWED))
    eq["sensors"]["lidar"]["mount"] = LIDAR_PITCHED
    eq["sensors"]["lidar"]["imu_in_lidar"] = {"xyz": list(t), "rpy": list(r)}
    return sep, load_robot(_write(tmp_path, eq, "eq_bot"))


@pytest.mark.parametrize("source", sorted(SOURCES))
def test_separate_imu_matches_equivalent_imu_in_lidar(tmp_path, source):
    sep, same = _sep_and_equivalent(tmp_path)
    site = load_site(SITE)
    got_sep, got_same = SOURCES[source](sep, site), SOURCES[source](same, site)
    for module in ("super_lio", "hdl"):
        a, b = got_sep[module], got_same[module]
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


@pytest.mark.parametrize("source", sorted(SOURCES))
def test_hdl_accel_unit_from_separate_imu(tmp_path, source):
    robot = load_robot(_write(tmp_path, _separate({"xyz": [0.1, 0, 0.6]}, {"xyz": [0.0, 0.05, 0.4]}, "mps2",
                                                  params=RENDERABLE)))
    assert SOURCES[source](robot, load_site(SITE))["hdl"][("imu", "acceleration_unit")] == "mps2"


def test_render_agrees_with_the_oracle(tmp_path):
    # the oracle parametrisation above is only worth something while it says what the render writes: same keys, same
    # values (derive.py's entries reproduce the template renderer's derivations exactly)
    site = load_site(SITE)
    robots = list(_sep_and_equivalent(tmp_path)) + [
        load_robot(_write(tmp_path, _separate({"xyz": [0.10, 0.0, 0.60]}, {"xyz": [0.0, 0.05, 0.40]},
                                              params=RENDERABLE), "plain_bot")),
        load_robot(_write(tmp_path, _separate({"xyz": [0.1, 0, 0.6]}, {"xyz": [0.0, 0.05, 0.4]}, "mps2",
                                              params=RENDERABLE), "mps2_bot")),
        load_robot(TRACER)]
    for robot in robots:
        assert _rendered(robot, site) == _oracle(robot, site), robot["robot"]


def test_point_format_derives_hdl_input_format():
    files = render_configs(load_robot(TRACER), load_site(SITE), {}, REPO)
    assert files["hdl.json"]["scan_matching"]["input_format"] == "MID360"     # livox_mid360.yaml point_format
    # MID360 is super_lio's own default: the render leaves lio.dora.point_format out (the Tracer's golden file)
    assert "lio.dora.point_format" not in _ros_params(files["super_lio.yaml"], "super_lio.yaml")
    livox = load_driver("livox_mid360", os.path.join(REPO, "robots", "_drivers"))        # and the oracle agrees
    d = _derived(_derive_hdl(load_robot(TRACER), load_site(SITE), {"lidar_driver": livox}))
    assert d[("scan_matching", "input_format")] == "MID360"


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
