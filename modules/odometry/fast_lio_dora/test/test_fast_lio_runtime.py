"""Opt-in Dora C API runtime tests using a local SDK stub."""

import ctypes
import json
import math
import os
from pathlib import Path
import shlex
import shutil
import struct
import subprocess
import sys

import pytest


pytestmark = pytest.mark.skipif(
    os.environ.get("FAST_LIO_RUN_RUNTIME_TESTS") != "1",
    reason="set FAST_LIO_RUN_RUNTIME_TESTS=1 to compile and run the Rust node",
)
ROOT = Path(__file__).resolve().parents[1]
ENV_KEYS = ("NAV_MAP_OUT", "NAV_MAP_ORIGIN", "NAV_SOURCE_CONFIG", "NAV_EXECUTION_CONFIG")


@pytest.fixture(scope="session")
def sdk(tmp_path_factory):
    sdk = tmp_path_factory.mktemp("sdk")
    include = sdk / "include"
    lib = sdk / "lib"
    include.mkdir()
    lib.mkdir()
    stub = ROOT / "test" / "sdk_stub"
    (include / "node_api.h").write_bytes((stub / "node_api.h").read_bytes())
    obj = sdk / "node_api.o"
    subprocess.run(
        [
            *shlex.split(os.environ.get("CC", "cc")), "-std=c11", "-Wall", "-Wextra",
            "-Werror", "-fPIC", "-I", str(include), "-c", str(stub / "node_api.c"), "-o", str(obj),
        ],
        check=True,
    )
    subprocess.run(
        ["ar", "rcs", str(lib / "libdora_node_api_c.a"), str(obj)], check=True
    )
    return sdk


def cargo_node(command, target, sdk):
    subprocess.run(
        [
            "cargo", command, "--locked", "--features", "dora-node", "--bin",
            "fast_lio_dora_node", "--target-dir", str(target),
        ],
        cwd=ROOT,
        env={
            **os.environ,
            "DORA_ROOT": str(sdk),
            "FAST_LIO_RUNTIME_LIB_DIR": str(target / "debug"),
        },
        check=True,
    )


@pytest.fixture(scope="session")
def node(tmp_path_factory, sdk):
    target = tmp_path_factory.mktemp("cargo")
    cargo_node("build", target, sdk)
    return target / "debug" / "fast_lio_dora_node"


def test_runtime_unit_tests_with_sdk_stub(node, sdk):
    # The default workspace test does not build the feature-gated binary.
    cargo_node("test", node.parent.parent, sdk)


def test_cmake_bundle_relocates_and_recovers_a_deleted_api_library(sdk, tmp_path):
    cmake = shutil.which("cmake")
    if not cmake:
        pytest.skip("cmake is not installed")
    build = tmp_path / "build"
    subprocess.run([cmake, "-S", str(ROOT), "-B", str(build), "-DDORA_ROOT=" + str(sdk)], check=True)
    subprocess.run([cmake, "--build", str(build)], check=True)
    binary = build / "fast_lio_dora_node"
    library = next(build.glob("libfast_lio_dora_api.*"))
    moved = tmp_path / "moved bundle with spaces"
    moved.mkdir()
    for source in (binary, library):
        shutil.copy2(source, moved / source.name)
    probe = subprocess.run([str(moved / binary.name)], capture_output=True, text=True)
    assert probe.returncode != 0 and "usage:" in probe.stderr
    library.unlink()
    subprocess.run([cmake, "--build", str(build)], check=True)
    assert library.is_file(), "rebuilding must restore a missing runtime library"
    probe = subprocess.run([str(binary)], capture_output=True, text=True)
    assert probe.returncode != 0 and "usage:" in probe.stderr


@pytest.fixture
def run_node(node, tmp_path):
    events_path = tmp_path / "events"
    output_path = tmp_path / "output"
    log_path = tmp_path / "calls"

    def invoke(events, *, config="{}", mapping=False, env=None):
        config_path = tmp_path / "config.json"
        argv = [str(node)]
        if config is not None:
            config_path.write_text(config)
            argv.append(str(config_path))
        events_path.write_bytes(
            b"".join(struct.pack("<cI", code, len(data)) + data for code, data in events)
        )
        node_env = {key: value for key, value in os.environ.items() if key not in ENV_KEYS}
        node_env.update(
            STUB_EVENTS=str(events_path), STUB_OUTPUTS=str(output_path), STUB_CALLS=str(log_path)
        )
        if mapping:
            node_env.update(NAV_MAP_OUT=str(tmp_path))
        node_env.update(env or {})
        proc = subprocess.run(argv, env=node_env, capture_output=True, text=True, timeout=20)
        outputs = []
        if output_path.exists():
            data = output_path.read_bytes()
            while data:
                id_len, len_payload = struct.unpack_from("<BI", data)
                end_id = 5 + id_len
                end_payload = end_id + len_payload
                assert end_payload <= len(data)
                outputs.append((data[5:end_id].decode(), data[end_id:end_payload]))
                data = data[end_payload:]
        return proc, outputs, log_path.read_text() if log_path.exists() else ""

    return invoke


def test_sdk_shim_only_exports_the_runtime_api(node):
    extension = "dylib" if sys.platform == "darwin" else "so"
    library = ctypes.CDLL(str(node.with_name(f"libfast_lio_dora_api.{extension}")))
    for name in (
        "init_dora_context_from_env", "free_dora_context", "dora_next_event",
        "free_dora_event", "read_dora_event_type", "read_dora_input_id",
        "read_dora_input_data", "dora_send_output",
    ):
        assert getattr(library, name)
    with pytest.raises(AttributeError):
        library.stub_private_symbol


def test_frees_the_stop_event_and_context(run_node):
    result, outputs, calls = run_node([(b"S", b"")])
    assert result.returncode == 0, result.stderr
    assert calls == "IEFC"
    assert not outputs


@pytest.mark.parametrize(
    ("code", "reason", "calls"),
    [
        (None, "event stream ended", "IXC"),
        (b"C", "input closed", "IEFC"),
        (b"E", "Dora error event", "IEFC"),
        (b"U", "unknown Dora event", "IEFC"),
        (b"T", "unknown Dora event", "IEFC"),
    ],
)
def test_abnormal_stream_termination_fails(run_node, code, reason, calls):
    result, outputs, lifecycle = run_node([] if code is None else [(code, b"")])
    assert result.returncode != 0
    assert reason in result.stderr
    assert lifecycle == calls
    assert not outputs


@pytest.mark.parametrize(
    ("config", "env", "reason"),
    [
        (None, {}, "config"),
        ('{"scan_rate":10,"scan_rate":20}', {}, "duplicate"),
        ('{"unexpected":1}', {}, "unknown"),
        ("{}", {"NAV_MAP_ORIGIN": "1,2,3"}, "NAV_MAP_OUT"),
        ("{}", {"NAV_MAP_OUT": ""}, "NAV_MAP_OUT"),
        ("{}", {"NAV_SOURCE_CONFIG": "/unused"}, "NAV_SOURCE_CONFIG"),
        ("{}", {"NAV_EXECUTION_CONFIG": "/unused"}, "NAV_EXECUTION_CONFIG"),
    ],
)
def test_rejects_invalid_config_before_contacting_sdk(run_node, config, env, reason):
    result, _, calls = run_node([(b"S", b"")], config=config, env=env)
    assert result.returncode != 0
    assert reason in result.stderr
    assert calls == ""


def test_null_context_fails_without_freeing_a_context(run_node):
    result, _, calls = run_node([], env={"STUB_FAIL_INIT": "1"})
    assert result.returncode != 0
    assert "Dora context" in result.stderr
    assert calls == "I"


@pytest.mark.parametrize(
    ("code", "payload", "reason"),
    [
        (b"P", b"broken", "pointcloud"),
        (b"M", b"broken", "imu"),
        (b"J", b"data", "input ID"),
        (b"K", b"data", "input ID"),
        (b"L", b"data", "input ID"),
        (b"B", b"data", "input ID"),
        (b"R", b"data", "other"),
        (b"N", b"data", "input data"),
        (b"H", b"data", "input data"),
        (b"M", b"", "input data"),
    ],
)
def test_rejects_bad_inputs_and_frees_the_event(run_node, code, payload, reason):
    result, outputs, calls = run_node([(code, payload), (b"S", b"")])
    assert result.returncode != 0
    assert reason in result.stderr
    assert not outputs
    assert calls == "IEFC"


def stationary_sensor_events(point_format="MID360"):
    # Three intersecting planes and a level IMU at rest give observable geometry.
    points = [(x * 0.3, y * 0.3, 0.9) for x in range(-10, 11) for y in range(-10, 11)]
    points += [(3.3, x * 0.3, z * 0.3) for x in range(-10, 11) for z in range(-6, 7)]
    points += [(x * 0.3, 3.3, z * 0.3) for x in range(-10, 11) for z in range(-6, 7)]
    if point_format == "MID360":
        cloud_data = b"".join(
            struct.pack("<ffffIBB2x", *point, 24, 80_000_000 * i // (len(points) - 1),
                        0, i % 4)
            for i, point in enumerate(points)
        )
    else:
        cloud_data = b"".join(
            struct.pack("<fffffH2x", *point, 24, 0.08 * i / (len(points) - 1), i % 4)
            for i, point in enumerate(points)
        )
    for scan in range(8):
        stamp = 1.0 + scan * 0.1
        if point_format == "MID360":
            header = struct.pack("<I4xdB3x", scan, stamp, 0)
        else:
            header = struct.pack(
                "<4sBBBBHHIdIIB7x", b"FLIO", 1, 0, 1, 3, 40, 24, scan, stamp,
                len(points), len(cloud_data), 3,
            )
        yield b"P", header + cloud_data
        for tick in range(20):
            header = {"timestamp": stamp + tick * 0.005, "frame_id": "imu"}
            # WIT includes seq. Livox's imu_json emits only timestamp and frame_id.
            if point_format == "XYZITRR":
                header["seq"] = scan * 20 + tick
            message = {
                "header": header,
                "linear_acceleration": {"x": 0.0, "y": 0.0, "z": 1.0},
                "angular_velocity": {"x": 0.0, "y": 0.0, "z": 0.0},
            }
            yield b"M", json.dumps(message).encode()


@pytest.mark.parametrize("point_format", ["MID360", "XYZITRR"])
def test_routes_both_sensors_and_emits_each_frame_in_order(run_node, tmp_path, point_format):
    result, outputs, calls = run_node(
        [*stationary_sensor_events(point_format), (b"S", b"")],
        config=json.dumps({"point_filter_num": 1, "point_format": point_format}),
    )
    assert result.returncode == 0, result.stderr
    assert len(outputs) >= 3 and len(outputs) % 3 == 0
    last_stamp = 0
    for start in range(0, len(outputs), 3):
        odom, body, world = outputs[start : start + 3]
        assert [odom[0], body[0], world[0]] == ["odom", "cloud_body", "cloud_world"]
        packet = json.loads(odom[1])
        # Bind the optional odometry field to the exact existing XYZI bytes.
        checksum = 0xcbf29ce484222325
        for byte in body[1]:
            checksum = ((checksum ^ byte) * 0x100000001b3) & 0xffffffffffffffff
        assert packet["cloud_body_fnv1a64"] == checksum
        header = packet["header"]
        assert header["frame_id"] == "odom"
        assert header["child_frame_id"] == "base_footprint"
        timestamp = header["timestamp"]
        assert timestamp > last_stamp
        assert any(timestamp == pytest.approx(1.08 + i * 0.1) for i in range(8))
        last_stamp = timestamp
        for _, cloud in (body, world):
            stamp, count = struct.unpack_from("<dI", cloud)
            assert stamp == timestamp
            assert count > 0 and len(cloud) == 12 + 16 * count
    assert calls.count("F") == calls.count("E")
    assert calls.endswith("FC")
    assert "FOOO" in calls
    assert not (tmp_path / "map.pcd").exists()


def test_mapping_stop_writes_a_transformed_pcd(run_node, tmp_path):
    result, outputs, _ = run_node(
        [*stationary_sensor_events(), (b"S", b"")],
        config='{"point_filter_num":1}',
        mapping=True, env={"NAV_MAP_ORIGIN": "10,-4,0"},
    )
    assert result.returncode == 0, result.stderr
    pcd = (tmp_path / "map.pcd").read_text()
    assert "DATA ascii" in pcd
    points = [line.split() for line in pcd.split("DATA ascii\n", 1)[1].splitlines()]
    assert len(points) > 1
    assert all(6.5 < float(point[0]) < 13.5 for point in points)
    odom = json.loads(outputs[0][1])
    assert odom["pose"]["position"]["x"] == pytest.approx(10, abs=0.1)
    assert odom["pose"]["position"]["y"] == pytest.approx(-4, abs=0.1)


@pytest.mark.parametrize(
    ("tail", "extra_env", "reason"),
    [
        ([], {}, "event stream ended"),
        ([(b"C", b"")], {}, "input closed"),
        ([(b"E", b"")], {}, "Dora error event"),
        ([(b"P", b"invalid"), (b"S", b"")], {}, "pointcloud"),
        ([(b"M", b"{}")], {}, "imu"),
        ([(b"M", json.dumps({
            "header": {"timestamp": 1.795, "frame_id": "imu"},
            "linear_acceleration": {"x": 0, "y": 0, "z": 1},
            "angular_velocity": {"x": 0, "y": 0, "z": 0},
        }).encode())], {}, "timestamp did not advance"),
        ([(b"M", json.dumps({
            "header": {"timestamp": 5.0, "frame_id": "imu"},
            "linear_acceleration": {"x": 0, "y": 0, "z": 1},
            "angular_velocity": {"x": 0, "y": 0, "z": 0},
        }).encode())], {}, "timestamp gap exceeded"),
        ([(b"S", b"")], {"STUB_FAIL_SEND": "2"}, "cloud_body"),
    ],
)
def test_mapping_failure_keeps_existing_pcd(run_node, tmp_path, tail, extra_env, reason):
    path = tmp_path / "map.pcd"
    original = b"previous map"
    path.write_bytes(original)

    # Make the final scan contribute a new voxel even on a perfectly stationary run.
    events = list(stationary_sensor_events())
    last = max(i for i, (port, _) in enumerate(events) if port == b"P")
    scan = bytearray(events[last][1])
    struct.pack_into("<fff", scan, len(scan) - 24, 8.0, 8.0, 1.0)
    events[last] = (b"P", scan)
    result, outputs, calls = run_node(
        [*events, *tail], config='{"point_filter_num":1,"map_voxel_size":0.1}',
        mapping=True, env=extra_env,
    )
    assert result.returncode != 0
    assert reason in result.stderr
    assert path.read_bytes() == original
    partial = (tmp_path / "map.partial.pcd").read_bytes()
    header, body = partial.split(b"DATA binary\n", 1)
    assert b"incomplete partial" in header
    count = int(next(line.split()[1] for line in header.splitlines() if line.startswith(b"POINTS ")))
    assert count > 1 and len(body) == count * 16
    assert all(math.isfinite(value) for point in struct.iter_unpack("<ffff", body) for value in point)
    assert outputs and outputs[0][0] == "odom"
    assert calls.count("F") == calls.count("E")
    assert calls.endswith("C")
    if extra_env:
        assert len(outputs) == 1
        assert calls.endswith("FOOC")
    else:
        # A stale first checkpoint is a valid PCD too. Compare against every
        # published frame to prove recovery included the latest voxels.
        expected = {}
        first_count = None
        for port, packet in outputs:
            if port != "cloud_world":
                continue
            for point in struct.iter_unpack("<ffff", packet[12:]):
                cell = tuple(math.floor(coord / 0.1) for coord in point[:3])
                expected.setdefault(cell, point)
            if first_count is None:
                first_count = len(expected)
        assert first_count is not None and len(expected) > first_count
        assert count == len(expected)
        assert set(struct.iter_unpack("<ffff", body)) == set(expected.values())


def test_mapping_error_before_any_points_preserves_both_old_artifacts(run_node, tmp_path):
    for name in ("map.pcd", "map.partial.pcd"):
        (tmp_path / name).write_text("previous " + name)
    result, _, _ = run_node([(b"M", b"{}")], mapping=True)
    assert result.returncode != 0 and "imu" in result.stderr
    for name in ("map.pcd", "map.partial.pcd"):
        assert (tmp_path / name).read_text() == "previous " + name


@pytest.mark.parametrize("second_bad_scan", [5, 6])
def test_empty_and_sparse_scans_share_the_tracking_limit(run_node, tmp_path, second_bad_scan):
    events = []
    for code, payload in stationary_sensor_events():
        if code == b"P":
            scan = struct.unpack_from("<I", payload)[0]
            if scan == 4:  # All points inside the blind zone.
                payload = bytearray(payload)
                for offset in range(20, len(payload), 24):
                    struct.pack_into("<fff", payload, offset, 0., 0., 0.)
            elif scan == second_bad_scan:  # Keep the endpoint but fewer than five points.
                payload = payload[:20 + 3 * 24] + payload[-24:]
        events.append((code, payload))
    result, outputs, _ = run_node(
        [*events, (b"S", b"")], mapping=True,
        config='{"point_filter_num":1,"max_consecutive_unmatched_scans":2}',
    )
    seq = [json.loads(data)["header"]["seq"] for port, data in outputs if port == "odom"]
    if second_bad_scan == 5:
        assert result.returncode != 0 and "2 consecutive scans" in result.stderr
        assert seq == [0]
        assert (tmp_path / "map.partial.pcd").is_file()
        assert not (tmp_path / "map.pcd").exists()
    else:
        assert result.returncode == 0, result.stderr
        assert seq == [0, 1, 2]
        assert result.stderr.count("consecutive 1/2") == 2
        assert (tmp_path / "map.pcd").is_file()


def test_undersized_imu_buffer_reports_stalled_warmup(run_node):
    result, outputs, _ = run_node(
        [*stationary_sensor_events(), (b"S", b"")],
        config='{"point_filter_num":1,"max_buffered_imu":8,"max_warmup_gap_s":0.25}',
    )
    assert result.returncode == 0, result.stderr
    assert not outputs
    assert result.stderr.count("max_buffered_imu") == 1


def test_mapping_capacity_warning_preserves_odom_and_marks_partial(run_node, tmp_path):
    result, outputs, _ = run_node(
        [*stationary_sensor_events(), (b"S", b"")], mapping=True,
        config='{"point_filter_num":1,"max_map_voxels":1}',
    )
    assert result.returncode == 0, result.stderr
    assert result.stderr.count("voxel limit") == 1
    assert "map.pcd was not updated" in result.stderr
    assert len([port for port, _ in outputs if port == "odom"]) == 5
    assert not (tmp_path / "map.pcd").exists()
    assert b"POINTS 1\nDATA binary\n" in (tmp_path / "map.partial.pcd").read_bytes()


def test_checkpoint_write_failure_still_publishes_and_saves_at_stop(run_node, tmp_path):
    (tmp_path / "map.partial.pcd").mkdir()
    result, outputs, calls = run_node(
        [*stationary_sensor_events(), (b"S", b"")], mapping=True,
        config='{"point_filter_num":1}',
    )
    assert result.returncode == 0, result.stderr
    assert "checkpoint" in result.stderr and "cannot save map" in result.stderr
    assert len([port for port, _ in outputs if port == "odom"]) == 5
    assert calls.endswith("FC") and (tmp_path / "map.pcd").is_file()


def test_failed_final_write_keeps_latest_partial_and_fails(run_node, tmp_path):
    (tmp_path / "map.pcd").mkdir()
    result, outputs, _ = run_node(
        [*stationary_sensor_events(), (b"S", b"")], mapping=True,
        config='{"point_filter_num":1}',
    )
    assert result.returncode != 0 and "recovered incomplete map" in result.stderr
    assert len([port for port, _ in outputs if port == "odom"]) == 5
    assert (tmp_path / "map.partial.pcd").is_file()


@pytest.mark.parametrize("burst", ["pointcloud", "imu"])
def test_sensor_backlog_after_first_sync_still_recovers_before_first_output(run_node, burst):
    events = list(stationary_sensor_events())
    prefix, tail = events[:21], events[21:]
    clouds = [event for event in tail if event[0] == b"P"]
    imus = [event for event in tail if event[0] == b"M"]
    reordered = clouds + imus if burst == "pointcloud" else imus + clouds
    resumed = []
    for code, payload in stationary_sensor_events():
        if code == b"P":
            payload = bytearray(payload)
            stamp = struct.unpack_from("<d", payload, 8)[0]
            struct.pack_into("<d", payload, 8, stamp + 1.0)
        else:
            message = json.loads(payload)
            message["header"]["timestamp"] += 1.0
            payload = json.dumps(message).encode()
        resumed.append((code, payload))
    result, outputs, _ = run_node(
        [*prefix, *reordered, *resumed, (b"S", b"")],
        config='{"point_filter_num":1,"max_buffered_scans":2,"max_buffered_imu":32}',
    )
    assert result.returncode == 0, result.stderr
    odoms = [json.loads(payload) for port, payload in outputs if port == "odom"]
    assert len(odoms) >= 2
    assert odoms[0]["header"]["seq"] == 0
    stamps = [odom["header"]["timestamp"] for odom in odoms]
    assert all(a < b for a, b in zip(stamps, stamps[1:]))


def test_odometry_session_is_stable_and_changes_across_process_restarts(run_node):
    sessions = []
    for _ in range(2):
        result, outputs, _ = run_node([*stationary_sensor_events("MID360"), (b"S", b"")])
        assert result.returncode == 0, result.stderr
        odoms = [json.loads(payload) for port, payload in outputs if port == "odom"]
        assert len(odoms) >= 2
        current = {odom["odom_session"] for odom in odoms}
        assert len(current) == 1
        session = current.pop()
        assert len(session) == 32 and all(c in "0123456789abcdef" for c in session)
        sessions.append(session)
    assert sessions[0] != sessions[1]
