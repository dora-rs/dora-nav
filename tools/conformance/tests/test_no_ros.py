import os
import subprocess

import pytest

from conflib.no_ros import ROS_PREFIX, check_no_ros, evidence, scan_no_ros

REPO = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", "..", ".."))


def fake_run(ldd="", readelf="", ldd_rc=0, readelf_rc=0, missing=()):
    def run(cmd, **kw):
        if cmd[0] in missing:
            raise FileNotFoundError(2, "No such file or directory")
        out, rc = (ldd, ldd_rc) if cmd[0] == "ldd" else (readelf, readelf_rc)
        return subprocess.CompletedProcess(cmd, rc, stdout=out, stderr="")
    return run


def exe(tmp_path, name="node"):
    p = tmp_path / name
    p.write_bytes(b"\x7fELF" + b"\0" * 12)
    return name


def flow(*nodes):
    return {"nodes": [dict(n, id="n%d" % i) for i, n in enumerate(nodes)]}


def test_clean_binary_passes(tmp_path):
    n = exe(tmp_path)
    bad, missing = check_no_ros(flow({"path": n}), str(tmp_path), [],
                                run=fake_run("libc.so.6 => /lib/libc.so.6\n", " 0x1 (NEEDED) libc\n"))
    assert (bad, missing) == ([], [])


def test_binary_linking_opt_ros_is_a_problem(tmp_path):
    n = exe(tmp_path)
    bad, _ = check_no_ros(flow({"path": n}), str(tmp_path), [],
                          run=fake_run("librclcpp.so => /opt/ros/humble/lib/librclcpp.so (0x1)\n"))
    assert len(bad) == 1 and "ldd" in bad[0] and ROS_PREFIX in bad[0]


def test_runpath_into_opt_ros_is_a_problem(tmp_path):
    n = exe(tmp_path)
    bad, _ = check_no_ros(flow({"path": n}), str(tmp_path), [],
                          run=fake_run("", " 0x1d (RUNPATH)  Library runpath: [/opt/ros/humble/lib]\n"))
    assert len(bad) == 1 and "RUNPATH" in bad[0]


def test_rpath_into_opt_ros_is_a_problem(tmp_path):
    n = exe(tmp_path)
    bad, _ = check_no_ros(flow({"path": n}), str(tmp_path), [],
                          run=fake_run("", " 0x0f (RPATH)  Library rpath: [/opt/ros/humble/lib]\n"))
    assert len(bad) == 1 and "RPATH" in bad[0]


def test_python_node_importing_rclpy_is_a_problem(tmp_path):
    (tmp_path / "a.py").write_text("import os\nimport rclpy\n")
    (tmp_path / "b.py").write_text("  from rospy.client import x\n")
    (tmp_path / "c.py").write_text("import os\n# import rclpy\nx = 'rclpy'\nimport rclpyx\n")
    bad, missing = check_no_ros(flow({"path": "a.py"}, {"path": "b.py"}, {"path": "c.py"}), str(tmp_path), [],
                                run=fake_run())
    assert len(bad) == 2 and "a.py" in bad[0] and "b.py" in bad[1] and missing == []


def test_ros_env_var_is_a_problem():
    bad, _ = check_no_ros(flow({"path": "/nonexistent/x", "env": {"ROS_DOMAIN_ID": "1", "AMENT_PREFIX_PATH": "x",
                                                                  "MY_ROS_X": "1", "FOO": "2"}}), "/", [])
    assert len(bad) == 2 and "ROS_DOMAIN_ID" in bad[0] and "AMENT_PREFIX_PATH" in bad[1]


def test_missing_binary_is_listed_not_failed(tmp_path):
    bad, missing = check_no_ros(flow({"path": "build/none"}), str(tmp_path), [], run=fake_run())
    assert bad == [] and missing == ["n0"]


def test_bare_command_looked_up_on_path(tmp_path, monkeypatch):
    monkeypatch.setenv("PATH", str(tmp_path))
    exe(tmp_path, "mytool")
    os.chmod(tmp_path / "mytool", 0o755)
    bad, missing = check_no_ros(flow({"path": "mytool"}, {"path": "absent_tool"}), str(tmp_path / "other"), [],
                                run=fake_run("/opt/ros/x\n"))
    assert len(bad) == 1 and "n0" in bad[0] and missing == ["n1"]


def test_package_cmake_cache_with_opt_ros_is_a_problem(tmp_path):
    bad_c = tmp_path / "CMakeCache.txt"
    bad_c.write_text("rclcpp_DIR:PATH=/opt/ros/humble/share/rclcpp\n")
    ok_c = tmp_path / "ok.txt"
    ok_c.write_text("CMAKE_BUILD_TYPE:STRING=Release\n")
    bad, _ = check_no_ros(flow(), str(tmp_path), [str(ok_c), str(bad_c)])
    assert len(bad) == 1 and str(bad_c) in bad[0]


def test_missing_tool_is_a_problem_not_clean(tmp_path):
    for tool in ("ldd", "readelf"):
        n = exe(tmp_path)
        bad, _ = check_no_ros(flow({"path": n}), str(tmp_path), [], run=fake_run(missing=(tool,)))
        assert len(bad) == 1 and tool in bad[0]


def test_nonzero_exit_is_a_problem(tmp_path):
    n = exe(tmp_path)
    bad, _ = check_no_ros(flow({"path": n}), str(tmp_path), [], run=fake_run("boom\n", ldd_rc=1))
    assert len(bad) == 1 and "ldd" in bad[0] and "boom" in bad[0]
    bad, _ = check_no_ros(flow({"path": n}), str(tmp_path), [], run=fake_run(readelf="bad elf\n", readelf_rc=1))
    assert len(bad) == 1 and "readelf" in bad[0]


def test_static_elf_is_fine_when_readelf_succeeds(tmp_path):
    n = exe(tmp_path)
    ok = fake_run("\tnot a dynamic executable\n", "There is no dynamic section in this file.\n", ldd_rc=1)
    bad, _, binaries, _ = scan_no_ros(flow({"path": n}), str(tmp_path), [], run=ok)
    assert bad == [] and binaries == 1
    bad, _ = check_no_ros(flow({"path": n}), str(tmp_path), [],
                          run=fake_run("\tnot a dynamic executable\n", "oops\n", ldd_rc=1, readelf_rc=1))
    assert len(bad) == 1 and "readelf" in bad[0]


def test_shebang_python_without_py_extension_is_scanned(tmp_path):
    (tmp_path / "tool").write_text("#!/usr/bin/env python3\nimport rclpy\n")
    (tmp_path / "sh").write_text("#!/bin/sh\necho hi\n")
    bad, _, binaries, scripts = scan_no_ros(flow({"path": "tool"}, {"path": "sh"}), str(tmp_path), [], run=fake_run())
    assert len(bad) == 1 and "tool" in bad[0] and binaries == 0 and scripts == 2


def test_evidence_text():
    assert evidence(0, 0, ["a", "b"]) == "nothing inspected: 0 inspected, 2 not built, 0 scripts (not built: a, b)"
    assert evidence(2, 1, []) == "3 inspected, 0 not built, 1 scripts"


def test_tracer_render_passes_on_this_tree(tmp_path):
    if not os.path.isdir(os.path.join(REPO, "build")):
        pytest.skip("no build/ in this tree yet: every C++ node is 'not built', so ldd has nothing to check")
    from conflib.static_checks import run_static
    rs = {r.id: r for r in run_static(REPO, "tracer_mini", "garage_20261121", str(tmp_path / "w"))}
    assert rs["static.no_ros"].result == "PASS", rs["static.no_ros"].evidence
