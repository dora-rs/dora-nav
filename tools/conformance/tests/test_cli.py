import json
import os
import subprocess
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
RUN = os.path.join(os.path.dirname(HERE), "run.py")


def run(*args):
    return subprocess.run([sys.executable, RUN] + list(args), capture_output=True, text=True)


def test_check_level0(tmp_path):
    rep = tmp_path / "r.json"
    p = run("check", "--robot", "tracer_mini", "--site", "garage_20261121", "--level", "0",
            "--work", str(tmp_path / "w"), "--report", str(rep))
    assert p.returncode == 0, p.stdout + p.stderr
    d = json.load(open(rep))
    assert d["level"] == 0 and d["meta"]["exceptions"] == []
    assert "level: L0" in p.stdout


def test_level1_not_implemented(tmp_path):
    p = run("check", "--robot", "tracer_mini", "--site", "garage_20261121", "--level", "1",
            "--work", str(tmp_path / "w"))
    assert p.returncode == 2 and "not implemented yet" in p.stderr


def test_selftest_live_exit2():
    assert run("selftest").returncode == 2
    assert run("live").returncode == 2


def test_unknown_robot_is_fail_not_crash(tmp_path):
    p = run("check", "--robot", "nope", "--site", "garage_20261121", "--level", "0", "--work", str(tmp_path / "w"))
    assert p.returncode == 1 and "static.profile" in p.stdout
