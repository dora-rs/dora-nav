"""Tests for the optional viz-bridge overlay (NAV_VIZ_BRIDGE) in autostart.sh / viz_overlay.py.

Everything runs in a scratch copy of the app files with DORA_DRYRUN=1 (dora replaced by echo, all waits skipped):
nothing touches the live dataflow, systemd or CAN.
"""
import os
import shutil
import stat
import subprocess
from pathlib import Path

import pytest

HERE = Path(__file__).resolve().parent
FILES = ["autostart.sh", "viz_overlay.py", "viz_bridge.yml.in", "tracer_nav.yml"]
INPUTS = {
    "pose": "pose_fuser/map_base", "path": "astar_planner/path", "goal": "goal_resume/goal",
    "goal_status": "pure_pursuit/goal_status", "scan": "cloud_to_scan/scan", "cloud": "super_lio/cloud_body",
    "trust": "loc_trust/status", "refine_state": "loc_refine/state", "gate_state": "cmd_gate/state",
    "chassis": "tracer/state",
}


@pytest.fixture
def app(tmp_path):
    d = tmp_path / "app"
    d.mkdir()
    for f in FILES:
        if (HERE / f).exists():
            shutil.copy(HERE / f, d / f)
    bridge = tmp_path / "bin" / "target" / "release" / "dorobot-nav-bridge"
    bridge.parent.mkdir(parents=True)
    bridge.write_text("#!/bin/sh\n")
    bridge.chmod(bridge.stat().st_mode | stat.S_IXUSR)
    cfg = tmp_path / "bin" / "config" / "tracer.json"
    cfg.parent.mkdir()
    cfg.write_text("{}")
    return d, bridge, cfg


def run_autostart(app_dir, extra_env=None):
    env = {k: v for k, v in os.environ.items() if not k.startswith("NAV_VIZ")}
    env["DORA_DRYRUN"] = "1"
    env.update(extra_env or {})
    return subprocess.run(["bash", str(app_dir / "autostart.sh")], capture_output=True, text=True, env=env, timeout=30)


def listing(d):
    return sorted(str(p.relative_to(d)) for p in d.rglob("*"))


def test_scripts_syntax():
    for s in ("autostart.sh", "autostop.sh", "install_autostart.sh"):
        subprocess.run(["bash", "-n", str(HERE / s)], check=True)


def test_unset_is_unchanged(app):
    d, _, _ = app
    before = listing(d)
    r = run_autostart(d)
    assert r.returncode == 0, r.stderr
    assert "dora start tracer_nav.yml --name tracer-nav --detach" in r.stdout
    assert "viz" not in r.stdout.split("dora start", 1)[1]
    assert listing(d) == before  # no generated file


def test_empty_is_unchanged(app):
    d, _, _ = app
    r = run_autostart(d, {"NAV_VIZ_BRIDGE": ""})
    assert "dora start tracer_nav.yml --name tracer-nav --detach" in r.stdout
    assert not (d / "tracer_nav.viz.yml").exists()


def test_overlay_appends_bridge(app):
    d, bridge, cfg = app
    r = run_autostart(d, {"NAV_VIZ_BRIDGE": str(bridge)})
    assert r.returncode == 0, r.stderr
    assert "dora start tracer_nav.viz.yml --name tracer-nav --detach" in r.stdout
    out = d / "tracer_nav.viz.yml"
    base = (d / "tracer_nav.yml").read_text().splitlines()
    gen = out.read_text().splitlines()
    assert gen[: len(base)] == base  # every original line, same order
    tail = "\n".join(gen[len(base):])
    assert tail.count("id: viz_bridge") == 1
    assert str(bridge) in tail and str(cfg) in tail  # default config next to the binary: ../../config/tracer.json
    assert str(out) in tail  # NAV_VIZ_DATAFLOW
    assert "@" not in tail
    for inp, src in INPUTS.items():
        assert f"{inp}: {{source: {src}, queue_size: 2}}" in tail
    assert tail.count("queue_size: 2") == 10


def test_config_override(app):
    d, bridge, _ = app
    other = d.parent / "other.json"
    other.write_text("{}")
    r = run_autostart(d, {"NAV_VIZ_BRIDGE": str(bridge), "NAV_VIZ_BRIDGE_CONFIG": str(other)})
    assert str(other) in (d / "tracer_nav.viz.yml").read_text()


def test_overlay_failure_falls_back(app):
    d, bridge, _ = app
    (d / "viz_bridge.yml.in").unlink()  # missing template
    r = run_autostart(d, {"NAV_VIZ_BRIDGE": str(bridge)})
    assert r.returncode == 0
    assert "dora start tracer_nav.yml --name tracer-nav --detach" in r.stdout
    assert "tracer_nav.viz.yml" not in r.stdout
    assert "viz bridge overlay failed" in r.stdout + r.stderr
    assert not (d / "tracer_nav.viz.yml").exists()


@pytest.mark.parametrize("case", ["no_binary", "no_config", "no_python_script"])
def test_other_failures_fall_back(app, case):
    d, bridge, cfg = app
    env = {"NAV_VIZ_BRIDGE": str(bridge)}
    if case == "no_binary":
        env["NAV_VIZ_BRIDGE"] = str(d / "nope")
    elif case == "no_config":
        cfg.unlink()
    else:
        (d / "viz_overlay.py").unlink()
    r = run_autostart(d, env)
    assert "dora start tracer_nav.yml --name tracer-nav --detach" in r.stdout
    assert not (d / "tracer_nav.viz.yml").exists()


def test_stale_output_removed_on_failure(app):
    d, bridge, _ = app
    (d / "tracer_nav.viz.yml").write_text("stale")
    (d / "viz_bridge.yml.in").unlink()
    r = run_autostart(d, {"NAV_VIZ_BRIDGE": str(bridge)})
    assert "dora start tracer_nav.yml " in r.stdout
    assert not (d / "tracer_nav.viz.yml").exists()
