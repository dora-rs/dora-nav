"""Tests for the optional viz-bridge overlay (NAV_VIZ_BRIDGE) in autostart.sh / viz_overlay.py.

Everything runs in a scratch copy of the app files. autostart.sh runs with DORA_DRYRUN=1 (all waits skipped) and with
recording stubs FIRST on PATH for dora, systemctl, timedatectl, ping and ip, HOME in the scratch directory (so
~/dora-lab/env.sh, which puts the real dora on PATH, is not read): even a broken DORA_DRYRUN guard cannot reach the
live dataflow, systemd or CAN. Every test checks the stub calls.
"""
import os
import shutil
import stat
import subprocess
import sys
from pathlib import Path

import pytest
import yaml

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import viz_overlay  # noqa: E402

FILES = ["autostart.sh", "viz_overlay.py", "viz_bridge.yml.in", "tracer_nav.yml"]
INPUTS = {
    "pose": "pose_fuser/map_base", "path": "astar_planner/path", "goal": "goal_resume/goal",
    "goal_status": "pure_pursuit/goal_status", "scan": "cloud_to_scan/scan", "cloud": "super_lio/cloud_body",
    "trust": "loc_trust/status", "refine_state": "loc_refine/state", "gate_state": "cmd_gate/state",
    "chassis": "tracer/state", "costmap": "astar_planner/costmap",
}
BASE_NODES = len(yaml.safe_load((HERE / "tracer_nav.yml").read_text())["nodes"])
PLAIN = "dora start tracer_nav.yml --name tracer-nav --detach"
VIZ = "dora start tracer_nav.viz.yml --name tracer-nav --detach"
STOP = "dora stop --name tracer-nav --grace-duration 10s"
USAGE = "usage: dorobot-nav-bridge <config.json>  (a node of a Dora dataflow; see README.md)"

# The stub dora: records "dora <args>" in calls.log next to it. `start tracer_nav.viz.yml` exits STUB_VIZ_RC and,
# when 0, makes the viz dataflow "run" and (STUB_BRIDGE_LOG=1) writes the bridge's start line where Dora 1.1 puts
# its log (out/<uuid>/log_viz_bridge.jsonl, relative to the app directory). `list` prints Dora's table: an old
# finished run, and the viz run as STUB_LIST says (running: Running with STUB_NODES nodes; failed; missing).
STUB_DORA = r"""#!/usr/bin/env bash
d=$(dirname "$0")
echo "dora $*" >> "$d/calls.log"
case "$1" in
  start)
    if [ "$2" = tracer_nav.viz.yml ]; then
      [ "${STUB_VIZ_RC:-0}" = 0 ] || { echo "stub: start failed" >&2; exit "$STUB_VIZ_RC"; }
      echo viz > "$d/state"
      mkdir -p out/01a2-viz
      case "${STUB_BRIDGE_LOG:-1}" in
        1) echo '{"level":"stdout","node":"viz_bridge","msg":"nav-bridge: started by Dora (dataflow 01a2-viz, node viz_bridge)"}' \
             > out/01a2-viz/log_viz_bridge.jsonl ;;
        old) echo '{"level":"stdout","node":"viz_bridge","msg":"nav-bridge: robot tracer, listening on tcp/0.0.0.0:7450, ..."}' \
             > out/01a2-viz/log_viz_bridge.jsonl ;;
        *) echo '{"level":"warn","node":"viz_bridge","msg":"node exited before initializing dora connection"}' \
             > out/01a2-viz/log_viz_bridge.jsonl ;;
      esac
    else
      echo plain > "$d/state"
    fi
    echo "dataflow started"
    ;;
  list)
    echo "UUID       Name        Status    Nodes  CPU    Memory"
    echo "01a1-old   tracer-nav  Finished  0      0.0%   0.0 MB"
    # STUB_LIST_SEQ="running,missing": the n-th `list` prints the n-th entry (the last one repeats); it overrides the
    # state below (a viz start that failed but left a half-started tracer-nav behind).
    if [ -n "${STUB_LIST_SEQ:-}" ]; then
      n=$(( $(cat "$d/listn" 2>/dev/null || echo 0) + 1 )); echo "$n" > "$d/listn"
      IFS=, read -ra seq <<<"$STUB_LIST_SEQ"
      i=$(( n > ${#seq[@]} ? ${#seq[@]} : n )); [ "${seq[i-1]}" = running ] && echo "01a3-half  tracer-nav  Running   ${STUB_NODES}     1.0%   100 MB"
      exit 0
    fi
    if [ "$(cat "$d/state" 2>/dev/null)" = viz ]; then
      case "${STUB_LIST:-running}" in
        running) echo "01a2-viz   tracer-nav  Running   ${STUB_NODES}     65.5%  946 MB" ;;
        failed)  echo "01a2-viz   tracer-nav  Failed    0      0.0%   0.0 MB" ;;
        missing) ;;
      esac
    fi
    ;;
  stop) echo stopped > "$d/state" ;;
esac
exit 0
"""
STUB_OTHER = """#!/bin/sh
echo "$(basename "$0") $*" >> "$(dirname "$0")/calls.log"
exit 1
"""


def write_exe(path, text):
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(text)
    path.chmod(path.stat().st_mode | stat.S_IXUSR)
    return path


@pytest.fixture
def app(tmp_path):
    d = tmp_path / "app"
    d.mkdir()
    for f in FILES:
        if (HERE / f).exists():
            shutil.copy(HERE / f, d / f)
    bridge = write_exe(tmp_path / "bin" / "target" / "release" / "dorobot-nav-bridge",
                       f"#!/bin/sh\n[ \"$1\" = --help ] && echo '{USAGE}' && exit 0\nexit 1\n")
    cfg = tmp_path / "bin" / "config" / "tracer.json"
    cfg.parent.mkdir()
    cfg.write_text("{}")
    return d, bridge, cfg


def run_autostart(app_dir, extra_env=None):
    """autostart.sh with the stubs first on PATH; returns (result, stub calls)."""
    stubs = app_dir.parent / "stubs"
    stubs.mkdir(exist_ok=True)
    dora = write_exe(stubs / "dora", STUB_DORA)
    for name in ("systemctl", "timedatectl", "ping", "ip"):
        write_exe(stubs / name, STUB_OTHER)
    (stubs / "calls.log").unlink(missing_ok=True)
    (stubs / "state").unlink(missing_ok=True)
    (stubs / "listn").unlink(missing_ok=True)
    home = app_dir.parent / "home"
    home.mkdir(exist_ok=True)
    env = {k: v for k, v in os.environ.items() if not k.startswith(("NAV_VIZ", "STUB_", "DORA"))}
    env.update({"PATH": f"{stubs}:{env['PATH']}", "HOME": str(home), "TMPDIR": str(app_dir.parent),
                "DORA_DRYRUN": "1", "DORA_DRYRUN_DORA": str(dora), "NAV_VIZ_START_WAIT": "2",
                "STUB_NODES": str(BASE_NODES + 1)})
    env.update(extra_env or {})
    r = subprocess.run(["bash", str(app_dir / "autostart.sh")], capture_output=True, text=True, env=env, timeout=60)
    log = stubs / "calls.log"
    calls = log.read_text().splitlines() if log.exists() else []
    return r, calls


def listing(d):
    return sorted(str(p.relative_to(d)) for p in d.rglob("*") if p.parts[len(d.parts)] != "out")


def test_scripts_syntax():
    for s in ("autostart.sh", "autostop.sh", "install_autostart.sh"):
        subprocess.run(["bash", "-n", str(HERE / s)], check=True)


def test_overlay_sources_are_outputs_of_the_real_dataflow():
    """The bridge's 11 inputs exist in the real tracer_nav.yml: a rename there breaks this test, not the car."""
    base = (HERE / "tracer_nav.yml").read_text()
    overlay = (HERE / "viz_bridge.yml.in").read_text()
    assert viz_overlay.bridge_sources(overlay) == INPUTS
    assert viz_overlay.missing_sources(base, overlay) == []
    assert set(INPUTS.values()) <= viz_overlay.outputs(base)


def test_template_has_costmap_input():
    overlay = (HERE / "viz_bridge.yml.in").read_text()
    assert viz_overlay.bridge_sources(overlay)["costmap"] == "astar_planner/costmap"
    assert "costmap: {source: astar_planner/costmap, queue_size: 2}" in overlay


def test_dry_run_without_a_stub_dora_refuses(app):
    d, _, _ = app
    r, calls = run_autostart(d, {"DORA_DRYRUN_DORA": ""})
    assert r.returncode == 2
    assert "needs DORA_DRYRUN_DORA" in r.stderr
    assert calls == []


def test_unset_is_unchanged(app):
    d, _, _ = app
    before = listing(d)
    r, calls = run_autostart(d)
    assert r.returncode == 0, r.stderr
    assert calls == [PLAIN]  # exactly today's command, nothing else (no systemctl, ping, ip, timedatectl, dora up)
    assert listing(d) == before  # no generated file


def test_empty_is_unchanged(app):
    d, _, _ = app
    r, calls = run_autostart(d, {"NAV_VIZ_BRIDGE": ""})
    assert calls == [PLAIN]
    assert not (d / "tracer_nav.viz.yml").exists()


def test_overlay_appends_bridge_and_waits_for_it(app):
    d, bridge, cfg = app
    r, calls = run_autostart(d, {"NAV_VIZ_BRIDGE": str(bridge)})
    assert r.returncode == 0, r.stderr
    assert calls == [VIZ, "dora list"]  # up at the first look; no stop, no plain start
    assert f"Running with the viz bridge ({BASE_NODES + 1} nodes)" in r.stdout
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
    assert tail.count("queue_size: 2") == len(INPUTS)
    assert len(yaml.safe_load(out.read_text())["nodes"]) == BASE_NODES + 1


def test_a_bridge_built_before_the_start_line_counts_as_up(app):
    """The bridge deployed before this change logs "nav-bridge: robot ..." first, also after Dora's init."""
    d, bridge, _ = app
    r, calls = run_autostart(d, {"NAV_VIZ_BRIDGE": str(bridge), "STUB_BRIDGE_LOG": "old"})
    assert r.returncode == 0, r.stderr
    assert calls == [VIZ, "dora list"]


def test_config_override(app):
    d, bridge, _ = app
    other = d.parent / "other.json"
    other.write_text("{}")
    r, calls = run_autostart(d, {"NAV_VIZ_BRIDGE": str(bridge), "NAV_VIZ_BRIDGE_CONFIG": str(other)})
    assert calls == [VIZ, "dora list"]
    assert str(other) in (d / "tracer_nav.viz.yml").read_text()


def fell_back_before_start(d, r, calls, reason):
    """The overlay refused: plain dataflow only, the reason on stderr, no generated file."""
    assert r.returncode == 0, r.stderr
    assert calls == [PLAIN]
    assert "viz bridge overlay failed -- starting tracer_nav.yml without the bridge" in r.stderr
    assert reason in r.stderr, r.stderr
    assert not (d / "tracer_nav.viz.yml").exists()


def test_overlay_failure_falls_back(app):
    d, bridge, _ = app
    (d / "viz_bridge.yml.in").unlink()  # missing template
    r, calls = run_autostart(d, {"NAV_VIZ_BRIDGE": str(bridge)})
    fell_back_before_start(d, r, calls, "viz_bridge.yml.in")


def test_a_source_missing_from_the_base_falls_back(app):
    d, bridge, _ = app
    base = d / "tracer_nav.yml"
    text = base.read_text()
    assert text.count("outputs: [scan]") == 1
    base.write_text(text.replace("outputs: [scan]", "outputs: [scan_2d]"))  # cloud_to_scan renamed its output
    r, calls = run_autostart(d, {"NAV_VIZ_BRIDGE": str(bridge)})
    fell_back_before_start(d, r, calls, "scan: cloud_to_scan/scan")


@pytest.mark.parametrize("which", ["config", "bridge"])
def test_a_path_with_a_space_falls_back(app, which):
    d, bridge, cfg = app
    spaced = d.parent / "my dir"
    spaced.mkdir()
    env = {"NAV_VIZ_BRIDGE": str(bridge)}
    if which == "config":
        shutil.copy(cfg, spaced / "tracer.json")
        env["NAV_VIZ_BRIDGE_CONFIG"] = str(spaced / "tracer.json")
    else:
        env["NAV_VIZ_BRIDGE"] = str(shutil.copy(bridge, spaced / "dorobot-nav-bridge"))
        env["NAV_VIZ_BRIDGE_CONFIG"] = str(cfg)
    r, calls = run_autostart(d, env)
    fell_back_before_start(d, r, calls, "unsupported character")


@pytest.mark.parametrize("case", ["not_executable", "help_fails", "not_the_bridge", "no_binary", "no_config",
                                  "no_python_script"])
def test_a_bridge_that_cannot_run_falls_back(app, case):
    d, bridge, cfg = app
    env = {"NAV_VIZ_BRIDGE": str(bridge)}
    reason = "viz_overlay"
    if case == "not_executable":
        bridge.chmod(0o644)
        reason = "not executable"
    elif case == "help_fails":
        write_exe(bridge, "#!/bin/sh\necho 'error while loading shared libraries' >&2\nexit 127\n")
        reason = "--help exited 127"
    elif case == "not_the_bridge":
        write_exe(bridge, "#!/bin/sh\nexit 0\n")
        reason = "bridge does not run"
    elif case == "no_binary":
        env["NAV_VIZ_BRIDGE"] = str(d / "nope")
        reason = "not found"
    elif case == "no_config":
        cfg.unlink()
        reason = "config not found"
    else:
        (d / "viz_overlay.py").unlink()
        reason = "viz_overlay.py"
    r, calls = run_autostart(d, env)
    fell_back_before_start(d, r, calls, reason)


def test_stale_output_removed_on_failure(app):
    d, bridge, _ = app
    (d / "tracer_nav.viz.yml").write_text("stale")
    (d / "viz_bridge.yml.in").unlink()
    r, calls = run_autostart(d, {"NAV_VIZ_BRIDGE": str(bridge)})
    assert calls == [PLAIN]
    assert not (d / "tracer_nav.viz.yml").exists()


def test_viz_start_failing_stops_before_plain(app):
    """A failed `dora start` can leave a half-started tracer-nav: stop it and wait for it to go before the plain start."""
    d, bridge, _ = app
    r, calls = run_autostart(d, {"NAV_VIZ_BRIDGE": str(bridge), "STUB_VIZ_RC": "1",
                                 "STUB_LIST_SEQ": "running,missing"})
    assert r.returncode == 0, r.stderr
    assert calls == [VIZ, STOP, "dora list", "dora list", PLAIN]
    assert "dora start tracer_nav.viz.yml failed -- starting tracer_nav.yml without the bridge" in r.stderr


@pytest.mark.parametrize("state", ["failed", "missing"])
def test_viz_dataflow_not_running_is_stopped_and_the_plain_one_started(app, state):
    d, bridge, _ = app
    r, calls = run_autostart(d, {"NAV_VIZ_BRIDGE": str(bridge), "STUB_LIST": state})
    assert r.returncode == 0, r.stderr
    assert calls == [VIZ, "dora list", STOP, "dora list", PLAIN]
    assert "is not Running (failed, finished or gone) -- starting tracer_nav.yml without the bridge" in r.stderr


@pytest.mark.parametrize("case", ["wrong_node_count", "no_bridge_start_line"])
def test_viz_dataflow_not_up_in_time_is_stopped_and_the_plain_one_started(app, case):
    d, bridge, _ = app
    env = {"NAV_VIZ_BRIDGE": str(bridge)}
    if case == "wrong_node_count":
        env["STUB_NODES"] = str(BASE_NODES)
        reason = f"Running with {BASE_NODES} nodes, not {BASE_NODES + 1}"
    else:
        env["STUB_BRIDGE_LOG"] = "0"  # the bridge never got through Dora's init: only the daemon's line
        reason = "no start line from the bridge in out/01a2-viz/log_viz_bridge.jsonl"
    r, calls = run_autostart(d, env)
    assert r.returncode == 0, r.stderr
    assert calls[0] == VIZ
    assert calls[-2:] == ["dora list", PLAIN]
    assert STOP in calls
    polls = calls[1:calls.index(STOP)]
    assert set(polls) == {"dora list"} and 2 <= len(polls) <= 4, calls  # NAV_VIZ_START_WAIT=2, one look a second
    assert reason in r.stderr, r.stderr


def test_non_integer_start_wait_uses_default(app):
    """NAV_VIZ_START_WAIT=30s used to kill the script (set -u, arithmetic) after the viz dataflow had started."""
    d, bridge, _ = app
    r, calls = run_autostart(d, {"NAV_VIZ_BRIDGE": str(bridge), "NAV_VIZ_START_WAIT": "30s"})
    assert r.returncode == 0, r.stderr
    assert "NAV_VIZ_START_WAIT" in r.stderr and "not a whole number" in r.stderr
    assert calls == [VIZ, "dora list"]
    assert f"Running with the viz bridge ({BASE_NODES + 1} nodes)" in r.stdout
