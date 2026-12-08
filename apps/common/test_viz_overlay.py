"""Tests for autostart.sh (render the robot profile, then start the generated dataflow), for autostop.sh (stop the
dataflow autostart.sh recorded in .started_name) and for the optional viz-bridge overlay (NAV_VIZ_BRIDGE) in
autostart.sh / viz_overlay.py.

Everything runs in a scratch tree <tmp>/repo/apps/: common/ holds copies of the shared scripts (apps/common/), tracer/
copies of the Tracer's wrappers (apps/tracer/autostart.sh etc.), which the tests run. autostart.sh and autostop.sh
run with DORA_DRYRUN=1 (all waits skipped, env.sh not read) and with recording stubs:
- NAV_PROFILE_RENDER is the stub render.py: it copies one real render of the default profiles (made once per session
  by the real tools/profile/render.py in another scratch copy of the repository) into <tmp>/repo/apps/tracer/, or fails;
- dora, systemctl, timedatectl, ping and ip are FIRST on PATH, HOME is in the scratch directory (so ~/dora-lab/env.sh,
  which puts the real dora on PATH, is not read).
So even a broken DORA_DRYRUN guard cannot reach the live dataflow, systemd, CAN or the repository's apps/tracer/gen/.
Every test checks the stub calls (render.py and dora, in order).
"""
import os
import re
import shutil
import stat
import subprocess
import sys
import time
from pathlib import Path

import pytest
import yaml

HERE = Path(__file__).resolve().parent
REPO = HERE.parent.parent
sys.path.insert(0, str(HERE))
import viz_overlay  # noqa: E402

ROBOT, SITE = "tracer_mini", "garage_20261121"
FILES = ["autostart.sh", "autostop.sh", "install_autostart.sh", "dora-nav.service.in", "wait_clock.sh", "viz_overlay.py",
         "viz_bridge.yml.in", "daemon_overlay.py"]        # apps/common/
WRAPPERS = ["autostart.sh", "autostop.sh", "install_autostart.sh"]   # apps/tracer/
TRACER_APP = REPO / "apps" / "tracer"
INPUTS = {
    "pose": "pose_fuser/map_base", "path": "astar_planner/path", "goal": "goal_resume/goal",
    "goal_status": "pure_pursuit/goal_status", "scan": "cloud_to_scan/scan", "cloud": "super_lio/cloud_body",
    "trust": "loc_trust/status", "refine_state": "loc_refine/state", "gate_state": "cmd_gate/state",
    "chassis": "tracer/state", "costmap": "astar_planner/costmap",
}
BASE_NODES = 14                       # the Tracer's dataflow: 14 nodes, 15 with the viz bridge
FLOW = "tracer-nav.gen.yml"           # bringup.env DATAFLOW_FILE of the default profile
VIZ_FLOW = "tracer-nav.viz.yml"       # <DATAFLOW_NAME>.viz.yml
PLAIN = "dora start tracer-nav.gen.yml --name tracer-nav --detach"
VIZ = "dora start tracer-nav.viz.yml --name tracer-nav --detach"
STOP = "dora stop --name tracer-nav --grace-duration 10s"
DESTROY = "dora destroy"
STARTED = ".started_name"             # the dataflow name autostart.sh started, for autostop.sh
USAGE = "usage: dorobot-nav-bridge <config.json>  (a node of a Dora dataflow; see README.md)"
RENDER_ERROR = "render.py: robots/tracer_mini/robot.yaml: kinematics.max_linaer: unknown field"


def last_good_line(reason, robot="tracer_mini", site="garage_20261121"):
    """The stderr line of a start on the last good render; group 1 is its render id."""
    return re.compile(r"^dora-nav: profile render failed \(" + re.escape(reason) + r"\) -- using the last good render "
                      r"([0-9a-f]{16}) for " + re.escape(f"{robot}/{site}") +
                      r" \(file time \d{4}-\d\d-\d\d \d\d:\d\d:\d\d, may predate NTP\)$", re.M)


LAST_GOOD = last_good_line(RENDER_ERROR)
TIMED_OUT = "render.py timed out after 1 s"   # NAV_PROFILE_RENDER_TIMEOUT=1 in the timeout tests

# The stub dora: records "dora <args>" in calls.log next to it (`stop` exits STUB_STOP_RC, default 0). `start <x>.viz.yml` exits STUB_VIZ_RC and, when 0,
# makes the viz dataflow "run" and (STUB_BRIDGE_LOG=1) writes the bridge's start line where Dora 1.1 puts its log
# (out/<uuid>/log_viz_bridge.jsonl, relative to the app directory). `list` prints Dora's table: an old finished run,
# and the viz run (named STUB_NAME, default tracer-nav) as STUB_LIST says (running: Running with STUB_NODES nodes;
# failed; missing).
STUB_DORA = r"""#!/usr/bin/env bash
d=$(dirname "$0")
echo "dora $*" >> "$d/calls.log"
name=${STUB_NAME:-tracer-nav}
case "$1" in
  start)
    if [[ "$2" == *.viz.yml ]]; then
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
    echo "01a1-old   $name  Finished  0      0.0%   0.0 MB"
    # STUB_LIST_SEQ="running,missing": the n-th `list` prints the n-th entry (the last one repeats); it overrides the
    # state below (a viz start that failed but left a half-started dataflow behind).
    if [ -n "${STUB_LIST_SEQ:-}" ]; then
      n=$(( $(cat "$d/listn" 2>/dev/null || echo 0) + 1 )); echo "$n" > "$d/listn"
      IFS=, read -ra seq <<<"$STUB_LIST_SEQ"
      i=$(( n > ${#seq[@]} ? ${#seq[@]} : n )); [ "${seq[i-1]}" = running ] && echo "01a3-half  $name  Running   ${STUB_NODES}     1.0%   100 MB"
      exit 0
    fi
    if [ "$(cat "$d/state" 2>/dev/null)" = viz ]; then
      case "${STUB_LIST:-running}" in
        running) echo "01a2-viz   $name  Running   ${STUB_NODES}     65.5%  946 MB" ;;
        failed)  echo "01a2-viz   $name  Failed    0      0.0%   0.0 MB" ;;
        missing) ;;
      esac
    fi
    ;;
  stop) echo stopped > "$d/state"; exit "${STUB_STOP_RC:-0}" ;;
esac
exit 0
"""
STUB_OTHER = """#!/bin/sh
echo "$(basename "$0") $*" >> "$(dirname "$0")/calls.log"
exit 1
"""
# The stub render.py (NAV_PROFILE_RENDER): records "render.py <args>" in calls.log next to it. STUB_RENDER:
#   ok (default) copies the render in STUB_RENDER_FROM into <--repo>/apps/tracer/ and prints STUB_RENDER_LINE (the real
#                render.py's success line of that render);
#   fail         prints a profile error on stderr and exits 2, writing nothing;
#   elsewhere    prints a success line with another render id and writes nothing (a profile whose apps_dir is not
#                tracer renders into another apps/ directory);
#   hang         sleeps 30 s (a hung render: SIGTERM ends it);
#   stubborn     ignores SIGTERM and sleeps 30 s (only SIGKILL ends it).
# It also writes the command line of its parent process (autostart.sh runs it under timeout) to render_parent.log and
# its pid to render.pid, both next to it.
STUB_RENDER = r'''#!/usr/bin/env python3
import os
import shutil
import signal
import sys
import time

args = sys.argv[1:]
here = os.path.dirname(os.path.abspath(__file__))
with open(os.path.join(here, "calls.log"), "a") as f:
    f.write("render.py %s\n" % " ".join(args))
with open("/proc/%d/cmdline" % os.getppid(), "rb") as f:
    parent = f.read().rstrip(b"\0").split(b"\0")
with open(os.path.join(here, "render_parent.log"), "w") as f:
    f.write("\n".join(a.decode() for a in parent) + "\n")
with open(os.path.join(here, "render.pid"), "w") as f:
    f.write("%d\n" % os.getpid())
mode = os.environ.get("STUB_RENDER", "ok")
if mode in ("hang", "stubborn"):
    if mode == "stubborn":
        signal.signal(signal.SIGTERM, signal.SIG_IGN)
    time.sleep(30)
    sys.exit(0)
if mode == "fail":
    sys.stderr.write("render.py: robots/tracer_mini/robot.yaml: kinematics.max_linaer: unknown field\n")
    sys.exit(2)
if mode == "elsewhere":
    print("render.py: robots/tracer_mini + sites/garage_20261121 -> x-nav.gen.yml + /x/apps/x/gen (14 files), "
          "render id 0123456789abcdef")
    sys.exit(0)
shutil.copytree(os.environ["STUB_RENDER_FROM"], os.path.join(args[args.index("--repo") + 1], "apps", "tracer"),
                dirs_exist_ok=True)
print(os.environ["STUB_RENDER_LINE"])
'''
RENDERED = {}


def write_exe(path, text):
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(text)
    path.chmod(path.stat().st_mode | stat.S_IXUSR)
    return path


def scratch_repo(root):
    """What render.py reads, copied: the profiles, the drivers, tools/profile, the module descriptions and the port
    types, every module's config/ directory."""
    ignore = shutil.ignore_patterns("__pycache__", ".pytest_cache")
    for rel in ("robots", "sites", "contracts", os.path.join("tools", "profile"), os.path.join("modules", "_catalog"),
                "types"):   # contracts/: versions.yaml (R1)
        shutil.copytree(REPO / rel, root / rel, ignore=ignore)
    for dirpath, dirnames, _ in os.walk(REPO / "modules"):
        if os.path.basename(dirpath) == "config":
            shutil.copytree(dirpath, root / os.path.relpath(dirpath, REPO))
            dirnames[:] = []
    return root


@pytest.fixture(scope="session", autouse=True)
def rendered(tmp_path_factory):
    """One real render of the default profiles (render.py --robot tracer_mini --site garage_20261121) in a scratch
    copy of the repository: RENDERED["src"] its apps/tracer/ (tracer-nav.gen.yml, gen/), RENDERED["line"] its output."""
    root = scratch_repo(tmp_path_factory.mktemp("render") / "repo")
    env = {k: v for k, v in os.environ.items() if not k.startswith("NAV_VIZ_")}
    r = subprocess.run([sys.executable, str(root / "tools" / "profile" / "render.py"), "--robot", ROBOT, "--site", SITE],
                       capture_output=True, text=True, env=env, timeout=120)
    assert r.returncode == 0, r.stderr
    RENDERED.update(src=root / "apps" / "tracer", line=r.stdout.strip())
    return RENDERED


def install_app(root):
    """apps/common/ (the shared scripts) and apps/tracer/ (the Tracer's wrappers) under root; returns apps/tracer."""
    d = root / "apps" / "tracer"
    d.mkdir(parents=True)
    common = d.parent / "common"
    common.mkdir()
    for f in FILES:
        shutil.copy2(HERE / f, common / f)
    for f in WRAPPERS:
        shutil.copy2(TRACER_APP / f, d / f)
    return d


@pytest.fixture
def app(tmp_path):
    d = install_app(tmp_path / "repo")
    bridge = write_exe(tmp_path / "bin" / "target" / "release" / "dorobot-nav-bridge",
                       f"#!/bin/sh\n[ \"$1\" = --help ] && echo '{USAGE}' && exit 0\nexit 1\n")
    cfg = tmp_path / "bin" / "config" / "tracer.json"     # Studio's config next to the binary: no longer the default
    cfg.parent.mkdir()
    cfg.write_text("{}")
    return d, bridge, cfg


def render_call(d, robot=ROBOT, site=SITE):
    """What the stub render.py records for autostart.sh in app directory d."""
    return f"render.py --robot {robot} --site {site} --repo {d.parents[1]}"


def populate(d, src=None):
    """A previous render in d (the last good one)."""
    shutil.copytree(src or RENDERED["src"], d, dirs_exist_ok=True)


def custom_render(tmp_path, edit):
    """A copy of the session's render for STUB_RENDER_FROM, changed by edit(dir) (the render id stays consistent)."""
    src = tmp_path / "custom-render"
    shutil.copytree(RENDERED["src"], src)
    edit(src)
    return src


def replace_once(path, old, new):
    text = path.read_text()
    assert text.count(old) == 1, (path, old)
    path.write_text(text.replace(old, new))


def run_autostart(app_dir, extra_env=None, script="autostart.sh"):
    """autostart.sh (or autostop.sh) with the stubs (render.py, dora first on PATH, ...); returns (result, stub calls)."""
    stubs = app_dir.parents[2] / "stubs"
    stubs.mkdir(exist_ok=True)
    dora = write_exe(stubs / "dora", STUB_DORA)
    render = write_exe(stubs / "render.py", STUB_RENDER)
    for name in ("systemctl", "timedatectl", "ping", "ip"):
        write_exe(stubs / name, STUB_OTHER)
    for name in ("calls.log", "state", "listn", "render_parent.log", "render.pid"):
        (stubs / name).unlink(missing_ok=True)
    home = app_dir.parents[2] / "home"
    home.mkdir(exist_ok=True)
    env = {k: v for k, v in os.environ.items()
           if not k.startswith(("NAV_VIZ", "NAV_PROFILE", "STUB_", "DORA"))
           and k not in ("ROBOT", "SITE", "NAV_APPS_DIR", "NAV_ENV_SH")}
    env.update({"PATH": f"{stubs}:{env['PATH']}", "HOME": str(home), "TMPDIR": str(app_dir.parents[2]),
                "DORA_DRYRUN": "1", "DORA_DRYRUN_DORA": str(dora), "NAV_PROFILE_RENDER": str(render),
                "STUB_RENDER_FROM": str(RENDERED["src"]), "STUB_RENDER_LINE": RENDERED["line"],
                "NAV_VIZ_START_WAIT": "2", "STUB_NODES": str(BASE_NODES + 1)})
    env.update(extra_env or {})
    r = subprocess.run(["bash", str(app_dir / script)], capture_output=True, text=True, env=env, timeout=60)
    log = stubs / "calls.log"
    calls = log.read_text().splitlines() if log.exists() else []
    return r, calls


def run_autostop(app_dir, extra_env=None):
    return run_autostart(app_dir, extra_env, script="autostop.sh")


def render_parent(d):
    """The command line autostart.sh ran the stub render.py with (its parent process), as a list."""
    return (d.parents[2] / "stubs" / "render_parent.log").read_text().splitlines()


def listing(d):
    return sorted(str(p.relative_to(d)) for p in d.rglob("*") if p.parts[len(d.parts)] != "out")


def no_dora_call(calls):
    return not any(c.startswith("dora ") for c in calls)


def test_scripts_syntax():
    for s in ("autostart.sh", "autostop.sh", "install_autostart.sh", "wait_clock.sh"):
        subprocess.run(["bash", "-n", str(HERE / s)], check=True)
    for s in WRAPPERS:
        subprocess.run(["bash", "-n", str(TRACER_APP / s)], check=True)


def test_the_default_render_has_14_nodes():
    nodes = yaml.safe_load((RENDERED["src"] / FLOW).read_text())["nodes"]
    assert len(nodes) == BASE_NODES
    assert [n["id"] for n in nodes][-2:] == ["tracer", "nav_logger"]
    assert ", render id " in RENDERED["line"]


def test_overlay_sources_are_outputs_of_the_rendered_dataflow():
    """The bridge's 11 inputs exist in the generated tracer-nav.gen.yml: a rename there breaks this test, not the car."""
    base = (RENDERED["src"] / FLOW).read_text()
    overlay = (HERE / "viz_bridge.yml.in").read_text()
    assert '"@PORT:chassis.state@"' in overlay and "tracer" not in overlay   # every source is a role port
    import json
    ports = json.loads((RENDERED["src"] / "gen" / "ports.json").read_text())["ports"]
    filled = re.sub(r"@PORT\??:([A-Za-z0-9_.]+)@", lambda m: ports[m.group(1)], overlay)
    assert viz_overlay.bridge_sources(filled) == INPUTS
    assert viz_overlay.missing_sources(base, filled) == []
    assert set(INPUTS.values()) <= viz_overlay.outputs(base)


def test_template_has_costmap_input():
    overlay = (HERE / "viz_bridge.yml.in").read_text()
    assert "costmap: {source: @PORT?:viz.costmap@, queue_size: 2}" in overlay       # optional: no producer, no line
    assert "cloud: {source: @PORT?:viz.cloud@, queue_size: 2}" in overlay


def test_gitignore_covers_the_overlay_old_and_new():
    for name in (VIZ_FLOW, "tracer_nav.viz.yml", STARTED):
        for app in ("tracer", "hunter"):
            r = subprocess.run(["git", "-C", str(REPO), "check-ignore", "-q", f"apps/{app}/{name}"])
            assert r.returncode == 0, (app, name)


def test_dry_run_without_a_stub_dora_refuses(app):
    d, _, _ = app
    r, calls = run_autostart(d, {"DORA_DRYRUN_DORA": ""})
    assert r.returncode == 2
    assert "needs DORA_DRYRUN_DORA" in r.stderr
    assert calls == []


def test_dry_run_without_a_stub_render_refuses(app):
    """A dry run never runs the real renderer (it would rewrite the repository's apps/tracer/gen/)."""
    d, _, _ = app
    r, calls = run_autostart(d, {"NAV_PROFILE_RENDER": ""})
    assert r.returncode == 2
    assert "needs NAV_PROFILE_RENDER" in r.stderr
    assert calls == []
    assert listing(d) == sorted(WRAPPERS)


# --- the render step ---

def test_autostart_renders_then_starts_generated(app):
    d, bridge, _ = app
    r, calls = run_autostart(d)
    assert r.returncode == 0, r.stderr
    assert calls == [render_call(d), PLAIN]                # render first, then the generated dataflow
    assert RENDERED["line"] in r.stdout                    # render.py's line (with its render id) goes to the journal
    assert (d / FLOW).read_bytes() == (RENDERED["src"] / FLOW).read_bytes()
    r, calls = run_autostart(d, {"NAV_VIZ_BRIDGE": str(bridge)})
    assert r.returncode == 0, r.stderr
    assert calls == [render_call(d), VIZ, "dora list"]     # the overlay of the generated dataflow
    assert (d / VIZ_FLOW).read_text().startswith((d / FLOW).read_text())


def test_robot_and_site_are_passed_to_the_renderer(app):
    d, _, _ = app
    r, calls = run_autostart(d, {"ROBOT": "go2_mid360", "SITE": "lab"})
    assert calls[0] == render_call(d, "go2_mid360", "lab")
    # the stub's render is the Tracer's: not a render of robots/go2_mid360 + sites/lab, so nothing starts
    assert r.returncode == 1 and no_dora_call(calls), r.stderr
    assert "robots/go2_mid360 + sites/lab" in r.stderr


def test_dry_run_reports_the_profile_waits(app):
    """The waits and the unit refusal are skipped in a dry run; their values (from gen/bringup.env) are printed."""
    d, _, _ = app
    r, calls = run_autostart(d)
    assert r.returncode == 0, r.stderr
    assert ("dora-nav: dry run, skipped: refuse while active: superlio-loc tracer-loc; wait for the clock; "
            "ping: 192.168.2.158; link up: can_usb; dora up") in r.stdout


def test_names_waits_and_units_come_from_bringup_env(app, tmp_path):
    """Another render (dataflow name and file, chassis node, waits, units changed consistently): autostart.sh uses
    gen/bringup.env's values, none of its own."""
    def edit(src):
        env = src / "gen" / "bringup.env"
        replace_once(env, "DATAFLOW_NAME=tracer-nav\n", "DATAFLOW_NAME=other-nav\n")
        replace_once(env, "DATAFLOW_FILE=tracer-nav.gen.yml\n", "DATAFLOW_FILE=other-nav.gen.yml\n")
        replace_once(env, "CHASSIS_NODE=tracer\n", "CHASSIS_NODE=base\n")
        replace_once(env, "WAIT_PING=192.168.2.158\n", "WAIT_PING='10.1.2.3 10.1.2.4'\n")
        replace_once(env, "WAIT_LINK=can_usb\n", "WAIT_LINK=vcan9\n")
        replace_once(env, "CONFLICTING_USER_UNITS='superlio-loc tracer-loc'\n", "CONFLICTING_USER_UNITS=unit-a\n")
        flow = src / FLOW
        replace_once(flow, "  - id: tracer\n", "  - id: base\n")
        flow.write_text(flow.read_text().replace("tracer/state", "base/state"))
        ports = src / "gen" / "ports.json"
        ports.write_text(ports.read_text().replace('"tracer/', '"base/').replace('"chassis": "tracer"', '"chassis": "base"'))
        flow.rename(src / "other-nav.gen.yml")

    d, bridge, _ = app
    other = {"STUB_RENDER_FROM": str(custom_render(tmp_path, edit)), "STUB_NAME": "other-nav"}
    r, calls = run_autostart(d, other)
    assert r.returncode == 0, r.stderr
    assert calls == [render_call(d), "dora start other-nav.gen.yml --name other-nav --detach"]
    r, calls = run_autostart(d, dict(other, NAV_VIZ_BRIDGE=str(bridge)))
    assert r.returncode == 0, r.stderr
    assert calls == [render_call(d), "dora start other-nav.viz.yml --name other-nav --detach", "dora list"]
    assert ("refuse while active: unit-a; wait for the clock; ping: 10.1.2.3 10.1.2.4; link up: vcan9;"
            in r.stdout), r.stdout
    bridge_node = yaml.safe_load((d / "other-nav.viz.yml").read_text())["nodes"][-1]
    assert bridge_node["inputs"]["chassis"] == {"source": "base/state", "queue_size": 2}
    assert not (d / VIZ_FLOW).exists()
    assert (d / STARTED).read_text() == "other-nav\n"      # what autostop.sh stops
    r, calls = run_autostop(d)
    assert r.returncode == 0, r.stderr
    assert calls == ["dora stop --name other-nav --grace-duration 10s", DESTROY]


def with_overlay(value="gen/zenoh-overlay.json5", write=True):
    """custom_render's edit: a render of a profile with dora.zenoh_real_time_queue (bringup.env ZENOH_OVERLAY and the
    overlay file; robot_profile 1.5)."""
    def edit(src):
        replace_once(src / "gen" / "bringup.env", "\nRENDER_ID=", "\nZENOH_OVERLAY=%s\nRENDER_ID=" % value)
        if write:
            (src / "gen" / "zenoh-overlay.json5").write_text('{"transport": {}}\n')
    return edit


def test_a_render_with_a_zenoh_overlay_hands_it_to_the_daemon(app, tmp_path):
    """The dry run says what the real run does with the overlay: export it for dora up, then check the daemon."""
    d, _, _ = app
    r, calls = run_autostart(d, {"STUB_RENDER_FROM": str(custom_render(tmp_path, with_overlay()))})
    assert r.returncode == 0, r.stderr
    assert calls == [render_call(d), PLAIN]
    assert ("link up: can_usb; dora up with DORA_ZENOH_CONFIG_OVERLAY=%s/gen/zenoh-overlay.json5, then "
            "daemon_overlay.py's check of the running daemon\n" % d) in r.stdout, r.stdout


def test_the_real_start_hands_the_overlay_to_the_daemon_before_dora_up():
    """The real branch needs a real Dora daemon, which no test starts, so this pins its order: the overlay is exported
    before `dora up` (a daemon it starts inherits it), then daemon_overlay.py checks the running daemon, and a failed
    check ends autostart.sh (exit 1) before any dora start, saying how to replace the daemon."""
    text = (HERE / "autostart.sh").read_text()
    real = text[text.index('if [ "${DORA_DRYRUN:-}" != 1 ]; then\n  for u in ${CONFLICTING_USER_UNITS'):]
    real = [line.strip() for line in real[:real.index("\nelse\n")].splitlines()]
    at = {k: [i for i, line in enumerate(real) if line.startswith(k)] for k in
          ('[ -n "$OVERLAY" ] && export DORA_ZENOH_CONFIG_OVERLAY=$OVERLAY', "dora up ",
           'if [ -n "$OVERLAY" ] && ! why=$(python3 "$SCRIPTS/daemon_overlay.py" "$OVERLAY" 2>&1); then')}
    assert all(len(v) == 1 for v in at.values()), at
    export, up, check = (v[0] for v in at.values())
    assert export < up < check, at
    refusal = real[check + 1:real.index("fi", check)]
    assert refusal[-1] == "exit 1" and "dora stop" in " ".join(refusal) and "dora destroy" in " ".join(refusal), refusal


def test_without_a_zenoh_overlay_the_daemon_is_not_checked(app):
    d, _, _ = app
    r, _ = run_autostart(d)
    assert r.returncode == 0, r.stderr
    assert "link up: can_usb; dora up\n" in r.stdout and "DORA_ZENOH_CONFIG_OVERLAY" not in r.stdout, r.stdout


@pytest.mark.parametrize("value,write,words", [
    ("gen/other.json5", True, "ZENOH_OVERLAY='gen/other.json5' is not gen/zenoh-overlay.json5"),
    ("gen/zenoh-overlay.json5", False, "no gen/zenoh-overlay.json5"),
])
def test_a_bad_zenoh_overlay_is_no_usable_render(app, tmp_path, value, write, words):
    d, _, _ = app
    r, calls = run_autostart(d, {"STUB_RENDER_FROM": str(custom_render(tmp_path, with_overlay(value, write)))})
    assert r.returncode == 1 and no_dora_call(calls), r.stderr
    assert words in r.stderr and "not starting" in r.stderr, r.stderr


def test_chassis_placeholder_filled(app):
    d, bridge, _ = app
    r, calls = run_autostart(d, {"NAV_VIZ_BRIDGE": str(bridge)})
    assert r.returncode == 0, r.stderr
    nodes = yaml.safe_load((d / VIZ_FLOW).read_text())["nodes"]
    assert nodes[-1]["id"] == "viz_bridge"
    assert nodes[-1]["inputs"]["chassis"] == {"source": "tracer/state", "queue_size": 2}
    assert "@" not in (d / VIZ_FLOW).read_text()


@pytest.mark.parametrize("viz", [False, True])
def test_render_failure_uses_last_good(app, viz):
    d, bridge, _ = app
    populate(d)
    before = {p: (d / p).read_bytes() for p in listing(d) if (d / p).is_file() and p not in WRAPPERS}
    env = {"STUB_RENDER": "fail"}
    if viz:
        env["NAV_VIZ_BRIDGE"] = str(bridge)
    r, calls = run_autostart(d, env)
    assert r.returncode == 0, r.stderr
    assert calls == [render_call(d)] + ([VIZ, "dora list"] if viz else [PLAIN])
    m = LAST_GOOD.search(r.stderr)
    assert m, r.stderr
    rid = re.search(r"^RENDER_ID=([0-9a-f]{16})$", (d / "gen" / "bringup.env").read_text(), re.M).group(1)
    assert m.group(1) == rid                  # the render it starts, by id (the file time may be from before NTP)
    assert {p: (d / p).read_bytes() for p in before} == before


def test_render_failure_without_last_good_exits(app):
    d, bridge, _ = app
    r, calls = run_autostart(d, {"STUB_RENDER": "fail", "NAV_VIZ_BRIDGE": str(bridge)})
    assert r.returncode == 1
    assert calls == [render_call(d)] and no_dora_call(calls)    # no start, no dora command at all
    assert f"dora-nav: profile render failed ({RENDER_ERROR}) -- no usable last good render" in r.stderr, r.stderr
    assert "gen/bringup.env" in r.stderr
    assert listing(d) == sorted(WRAPPERS)


@pytest.mark.parametrize("case", ["mixed_ids", "no_render_id", "no_dataflow", "no_bringup_env", "incomplete_env",
                                  "other_robot", "other_site"])
def test_an_unusable_last_render_is_no_last_good(app, case):
    """Ruling R9: the last render counts only when gen/bringup.env's RENDER_ID equals the dataflow banner's render id
    (a crash between the renames leaves two ids); and only when it is a render of robots/$ROBOT + sites/$SITE."""
    d, _, _ = app
    populate(d)
    env = {"STUB_RENDER": "fail"}
    robot, site = ROBOT, SITE
    benv = d / "gen" / "bringup.env"
    if case == "mixed_ids":
        text = benv.read_text()
        rid = re.search(r"^RENDER_ID=([0-9a-f]{16})$", text, re.M).group(1)
        benv.write_text(text.replace(rid, "f" * 16 if rid != "f" * 16 else "e" * 16))
        reason = "are not one render"
    elif case == "no_render_id":
        flow = d / FLOW
        flow.write_text(re.sub(r"^# render id: .*\n", "", flow.read_text(), flags=re.M))
        reason = "render id none"
    elif case == "no_dataflow":
        (d / FLOW).unlink()
        reason = f"no {FLOW}"
    elif case == "no_bringup_env":
        benv.unlink()
        reason = "no gen/bringup.env"
    elif case == "incomplete_env":
        benv.write_text(re.sub(r"^DATAFLOW_FILE=.*\n", "", benv.read_text(), flags=re.M))
        reason = "gen/bringup.env lacks"
    elif case == "other_robot":
        robot = env["ROBOT"] = "go2_mid360"
        reason = "not a render of robots/go2_mid360 + sites/garage_20261121"
    else:
        site = env["SITE"] = "garage_b"
        reason = "not a render of robots/tracer_mini + sites/garage_b"
    r, calls = run_autostart(d, env)
    assert r.returncode == 1, r.stderr
    assert calls == [render_call(d, robot, site)] and no_dora_call(calls)
    assert "no usable last good render" in r.stderr and reason in r.stderr, r.stderr


def test_a_render_made_elsewhere_is_refused(app):
    """render.py succeeded, but the render in this directory is not the one it made (the profile's apps_dir is not
    this directory): the stale render here is not started."""
    d, _, _ = app
    populate(d)
    r, calls = run_autostart(d, {"STUB_RENDER": "elsewhere"})
    assert r.returncode == 1, r.stderr
    assert calls == [render_call(d)] and no_dora_call(calls)
    assert "0123456789abcdef" in r.stderr and "apps_dir" in r.stderr, r.stderr


# --- the render runs under a timeout ---

def test_the_render_runs_under_timeout(app):
    """render.py runs as `timeout -k 5 60 python3 render.py ...`: a hung render cannot hold the boot until systemd's
    TimeoutStartSec."""
    d, _, _ = app
    r, calls = run_autostart(d)
    assert r.returncode == 0, r.stderr
    stub = str(d.parents[2] / "stubs" / "render.py")
    assert render_parent(d) == ["timeout", "-k", "5", "60", "python3", stub] + render_call(d).split()[1:]


@pytest.mark.parametrize("value", ["abc", "0", "-3", "1.5", " 7"])
def test_a_bad_render_timeout_override_uses_60(app, value):
    """NAV_PROFILE_RENDER_TIMEOUT (dry run only) must be a whole number of seconds > 0 (timeout 0 would mean none)."""
    d, _, _ = app
    r, calls = run_autostart(d, {"NAV_PROFILE_RENDER_TIMEOUT": value})
    assert r.returncode == 0, r.stderr
    assert "NAV_PROFILE_RENDER_TIMEOUT" in r.stderr and "using 60" in r.stderr, r.stderr
    assert render_parent(d)[:4] == ["timeout", "-k", "5", "60"]
    assert calls == [render_call(d), PLAIN]


@pytest.mark.parametrize("mode,last_good", [("hang", True), ("hang", False), ("stubborn", True)])
def test_a_hanging_render_times_out(app, mode, last_good):
    """A render that does not end in time (hang: ends on SIGTERM; stubborn: only SIGKILL, 5 s later, ends it) is a
    failed render: the last good render starts, or nothing (exit 1). The render process is gone afterwards."""
    d, _, _ = app
    if last_good:
        populate(d)
    t0 = time.monotonic()
    r, calls = run_autostart(d, {"STUB_RENDER": mode, "NAV_PROFILE_RENDER_TIMEOUT": "1"})
    took = time.monotonic() - t0
    assert took < (1 + 5 + 10 if mode == "stubborn" else 1 + 10), took
    if mode == "stubborn":
        assert took >= 1 + 5 - 0.5, took                    # TERM ignored: KILL 5 s after it
    pid = int((d.parents[2] / "stubs" / "render.pid").read_text())
    with pytest.raises(ProcessLookupError):
        os.kill(pid, 0)
    if last_good:
        assert r.returncode == 0, r.stderr
        assert calls == [render_call(d), PLAIN]
        assert last_good_line(TIMED_OUT).search(r.stderr), r.stderr
    else:
        assert r.returncode == 1, r.stderr
        assert calls == [render_call(d)] and no_dora_call(calls)
        assert f"dora-nav: profile render failed ({TIMED_OUT}) -- no usable last good render" in r.stderr, r.stderr
        assert not (d / STARTED).exists()


# --- .started_name and autostop.sh ---

@pytest.mark.parametrize("viz", [False, True])
def test_the_started_name_is_recorded(app, viz):
    d, bridge, _ = app
    (d / STARTED).write_text("old-name\n")
    r, calls = run_autostart(d, {"NAV_VIZ_BRIDGE": str(bridge)} if viz else {})
    assert r.returncode == 0, r.stderr
    assert calls[-1] == ("dora list" if viz else PLAIN)
    assert (d / STARTED).read_text() == "tracer-nav\n"
    assert not [p for p in listing(d) if p.startswith(STARTED + ".")]   # no temporary file left


def test_a_start_that_never_happens_records_nothing(app):
    """No dataflow started (no usable render): the recorded name stays as it was."""
    d, _, _ = app
    (d / STARTED).write_text("old-name\n")
    r, calls = run_autostart(d, {"STUB_RENDER": "fail"})
    assert r.returncode == 1
    assert (d / STARTED).read_text() == "old-name\n"


def test_autostop_stops_the_recorded_name(app):
    d, _, _ = app
    (d / STARTED).write_text("other-nav\n")
    r, calls = run_autostop(d)
    assert r.returncode == 0, r.stderr
    assert calls == ["dora stop --name other-nav --grace-duration 10s", DESTROY]
    assert "falling back" not in r.stderr


@pytest.mark.parametrize("content", [None, "", "\n", "bad name\n", "x.y\n", "../x\n", "a\nb\n", "$(touch pwned)\n",
                                     "-rf\n", "dir"])
def test_autostop_falls_back_to_tracer_nav(app, content):
    """A missing, unreadable or odd .started_name: autostop.sh stops tracer-nav (the name before the robot profile)
    and still destroys; only a plain name (^[A-Za-z0-9_-]+$, not starting with "-") is passed to dora."""
    d, _, _ = app
    if content == "dir":
        (d / STARTED).mkdir()
    elif content is not None:
        (d / STARTED).write_text(content)
    r, calls = run_autostop(d)
    assert r.returncode == 0, r.stderr
    assert calls == [STOP, DESTROY]
    if content is not None:
        assert "falling back to tracer-nav" in r.stderr, r.stderr
    assert not (d / "pwned").exists() and not (d.parents[2] / "pwned").exists()


def test_autostop_destroys_when_the_stop_fails(app):
    d, _, _ = app
    (d / STARTED).write_text("tracer-nav\n")
    r, calls = run_autostop(d, {"STUB_STOP_RC": "1"})
    assert r.returncode == 0, r.stderr
    assert calls == [STOP, DESTROY]


def test_autostop_dry_run_without_a_stub_dora_refuses(app):
    d, _, _ = app
    r, calls = run_autostop(d, {"DORA_DRYRUN_DORA": ""})
    assert r.returncode == 2
    assert "needs DORA_DRYRUN_DORA" in r.stderr
    assert calls == []


def test_the_real_renderer_in_a_scratch_repository(tmp_path):
    """The real render.py (a scratch copy of the repository, NAV_PROFILE_RENDER pointing at its render.py) and
    autostart.sh agree: its success line carries the render id autostart.sh checks."""
    root = scratch_repo(tmp_path / "repo")
    d = install_app(root)
    r, calls = run_autostart(d, {"NAV_PROFILE_RENDER": str(root / "tools" / "profile" / "render.py")})
    assert r.returncode == 0, r.stderr
    assert calls == [PLAIN]                    # the real render.py records nothing
    assert "render failed" not in r.stderr and ", render id " in r.stdout
    assert sorted(os.listdir(d / "gen")) == sorted(os.listdir(RENDERED["src"] / "gen"))


# --- the viz bridge overlay (behaviour as before the robot profile; only the file names changed) ---

def test_unset_is_unchanged(app):
    d, _, _ = app
    before = listing(d)
    r, calls = run_autostart(d)
    assert r.returncode == 0, r.stderr
    # today's command (on the generated dataflow) after the render, nothing else (no systemctl, ping, ip, dora up)
    assert calls == [render_call(d), PLAIN]
    # the render and the name autostart.sh started (for autostop.sh), no other generated file
    assert listing(d) == sorted(before + listing(RENDERED["src"]) + [STARTED])


def test_empty_is_unchanged(app):
    d, _, _ = app
    r, calls = run_autostart(d, {"NAV_VIZ_BRIDGE": ""})
    assert calls == [render_call(d), PLAIN]
    assert not (d / VIZ_FLOW).exists()


def test_overlay_appends_bridge_and_waits_for_it(app):
    d, bridge, cfg = app
    r, calls = run_autostart(d, {"NAV_VIZ_BRIDGE": str(bridge)})
    assert r.returncode == 0, r.stderr
    assert calls == [render_call(d), VIZ, "dora list"]  # up at the first look; no stop, no plain start
    assert f"Running with the viz bridge ({BASE_NODES + 1} nodes)" in r.stdout
    out = d / VIZ_FLOW
    base = (d / FLOW).read_text().splitlines()
    gen = out.read_text().splitlines()
    assert gen[: len(base)] == base  # every original line, same order
    tail = "\n".join(gen[len(base):])
    assert tail.count("id: viz_bridge") == 1
    assert str(bridge) in tail
    assert str(d / "gen" / "bridge.json") in tail and str(cfg) not in tail  # default: the rendered gen/bridge.json
    assert str(out) in tail  # NAV_VIZ_DATAFLOW
    assert "@" not in tail
    inputs = yaml.safe_load(out.read_text())["nodes"][-1]["inputs"]
    assert inputs == {k: {"source": v, "queue_size": 2} for k, v in INPUTS.items()}
    assert tail.count("queue_size: 2") == len(INPUTS)
    assert len(yaml.safe_load(out.read_text())["nodes"]) == BASE_NODES + 1


def test_a_bridge_built_before_the_start_line_counts_as_up(app):
    """The bridge deployed before this change logs "nav-bridge: robot ..." first, also after Dora's init."""
    d, bridge, _ = app
    r, calls = run_autostart(d, {"NAV_VIZ_BRIDGE": str(bridge), "STUB_BRIDGE_LOG": "old"})
    assert r.returncode == 0, r.stderr
    assert calls == [render_call(d), VIZ, "dora list"]


def test_config_override(app):
    d, bridge, _ = app
    other = d.parent / "other.json"
    other.write_text("{}")
    r, calls = run_autostart(d, {"NAV_VIZ_BRIDGE": str(bridge), "NAV_VIZ_BRIDGE_CONFIG": str(other)})
    assert calls == [render_call(d), VIZ, "dora list"]
    text = (d / VIZ_FLOW).read_text()
    assert str(other) in text and "gen/bridge.json" not in text


def fell_back_before_start(d, r, calls, reason):
    """The overlay refused: plain dataflow only, the reason on stderr, no generated overlay."""
    assert r.returncode == 0, r.stderr
    assert calls == [render_call(d), PLAIN]
    assert f"viz bridge overlay failed -- starting {FLOW} without the bridge" in r.stderr
    assert reason in r.stderr, r.stderr
    assert not (d / VIZ_FLOW).exists()


def test_overlay_failure_falls_back(app):
    d, bridge, _ = app
    (d.parent / "common" / "viz_bridge.yml.in").unlink()  # missing template
    r, calls = run_autostart(d, {"NAV_VIZ_BRIDGE": str(bridge)})
    fell_back_before_start(d, r, calls, "viz_bridge.yml.in")


def test_a_source_missing_from_the_base_falls_back(app, tmp_path):
    d, bridge, _ = app
    # cloud_to_scan renamed its output in the render
    src = custom_render(tmp_path, lambda s: replace_once(s / FLOW, "outputs: [scan]", "outputs: [scan_2d]"))
    r, calls = run_autostart(d, {"NAV_VIZ_BRIDGE": str(bridge), "STUB_RENDER_FROM": str(src)})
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
        env["NAV_VIZ_BRIDGE_CONFIG"] = str(cfg.parent / "missing.json")
        reason = "config not found"
    else:
        (d.parent / "common" / "viz_overlay.py").unlink()
        reason = "viz_overlay.py"
    r, calls = run_autostart(d, env)
    fell_back_before_start(d, r, calls, reason)


def test_stale_output_removed_on_failure(app):
    d, bridge, _ = app
    (d / VIZ_FLOW).write_text("stale")
    (d.parent / "common" / "viz_bridge.yml.in").unlink()
    r, calls = run_autostart(d, {"NAV_VIZ_BRIDGE": str(bridge)})
    assert calls == [render_call(d), PLAIN]
    assert not (d / VIZ_FLOW).exists()


def test_viz_start_failing_stops_before_plain(app):
    """A failed `dora start` can leave a half-started tracer-nav: stop it and wait for it to go before the plain start."""
    d, bridge, _ = app
    r, calls = run_autostart(d, {"NAV_VIZ_BRIDGE": str(bridge), "STUB_VIZ_RC": "1",
                                 "STUB_LIST_SEQ": "running,missing"})
    assert r.returncode == 0, r.stderr
    assert calls == [render_call(d), VIZ, STOP, "dora list", "dora list", PLAIN]
    assert f"dora start {VIZ_FLOW} failed -- starting {FLOW} without the bridge" in r.stderr


@pytest.mark.parametrize("state", ["failed", "missing"])
def test_viz_dataflow_not_running_is_stopped_and_the_plain_one_started(app, state):
    d, bridge, _ = app
    r, calls = run_autostart(d, {"NAV_VIZ_BRIDGE": str(bridge), "STUB_LIST": state})
    assert r.returncode == 0, r.stderr
    assert calls == [render_call(d), VIZ, "dora list", STOP, "dora list", PLAIN]
    assert f"is not Running (failed, finished or gone) -- starting {FLOW} without the bridge" in r.stderr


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
    assert calls[:2] == [render_call(d), VIZ]
    assert calls[-2:] == ["dora list", PLAIN]
    assert STOP in calls
    polls = calls[2:calls.index(STOP)]
    assert set(polls) == {"dora list"} and 2 <= len(polls) <= 4, calls  # NAV_VIZ_START_WAIT=2, one look a second
    assert reason in r.stderr, r.stderr


def test_non_integer_start_wait_uses_default(app):
    """NAV_VIZ_START_WAIT=30s used to kill the script (set -u, arithmetic) after the viz dataflow had started."""
    d, bridge, _ = app
    r, calls = run_autostart(d, {"NAV_VIZ_BRIDGE": str(bridge), "NAV_VIZ_START_WAIT": "30s"})
    assert r.returncode == 0, r.stderr
    assert "NAV_VIZ_START_WAIT" in r.stderr and "not a whole number" in r.stderr
    assert calls == [render_call(d), VIZ, "dora list"]
    assert f"Running with the viz bridge ({BASE_NODES + 1} nodes)" in r.stdout


# --- viz_overlay.render directly ---

def overlay_env(bridge, **extra):
    env = {"NAV_VIZ_BRIDGE": str(bridge), "CHASSIS_NODE": "tracer"}
    env.update(extra)
    return {k: v for k, v in env.items() if v is not None}


def test_overlay_default_config_is_gen_bridge_json(app):
    d, bridge, _ = app
    populate(d)
    text, count = viz_overlay.render(str(d / FLOW), str(d.parent / "common" / "viz_bridge.yml.in"), str(d / VIZ_FLOW),
                                     overlay_env(bridge))
    assert count == BASE_NODES + 1
    assert f'args: "{d / "gen" / "bridge.json"}"' in text
    (d / "gen" / "bridge.json").unlink()
    with pytest.raises(viz_overlay.Refused, match="bridge config not found: .*gen/bridge.json"):
        viz_overlay.render(str(d / FLOW), str(d.parent / "common" / "viz_bridge.yml.in"), str(d / VIZ_FLOW), overlay_env(bridge))


def test_overlay_chassis_node_is_the_port_tables(app):
    """The chassis input is the producer gen/ports.json names for chassis.state, whatever CHASSIS_NODE says."""
    import json
    d, bridge, _ = app
    populate(d)
    pj = d / "gen" / "ports.json"
    doc = json.loads(pj.read_text())
    doc["ports"]["chassis.state"] = "base/state"
    pj.write_text(json.dumps(doc))
    with pytest.raises(viz_overlay.Refused, match="chassis: base/state"):      # not an output of the base
        viz_overlay.render(str(d / FLOW), str(d.parent / "common" / "viz_bridge.yml.in"), str(d / VIZ_FLOW),
                           overlay_env(bridge, CHASSIS_NODE=None))


# --- any robot: apps/common/ run directly (2026-11-28, plan 4: deployment decoupled from apps/tracer) ---

def common_env(root, **kw):
    """Run the shared scripts directly: no Tracer wrapper, so no Tracer defaults."""
    return dict({"NAV_PROFILE_RENDER": str(root / "tools" / "profile" / "render.py")}, **kw)


@pytest.mark.parametrize("missing", ["ROBOT", "SITE", "NAV_APPS_DIR"])
def test_common_autostart_needs_robot_site_and_app_dir(app, missing):
    d, _, _ = app
    env = {"ROBOT": "go2_mid360", "SITE": SITE, "NAV_APPS_DIR": "go2"}
    del env[missing]
    r, calls = run_autostart(d.parent / "common", env)
    assert r.returncode == 2 and f"{missing} is not set" in r.stderr
    assert calls == []


def test_another_robot_starts_from_its_own_app_dir(tmp_path):
    """The real renderer, another robot (go2_mid360, apps_dir go2): apps/common/autostart.sh with NAV_APPS_DIR=go2
    starts go2-nav from apps/go2/ and records it there; autostop.sh stops that name."""
    root = scratch_repo(tmp_path / "repo")
    common = install_app(root).parent / "common"
    env = common_env(root, ROBOT="go2_mid360", SITE=SITE, NAV_APPS_DIR="go2")
    r, calls = run_autostart(common, env)
    assert r.returncode == 0, r.stderr
    assert calls == ["dora start go2-nav.gen.yml --name go2-nav --detach"]
    go2 = root / "apps" / "go2"
    assert (go2 / STARTED).read_text() == "go2-nav\n" and not (root / "apps" / "tracer" / STARTED).exists()
    r, calls = run_autostop(common, {"NAV_APPS_DIR": "go2"})
    assert r.returncode == 0 and calls == ["dora stop --name go2-nav --grace-duration 10s", DESTROY]


def test_the_wrong_app_dir_is_refused(tmp_path):
    """A profile renders into its own apps_dir: NAV_APPS_DIR naming another directory starts nothing."""
    root = scratch_repo(tmp_path / "repo")
    common = install_app(root).parent / "common"
    r, calls = run_autostart(common, common_env(root, ROBOT="go2_mid360", SITE=SITE, NAV_APPS_DIR="tracer"))
    assert r.returncode == 1 and "apps_dir must be tracer" in r.stderr
    assert no_dora_call(calls)


def test_autostop_without_a_record_stops_the_rendered_name(app):
    """No .started_name: the name in gen/bringup.env (here the Tracer's render: tracer-nav), said on stderr."""
    d, _, _ = app
    populate(d)
    other = d.parent / "other"
    shutil.copytree(d / "gen", other / "gen")
    replace_once(other / "gen" / "bringup.env", "DATAFLOW_NAME=tracer-nav", "DATAFLOW_NAME=other-nav")
    r, calls = run_autostop(d.parent / "common", {"NAV_APPS_DIR": "other"})
    assert r.returncode == 0 and calls == ["dora stop --name other-nav --grace-duration 10s", DESTROY]
    assert "using other-nav from" in r.stderr


def run_wait_clock(tmp_path, timedatectl, year):
    """wait_clock with stub timedatectl / date on PATH; (exit code, stderr). A clock that never becomes good times out."""
    stubs = tmp_path / "clock"
    write_exe(stubs / "timedatectl", timedatectl)
    write_exe(stubs / "date", f"#!/bin/sh\necho {year}\n")
    env = dict(os.environ, PATH=f"{stubs}:{os.environ['PATH']}", NAV_CLOCK_POLL_S="0.05")
    try:
        r = subprocess.run(["bash", "-c", f"source {HERE / 'wait_clock.sh'}; wait_clock"], capture_output=True,
                           text=True, env=env, timeout=3)
        return r.returncode, r.stderr
    except subprocess.TimeoutExpired:
        return None, ""


def test_wait_clock(tmp_path):
    synced, unsynced = "#!/bin/sh\necho yes\n", "#!/bin/sh\necho no\n"
    no_systemd = "#!/bin/sh\necho 'System has not been booted with systemd' >&2\nexit 1\n"
    assert run_wait_clock(tmp_path, synced, 2026)[0] == 0
    assert run_wait_clock(tmp_path, unsynced, 2026)[0] is None         # NTP not synced yet: keeps waiting
    assert run_wait_clock(tmp_path, synced, 1970)[0] is None           # no RTC battery, before NTP
    rc, err = run_wait_clock(tmp_path, no_systemd, 2026)               # a container: only the year counts
    assert rc == 0 and err.count("timedatectl cannot answer") == 1
    assert run_wait_clock(tmp_path, no_systemd, 1970)[0] is None


def install_unit(app_dir, apps_dir):
    unit_dir = app_dir.parents[2] / "units"
    r = subprocess.run(["bash", str(app_dir.parent / "common" / "install_autostart.sh"), apps_dir],
                       capture_output=True, text=True, timeout=30,
                       env=dict(os.environ, NAV_UNIT_DIR=str(unit_dir), NAV_UNIT_DRYRUN="1"))
    unit = unit_dir / "dora-nav.service"
    return r, (unit.read_text() if unit.exists() else None)


def test_the_unit_follows_the_render(app):
    d, _, _ = app
    populate(d)
    r, unit = install_unit(d, "tracer")
    assert r.returncode == 0, r.stderr
    assert "Description=Dora navigation dataflow (tracer, unarmed at boot)" in unit
    assert "Conflicts=superlio-loc.service tracer-loc.service\n" in unit       # bringup.conflicting_user_units
    assert "Environment=NAV_APPS_DIR=tracer\n" in unit
    assert f"ExecStart={d.parent / 'common'}/autostart.sh\n" in unit
    assert f"ExecStop={d.parent / 'common'}/autostop.sh\n" in unit
    assert "@" not in unit.split("[Unit]", 1)[1]
    other = d.parent / "other"
    shutil.copytree(d / "gen", other / "gen")
    replace_once(other / "gen" / "bringup.env", "APPS_DIR=tracer", "APPS_DIR=other")
    text = (other / "gen" / "bringup.env").read_text()
    (other / "gen" / "bringup.env").write_text(re.sub(r"(?m)^CONFLICTING_USER_UNITS=.*$", "CONFLICTING_USER_UNITS=''",
                                                      re.sub(r"(?m)^ROBOT_ID=.*$", "ROBOT_ID=other", text)))
    r, unit = install_unit(d, "other")
    assert r.returncode == 0, r.stderr
    assert "(other, unarmed at boot)" in unit and "\nConflicts=" not in unit and "NAV_APPS_DIR=other\n" in unit


def test_the_unit_needs_a_render_of_that_app_dir(app):
    d, _, _ = app
    r, unit = install_unit(d, "tracer")
    assert r.returncode == 2 and "render the profile first" in r.stderr and unit is None
    populate(d)
    shutil.copytree(d / "gen", d.parent / "other" / "gen")             # a render for apps_dir tracer, not other
    r, unit = install_unit(d, "other")
    assert r.returncode == 2 and "not 'other'" in r.stderr and unit is None


# --- R2: boot from a workspace (NAV_WORKSPACE, NAV_PACKAGE; plan docs/superpowers/plans/2026-11-30-r2-package-tooling.md)

def _make_package(tmp_path):
    """The robot package of tools/profile/tests/test_layout.py (the Hunter's profile as pkgbot, apps_dir pkgbot)."""
    import importlib.util
    for extra in (REPO / "tools" / "profile", REPO / "tools" / "profile" / "tests"):
        if str(extra) not in sys.path:
            sys.path.insert(0, str(extra))
    spec = importlib.util.spec_from_file_location("r2_test_layout", REPO / "tools" / "profile" / "tests" / "test_layout.py")
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return Path(mod.make_package(tmp_path))


def _apps_files(root):
    d = root / "apps"
    return sorted(str(p.relative_to(d)) for p in d.rglob("*")) if d.exists() else []


def test_a_workspace_render_starts_and_stops_there(tmp_path):
    """NAV_WORKSPACE: render.py --workspace, the dataflow started from <workspace>/apps/go2/ (absolute node paths) and
    recorded there; autostop.sh with the same NAV_WORKSPACE stops it. The tree's apps/ gets nothing."""
    root = scratch_repo(tmp_path / "repo")
    common = install_app(root).parent / "common"
    before = _apps_files(root)
    ws = tmp_path / "ws"
    env = common_env(root, ROBOT="go2_mid360", SITE=SITE, NAV_APPS_DIR="go2", NAV_WORKSPACE=str(ws))
    r, calls = run_autostart(common, env)
    assert r.returncode == 0, r.stderr
    assert calls == ["dora start go2-nav.gen.yml --name go2-nav --detach"]
    app = ws / "apps" / "go2"
    assert (app / STARTED).read_text() == "go2-nav\n" and (app / "gen" / "bringup.env").is_file()
    flow = yaml.safe_load((app / "go2-nav.gen.yml").read_text())
    paths = [n["path"] for n in flow["nodes"] if "/" in n.get("path", "")]
    assert paths and all(os.path.isabs(p) for p in paths)             # the dataflow is outside the tree
    assert "-> go2-nav.gen.yml + %s/gen" % app in r.stdout             # the real render.py's line
    assert _apps_files(root) == before                                # nothing rendered into the tree
    r, calls = run_autostop(common, {"NAV_APPS_DIR": "go2", "NAV_WORKSPACE": str(ws)})
    assert r.returncode == 0 and calls == ["dora stop --name go2-nav --grace-duration 10s", DESTROY]
    assert "no recorded name" not in r.stderr


def test_a_package_starts_from_the_workspace(tmp_path):
    """NAV_PACKAGE + NAV_WORKSPACE: render.py --workspace --package (the package's manifest, robot, driver); the render
    is a render of robots/pkgbot + sites/pkgsite, so autostart.sh starts it; autostop.sh stops it."""
    root = scratch_repo(tmp_path / "repo")
    common = install_app(root).parent / "common"
    pkg, ws = _make_package(tmp_path), tmp_path / "ws"
    env = common_env(root, ROBOT="pkgbot", SITE="pkgsite", NAV_APPS_DIR="pkgbot", NAV_WORKSPACE=str(ws),
                     NAV_PACKAGE=str(pkg))
    r, calls = run_autostart(common, env)
    assert r.returncode == 0, r.stderr
    assert "render.py: pkgbot (package %s)" % pkg in r.stdout
    assert calls == ["dora start pkgbot-nav.gen.yml --name pkgbot-nav --detach"]
    app = ws / "apps" / "pkgbot"
    assert (app / STARTED).read_text() == "pkgbot-nav\n"
    flow = yaml.safe_load((app / "pkgbot-nav.gen.yml").read_text())
    base = [n for n in flow["nodes"] if n["id"] == "base"][0]
    assert base["path"] == str(pkg / "pkgbot_node" / "chassis_node.py")   # the package's adapter
    assert "link up: can0" in r.stdout                                    # the waits come from the package's render
    r, calls = run_autostop(common, {"NAV_APPS_DIR": "pkgbot", "NAV_WORKSPACE": str(ws)})
    assert r.returncode == 0 and calls == ["dora stop --name pkgbot-nav --grace-duration 10s", DESTROY]


def test_a_package_whose_versions_do_not_match_starts_nothing(tmp_path):
    """The manifest is checked first (R1): a package that needs a newer profile format renders nothing, and with no
    last good render nothing starts."""
    root = scratch_repo(tmp_path / "repo")
    common = install_app(root).parent / "common"
    pkg, ws = _make_package(tmp_path), tmp_path / "ws"
    m = pkg / "dora_nav_package.yaml"
    m.write_text(re.sub(r'robot_profile: "[^"]*"', 'robot_profile: ">=1.9,<2"', m.read_text()))
    env = common_env(root, ROBOT="pkgbot", SITE="pkgsite", NAV_APPS_DIR="pkgbot", NAV_WORKSPACE=str(ws),
                     NAV_PACKAGE=str(pkg))
    r, calls = run_autostart(common, env)
    assert r.returncode == 1 and "requires robot_profile >=1.9,<2" in r.stderr and "not starting" in r.stderr
    assert no_dora_call(calls)


def _two_packages(tmp_path):
    """Package A (robot twod_bot, its drivers) and package B (the module test_loc twod_bot's pipeline uses): neither
    renders alone (tools/profile/tests/test_multi_package.py split())."""
    for extra in (REPO / "tools" / "profile", REPO / "tools" / "profile" / "tests"):
        if str(extra) not in sys.path:
            sys.path.insert(0, str(extra))
    from test_multi_package import split
    a, b, _ = split(tmp_path / "pkgs")
    return Path(a), Path(b)


def test_several_packages_start_from_the_workspace(tmp_path):
    """NAV_PACKAGE=A:B (a list, as PATH): render.py --package A --package B in that order (the 2D Tracer needs its
    robot package, the lidar package and the localization package); the dataflow takes each node from its package."""
    root = scratch_repo(tmp_path / "repo")
    common = install_app(root).parent / "common"
    a, b = _two_packages(tmp_path)
    ws = tmp_path / "ws"
    env = common_env(root, ROBOT="twod_bot", SITE=SITE, NAV_APPS_DIR="tracer", NAV_WORKSPACE=str(ws),
                     NAV_PACKAGE="%s:%s" % (a, b))
    r, calls = run_autostart(common, env)
    assert r.returncode == 0, r.stderr
    assert "render.py: twod_bot (package %s, %s)" % (a, b) in r.stdout          # both, in the order given
    assert calls == ["dora start tracer-nav.gen.yml --name tracer-nav --detach"]
    flow = yaml.safe_load((ws / "apps" / "tracer" / "tracer-nav.gen.yml").read_text())
    n = {x["id"]: x for x in flow["nodes"]}
    assert n["test_loc"]["path"].startswith(str(b) + os.sep) and n["lidar2d"]["path"].startswith(str(a) + os.sep)
    r, _ = run_autostart(common, dict(env, NAV_PACKAGE=str(a)))     # A alone: test_loc is not found, the render fails
    assert r.returncode == 0 and "profile render failed" in r.stderr and "test_loc" in r.stderr, r.stderr
    assert "using the last good render" in r.stderr                  # (the one made with both, above)


@pytest.mark.parametrize("env,words", [
    ({"NAV_PACKAGE": "@PKG@"}, "NAV_PACKAGE needs NAV_WORKSPACE"),
    ({"NAV_WORKSPACE": "ws"}, "is not an absolute path"),
    ({"NAV_WORKSPACE": "/tmp/a b"}, "is not an absolute path"),
    ({"NAV_WORKSPACE": "@WS@", "NAV_PACKAGE": "@WS@"}, "no dora_nav_package.yaml"),
    ({"NAV_WORKSPACE": "@WS@", "NAV_PACKAGE": "@PKG@:@WS@"}, "NAV_PACKAGE entry @WS@ has no dora_nav_package.yaml"),
    ({"NAV_WORKSPACE": "@WS@", "NAV_PACKAGE": "@PKG@:pkg"}, "NAV_PACKAGE entry 'pkg' is not an absolute path"),
    ({"NAV_WORKSPACE": "@WS@", "NAV_PACKAGE": "@PKG@:"}, "NAV_PACKAGE entry '' is not an absolute path"),
    ({"NAV_WORKSPACE": "@WS@", "NAV_PACKAGE": "@PKG@:@PKG@"}, "NAV_PACKAGE names @PKG@ twice"),
])
def test_bad_workspace_settings_start_nothing(tmp_path, env, words):
    root = scratch_repo(tmp_path / "repo")
    common = install_app(root).parent / "common"
    pkg = _make_package(tmp_path)
    (tmp_path / "ws").mkdir()
    env = {k: v.replace("@PKG@", str(pkg)).replace("@WS@", str(tmp_path / "ws")) for k, v in env.items()}
    words = words.replace("@PKG@", str(pkg)).replace("@WS@", str(tmp_path / "ws"))
    r, calls = run_autostart(common, common_env(root, ROBOT="pkgbot", SITE="pkgsite", NAV_APPS_DIR="pkgbot", **env))
    assert r.returncode == 2 and words in r.stderr, r.stderr
    assert calls == []
    assert not (tmp_path / "ws" / "apps").exists() and not (root / "apps" / "pkgbot").exists()


def test_rollback_from_the_workspace_to_the_tree(tmp_path):
    """The documented way back (apps/common/README.md): stop the workspace dataflow (autostop.sh with NAV_WORKSPACE, as
    the old unit does), then start without NAV_WORKSPACE (the reinstalled in-tree unit): each step renders, starts and
    stops in its own directory. And forwards again."""
    root = scratch_repo(tmp_path / "repo")
    common = install_app(root).parent / "common"
    ws = tmp_path / "ws"
    tree_env = common_env(root, ROBOT="go2_mid360", SITE=SITE, NAV_APPS_DIR="go2")
    ws_env = dict(tree_env, NAV_WORKSPACE=str(ws))
    start = ["dora start go2-nav.gen.yml --name go2-nav --detach"]
    stop = ["dora stop --name go2-nav --grace-duration 10s", DESTROY]
    for env, app in ((ws_env, ws / "apps" / "go2"), (tree_env, root / "apps" / "go2"),
                     (ws_env, ws / "apps" / "go2")):
        r, calls = run_autostart(common, env)
        assert r.returncode == 0 and calls == start, r.stderr
        assert (app / STARTED).read_text() == "go2-nav\n"
        stop_env = {"NAV_APPS_DIR": "go2", **({"NAV_WORKSPACE": str(ws)} if "NAV_WORKSPACE" in env else {})}
        r, calls = run_autostop(common, stop_env)
        assert r.returncode == 0 and calls == stop and "falling back" not in r.stderr
    # out of order (the unit reinstalled while the workspace dataflow runs): the in-tree autostop.sh stops the same
    # name, since the dataflow name comes from the profile
    r, calls = run_autostart(common, ws_env)
    assert r.returncode == 0
    r, calls = run_autostop(common, {"NAV_APPS_DIR": "go2"})
    assert r.returncode == 0 and calls == stop


def install_unit_args(app_dir, *args):
    unit_dir = app_dir.parents[2] / "units"
    r = subprocess.run(["bash", str(app_dir.parent / "common" / "install_autostart.sh")] + list(args),
                       capture_output=True, text=True, timeout=30,
                       env=dict(os.environ, NAV_UNIT_DIR=str(unit_dir), NAV_UNIT_DRYRUN="1"))
    unit = unit_dir / "dora-nav.service"
    text = unit.read_text() if unit.exists() else None
    if unit.exists():
        unit.unlink()
    return r, text


def test_the_unit_for_a_workspace_and_back(app, tmp_path):
    d, _, _ = app
    populate(d)
    r, tree_unit = install_unit_args(d, "tracer")
    assert r.returncode == 0, r.stderr
    template = (d.parent / "common" / "dora-nav.service.in").read_text()
    assert "NAV_WORKSPACE" not in tree_unit and "@" not in tree_unit.split("[Unit]", 1)[1]
    assert len(tree_unit.splitlines()) == len(template.splitlines()) - 1     # only the @WORKSPACE_ENV@ line goes
    ws, pkg = tmp_path / "ws", _make_package(tmp_path)
    shutil.copytree(d / "gen", ws / "apps" / "tracer" / "gen")
    r, unit = install_unit_args(d, "tracer", "--workspace", str(ws), "--package", str(pkg))
    assert r.returncode == 0, r.stderr
    assert "Environment=NAV_APPS_DIR=tracer\nEnvironment=NAV_WORKSPACE=%s\nEnvironment=NAV_PACKAGE=%s\n" % (ws, pkg) \
        in unit
    assert unit.replace("Environment=NAV_WORKSPACE=%s\nEnvironment=NAV_PACKAGE=%s\n" % (ws, pkg), "") == tree_unit
    assert "workspace %s" % ws in r.stdout
    a, b = _two_packages(tmp_path)
    r, unit = install_unit_args(d, "tracer", "--workspace", str(ws), "--package", str(a), "--package", str(b) + "/")
    assert r.returncode == 0, r.stderr
    assert "Environment=NAV_WORKSPACE=%s\nEnvironment=NAV_PACKAGE=%s:%s\n" % (ws, a, b) in unit   # in the order given
    r, unit = install_unit_args(d, "tracer", "--workspace", str(ws))
    assert r.returncode == 0 and "NAV_WORKSPACE=%s\n" % ws in unit and "NAV_PACKAGE" not in unit
    r, unit = install_unit_args(d, "tracer")                                  # rollback: the in-tree unit again
    assert r.returncode == 0 and unit == tree_unit


@pytest.mark.parametrize("args,words", [
    (["--package", "@PKG@"], "--package needs --workspace"),
    (["--workspace", "ws"], "absolute path"),
    (["--workspace", "@EMPTY@"], "render the profile first"),
    (["--workspace", "@WS@", "--package", "@WS@"], "not a robot package"),
    (["--workspace", "@WS@", "--package", "@PKG@", "--package", "@WS@"], "not a robot package"),
    (["--workspace", "@WS@", "--package", "@PKG@", "--package", "@PKG@"], "given twice"),
    (["--workspace"], "usage"),
    (["--bogus"], "usage"),
])
def test_bad_unit_options_write_nothing(app, tmp_path, args, words):
    d, _, _ = app
    populate(d)
    pkg = _make_package(tmp_path)
    (tmp_path / "empty").mkdir()
    shutil.copytree(d / "gen", tmp_path / "ws" / "apps" / "tracer" / "gen")
    args = [a.replace("@PKG@", str(pkg)).replace("@EMPTY@", str(tmp_path / "empty")).replace("@WS@", str(tmp_path / "ws"))
            for a in args]
    r, unit = install_unit_args(d, "tracer", *args)
    assert r.returncode == 2 and words in r.stderr, r.stderr
    assert unit is None


# --- the bridge binds role ports through gen/ports.json (nav modules P1b, Task 7) ---

TEST_DATA = HERE / "test_data"
OPTIONAL = {"cloud": "viz.cloud", "costmap": "viz.costmap"}


def comment_free(text):
    return "".join(l + "\n" for l in text.splitlines() if not l.lstrip().startswith("#"))


def render_overlay_of(robot, site, tmp_path):
    """The overlay part of the .viz.yml (paths as @BRIDGE@ / @BRIDGE_CONFIG@ / @DATAFLOW@) of a render of robot/site
    made in memory by render_outputs and written under tmp_path, through viz_overlay.render."""
    sys.path[:0] = [str(REPO / "tools" / "profile")]
    try:
        import render
        from profile_lib.layout import Layout
        gen, files, _ = render.render_outputs(Layout(str(REPO), None, None), robot, site, render.declared_env(None, {}))
    finally:
        sys.path.pop(0)
    appd = tmp_path / "apps" / "x"
    for p, t in files:
        q = appd / os.path.relpath(p, os.path.dirname(gen)) if p.startswith(gen) else appd / os.path.basename(p)
        q.parent.mkdir(parents=True, exist_ok=True)
        q.write_text(t)
    base = appd / next(os.path.basename(p) for p, _ in files if p.endswith(".gen.yml"))
    chassis = re.search(r"^CHASSIS_NODE=(.*)$", (appd / "gen" / "bringup.env").read_text(), re.M).group(1).strip("'\"")
    bridge = write_exe(tmp_path / "bridge", f"#!/bin/sh\necho '{USAGE}'\n")
    out = appd / "x.viz.yml"
    text, _ = viz_overlay.render(str(base), str(HERE / "viz_bridge.yml.in"), str(out),
                                 {"NAV_VIZ_BRIDGE": str(bridge), "CHASSIS_NODE": chassis})
    b = base.read_text()
    ov = text[len(b if b.endswith("\n") else b + "\n"):]
    return (ov.replace(str(bridge), "@BRIDGE@").replace(str(appd / "gen" / "bridge.json"), "@BRIDGE_CONFIG@")
            .replace(str(out), "@DATAFLOW@")), appd


@pytest.mark.parametrize("robot,site,snap", [("tracer_mini", "garage_20261121", "tracer_overlay_db066e4.yml"),
                                             ("hunter_se", "area_3p2x4p6_20261127", "hunter_se_overlay_db066e4.yml")])
def test_overlay_unchanged(robot, site, snap, tmp_path):
    """The overlay the bound ports give is the snapshot of the pre-ports.json overlay, word for word (comments aside)."""
    got, _ = render_overlay_of(robot, site, tmp_path)
    assert comment_free(got) == comment_free((TEST_DATA / snap).read_text())


def test_tracer_overlay_unchanged(tmp_path):
    got, _ = render_overlay_of(ROBOT, SITE, tmp_path)
    assert comment_free(got) == comment_free((TEST_DATA / "tracer_overlay_db066e4.yml").read_text())


def test_ports_json_format():
    import json
    doc = json.loads((RENDERED["src"] / "gen" / "ports.json").read_text())
    assert set(doc) == {"ports", "chassis"} and doc["chassis"] == "tracer"
    assert doc["ports"]["localization.pose"] == "pose_fuser/map_base"
    assert doc["ports"]["chassis.state"] == "tracer/state"
    assert all(re.fullmatch(r"[A-Za-z_][A-Za-z0-9_-]*/[A-Za-z0-9_]+", v) for v in doc["ports"].values())


def test_ports_json_is_part_of_the_render_id():
    """render_outputs hashes gen/ports.json with the other gen files: the same render with another port table gets
    another id."""
    sys.path[:0] = [str(REPO / "tools" / "profile")]
    try:
        import render
        from profile_lib import assemble
        from profile_lib.layout import Layout
        repo, env = Layout(str(REPO), None, None), render.declared_env(None, {})
        _, files, rid = render.render_outputs(repo, ROBOT, SITE, env)
        assert any(p.endswith("/gen/ports.json") for p, _ in files)
        orig = assemble.assemble_ports
        try:
            render.assemble_ports = lambda *a, **k: dict(orig(*a, **k), chassis="other")
            _, files2, rid2 = render.render_outputs(repo, ROBOT, SITE, env)
        finally:
            render.assemble_ports = orig
    finally:
        sys.path.pop(0)
    assert rid2 != rid
    assert dict((os.path.basename(p), t) for p, t in files2)["ports.json"] != dict((os.path.basename(p), t) for p, t in files)["ports.json"]


def test_optional_viz_port_without_producer_is_dropped(app):
    import json
    d, bridge, _ = app
    populate(d)
    pj = d / "gen" / "ports.json"
    doc = json.loads(pj.read_text())
    for port in OPTIONAL.values():
        del doc["ports"][port]
    pj.write_text(json.dumps(doc))
    text, count = viz_overlay.render(str(d / FLOW), str(d.parent / "common" / "viz_bridge.yml.in"), str(d / VIZ_FLOW),
                                     overlay_env(bridge))
    assert count == BASE_NODES + 1
    assert set(INPUTS) - set(OPTIONAL) == set(yaml.safe_load(text)["nodes"][-1]["inputs"])
    assert "cloud:" not in text.split("id: viz_bridge")[1] and "costmap:" not in text.split("id: viz_bridge")[1]
    assert "@" not in text


def test_missing_ports_json_asks_for_a_render(app):
    d, bridge, _ = app
    populate(d)
    (d / "gen" / "ports.json").unlink()
    with pytest.raises(viz_overlay.Refused, match=r"ports\.json.*render"):
        viz_overlay.render(str(d / FLOW), str(d.parent / "common" / "viz_bridge.yml.in"), str(d / VIZ_FLOW),
                           overlay_env(bridge))


def test_required_port_without_producer_is_refused(app):
    import json
    d, bridge, _ = app
    populate(d)
    pj = d / "gen" / "ports.json"
    doc = json.loads(pj.read_text())
    del doc["ports"]["localization.pose"]
    pj.write_text(json.dumps(doc))
    with pytest.raises(viz_overlay.Refused, match="localization.pose"):
        viz_overlay.render(str(d / FLOW), str(d.parent / "common" / "viz_bridge.yml.in"), str(d / VIZ_FLOW),
                           overlay_env(bridge))


@pytest.mark.parametrize("flow,robot,site,ackermann", [("nav", ROBOT, SITE, False), ("localization", ROBOT, SITE, False),
                                                       ("nav", "hunter_se", "area_3p2x4p6_20261127", True)])
def test_logger_names_l4_reads(flow, robot, site, ackermann):
    """The black box inputs L4 reads (conflib/live.py: L4_LOGGER_READS; a localization flow records the localization
    part, L4_LOCALIZATION_READS; an Ackermann robot also L4_ACKERMANN_READS) are inputs of nav_logger in the assembled dataflow."""
    sys.path[:0] = [str(REPO / "tools" / "profile"), str(REPO / "tools" / "conformance")]
    try:
        import render
        from conflib import live
        from profile_lib.assemble import assemble_dataflow
        from profile_lib.layout import Layout
        repo = Layout(str(REPO), None, None)
        rb, st = render.load_profiles(repo, robot, site)
        text = assemble_dataflow(rb, st, repo, flow=flow)
        want = live.L4_LOGGER_READS if flow == "nav" else live.L4_LOCALIZATION_READS
        want += live.L4_ACKERMANN_READS if ackermann else ()
    finally:
        del sys.path[:2]
    logger = next(n for n in yaml.safe_load(text)["nodes"] if n["id"] == "nav_logger")
    assert set(want) <= set(logger["inputs"]), sorted(set(want) - set(logger["inputs"]))


def test_malformed_port_token_is_refused(app):
    d, bridge, _ = app
    populate(d)
    ov = d.parent / "common" / "viz_bridge.yml.in"
    ov.write_text(ov.read_text().replace("@PORT:task.goal@", "@PORT:foo bar@"))
    with pytest.raises(viz_overlay.Refused, match=r"malformed port placeholder.*@PORT:foo bar@"):
        viz_overlay.render(str(d / FLOW), str(ov), str(d / VIZ_FLOW), overlay_env(bridge))


def test_port_table_accepts_a_dash_in_an_output_name(tmp_path):
    """tools/profile ID_RE lets an output name hold '-': one such output must not refuse the whole port table."""
    import json
    pj = tmp_path / "ports.json"
    pj.write_text(json.dumps({"ports": {"a.b": "node-1/out-put", "c.d": "n/o"}, "chassis": "base"}))
    ports, chassis = viz_overlay.read_ports(str(pj))
    assert ports["a.b"] == "node-1/out-put" and chassis == "base"
    pj.write_text(json.dumps({"ports": {"a.b": "node/-bad"}, "chassis": "base"}))
    with pytest.raises(viz_overlay.Refused, match="not a port table"):
        viz_overlay.read_ports(str(pj))
