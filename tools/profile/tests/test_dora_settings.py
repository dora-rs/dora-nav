"""The robot profile's dora: block (robot_profile 1.5): P4B's Dora fixes A and B for a production render
(docs/ROBOT_PROFILE.md "dora").

A: dora.shared_memory_pool_size gives the named nodes of every flow Dora's `shared_memory_pool_size` (bytes).
B: dora.zenoh_real_time_queue renders gen/zenoh-overlay.json5 and names it in bringup.env (ZENOH_OVERLAY), for
autostart.sh to hand to the Dora daemon. Dora takes DORA_ZENOH_CONFIG_OVERLAY only from the daemon's environment:
its spawner drops the variable from a node's `env:` (binaries/daemon/src/spawn/spawner.rs DEPLOYMENT_ZENOH_ENV), so
the render never writes it there, and refuses a description that does."""
import json
import os
import subprocess

import pytest
import yaml

from profile_lib import modules
from profile_lib.assemble import _expand, assemble_configs
from profile_lib.layout import PACKAGE_MANIFEST, Layout
from profile_lib.render_dataflow import _node_block, render_bringup_env, render_dataflow
from profile_lib.schema import ProfileError, load_robot, load_site
from render import render_outputs

REPO = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", "..", ".."))
ROBOT_YAML = os.path.join(REPO, "robots", "hunter_se", "robot.yaml")
SITE_NAME = "area_3p2x4p6_20261127"
SITE = load_site(os.path.join(REPO, "sites", SITE_NAME, "site.yaml"))
MIB = 1024 * 1024
P4B = "dora:\n  shared_memory_pool_size: {rslidar: 64MiB, super_lio: 64MiB}\n  zenoh_real_time_queue: 16\n"
# tests/runtime_v2/graph_p4b.py ZENOH_OVERLAY (P4B fix B): real_time 16, the 1 ms wait before a drop as it was
P4B_OVERLAY = {"transport": {"link": {"tx": {"queue": {"size": {"real_time": 16},
                                                       "congestion_control": {"drop": {"wait_before_drop": 1000}}}}}}}
OVERLAY = "zenoh-overlay.json5"


def robot_with(tmp_path, block, robot=None):
    text = open(ROBOT_YAML).read()
    if robot:
        text = text.replace("robot: hunter_se\n", "robot: %s\n" % robot, 1)
    p = tmp_path / "robot.yaml"
    p.write_text(text + "\n" + block)
    return load_robot(str(p))


def nodes(text):
    return {n["id"]: n for n in yaml.safe_load(text)["nodes"]}


def pools(text):
    return {i: n["shared_memory_pool_size"] for i, n in nodes(text).items() if "shared_memory_pool_size" in n}


# --- the profile ---

def test_a_profile_without_the_block_has_none():
    assert load_robot(ROBOT_YAML)["dora"] is None


def test_the_block_is_read_as_bytes_and_a_queue(tmp_path):
    assert robot_with(tmp_path, P4B)["dora"] == {"shared_memory_pool_size": {"rslidar": 64 * MIB, "super_lio": 64 * MIB},
                                                 "zenoh_real_time_queue": 16}
    assert robot_with(tmp_path, "dora: {}\n")["dora"] == {"shared_memory_pool_size": {}, "zenoh_real_time_queue": None}


@pytest.mark.parametrize("block,field,words", [
    ("dora:\n  shm: 1\n", "dora.shm", "unknown field"),
    ("dora: [1]\n", "dora", "expected a mapping"),
    ("dora:\n  shared_memory_pool_size: [rslidar]\n", "dora.shared_memory_pool_size", "expected a mapping"),
    ("dora:\n  shared_memory_pool_size: {rslidar: 7MiB}\n", "dora.shared_memory_pool_size.rslidar", "8 to 256"),
    ("dora:\n  shared_memory_pool_size: {rslidar: 257MiB}\n", "dora.shared_memory_pool_size.rslidar", "8 to 256"),
    ("dora:\n  shared_memory_pool_size: {rslidar: 64MB}\n", "dora.shared_memory_pool_size.rslidar", "like 64MiB"),
    ("dora:\n  shared_memory_pool_size: {rslidar: 67108864}\n", "dora.shared_memory_pool_size.rslidar", "like 64MiB"),
    ("dora:\n  shared_memory_pool_size: {rslidar: 064MiB}\n", "dora.shared_memory_pool_size.rslidar", "like 64MiB"),
    ("dora:\n  shared_memory_pool_size: {1x: 64MiB}\n", "dora.shared_memory_pool_size.1x", "not a node id"),
    ("dora:\n  zenoh_real_time_queue: 1\n", "dora.zenoh_real_time_queue", "2 to 16"),
    ("dora:\n  zenoh_real_time_queue: 17\n", "dora.zenoh_real_time_queue", "2 to 16"),
    ("dora:\n  zenoh_real_time_queue: true\n", "dora.zenoh_real_time_queue", "2 to 16"),
    ("dora:\n  zenoh_real_time_queue: 16.0\n", "dora.zenoh_real_time_queue", "2 to 16"),
    ("dora:\n  zenoh_real_time_queue: '16'\n", "dora.zenoh_real_time_queue", "2 to 16"),
])
def test_a_bad_block_names_its_field(tmp_path, block, field, words):
    with pytest.raises(ProfileError) as e:
        robot_with(tmp_path, block)
    assert ": %s: " % field in str(e.value) and words in str(e.value), str(e.value)


# --- A: the SHM pools ---

def test_without_the_block_no_node_has_a_pool():
    assert pools(render_dataflow(load_robot(ROBOT_YAML), SITE, REPO)) == {}


@pytest.mark.parametrize("flow", ["nav", "localization", "mapping"])
def test_the_pools_go_on_exactly_the_named_nodes_of_every_flow(tmp_path, flow):
    robot = robot_with(tmp_path, P4B)
    site, kw = (None, {"map_dir": "/nav-test/map"}) if flow == "mapping" else (SITE, {})
    assert pools(render_dataflow(robot, site, REPO, flow=flow, **kw)) == {"rslidar": 64 * MIB, "super_lio": 64 * MIB}


def test_the_pool_is_written_as_dora_reads_it(tmp_path):
    text = render_dataflow(robot_with(tmp_path, "dora:\n  shared_memory_pool_size: {super_lio: 8MiB}\n"), SITE, REPO)
    block = text.split("  - id: super_lio\n", 1)[1].split("\n  - id: ", 1)[0]
    assert "\n    shared_memory_pool_size: 8388608" in "\n" + block


@pytest.mark.parametrize("name,flow", [("no_such_node", "nav"), ("cloud_to_scan", "mapping")])
def test_a_pool_for_a_node_the_flow_does_not_have_is_refused(tmp_path, name, flow):
    robot = robot_with(tmp_path, "dora:\n  shared_memory_pool_size: {%s: 64MiB}\n" % name)
    site, kw = (None, {"map_dir": "/nav-test/map"}) if flow == "mapping" else (SITE, {})
    with pytest.raises(ProfileError) as e:
        render_dataflow(robot, site, REPO, flow=flow, **kw)
    assert "dora.shared_memory_pool_size.%s: not a node of the %s dataflow" % (name, flow) in str(e.value), str(e.value)


def test_a_driver_cannot_set_the_pool_itself():
    with pytest.raises(ProfileError) as e:
        _node_block("lidar", {"node": {"path": "x", "shared_memory_pool_size": 1}}, "drv.yaml", "lidar", {})
    assert "drv.yaml: node.shared_memory_pool_size: " in str(e.value)
    assert "the robot profile's dora.shared_memory_pool_size" in str(e.value), str(e.value)


def test_a_module_description_cannot_set_the_pool_itself():
    m = {"nodes": [{"id": "a", "path": "p", "shared_memory_pool_size": 1}]}
    with pytest.raises(ProfileError) as e:
        modules._check_nodes(m, "mod.yaml", "localization", False, False, False)
    assert "mod.yaml: nodes[0].shared_memory_pool_size: " in str(e.value)
    assert "the robot profile's dora.shared_memory_pool_size" in str(e.value), str(e.value)


# --- B: the zenoh overlay ---

@pytest.mark.parametrize("flow", ["nav", "localization", "mapping"])
def test_the_overlay_file_is_p4b_s(tmp_path, flow):
    robot = robot_with(tmp_path, P4B)
    site, kw = (None, {"map_dir": "/nav-test/map"}) if flow == "mapping" else (SITE, {})
    assert assemble_configs(robot, site, {}, REPO, flow=flow, **kw)[OVERLAY] == P4B_OVERLAY


def test_the_queue_is_the_profile_s(tmp_path):
    cfg = assemble_configs(robot_with(tmp_path, "dora:\n  zenoh_real_time_queue: 4\n"), SITE, {}, REPO)
    assert cfg[OVERLAY]["transport"]["link"]["tx"]["queue"]["size"] == {"real_time": 4}


def test_without_the_queue_no_overlay(tmp_path):
    robot = robot_with(tmp_path, "dora:\n  shared_memory_pool_size: {rslidar: 64MiB}\n")
    assert OVERLAY not in assemble_configs(robot, SITE, {}, REPO)
    assert "ZENOH_OVERLAY" not in render_bringup_env(robot, REPO)


def test_bringup_env_names_the_overlay_before_the_render_id(tmp_path):
    env = render_bringup_env(robot_with(tmp_path, P4B), REPO, render_id="0123456789abcdef")
    assert env.endswith("CONFLICTING_USER_UNITS=''\nZENOH_OVERLAY=gen/zenoh-overlay.json5\nRENDER_ID=0123456789abcdef\n")


def test_no_node_env_carries_the_overlay(tmp_path):
    # Dora's daemon drops DORA_ZENOH_CONFIG_OVERLAY from a node's env: only the daemon's own environment applies
    for flow in ("nav", "localization"):
        for n in nodes(render_dataflow(robot_with(tmp_path, P4B), SITE, REPO, flow=flow)).values():
            assert "DORA_ZENOH_CONFIG_OVERLAY" not in (n.get("env") or {}), n["id"]


# The overlay reaches the nodes only through the Dora daemon's environment: autostart.sh hands it over, and the banner
# of every flow that has one says how to start the daemon by hand (dora up, then dora start, as the banner's "Run")
HAND_UP = "DORA_ZENOH_CONFIG_OVERLAY=$PWD/gen/zenoh-overlay.json5 dora up"


def banner(text):
    return text[:text.index("\nnodes:\n")].splitlines()


def overlay_note(text):
    lines = banner(text)
    return lines[[i for i, line in enumerate(lines) if "zenoh overlay" in line][0]:]


def note_commands(note):
    """The note's commands as they are pasted: its indented lines without the comment marker."""
    return [line[4:] for line in note if line.startswith("#   ")]


@pytest.mark.parametrize("flow", ["nav", "localization", "mapping"])
def test_the_banner_says_how_the_daemon_gets_the_overlay(tmp_path, flow):
    site, kw = (None, {"map_dir": "/nav-test/map"}) if flow == "mapping" else (SITE, {})
    text = render_dataflow(robot_with(tmp_path, P4B), site, REPO, flow=flow, **kw)
    note = overlay_note(text)
    assert all(line.startswith("# ") and len(line) <= 120 for line in note), note
    cmds = note_commands(note)
    start = [line for line in banner(text) if line.startswith("# Run from this directory")][0]
    start = start.split(": ", 1)[1].split("  (or autostart.sh)")[0]
    assert cmds == [HAND_UP,
                    "python3 ../common/daemon_overlay.py $PWD/gen/zenoh-overlay.json5 && \\",
                    "  " + start], cmds                                 # the check gates the start
    # from this directory (apps/<apps_dir>/, made by the render: not in the tree)
    assert os.path.isfile(os.path.normpath(os.path.join(REPO, "apps", load_robot(ROBOT_YAML)["apps_dir"],
                                                        "../common/daemon_overlay.py")))
    assert "dora stop, dora destroy" in "\n".join(note), note
    assert ("autostart.sh" in "\n".join(note)) == (flow == "nav"), note    # only the nav flow is autostart.sh's
    script = tmp_path / "hand_start.sh"
    script.write_text("\n".join(cmds) + "\n")
    r = subprocess.run(["bash", "-n", str(script)], capture_output=True, text=True)
    assert r.returncode == 0, r.stderr                                    # it pastes into a shell as it is


def test_a_workspace_render_names_the_core_s_checker(tmp_path):
    # a package's dataflow is rendered outside the tree: the checker is the Dora Nav checkout's, by its absolute path
    layout = _package(tmp_path, "dora:\n  zenoh_real_time_queue: 16\n")
    cmds = note_commands(overlay_note(render_dataflow(load_robot(layout.robot("hunter_dora")[0]), SITE, layout)))
    assert cmds[1] == "python3 %s $PWD/gen/zenoh-overlay.json5 && \\" % os.path.join(REPO, "apps", "common",
                                                                                         "daemon_overlay.py"), cmds


@pytest.mark.parametrize("block", ["", "dora:\n  shared_memory_pool_size: {rslidar: 64MiB}\n"])
def test_without_an_overlay_the_banner_has_no_note(tmp_path, block):
    lines = banner(render_dataflow(robot_with(tmp_path, block), SITE, REPO))
    assert not any("zenoh" in line or "DORA_ZENOH" in line for line in lines), lines


# Dora 1.1's spawner drops these from a node's env: (binaries/daemon/src/spawn/spawner.rs): the deployment's zenoh
# settings reach a node only from the daemon's environment, the control-plane wiring the daemon sets itself
DEPLOYMENT = ["ZENOH_CONFIG", "DORA_ZENOH_CONFIG_OVERLAY", "DORA_ZENOH_OPEN_TIMEOUT_MS"]
CONTROL = ["DORA_NODE_CONFIG", "DORA_RUNTIME_CONFIG", "DORA_ZENOH_LISTEN", "DORA_ZENOH_LISTEN_EXTRA",
           "DORA_ZENOH_CONNECT", "DORA_ZENOH_MULTICAST", "DORA_RUN_PARENT_PID"]


def _refusal(name):
    return ("Dora takes %s only from the daemon's environment" % name if name in DEPLOYMENT else
            "Dora sets %s for each node itself" % name)


@pytest.mark.parametrize("name", DEPLOYMENT + CONTROL)
def test_a_driver_env_dora_would_drop_is_refused(name):
    with pytest.raises(ProfileError) as e:
        _node_block("lidar", {"node": {"path": "x", "env": {name: "/a.json5"}}}, "drv.yaml", "lidar", {})
    assert "drv.yaml: node.env.%s: %s" % (name, _refusal(name)) in str(e.value), str(e.value)
    assert ("dora.zenoh_real_time_queue" in str(e.value)) == (name in DEPLOYMENT[:2]), str(e.value)


@pytest.mark.parametrize("name", DEPLOYMENT + CONTROL)
def test_a_description_env_dora_would_drop_is_refused(tmp_path, name):
    with pytest.raises(ProfileError) as e:
        _expand(None, load_robot(ROBOT_YAML), {"_file": "mod.yaml"}, 0, {"id": "a", "env": {name: "/a.json5"}}, {},
                "nav", {})
    assert "mod.yaml: nodes[0].env.%s: %s" % (name, _refusal(name)) in str(e.value), str(e.value)


def _package(tmp_path, block):
    pkg = tmp_path / "pkg"
    (pkg / "robots" / "hunter_dora").mkdir(parents=True, exist_ok=True)
    (pkg / PACKAGE_MANIFEST).write_text('manifest_version: "1.1"\npackage: dora-test\n'
                                        'requires: {robot_profile: ">=1.5,<2"}\n')
    text = open(ROBOT_YAML).read().replace("robot: hunter_se\n", "robot: hunter_dora\n", 1)
    (pkg / "robots" / "hunter_dora" / "robot.yaml").write_text(text + "\n" + block)
    return Layout(REPO, str(pkg), str(tmp_path / "ws"))


def test_the_render_id_covers_the_overlay(tmp_path):
    def render(q):      # the same package and workspace each time: only the queue differs
        layout = _package(tmp_path, "dora:\n  zenoh_real_time_queue: %d\n" % q)
        gen, files, rid = render_outputs(layout, "hunter_dora", SITE_NAME, {})
        return dict(files)[os.path.join(gen, OVERLAY)], dict(files)[os.path.join(gen, "bringup.env")], rid
    a, b, a2 = render(16), render(8), render(16)
    assert a == a2
    assert json.loads(a[0]) == P4B_OVERLAY and json.loads(b[0]) != P4B_OVERLAY
    assert "ZENOH_OVERLAY=gen/zenoh-overlay.json5\n" in a[1] and a[2] != b[2]
