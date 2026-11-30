"""The dataflow, bridge.json and bringup.env rendered from robots/tracer_mini + sites/garage_20261121, and render.py.

Golden files (tests/golden/tracer_mini/): tracer_nav.yml is a byte copy of apps/tracer/tracer_nav.yml at 06fac01;
bridge_installed.json is a byte copy of the bridge config installed on the car (opt/nav-bridge/tracer.json).

The generated dataflow is compared parsed, node by node, in order (id, path, args, env, inputs with source and
queue_size, outputs, restart policy: every key of every node). Allowed differences, and only these:
  - CONFIG_MOVED: a node's config path points into gen/ (relative to the dataflow directory, apps/tracer/);
  - ARGS_ADDED: super_lio, loc_refine, loc_trust and cloud_to_scan get `args`, their generated config (before, the
    first three read their *_tracer.* default and cloud_to_scan used its code defaults);
  - NAV_API_ADDED (2026-11-29, docs/NAV_API.md): navcmd, the navigation interface's server, gets NAV_ROBOT_ID, the
    status inputs (goal_status, pose, trust, gate, chassis) and the cancel_request output; cmd_gate gets the
    cancel_request input. Nothing else of the Tracer's dataflow changes.
bridge.json equals the installed config with NAV_VIZ_CMD_GOAL_ENABLED=1, except the robot_model_* keys (new; the
bridge of today ignores them), keys starting with "_" and FORMAT_ADDED: "format" (R1, 2026-11-30), the file's format
version from contracts/versions.yaml bridge_json; Studio's bridge ignores it before R1 and checks its major after.
bridge_installed.json stays the byte copy of the car's file (which has no "format").
"""
import copy
import hashlib
import importlib.util
import json
import os
import re
import shlex
import shutil
import subprocess
import sys

import pytest
import yaml

import render as render_cli
from profile_lib.render_configs import render_configs
from profile_lib.render_dataflow import render_bridge, render_bringup_env, render_dataflow
from profile_lib.schema import ProfileError, load_robot, load_site
from profile_lib import versions as versions_mod

REPO = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", "..", ".."))
GOLDEN = os.path.join(REPO, "tests", "golden", "tracer_mini")
ROBOT = os.path.join(REPO, "robots", "tracer_mini", "robot.yaml")
SITE = os.path.join(REPO, "sites", "garage_20261121", "site.yaml")
RENDER = os.path.join(REPO, "tools", "profile", "render.py")
TEMPLATES = os.path.join(REPO, "tools", "profile", "templates")

# (node id, key[, env name]): (value in tracer_nav.yml, value in the generated dataflow)
CONFIG_MOVED = {
    ("livox", "env", "LIVOX_CONFIG"): ("../../modules/drivers/livox_driver/config/MID360_tracer.json",
                                       "gen/lidar.json"),
    ("hdl", "args"): ("hdl_tracer_live.json", "gen/hdl.json"),
    ("goal_resume", "args"): ("../../modules/interface/goal_resume_dora/config/goal_resume_tracer.json",
                              "gen/goal_resume.json"),
    ("astar_planner", "args"): ("../../modules/planner/global_planner/astar_planner_dora/config/"
                                "astar_planner_tracer.json", "gen/astar_planner.json"),
    ("pure_pursuit", "args"): ("../../modules/planner/local_planner/pure_pursuit_dora/config/pure_pursuit_tracer.json",
                               "gen/pure_pursuit.json"),
    ("cmd_gate", "args"): ("../../modules/safety/cmd_gate_dora/config/cmd_gate_tracer.json", "gen/cmd_gate.json"),
    ("tracer", "args"): ("../../modules/chassis/tracer_dora_node/config/tracer_mini.json", "gen/chassis.json"),
}
ARGS_ADDED = {
    "super_lio": "gen/super_lio.yaml",
    "loc_refine": "gen/loc_refine.yaml",
    "loc_trust": "gen/loc_trust.json",
    "cloud_to_scan": "gen/cloud_to_scan.json",
}
# navigation interface v1 (docs/NAV_API.md): node id -> keys added to the node (inputs merged, outputs appended)
NAV_API_ADDED = {
    "navcmd": {"env": {"NAV_ROBOT_ID": "tracer"},
               "inputs": {"goal_status": "pure_pursuit/goal_status", "pose": "pose_fuser/map_base",
                          "trust": "loc_trust/status", "gate": "cmd_gate/state", "chassis": "tracer/state"},
               "outputs": ["cancel_request"]},
    "cmd_gate": {"inputs": {"cancel_request": "navcmd/cancel_request"}},
}
NODE_CONFIGS = {"hdl.json", "super_lio.yaml", "loc_refine.yaml", "loc_trust.json", "goal_resume.json",
                "astar_planner.json", "pure_pursuit.json", "cmd_gate.json", "cloud_to_scan.json", "chassis.json",
                "lidar.json"}
SIM_CONFIGS = {"sim2d.json"}      # rendered with the node configs, read by apps/nav_sim2d.yml only
BRIDGE_ROBOT_KEYS = {"robot_id", "map_yaml", "map_pcd", "footprint", "robot_model", "robot_model_file",
                     "robot_model_color", "robot_model_pose", "robot_model_sha256"}
# the Tracer STL: a byte copy of Studio plugins/dviz/assets/tracer_mini.stl (d6ed4e6), the model Studio embeds
TRACER_STL_SHA256 = "f13235431306a6b36264f9a3a56f24191c177c85bec0a1403a64e5c6ab8e065c"
BRINGUP_KEYS = ["ROBOT_ID", "DATAFLOW_NAME", "DATAFLOW_FILE", "APPS_DIR", "CHASSIS_NODE", "WAIT_PING", "WAIT_LINK",
                "CONFLICTING_USER_UNITS"]


def parse_file(path):
    with open(path) as f:
        return json.load(f) if path.endswith(".json") else yaml.safe_load(f)


def tracer():
    return load_robot(ROBOT)


def site():
    return load_site(SITE)


def tracer_with(**patch):
    """The Tracer profile, loaded, with a__b=value set (as test_golden_configs.tracer_with)."""
    robot = load_robot(ROBOT)
    for dotted, value in patch.items():
        d = robot
        keys = dotted.split("__")
        for k in keys[:-1]:
            d = d.setdefault(k, {})
        d[keys[-1]] = value
    return robot


def bringup(text):
    """KEY=VALUE lines of bringup.env (shell words) -> {key: value}; comments and blank lines skipped."""
    out = {}
    for line in text.splitlines():
        if not line.strip() or line.startswith("#"):
            continue
        key, sep, value = line.partition("=")
        assert sep and re.fullmatch(r"[A-Z_]+", key), line
        words = shlex.split(value)
        assert len(words) <= 1, line          # one shell word: sourcing gives exactly this value
        out[key] = words[0] if words else ""
    return out


# --- a scratch copy of the repository's inputs (profiles, drivers, module descriptions and defaults, port types, the
# bridge's template) ---

@pytest.fixture
def repo(tmp_path):
    root = tmp_path / "repo"
    for rel in ("robots", "sites", "contracts", os.path.join("tools", "profile", "templates"),
                os.path.join("modules", "_catalog"), "types"):
        shutil.copytree(os.path.join(REPO, rel), str(root / rel))
    for dirpath, dirnames, _ in os.walk(os.path.join(REPO, "modules")):
        if os.path.basename(dirpath) == "config":
            rel = os.path.relpath(dirpath, REPO)
            shutil.copytree(dirpath, str(root / rel))
            dirnames[:] = []
    return root


def edit_yaml(path, fn):
    with open(str(path)) as f:
        doc = yaml.safe_load(f)
    fn(doc)
    with open(str(path), "w") as f:
        yaml.safe_dump(doc, f, sort_keys=False)


def driver_file(repo, name):
    return repo / "robots" / "_drivers" / (name + ".yaml")


def run_cli(*args, env=None):
    base = {k: v for k, v in os.environ.items() if not k.startswith("NAV_VIZ_")}
    base.update(env or {})
    return subprocess.run([sys.executable, RENDER] + list(args), capture_output=True, text=True, env=base,
                          timeout=60)


def snapshot(root):
    """{relative path: (bytes, mtime_ns)} of every file under root."""
    out = {}
    for dirpath, _, files in os.walk(str(root)):
        for name in files:
            p = os.path.join(dirpath, name)
            with open(p, "rb") as f:
                out[os.path.relpath(p, str(root))] = (f.read(), os.stat(p).st_mtime_ns)
    return out


# --- the dataflow ---

def golden_nodes():
    return parse_file(os.path.join(GOLDEN, "tracer_nav.yml"))["nodes"]


def expected_nodes():
    """tracer_nav.yml with exactly the allowed differences applied."""
    nodes = copy.deepcopy(golden_nodes())
    by_id = {n["id"]: n for n in nodes}
    for (node_id, *path), (old, new) in CONFIG_MOVED.items():
        d = by_id[node_id]
        for k in path[:-1]:
            d = d[k]
        assert d[path[-1]] == old, (node_id, path)
        d[path[-1]] = new
    for node_id, args in ARGS_ADDED.items():
        assert "args" not in by_id[node_id], node_id
        by_id[node_id]["args"] = args
    for node_id, added in NAV_API_ADDED.items():
        d = by_id[node_id]
        assert "env" not in d or "NAV_ROBOT_ID" not in d["env"], node_id
        if "env" in added:
            d.setdefault("env", {}).update(added["env"])
        for k, src in added.get("inputs", {}).items():
            assert k not in d["inputs"], (node_id, k)
            d["inputs"][k] = src
        d["outputs"] = list(d["outputs"]) + [o for o in added.get("outputs", []) if o not in d["outputs"]]
    return nodes


def test_dataflow_matches_golden():
    got = yaml.safe_load(render_dataflow(tracer(), site(), REPO))
    assert list(got) == ["nodes"]
    want = expected_nodes()
    assert [n["id"] for n in got["nodes"]] == [n["id"] for n in want]     # same nodes, same order
    for g, w in zip(got["nodes"], want):
        assert g == w, g["id"]                                          # every key of the node, exactly


def test_dataflow_paths_are_textually_today():
    got = {n["id"]: n for n in yaml.safe_load(render_dataflow(tracer(), site(), REPO))["nodes"]}
    for n in golden_nodes():
        assert got[n["id"]]["path"] == n["path"]
    assert got["loc_refine"]["env"]["MAP_PCD"] == "/home/nvidia/nvme/tracer_slam/maps/garage_20261121/map.pcd"


def test_every_config_the_dataflow_names_is_rendered():
    nodes = yaml.safe_load(render_dataflow(tracer(), site(), REPO))["nodes"]
    named = set()
    for n in nodes:
        values = [n.get("args", "")] + list((n.get("env") or {}).values())
        named |= {v[len("gen/"):] for v in values if isinstance(v, str) and v.startswith("gen/")}
    assert named == NODE_CONFIGS
    assert set(render_configs(tracer(), site(), {}, REPO)) == NODE_CONFIGS | SIM_CONFIGS


def test_dataflow_header_and_shape():
    text = render_dataflow(tracer(), site(), REPO)
    head = text.split("\nnodes:", 1)[0]
    assert all(l.startswith("#") for l in head.splitlines()), head
    for want in ("do not edit", "robots/tracer_mini/robot.yaml", "sites/garage_20261121/site.yaml",
                 "dora start tracer-nav.gen.yml --name tracer-nav", "NOT armed"):
        assert want in head, want
    assert not re.search(r"@[A-Z_]+@", text)
    assert "\n##" not in text                     # template-only notes stay in the template
    top = [l for l in text.splitlines() if re.match(r"[A-Za-z_]", l)]
    assert top == ["nodes:"]                      # viz_overlay.py appends the bridge to the last top-level key


def load_viz_overlay():
    spec = importlib.util.spec_from_file_location("viz_overlay", os.path.join(REPO, "apps", "common", "viz_overlay.py"))
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


def test_viz_bridge_inputs_find_their_sources():
    viz = load_viz_overlay()
    with open(os.path.join(REPO, "apps", "common", "viz_bridge.yml.in")) as f:
        overlay = f.read()
    # every source is a role port, bound through gen/ports.json (the renderer's assemble_ports)
    from profile_lib.assemble import assemble_ports
    assert "@PORT:chassis.state@" in overlay
    overlay = viz.bind_ports(overlay, assemble_ports(tracer(), REPO)["ports"])
    assert viz.missing_sources(render_dataflow(tracer(), site(), REPO), overlay) == []


def test_dataflow_is_deterministic_and_env_isolated(monkeypatch):
    first = render_dataflow(tracer(), site(), REPO)
    monkeypatch.setenv("FOO", "1")
    monkeypatch.setenv("NAV_VIZ_CMD_GOAL_ENABLED", "1")
    assert render_dataflow(tracer(), site(), REPO) == first


def test_dataflow_does_not_mutate_the_profile():
    robot = tracer()
    before = copy.deepcopy(robot)
    render_dataflow(robot, site(), REPO)
    render_bridge(robot, site(), {}, REPO)
    render_bringup_env(robot, REPO)
    assert robot == before


def test_chassis_node_id_comes_from_the_profile():
    nodes = yaml.safe_load(render_dataflow(tracer_with(chassis__node_id="base"), site(), REPO))["nodes"]
    ids = [n["id"] for n in nodes]
    assert "tracer" not in ids and ids[-2] == "base"
    by_id = {n["id"]: n for n in nodes}
    assert by_id["cmd_gate"]["inputs"]["chassis"] == "base/state"
    assert by_id["nav_logger"]["inputs"]["chassis_state"] == "base/state"


@pytest.mark.parametrize("patch,field", [
    ({"chassis__node_id": "navcmd"}, "chassis.node_id"),           # already a node of the dataflow
    ({"chassis__node_id": "a/b"}, "chassis.node_id"),
    ({"apps_dir": "../x"}, "apps_dir"),
    ({"dataflow_name": "tracer nav"}, "dataflow_name"),
])
def test_bad_dataflow_names_are_errors(patch, field):
    with pytest.raises(ProfileError) as e:
        render_dataflow(tracer_with(**patch), site(), REPO)
    assert "robots/tracer_mini/robot.yaml" in str(e.value) and field in str(e.value), str(e.value)


@pytest.mark.parametrize("kind,name,field", [("chassis", "tracer_agilex", "chassis.driver"),
                                             ("lidar", "livox_mid360", "sensors.lidar.driver")])
def test_unimplemented_driver_refuses_dataflow(repo, kind, name, field):
    edit_yaml(driver_file(repo, name), lambda d: d.update(implemented=False))
    with pytest.raises(ProfileError) as e:
        render_dataflow(tracer(), site(), str(repo))
    msg = str(e.value)
    assert field in msg and name in msg and "not implemented" in msg, msg
    render_configs(tracer(), site(), {}, str(repo))      # node configs still render


def _set(path, value):
    def fn(doc):
        d = doc
        for k in path[:-1]:
            d = d[k]
        if value is None:
            d.pop(path[-1])
        else:
            d[path[-1]] = value
    return fn


@pytest.mark.parametrize("name,path,value,field", [
    ("tracer_agilex", ("node", "restart_polcy"), "on-failure", "node.restart_polcy"),   # typo
    ("tracer_agilex", ("node", "id"), "tracer", "node.id"),            # the chassis id is chassis.node_id
    ("tracer_agilex", ("node", "path"), None, "node.path"),
    ("tracer_agilex", ("node", "outputs"), ["odom"], "tracer/state"),  # cmd_gate and nav_logger read it
    ("tracer_agilex", ("node", "inputs", "cmd_vel"), "cmd_gate", "node.inputs.cmd_vel"),
    ("tracer_agilex", ("node", "inputs", "cmd_vel"), "cmd_gate/cmd_vell", "cmd_gate/cmd_vell"),
    ("tracer_agilex", ("node", "restart_policy"), "sometimes", "node.restart_policy"),
    ("tracer_agilex", ("node", "args"), "@GENN@/chassis.json", "node.args"),
    ("livox_mid360", ("node", "id"), None, "node.id"),
    ("livox_mid360", ("node", "env", "POINT_CLOUD_FORMAT"), ["MID360"], "node.env.POINT_CLOUD_FORMAT"),
    ("livox_mid360", ("node", "outputs"), ["pointcloud"], "livox/imu"),
    ("livox_mid360", ("node", "id"), "hdl", "node.id"),                # already a node of the dataflow
    ("livox_mid360", ("nodes",), {}, "nodes"),                         # unknown top-level field
])
def test_bad_driver_node_block_names_file_and_field(repo, name, path, value, field):
    edit_yaml(driver_file(repo, name), _set(path, value))
    with pytest.raises(ProfileError) as e:
        render_dataflow(tracer(), site(), str(repo))
    msg = str(e.value)
    assert "robots/_drivers/%s.yaml" % name in msg and field in msg, msg


# --- bridge.json ---

def comparable(bridge):
    """bridge.json without the allowed differences; FORMAT_ADDED: "format" must be the bridge_json version."""
    if "format" in bridge:
        assert bridge["format"] == versions_mod.load_versions(REPO)["interfaces"]["bridge_json"]["version"].__str__()
    return {k: v for k, v in bridge.items()
            if not k.startswith("_") and not k.startswith("robot_model_") and k != "format"}


def test_bridge_has_its_format_version():                  # FORMAT_ADDED (R1)
    got = render_bridge(tracer(), site(), {}, REPO)
    assert got["format"] == "1.0"
    assert "format" not in parse_file(os.path.join(GOLDEN, "bridge_installed.json"))


def test_bridge_matches_installed_when_enabled():
    got = render_bridge(tracer(), site(), {"NAV_VIZ_CMD_GOAL_ENABLED": "1"}, REPO)
    want = parse_file(os.path.join(GOLDEN, "bridge_installed.json"))
    assert comparable(got) == want
    assert got["robot_model"] == "tracer_mini"


@pytest.mark.parametrize("env", [{}, {"NAV_VIZ_CMD_GOAL_ENABLED": "0"}, {"NAV_VIZ_CMD_GOAL_ENABLED": "true"},
                                 {"NAV_VIZ_CMD_GOAL_ENABLED": ""}, {"FOO": "1"}])
def test_bridge_goal_channel_off_unless_enabled(env):
    got = render_bridge(tracer(), site(), env, REPO)
    assert got["cmd"]["goal_enabled"] is False
    want = parse_file(os.path.join(GOLDEN, "bridge_installed.json"))
    want["cmd"]["goal_enabled"] = False
    assert comparable(got) == want


def test_bridge_model_fields():
    got = render_bridge(tracer(), site(), {}, REPO)
    stl = os.path.join(REPO, "robots", "tracer_mini", "model", "tracer_mini.stl")
    assert got["robot_model_file"] == stl and os.path.isabs(got["robot_model_file"])
    with open(stl, "rb") as f:
        assert hashlib.sha256(f.read()).hexdigest() == TRACER_STL_SHA256
    assert got["robot_model_sha256"] == TRACER_STL_SHA256
    assert got["robot_model_color"] == [64, 64, 64, 255]
    assert got["robot_model_pose"] == {"xyz": [0.0, 0.0, 0.0], "rpy": [0.0, 0.0, 0.0]}
    assert got["robot_model"] == "tracer_mini"


def test_bridge_without_model_draws_none():
    got = render_bridge(tracer_with(studio={}), site(), {}, REPO)
    assert got["robot_model"] is None            # explicit null: the bridge's default would be tracer_mini
    assert not [k for k in got if k.startswith("robot_model_")]


@pytest.mark.parametrize("model", [{"file": "model/nope.stl"}, {"file": "model/NOTICE.md"},
                                   {"file": "/etc/hostname.stl"}])
def test_bad_model_file_is_an_error(model):
    m = {"color": [64, 64, 64, 255], "pose": {"xyz": [0.0] * 3, "rpy": [0.0] * 3}}
    m.update(model)
    with pytest.raises(ProfileError) as e:
        render_bridge(tracer_with(studio={"model": m}), site(), {}, REPO)
    assert "robots/tracer_mini/robot.yaml" in str(e.value) and "studio.model.file" in str(e.value), str(e.value)


def test_bridge_template_holds_only_defaults():
    t = parse_file(os.path.join(TEMPLATES, "bridge.json"))
    assert not BRIDGE_ROBOT_KEYS & set(t)
    assert t["cmd"]["goal_enabled"] is False     # off in the repository; the car turns it on (env file)
    installed = parse_file(os.path.join(GOLDEN, "bridge_installed.json"))
    for k in set(installed) - BRIDGE_ROBOT_KEYS - {"cmd"}:
        assert t[k] == installed[k], k


# --- bringup.env ---

def test_bringup_env_values():
    env = bringup(render_bringup_env(tracer(), REPO))
    assert list(env) == BRINGUP_KEYS
    assert env == {"ROBOT_ID": "tracer", "DATAFLOW_NAME": "tracer-nav", "DATAFLOW_FILE": "tracer-nav.gen.yml",
                   "APPS_DIR": "tracer", "CHASSIS_NODE": "tracer", "WAIT_PING": "192.168.2.158",
                   "WAIT_LINK": "can_usb", "CONFLICTING_USER_UNITS": "superlio-loc tracer-loc"}


def test_bringup_env_sources_in_bash(tmp_path):
    p = tmp_path / "bringup.env"
    p.write_text(render_bringup_env(tracer(), REPO))
    r = subprocess.run(["bash", "-c", 'set -eu; . "$1"; printf "%s|" "$WAIT_PING" "$WAIT_LINK" '
                        '"$CONFLICTING_USER_UNITS" "$DATAFLOW_FILE" "$CHASSIS_NODE"', "_", str(p)],
                       capture_output=True, text=True)
    assert r.returncode == 0, r.stderr
    assert r.stdout == "192.168.2.158|can_usb|superlio-loc tracer-loc|tracer-nav.gen.yml|tracer|"


def test_tracer_profile_derives_its_waits():
    with open(ROBOT) as f:
        raw = yaml.safe_load(f)
    assert "wait_for" not in raw["bringup"]       # derived from lidar_ip and chassis.params.port (ruling R7)
    env = bringup(render_bringup_env(tracer_with(sensors__lidar__network={"nic": "eno1", "host_ip": "10.0.0.2",
                                                                          "lidar_ip": "10.0.0.3"},
                                                 chassis__params={"port": "can0"}), REPO))
    assert (env["WAIT_PING"], env["WAIT_LINK"]) == ("10.0.0.3", "can0")


@pytest.mark.parametrize("wait_for,ping,link", [
    ([], "", ""),                                            # given: wait for nothing
    ([{"ping": "192.168.2.158"}], "192.168.2.158", ""),
    ([{"link_up": "can_usb"}, {"ping": "192.168.2.158"}], "192.168.2.158", "can_usb"),
])
def test_given_wait_for_is_used(wait_for, ping, link):
    env = bringup(render_bringup_env(tracer_with(bringup__wait_for=wait_for), REPO))
    assert (env["WAIT_PING"], env["WAIT_LINK"]) == (ping, link)


@pytest.mark.parametrize("wait_for,field,source", [
    ([{"ping": "192.168.2.159"}], "bringup.wait_for[0].ping", "sensors.lidar.network.lidar_ip"),
    ([{"ping": "192.168.2.158"}, {"link_up": "can0"}], "bringup.wait_for[1].link_up", "chassis.params.port"),
    ([{"http": "x"}], "bringup.wait_for[0].http", "ping"),
    ([{"ping": 7}], "bringup.wait_for[0].ping", "string"),
])
def test_given_wait_for_must_match_the_profile(wait_for, field, source):
    with pytest.raises(ProfileError) as e:
        render_bringup_env(tracer_with(bringup__wait_for=wait_for), REPO)
    msg = str(e.value)
    assert "robots/tracer_mini/robot.yaml" in msg and field in msg and source in msg, msg


def test_link_wait_only_when_the_driver_declares_it(repo):
    edit_yaml(driver_file(repo, "tracer_agilex"), lambda d: d.pop("bringup_link_param"))
    env = bringup(render_bringup_env(tracer(), str(repo)))
    assert (env["WAIT_PING"], env["WAIT_LINK"]) == ("192.168.2.158", "")


@pytest.mark.parametrize("patch,field", [
    ({"bringup__conflicting_user_units": ["superlio-loc", "x;reboot"]}, "bringup.conflicting_user_units[1]"),
    ({"sensors__lidar__network": {"lidar_ip": "$(reboot)"}}, "sensors.lidar.network.lidar_ip"),
    ({"chassis__params": {"port": "can usb"}}, "chassis.params.port"),
    ({"robot_id": "tracer'x"}, "robot_id"),
])
def test_bringup_env_refuses_unsafe_values(patch, field):
    with pytest.raises(ProfileError) as e:
        render_bringup_env(tracer_with(**patch), REPO)
    assert field in str(e.value), str(e.value)


# --- render.py ---

GEN_FILES = NODE_CONFIGS | SIM_CONFIGS | {"bridge.json", "bringup.env", "ports.json"}


def test_cli_default_repo_is_the_scripts_repo():
    assert os.path.samefile(render_cli.default_repo(), REPO)


def test_cli_writes_files_and_exits_2_on_error(repo):
    r = run_cli("--repo", str(repo), "--robot", "tracer_mini", "--site", "garage_20261121")
    assert r.returncode == 0, r.stderr
    app = repo / "apps" / "tracer"
    assert sorted(os.listdir(str(app))) == ["gen", "tracer-nav.gen.yml"]
    assert set(os.listdir(str(app / "gen"))) == GEN_FILES          # no temporary files left behind
    # the written bytes are what the library renders
    robot, s = load_robot(str(repo / "robots/tracer_mini/robot.yaml")), load_site(str(repo / "sites/garage_20261121/site.yaml"))
    rid = bringup((app / "gen" / "bringup.env").read_text())["RENDER_ID"]
    assert (app / "tracer-nav.gen.yml").read_text() == render_dataflow(robot, s, str(repo), render_id=rid)
    assert (app / "gen" / "bringup.env").read_text() == render_bringup_env(robot, str(repo), render_id=rid)
    bridge = json.loads((app / "gen" / "bridge.json").read_text())
    assert bridge == json.loads(json.dumps(render_bridge(robot, s, {}, str(repo))))
    assert bridge["robot_model_file"] == str(repo / "robots/tracer_mini/model/tracer_mini.stl")
    for name in NODE_CONFIGS:
        assert parse_file(str(app / "gen" / name)) == json.loads(json.dumps(render_configs(robot, s, {}, str(repo))[name]))

    before = snapshot(app)
    prof = repo / "robots" / "tracer_mini" / "robot.yaml"
    prof.write_text(prof.read_text().replace("  min_linear: 0.0", "  min_linaer: 0.0"))
    r = run_cli("--repo", str(repo), "--robot", "tracer_mini", "--site", "garage_20261121")
    assert r.returncode == 2
    assert r.stderr.count("\n") == 1 and "kinematics.min_linaer" in r.stderr and "robot.yaml" in r.stderr, r.stderr
    assert snapshot(app) == before                # nothing in gen/ or the .gen.yml touched


def test_cli_render_is_byte_identical_twice(repo):
    args = ("--repo", str(repo), "--robot", "tracer_mini", "--site", "garage_20261121")
    assert run_cli(*args).returncode == 0
    first = {k: v[0] for k, v in snapshot(repo / "apps").items()}
    assert run_cli(*args, env={"FOO": "1", "NAV_VIZ_BRIDGE_CONFIG": "/x.json"}).returncode == 0
    assert {k: v[0] for k, v in snapshot(repo / "apps").items()} == first


def test_unimplemented_driver_refuses_dataflow_but_configs_only_ok(repo):
    edit_yaml(driver_file(repo, "tracer_agilex"), lambda d: d.update(implemented=False))
    args = ("--repo", str(repo), "--robot", "tracer_mini", "--site", "garage_20261121")
    r = run_cli(*args)
    assert r.returncode == 2
    assert "tracer_agilex" in r.stderr and "not implemented" in r.stderr, r.stderr
    assert not (repo / "apps").exists()           # nothing written
    r = run_cli(*args, "--configs-only")
    assert r.returncode == 0, r.stderr
    app = repo / "apps" / "tracer"
    assert os.listdir(str(app)) == ["gen"]        # no dataflow
    assert set(os.listdir(str(app / "gen"))) == NODE_CONFIGS | SIM_CONFIGS | {"bridge.json"}   # no bringup.env


def test_cli_late_error_leaves_the_last_render(repo):
    """An error found only by the dataflow renderer, after the node configs rendered: still nothing written."""
    args = ("--repo", str(repo), "--robot", "tracer_mini", "--site", "garage_20261121")
    assert run_cli(*args, env={"NAV_VIZ_CMD_GOAL_ENABLED": "1"}).returncode == 0
    before = snapshot(repo / "apps")
    edit_yaml(driver_file(repo, "tracer_agilex"), _set(("node", "outputs"), ["odom"]))
    prof = repo / "robots" / "tracer_mini" / "robot.yaml"
    prof.write_text(prof.read_text().replace("lookahead_dist: 0.6", "lookahead_dist: 0.7"))   # configs would change
    r = run_cli(*args)                                                    # and the goal channel would turn off
    assert r.returncode == 2 and "tracer/state" in r.stderr, r.stderr
    assert snapshot(repo / "apps") == before


@pytest.mark.parametrize("flag,name,field", [("--robot", "tracer_b", "robot"), ("--site", "garage_b", "site")])
def test_cli_profile_directory_must_match_its_name(repo, flag, name, field):
    src = "robots/tracer_mini" if flag == "--robot" else "sites/garage_20261121"
    shutil.copytree(str(repo / src), str(repo / os.path.dirname(src) / name))
    args = {"--robot": "tracer_mini", "--site": "garage_20261121"}
    args[flag] = name
    r = run_cli("--repo", str(repo), "--robot", args["--robot"], "--site", args["--site"])
    assert r.returncode == 2
    assert "%s/%s/" % (os.path.dirname(src), name) in r.stderr and ": %s: " % field in r.stderr, r.stderr


@pytest.mark.parametrize("name", ["../tracer_mini", "tracer mini", ""])
def test_cli_refuses_bad_profile_names(repo, name):
    r = run_cli("--repo", str(repo), "--robot", name, "--site", "garage_20261121")
    assert r.returncode == 2 and "--robot" in r.stderr, r.stderr


def _bridge_goal(repo):
    return json.loads((repo / "apps" / "tracer" / "gen" / "bridge.json").read_text())["cmd"]["goal_enabled"]


def test_cli_goal_channel_from_env_or_env_file(repo, tmp_path):
    args = ("--repo", str(repo), "--robot", "tracer_mini", "--site", "garage_20261121")
    assert run_cli(*args).returncode == 0
    assert _bridge_goal(repo) is False
    assert run_cli(*args, env={"NAV_VIZ_CMD_GOAL_ENABLED": "1"}).returncode == 0
    assert _bridge_goal(repo) is True
    on = tmp_path / "on.env"
    on.write_text("# dora-nav\nNAV_VIZ_BRIDGE=/opt/x\nexport NAV_VIZ_CMD_GOAL_ENABLED=\"1\"\n")
    assert run_cli(*args, "--env-file", str(on)).returncode == 0
    assert _bridge_goal(repo) is True
    off = tmp_path / "off.env"
    off.write_text("NAV_VIZ_BRIDGE=/opt/x\n")
    # given a file, only the file counts for the declared variables
    assert run_cli(*args, "--env-file", str(off), env={"NAV_VIZ_CMD_GOAL_ENABLED": "1"}).returncode == 0
    assert _bridge_goal(repo) is False
    r = run_cli(*args, "--env-file", str(tmp_path / "missing.env"))
    assert r.returncode == 2 and "missing.env" in r.stderr, r.stderr


def test_read_env_file_takes_declared_vars_only(tmp_path):
    p = tmp_path / "env"
    p.write_text("FOO=1\n; comment\n  NAV_VIZ_CMD_GOAL_ENABLED = '1'  \nNAV_VIZ_OTHER=2\n")
    assert render_cli.read_env_file(str(p)) == {"NAV_VIZ_CMD_GOAL_ENABLED": "1"}


def test_gitignore_covers_generated_files():
    with open(os.path.join(REPO, ".gitignore")) as f:
        lines = {l.strip() for l in f}
    assert {"apps/*/gen/", "apps/*/*.gen.yml"} <= lines


# --- fix round 1: writing as a set, render id, --out, absolute site maps ---

def _full(repo, env=None):
    return run_cli("--repo", str(repo), "--robot", "tracer_mini", "--site", "garage_20261121", env=env)


def _retune(repo, old, new):
    prof = repo / "robots" / "tracer_mini" / "robot.yaml"
    text = prof.read_text()
    assert old in text
    prof.write_text(text.replace(old, new))


def test_write_failure_leaves_previous_render_intact(repo):
    assert _full(repo).returncode == 0
    gen = repo / "apps" / "tracer" / "gen"
    (gen / "loc_refine.yaml").unlink()
    (gen / "loc_refine.yaml").mkdir()             # a target that cannot be replaced
    before = snapshot(repo / "apps")
    _retune(repo, "max_linear: 0.2", "max_linear: 0.15")   # chassis, cmd_gate, pure_pursuit would change
    r = _full(repo)
    assert r.returncode == 1 and r.stderr.count("\n") == 1 and "loc_refine.yaml" in r.stderr, r.stderr
    assert snapshot(repo / "apps") == before      # every file as before, no temporary file left


def test_write_failure_while_replacing_rolls_back(repo, monkeypatch):
    """A rename that fails half-way through the set: the files already replaced get their previous version back."""
    monkeypatch.delenv("NAV_VIZ_CMD_GOAL_ENABLED", raising=False)
    args = ["--repo", str(repo), "--robot", "tracer_mini", "--site", "garage_20261121"]
    assert render_cli.main(args) == 0
    before = snapshot(repo / "apps")
    _retune(repo, "max_linear: 0.2", "max_linear: 0.15")
    real, calls = os.replace, []

    def replace(src, dst):
        calls.append(os.path.basename(str(dst)))
        if str(src).endswith(".tmp") and str(dst).endswith("pure_pursuit.json"):
            raise OSError(5, "Input/output error", str(dst))
        return real(src, dst)

    monkeypatch.setattr(os, "replace", replace)
    assert render_cli.main(args) == 1
    monkeypatch.setattr(os, "replace", real)
    assert {"tracer-nav.gen.yml", "chassis.json", "cmd_gate.json"} <= set(calls[:calls.index("pure_pursuit.json")])
    assert snapshot(repo / "apps") == before


def _render_ids(repo):
    app = repo / "apps" / "tracer"
    env_id = bringup((app / "gen" / "bringup.env").read_text())["RENDER_ID"]
    flow_ids = re.findall(r"^# render id: (\S+)$", (app / "tracer-nav.gen.yml").read_text(), re.M)
    assert flow_ids == [env_id] and re.fullmatch(r"[0-9a-f]{16}", env_id), (flow_ids, env_id)
    return env_id


def test_render_id_consistent_and_changes_with_inputs(repo):
    assert _full(repo).returncode == 0
    first = _render_ids(repo)
    assert _full(repo).returncode == 0
    assert _render_ids(repo) == first             # same inputs, same id
    flow = (repo / "apps" / "tracer" / "tracer-nav.gen.yml").read_text()
    _retune(repo, "lookahead_dist: 0.6", "lookahead_dist: 0.7")   # changes gen/pure_pursuit.json only
    assert _full(repo).returncode == 0
    second = _render_ids(repo)
    assert second != first
    assert (repo / "apps" / "tracer" / "tracer-nav.gen.yml").read_text() == flow.replace(first, second)
    assert _full(repo, env={"NAV_VIZ_CMD_GOAL_ENABLED": "1"}).returncode == 0   # changes gen/bridge.json only
    assert _render_ids(repo) not in (first, second)


def test_configs_only_out_dir_leaves_live_gen_untouched(repo, tmp_path):
    assert _full(repo).returncode == 0
    before = snapshot(repo / "apps")
    out = tmp_path / "sim" / "gen"
    r = run_cli("--repo", str(repo), "--robot", "tracer_mini", "--site", "garage_20261121", "--configs-only",
                "--out", str(out))
    assert r.returncode == 0, r.stderr
    assert set(os.listdir(str(out))) == NODE_CONFIGS | SIM_CONFIGS | {"bridge.json"}
    for name in NODE_CONFIGS | SIM_CONFIGS | {"bridge.json"}:
        assert (out / name).read_bytes() == (repo / "apps" / "tracer" / "gen" / name).read_bytes(), name
    assert snapshot(repo / "apps") == before
    other = tmp_path / "other"
    r = run_cli("--repo", str(repo), "--robot", "tracer_mini", "--site", "garage_20261121", "--out", str(other))
    assert r.returncode == 2 and "--out" in r.stderr and "--configs-only" in r.stderr, r.stderr
    assert not other.exists() and snapshot(repo / "apps") == before
